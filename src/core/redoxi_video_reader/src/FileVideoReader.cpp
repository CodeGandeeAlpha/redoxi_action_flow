#include <redoxi_video_reader/FileVideoReader.hpp>
#include <redoxi_video_reader/backends/Nv12ColorConvert.hpp>
#include <redoxi_video_reader/backends/VideoIngestPipeline.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <redoxi_basic_cpp/logging/ros_logging.hpp>
#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <redoxi_common_cpp/image_proc/FrameMediator.hpp>
#include <redoxi_common_cpp/ros_utils/common.hpp>

#if RDX_HAVE_LIBAV
extern "C" {
#    include <libavcodec/avcodec.h>
#    if LIBAVCODEC_VERSION_INT >= AV_VERSION_INT(58, 91, 100)
#        include <libavcodec/bsf.h>
#    endif
#    include <libavformat/avformat.h>
#    include <libavutil/avutil.h>
#    include <libavutil/error.h>
#    include <libavutil/mathematics.h>
#    include <libavutil/rational.h>
}
#endif

namespace redoxi_works::video_readers
{

namespace
{

#if RDX_HAVE_LIBAV

std::string av_err_string(int errnum)
{
    char buf[AV_ERROR_MAX_STRING_SIZE] = {};
    av_strerror(errnum, buf, sizeof(buf));
    return std::string(buf);
}

VideoCodecId map_av_codec_id(AVCodecID codec_id) noexcept
{
    switch (codec_id) {
        case AV_CODEC_ID_H264:
            return VideoCodecId::H264;
        case AV_CODEC_ID_HEVC:
            return VideoCodecId::H265;
        case AV_CODEC_ID_MJPEG:
            return VideoCodecId::MJPEG;
        case AV_CODEC_ID_MPEG4:
            return VideoCodecId::MPEG4;
        default:
            return VideoCodecId::OTHER;
    }
}

bool is_annexb_extradata(const uint8_t *data, int size) noexcept
{
    if (data == nullptr || size < 3) {
        return false;
    }
    if (data[0] == 0x00 && data[1] == 0x00 && data[2] == 0x01) {
        return true;
    }
    if (size >= 4 && data[0] == 0x00 && data[1] == 0x00 && data[2] == 0x00 && data[3] == 0x01) {
        return true;
    }
    return false;
}

bool needs_mp4_to_annexb_bsf(VideoCodecId codec, const uint8_t *extradata, int extradata_size) noexcept
{
    if (codec != VideoCodecId::H264 && codec != VideoCodecId::H265) {
        return false;
    }
    if (extradata == nullptr || extradata_size <= 0) {
        return false;
    }
    return !is_annexb_extradata(extradata, extradata_size);
}

#endif // RDX_HAVE_LIBAV

} // namespace

struct FileVideoReader::Impl {
    VideoBackendMode decoder_mode{VideoBackendMode::AUTO};
    VideoBackendMode scaler_mode{VideoBackendMode::AUTO};
    VideoCodecId stream_codec{VideoCodecId::UNKNOWN};
    std::atomic<uint64_t> replay_count{0};

    VideoIngestPipeline pipeline;
    std::deque<VideoIngestOutputFrame> ready_frames;
    bool eof_flushed{false};
    int64_t packet_counter{0};
    double stream_fps{30.0};

#if RDX_HAVE_LIBAV
    AVFormatContext *fmt_ctx{nullptr};
    AVBSFContext *bsf_ctx{nullptr};
    AVPacket *demux_pkt{nullptr};
    AVPacket *bsf_pkt{nullptr};
    int video_stream_idx{-1};
    AVRational stream_time_base{1, 1000000};
    int64_t stream_start_time{AV_NOPTS_VALUE};
#else
    std::shared_ptr<cv::VideoCapture> cv_capture;
#endif

    void close_media() noexcept
    {
        pipeline.close();
        ready_frames.clear();
        eof_flushed = false;
        packet_counter = 0;

#if RDX_HAVE_LIBAV
        if (bsf_pkt != nullptr) {
            av_packet_free(&bsf_pkt);
        }
        if (demux_pkt != nullptr) {
            av_packet_free(&demux_pkt);
        }
        if (bsf_ctx != nullptr) {
            av_bsf_free(&bsf_ctx);
        }
        if (fmt_ctx != nullptr) {
            avformat_close_input(&fmt_ctx);
        }
        video_stream_idx = -1;
        stream_start_time = AV_NOPTS_VALUE;
#else
        cv_capture.reset();
#endif
    }

    int open_media(const FileVideoReader *owner,
                   const InitConfig_t &init_cfg,
                   const RuntimeConfig_t &rt_cfg)
    {
        close_media();

        if (init_cfg.video_url.find_first_not_of(" \t\r\n\f\v") == std::string::npos) {
            RDX_LOG_ERROR(owner, __func__, "{}", "FileVideoReader: video_url is empty");
            return -1;
        }

#if RDX_HAVE_LIBAV
        int ret = avformat_open_input(&fmt_ctx, init_cfg.video_url.c_str(), nullptr, nullptr);
        if (ret < 0) {
            RDX_LOG_ERROR(owner, __func__, "FileVideoReader: avformat_open_input failed for '{}': {}",
                          init_cfg.video_url, av_err_string(ret));
            close_media();
            return -1;
        }

        ret = avformat_find_stream_info(fmt_ctx, nullptr);
        if (ret < 0) {
            RDX_LOG_ERROR(owner, __func__, "FileVideoReader: avformat_find_stream_info failed for '{}': {}",
                          init_cfg.video_url, av_err_string(ret));
            close_media();
            return -1;
        }

        video_stream_idx = av_find_best_stream(fmt_ctx, AVMEDIA_TYPE_VIDEO, -1, -1, nullptr, 0);
        if (video_stream_idx < 0) {
            RDX_LOG_ERROR(owner, __func__, "FileVideoReader: no video stream found in '{}'", init_cfg.video_url);
            close_media();
            return -1;
        }

        AVStream *stream = fmt_ctx->streams[video_stream_idx];
        stream_time_base = stream->time_base;
        stream_start_time = stream->start_time;

        double fps = 0.0;
        if (stream->avg_frame_rate.num > 0 && stream->avg_frame_rate.den > 0) {
            fps = av_q2d(stream->avg_frame_rate);
        } else if (stream->r_frame_rate.num > 0 && stream->r_frame_rate.den > 0) {
            fps = av_q2d(stream->r_frame_rate);
        }
        stream_fps = (fps > 0.1 && fps < 1000.0) ? fps : 30.0;

        AVCodecParameters *codecpar = stream->codecpar;
        stream_codec = map_av_codec_id(codecpar->codec_id);

        // Configure MP4->Annex-B bitstream filter BEFORE opening the decoder so both
        // hardware VPU and CPU libavcodec receive matching Annex-B codecpar & packets.
        const AVCodecParameters *effective_codecpar = codecpar;
        if (needs_mp4_to_annexb_bsf(stream_codec, codecpar->extradata, codecpar->extradata_size)) {
            const char *bsf_name = (stream_codec == VideoCodecId::H264) ? "h264_mp4toannexb" : "hevc_mp4toannexb";
            const AVBitStreamFilter *bsf = av_bsf_get_by_name(bsf_name);
            if (bsf == nullptr) {
                RDX_LOG_ERROR(owner, __func__, "FileVideoReader: bitstream filter '{}' not available", bsf_name);
                close_media();
                return -1;
            }
            ret = av_bsf_alloc(bsf, &bsf_ctx);
            if (ret < 0 || bsf_ctx == nullptr) {
                RDX_LOG_ERROR(owner, __func__, "FileVideoReader: av_bsf_alloc('{}') failed: {}",
                              bsf_name, av_err_string(ret));
                close_media();
                return -1;
            }
            ret = avcodec_parameters_copy(bsf_ctx->par_in, codecpar);
            if (ret < 0) {
                RDX_LOG_ERROR(owner, __func__, "FileVideoReader: avcodec_parameters_copy failed: {}",
                              av_err_string(ret));
                close_media();
                return -1;
            }
            bsf_ctx->time_base_in = stream->time_base;
            ret = av_bsf_init(bsf_ctx);
            if (ret < 0) {
                RDX_LOG_ERROR(owner, __func__, "FileVideoReader: av_bsf_init('{}') failed: {}",
                              bsf_name, av_err_string(ret));
                close_media();
                return -1;
            }
            effective_codecpar = bsf_ctx->par_out;
        }

        VideoIngestPipelineConfig pipe_cfg;
        pipe_cfg.decoder_mode = decoder_mode;
        pipe_cfg.scaler_mode = scaler_mode;
        static_cast<DecoderOptions &>(pipe_cfg.decoder_config) = init_cfg.decoder_options;
        pipe_cfg.scaler_options = init_cfg.scaler_options;
        pipe_cfg.output_image_size = rt_cfg.output_image_size;
        pipe_cfg.output_image_encoding = rt_cfg.output_image_encoding;
        pipe_cfg.use_decoder = true;
        pipe_cfg.decoder_config.codec = stream_codec;
        pipe_cfg.decoder_config.coded_width = effective_codecpar->width;
        pipe_cfg.decoder_config.coded_height = effective_codecpar->height;
        pipe_cfg.decoder_config.fps = stream_fps;
        pipe_cfg.decoder_config.av_codec_id = static_cast<int>(effective_codecpar->codec_id);
        pipe_cfg.decoder_config.av_codecpar = effective_codecpar;
        if (effective_codecpar->extradata != nullptr && effective_codecpar->extradata_size > 0) {
            pipe_cfg.decoder_config.extradata.assign(
                effective_codecpar->extradata,
                effective_codecpar->extradata + effective_codecpar->extradata_size);
        }

        std::string pipe_err;
        std::string pipe_warn;
        if (pipeline.open(pipe_cfg, &pipe_err, &pipe_warn) != 0) {
            RDX_LOG_ERROR(owner, __func__, "FileVideoReader: failed to open ingest pipeline for '{}': {}",
                          init_cfg.video_url, pipe_err);
            close_media();
            return -1;
        }
        if (!pipe_warn.empty()) {
            RDX_WARN_PRODUCTION(owner, __func__, "FileVideoReader: {}", pipe_warn);
        }

        demux_pkt = av_packet_alloc();
        bsf_pkt = av_packet_alloc();
        if (demux_pkt == nullptr || bsf_pkt == nullptr) {
            RDX_LOG_ERROR(owner, __func__, "{}", "FileVideoReader: failed to allocate AVPacket");
            close_media();
            return -1;
        }

        // Seek to video_start_time if positive.
        if (rt_cfg.video_start_time > RuntimeConfig_t::TimeUnit_t{0}) {
            const int64_t start_us = std::chrono::duration_cast<std::chrono::microseconds>(
                                         rt_cfg.video_start_time)
                                         .count();
            int64_t seek_ts = av_rescale_q(start_us, AVRational{1, 1000000}, stream_time_base);
            if (stream_start_time != AV_NOPTS_VALUE) {
                seek_ts += stream_start_time;
            }
            const int seek_ret = av_seek_frame(fmt_ctx, video_stream_idx, seek_ts, AVSEEK_FLAG_BACKWARD);
            if (seek_ret < 0) {
                RDX_WARN_PRODUCTION(owner, __func__,
                                    "FileVideoReader: av_seek_frame to {} us failed ({}); will filter pre-roll frames linearly",
                                    start_us, av_err_string(seek_ret));
            }
        }

        RDX_INFO_PRODUCTION(owner, __func__,
                            "FileVideoReader opened '{}' ({}x{}, codec={}, decoder={}, scaler={})",
                            init_cfg.video_url,
                            effective_codecpar->width,
                            effective_codecpar->height,
                            video_codec_id_to_string(stream_codec),
                            pipeline.active_decoder_name(),
                            pipeline.active_scaler_name());
        return 0;
#else
        // Minimal non-RDK build without libavformat/libavcodec: enforce backend policy
        // deterministically (RDK fails cleanly when unavailable), then read via OpenCV VideoCapture.
        VideoIngestPipelineConfig pipe_cfg;
        pipe_cfg.decoder_mode = decoder_mode;
        pipe_cfg.scaler_mode = scaler_mode;
        static_cast<DecoderOptions &>(pipe_cfg.decoder_config) = init_cfg.decoder_options;
        pipe_cfg.scaler_options = init_cfg.scaler_options;
        pipe_cfg.output_image_size = rt_cfg.output_image_size;
        pipe_cfg.output_image_encoding = rt_cfg.output_image_encoding;
        pipe_cfg.use_decoder = false;

        if (decoder_mode == VideoBackendMode::RDK) {
            RDX_LOG_ERROR(owner, __func__, "{}",
                          "FileVideoReader: decoder_backend=rdk requires libavformat demux support");
            return -1;
        }

        std::string pipe_err;
        std::string pipe_warn;
        if (pipeline.open(pipe_cfg, &pipe_err, &pipe_warn) != 0) {
            RDX_LOG_ERROR(owner, __func__, "FileVideoReader: {}", pipe_err);
            return -1;
        }
        if (!pipe_warn.empty()) {
            RDX_WARN_PRODUCTION(owner, __func__, "FileVideoReader: {}", pipe_warn);
        }

        cv_capture = std::make_shared<cv::VideoCapture>(init_cfg.video_url);
        if (!cv_capture->isOpened()) {
            RDX_LOG_ERROR(owner, __func__, "FileVideoReader: cv::VideoCapture failed to open '{}'",
                          init_cfg.video_url);
            close_media();
            return -1;
        }
        if (rt_cfg.video_start_time > RuntimeConfig_t::TimeUnit_t{0}) {
            const double start_ms = std::chrono::duration<double, std::milli>(rt_cfg.video_start_time).count();
            cv_capture->set(cv::CAP_PROP_POS_MSEC, start_ms);
        }
        stream_codec = VideoCodecId::OTHER;
        return 0;
#endif
    }

#if RDX_HAVE_LIBAV
    int64_t packet_pts_to_us(const AVPacket *pkt, int64_t fallback_index) const noexcept
    {
        const int64_t raw_ts = (pkt->pts != AV_NOPTS_VALUE) ? pkt->pts : pkt->dts;
        if (raw_ts != AV_NOPTS_VALUE) {
            const int64_t rel_ts = (stream_start_time != AV_NOPTS_VALUE) ? (raw_ts - stream_start_time) : raw_ts;
            return av_rescale_q(rel_ts, stream_time_base, AVRational{1, 1000000});
        }
        return static_cast<int64_t>((static_cast<double>(fallback_index) * 1e6) / stream_fps);
    }

    int submit_packet_to_pipeline(const AVPacket *pkt,
                                  int64_t start_us,
                                  int64_t end_us,
                                  bool &reached_end_time,
                                  std::string *error_out)
    {
        const int64_t pkt_idx = packet_counter++;
        EncodedPacket ep;
        ep.data = pkt->data;
        ep.size = static_cast<std::size_t>(std::max(0, pkt->size));
        ep.pts_us = packet_pts_to_us(pkt, pkt_idx);
        ep.dts_us = (pkt->dts != AV_NOPTS_VALUE)
                        ? av_rescale_q(
                              (stream_start_time != AV_NOPTS_VALUE) ? (pkt->dts - stream_start_time) : pkt->dts,
                              stream_time_base,
                              AVRational{1, 1000000})
                        : ep.pts_us;
        ep.source_frame_index = pkt_idx;
        ep.is_keyframe = (pkt->flags & AV_PKT_FLAG_KEY) != 0;

        std::vector<VideoIngestOutputFrame> produced;
        const int ret = pipeline.process_encoded_packet(ep, produced, error_out);
        if (ret != 0) {
            return ret;
        }
        for (auto &f : produced) {
            if (start_us > 0 && f.pts_us < start_us) {
                continue;
            }
            if (end_us >= 0 && f.pts_us > end_us) {
                reached_end_time = true;
                break;
            }
            ready_frames.push_back(std::move(f));
        }
        return 0;
    }
#endif
};

void FileVideoReader::ImplDeleter::operator()(Impl *ptr) const noexcept
{
    delete ptr;
}

FileVideoReader::~FileVideoReader() noexcept
{
    _stop_step_thread();
    if (m_file_impl) {
        m_file_impl->close_media();
    }
}

std::string FileVideoReader::get_video_url() const
{
    auto init_config = std::dynamic_pointer_cast<InitConfig_t>(m_init_config);
    return init_config ? init_config->video_url : std::string();
}

std::string FileVideoReader::get_active_decoder_name() const
{
    return m_file_impl ? m_file_impl->pipeline.active_decoder_name() : std::string();
}

std::string FileVideoReader::get_active_scaler_name() const
{
    return m_file_impl ? m_file_impl->pipeline.active_scaler_name() : std::string();
}

EffectiveVideoBackendConfig FileVideoReader::get_effective_backend_config() const
{
    return m_file_impl ? m_file_impl->pipeline.effective_config() : EffectiveVideoBackendConfig{};
}

bool FileVideoReader::is_decoder_hardware() const noexcept
{
    return m_file_impl ? m_file_impl->pipeline.is_decoder_hardware() : false;
}

bool FileVideoReader::is_scaler_hardware() const noexcept
{
    return m_file_impl ? m_file_impl->pipeline.is_scaler_hardware() : false;
}

VideoCodecId FileVideoReader::get_stream_codec_id() const noexcept
{
    return m_file_impl ? m_file_impl->stream_codec : VideoCodecId::UNKNOWN;
}

uint64_t FileVideoReader::get_replay_count() const noexcept
{
    return m_file_impl ? m_file_impl->replay_count.load(std::memory_order_relaxed) : 0;
}

int FileVideoReader::_open()
{
    const int base_ret = RedoxiVideoReaderBase::_open();
    if (base_ret != 0) {
        return base_ret;
    }

    auto init_config = std::dynamic_pointer_cast<InitConfig_t>(m_init_config);
    auto runtime_config = std::dynamic_pointer_cast<RuntimeConfig_t>(m_runtime_config);
    if (!init_config || !runtime_config) {
        RDX_LOG_ERROR(this, __func__, "{}", "FileVideoReader: missing init or runtime configuration");
        return -1;
    }
    if (const char *error = video_output_format_error(runtime_config->output_image_size,
                                                       runtime_config->output_image_encoding)) {
        RDX_LOG_ERROR(this, __func__, "FileVideoReader: {}", error);
        return -1;
    }
    if (const char *error = init_config->decoder_options.validation_error()) {
        RDX_LOG_ERROR(this, __func__, "FileVideoReader: {}", error);
        return -1;
    }
    if (const char *error = init_config->scaler_options.validation_error()) {
        RDX_LOG_ERROR(this, __func__, "FileVideoReader: {}", error);
        return -1;
    }
    if (runtime_config->video_start_time.count() < 0) {
        RDX_LOG_ERROR(this, __func__, "{}", "FileVideoReader: video_start_time must be non-negative");
        return -1;
    }
    const auto end = runtime_config->video_end_time;
    if (end.count() < -1 || (end.count() >= 0 && end < runtime_config->video_start_time)) {
        RDX_LOG_ERROR(this, __func__, "{}", "FileVideoReader: video_end_time must be -1 or >= video_start_time");
        return -1;
    }

    if (!m_file_impl) {
        m_file_impl.reset(new Impl());
    }
    m_file_impl->replay_count.store(0, std::memory_order_relaxed);

    if (!parse_video_backend_mode(init_config->decoder_backend, m_file_impl->decoder_mode)) {
        RDX_LOG_ERROR(this, __func__, "FileVideoReader: invalid decoder_backend '{}'",
                      init_config->decoder_backend);
        return -1;
    }
    if (!parse_video_backend_mode(init_config->scaler_backend, m_file_impl->scaler_mode)) {
        RDX_LOG_ERROR(this, __func__, "FileVideoReader: invalid scaler_backend '{}'",
                      init_config->scaler_backend);
        return -1;
    }

    return m_file_impl->open_media(this, *init_config, *runtime_config);
}

int FileVideoReader::_close()
{
    if (m_file_impl) {
        m_file_impl->close_media();
    }
    return RedoxiVideoReaderBase::_close();
}

int FileVideoReader::_update_runtime_config(std::shared_ptr<RootRuntimeConfig_t> config)
{
    const int ret = RedoxiVideoReaderBase::_update_runtime_config(config);
    if (ret != 0) {
        return ret;
    }
    auto runtime_config = std::dynamic_pointer_cast<RuntimeConfig_t>(m_runtime_config);
    if (m_file_impl && runtime_config && m_file_impl->pipeline.is_open()) {
        m_file_impl->pipeline.set_output_format(runtime_config->output_image_size,
                                                runtime_config->output_image_encoding);
    }
    return 0;
}

FileVideoReader::ReadFrameResult FileVideoReader::_read_frame(SourceData_t &source_data,
                                                              std::atomic<int64_t> &frame_number)
{
    if (!m_file_impl) {
        return ReadFrameResult::ERROR;
    }

    auto init_config = std::dynamic_pointer_cast<InitConfig_t>(m_init_config);
    auto runtime_config = std::dynamic_pointer_cast<RuntimeConfig_t>(m_runtime_config);
    if (!init_config || !runtime_config) {
        return ReadFrameResult::ERROR;
    }

    const int64_t start_us = (runtime_config->video_start_time > RuntimeConfig_t::TimeUnit_t{0})
                                 ? std::chrono::duration_cast<std::chrono::microseconds>(
                                       runtime_config->video_start_time)
                                       .count()
                                 : 0;
    const int64_t end_us = (runtime_config->video_end_time >= RuntimeConfig_t::TimeUnit_t{0})
                               ? std::chrono::duration_cast<std::chrono::microseconds>(
                                     runtime_config->video_end_time)
                                     .count()
                               : -1;

#if RDX_HAVE_LIBAV
    if (m_file_impl->fmt_ctx == nullptr) {
        return ReadFrameResult::ERROR;
    }

    while (m_file_impl->ready_frames.empty()) {
        if (m_file_impl->eof_flushed) {
            if (init_config->auto_replay) {
                if (m_file_impl->open_media(this, *init_config, *runtime_config) != 0) {
                    return ReadFrameResult::END_OF_VIDEO;
                }
                m_file_impl->replay_count.fetch_add(1, std::memory_order_relaxed);
                continue;
            }
            return ReadFrameResult::END_OF_VIDEO;
        }

        int read_ret = 0;
        {
            RDX_PERF_SCOPE("video_demux_packet");
            av_packet_unref(m_file_impl->demux_pkt);
            read_ret = av_read_frame(m_file_impl->fmt_ctx, m_file_impl->demux_pkt);
        }

        if (read_ret == AVERROR_EOF) {
            bool reached_end_time = false;
            std::string err;

            if (m_file_impl->bsf_ctx != nullptr) {
                if (av_bsf_send_packet(m_file_impl->bsf_ctx, nullptr) >= 0) {
                    while (av_bsf_receive_packet(m_file_impl->bsf_ctx, m_file_impl->bsf_pkt) == 0) {
                        const int sub_ret = m_file_impl->submit_packet_to_pipeline(
                            m_file_impl->bsf_pkt, start_us, end_us, reached_end_time, &err);
                        av_packet_unref(m_file_impl->bsf_pkt);
                        if (sub_ret != 0) {
                            RDX_LOG_ERROR(this, __func__, "FileVideoReader: BSF drain decode error: {}", err);
                            break;
                        }
                        if (reached_end_time) {
                            break;
                        }
                    }
                }
            }

            if (!reached_end_time) {
                std::vector<VideoIngestOutputFrame> drained;
                if (m_file_impl->pipeline.flush_decoder(drained, &err) != 0) {
                    RDX_LOG_ERROR(this, __func__, "FileVideoReader: decoder flush error: {}", err);
                } else {
                    for (auto &f : drained) {
                        if (start_us > 0 && f.pts_us < start_us) {
                            continue;
                        }
                        if (end_us >= 0 && f.pts_us > end_us) {
                            break;
                        }
                        m_file_impl->ready_frames.push_back(std::move(f));
                    }
                }
            }

            m_file_impl->eof_flushed = true;
            continue;
        }

        if (read_ret < 0) {
            RDX_LOG_ERROR(this, __func__, "FileVideoReader: av_read_frame error: {}", av_err_string(read_ret));
            m_file_impl->eof_flushed = true;
            continue;
        }

        if (m_file_impl->demux_pkt->stream_index != m_file_impl->video_stream_idx) {
            av_packet_unref(m_file_impl->demux_pkt);
            continue;
        }

        bool reached_end_time = false;
        std::string err;
        if (m_file_impl->bsf_ctx != nullptr) {
            const int send_ret = av_bsf_send_packet(m_file_impl->bsf_ctx, m_file_impl->demux_pkt);
            av_packet_unref(m_file_impl->demux_pkt);
            if (send_ret < 0) {
                RDX_LOG_ERROR(this, __func__, "FileVideoReader: av_bsf_send_packet failed: {}",
                              av_err_string(send_ret));
                return ReadFrameResult::ERROR;
            }
            while (true) {
                const int recv_ret = av_bsf_receive_packet(m_file_impl->bsf_ctx, m_file_impl->bsf_pkt);
                if (recv_ret == AVERROR(EAGAIN) || recv_ret == AVERROR_EOF) {
                    break;
                }
                if (recv_ret < 0) {
                    RDX_LOG_ERROR(this, __func__, "FileVideoReader: av_bsf_receive_packet failed: {}",
                                  av_err_string(recv_ret));
                    return ReadFrameResult::ERROR;
                }
                const int sub_ret = m_file_impl->submit_packet_to_pipeline(
                    m_file_impl->bsf_pkt, start_us, end_us, reached_end_time, &err);
                av_packet_unref(m_file_impl->bsf_pkt);
                if (sub_ret != 0) {
                    RDX_LOG_ERROR(this, __func__, "FileVideoReader: packet decode error: {}", err);
                    return ReadFrameResult::ERROR;
                }
                if (reached_end_time) {
                    break;
                }
            }
        } else {
            const int sub_ret = m_file_impl->submit_packet_to_pipeline(
                m_file_impl->demux_pkt, start_us, end_us, reached_end_time, &err);
            av_packet_unref(m_file_impl->demux_pkt);
            if (sub_ret != 0) {
                RDX_LOG_ERROR(this, __func__, "FileVideoReader: packet decode error: {}", err);
                return ReadFrameResult::ERROR;
            }
        }

        if (reached_end_time) {
            m_file_impl->eof_flushed = true;
        }
    }

    VideoIngestOutputFrame out = std::move(m_file_impl->ready_frames.front());
    m_file_impl->ready_frames.pop_front();

    _set_source_frame_size(out.source_size);
    image_utils::FrameMediator fm(out.image, out.encoding);
    auto &primary_frame = source_data.get_primary_frame();
    primary_frame.from_raw_data({.image = out.image, .metadata = fm.get_metadata()});

    const int64_t fno = _increment_frame_number_by(frame_number, 1);
    primary_frame.get_metadata().frame_num = fno;
    primary_frame.get_metadata().source_frame_index = fno;
    const double ts_ms = static_cast<double>(std::max<int64_t>(0, out.pts_us)) / 1000.0;
    primary_frame.get_metadata().source_timestamp = ros2_time_msg_from_ms(ts_ms);
    return ReadFrameResult::OK;
#else
    if (!m_file_impl->cv_capture || !m_file_impl->cv_capture->isOpened()) {
        return ReadFrameResult::ERROR;
    }

    if (end_us >= 0) {
        const double current_ms = m_file_impl->cv_capture->get(cv::CAP_PROP_POS_MSEC);
        if (current_ms * 1000.0 > static_cast<double>(end_us)) {
            if (init_config->auto_replay) {
                if (m_file_impl->open_media(this, *init_config, *runtime_config) != 0) {
                    return ReadFrameResult::END_OF_VIDEO;
                }
                m_file_impl->replay_count.fetch_add(1, std::memory_order_relaxed);
            } else {
                return ReadFrameResult::END_OF_VIDEO;
            }
        }
    }

    cv::Mat raw_bgr;
    bool read_ok = false;
    {
        RDX_PERF_SCOPE("video_demux_packet");
        read_ok = m_file_impl->cv_capture->read(raw_bgr);
    }
    if (!read_ok || raw_bgr.empty()) {
        if (init_config->auto_replay) {
            if (m_file_impl->open_media(this, *init_config, *runtime_config) != 0) {
                return ReadFrameResult::END_OF_VIDEO;
            }
            m_file_impl->replay_count.fetch_add(1, std::memory_order_relaxed);
            read_ok = m_file_impl->cv_capture->read(raw_bgr);
            if (!read_ok || raw_bgr.empty()) {
                return ReadFrameResult::END_OF_VIDEO;
            }
        } else {
            return ReadFrameResult::END_OF_VIDEO;
        }
    }

    const double pos_ms = std::max(0.0, m_file_impl->cv_capture->get(cv::CAP_PROP_POS_MSEC));
    const int64_t pts_us = static_cast<int64_t>(pos_ms * 1000.0);
    if (start_us > 0 && pts_us < start_us) {
        return ReadFrameResult::NO_FRAME_DATA;
    }

    const cv::Size src_size(raw_bgr.cols, raw_bgr.rows);
    const cv::Size target_size = resolve_target_image_size(src_size, runtime_config->output_image_size);
    cv::Mat sized_bgr = raw_bgr;
    if (target_size.width > 0 && target_size.height > 0 && target_size != src_size) {
        RDX_PERF_SCOPE("video_sw_scale");
        sized_bgr = acquire_output_frame_mat(target_size.width, target_size.height, raw_bgr.type());
        cv::resize(raw_bgr, sized_bgr, target_size);
    }

    const std::string &enc = runtime_config->output_image_encoding;
    cv::Mat out_mat;
    {
        RDX_PERF_SCOPE("video_csc_to_bgr");
        if (enc == sensor_msgs::image_encodings::BGR8) {
            out_mat = acquire_output_frame_mat(sized_bgr.cols, sized_bgr.rows, CV_8UC3);
            sized_bgr.copyTo(out_mat);
        } else if (enc == sensor_msgs::image_encodings::RGB8) {
            out_mat = acquire_output_frame_mat(sized_bgr.cols, sized_bgr.rows, CV_8UC3);
            cv::cvtColor(sized_bgr, out_mat, cv::COLOR_BGR2RGB);
        } else if (enc == sensor_msgs::image_encodings::MONO8) {
            out_mat = acquire_output_frame_mat(sized_bgr.cols, sized_bgr.rows, CV_8UC1);
            cv::cvtColor(sized_bgr, out_mat, cv::COLOR_BGR2GRAY);
        } else {
            RDX_LOG_ERROR(this, __func__, "FileVideoReader: unsupported encoding '{}'", enc);
            return ReadFrameResult::ERROR;
        }
    }

    _set_source_frame_size(src_size);
    image_utils::FrameMediator fm(out_mat, enc);
    auto &primary_frame = source_data.get_primary_frame();
    primary_frame.from_raw_data({.image = out_mat, .metadata = fm.get_metadata()});

    const int64_t fno = _increment_frame_number_by(frame_number, 1);
    primary_frame.get_metadata().frame_num = fno;
    primary_frame.get_metadata().source_frame_index = fno;
    primary_frame.get_metadata().source_timestamp = ros2_time_msg_from_ms(pos_ms);
    return ReadFrameResult::OK;
#endif
}

} // namespace redoxi_works::video_readers
