#include <redoxi_video_reader/IpCameraVideoReader.hpp>
#include <redoxi_video_reader/backends/VideoBackendLoader.hpp>
#include <redoxi_video_reader/backends/VideoIngestPipeline.hpp>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cctype>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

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
#    include <libavutil/dict.h>
#    include <libavutil/error.h>
#    include <libavutil/mathematics.h>
#    include <libavutil/rational.h>
}
#endif

namespace redoxi_works::video_readers
{

namespace
{

std::string to_lower_copy(std::string_view text)
{
    std::string out;
    out.reserve(text.size());
    for (char ch : text) {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    return out;
}

#if RDX_HAVE_LIBAV

int64_t steady_now_ns() noexcept
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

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

struct AvioInterruptState {
    std::atomic<bool> stop_requested{false};
    std::atomic<int64_t> deadline_steady_ns{0};
};

int avio_interrupt_callback(void *opaque)
{
    const auto *state = static_cast<const AvioInterruptState *>(opaque);
    if (state == nullptr) {
        return 0;
    }
    if (state->stop_requested.load(std::memory_order_relaxed)) {
        return 1;
    }
    const int64_t deadline = state->deadline_steady_ns.load(std::memory_order_relaxed);
    if (deadline > 0 && steady_now_ns() >= deadline) {
        return 1;
    }
    return 0;
}

#endif // RDX_HAVE_LIBAV

} // namespace

struct IpCameraVideoReader::Impl {
    VideoBackendMode decoder_mode{VideoBackendMode::AUTO};
    VideoBackendMode scaler_mode{VideoBackendMode::AUTO};
    std::string normalized_protocol{"rtsp"};
    std::string normalized_transport{"tcp"};

    std::atomic<bool> stop_requested{false};
    std::atomic<bool> stream_exhausted{false};
    std::atomic<uint64_t> reconnect_attempt_count{0};
    std::atomic<uint64_t> reconnect_success_count{0};
    std::atomic<uint64_t> dropped_stale_frame_count{0};

    mutable std::mutex state_mutex;
    std::string active_decoder_name;
    std::string active_scaler_name;
    EffectiveVideoBackendConfig effective_backend_config;
    bool decoder_is_hardware{false};
    bool scaler_is_hardware{false};
    cv::Size runtime_output_size{-1, -1};
    std::string runtime_output_encoding{"bgr8"};

    std::mutex queue_mutex;
    std::condition_variable queue_cv;
    std::deque<VideoIngestOutputFrame> live_queue;

    std::mutex sleep_mutex;
    std::condition_variable sleep_cv;

    std::thread capture_thread;

#if RDX_HAVE_LIBAV
    std::shared_ptr<AvioInterruptState> interrupt_state{std::make_shared<AvioInterruptState>()};
#endif

    void signal_stop() noexcept
    {
        stop_requested.store(true, std::memory_order_release);
#if RDX_HAVE_LIBAV
        if (interrupt_state) {
            interrupt_state->stop_requested.store(true, std::memory_order_release);
        }
#endif
        {
            std::lock_guard<std::mutex> lock(sleep_mutex);
        }
        sleep_cv.notify_all();
        {
            std::lock_guard<std::mutex> lock(queue_mutex);
        }
        queue_cv.notify_all();
    }

    void join_worker() noexcept
    {
        signal_stop();
        if (capture_thread.joinable()) {
            capture_thread.join();
        }
        {
            std::lock_guard<std::mutex> lock(queue_mutex);
            live_queue.clear();
        }
    }

    void update_backend_status(const VideoIngestPipeline &pipe)
    {
        std::lock_guard<std::mutex> lock(state_mutex);
        active_decoder_name = pipe.active_decoder_name();
        active_scaler_name = pipe.active_scaler_name();
        decoder_is_hardware = pipe.is_decoder_hardware();
        scaler_is_hardware = pipe.is_scaler_hardware();
        effective_backend_config = pipe.effective_config();
    }

    void clear_backend_status()
    {
        std::lock_guard<std::mutex> lock(state_mutex);
        active_decoder_name.clear();
        active_scaler_name.clear();
        decoder_is_hardware = false;
        scaler_is_hardware = false;
        effective_backend_config = {};
    }

    void push_live_frame(VideoIngestOutputFrame &&frame, int capacity, bool drop_stale)
    {
        const std::size_t cap = static_cast<std::size_t>(std::max(1, capacity));
        std::unique_lock<std::mutex> lock(queue_mutex);
        if (drop_stale) {
            while (live_queue.size() >= cap) {
                live_queue.pop_front();
                dropped_stale_frame_count.fetch_add(1, std::memory_order_relaxed);
            }
            live_queue.push_back(std::move(frame));
            lock.unlock();
            queue_cv.notify_one();
        } else {
            queue_cv.wait(lock, [&]() {
                return stop_requested.load(std::memory_order_acquire) || live_queue.size() < cap;
            });
            if (stop_requested.load(std::memory_order_acquire)) {
                return;
            }
            live_queue.push_back(std::move(frame));
            lock.unlock();
            queue_cv.notify_one();
        }
    }

    bool wait_backoff_ms(int delay_ms)
    {
        if (delay_ms <= 0) {
            return !stop_requested.load(std::memory_order_acquire);
        }
        std::unique_lock<std::mutex> lock(sleep_mutex);
        sleep_cv.wait_for(lock, std::chrono::milliseconds(delay_ms), [&]() {
            return stop_requested.load(std::memory_order_acquire);
        });
        return !stop_requested.load(std::memory_order_acquire);
    }

    void capture_loop(IpCameraVideoReader *owner, InitConfig_t init_cfg)
    {
        RDX_PERF_NODE_SCOPE(owner->get_name());

#if RDX_HAVE_LIBAV
        int consecutive_failures = 0;
        int current_delay_ms = init_cfg.reconnect_initial_delay_ms;
        const int max_delay_ms = init_cfg.reconnect_max_delay_ms;
        bool had_connected_once = false;
        bool is_reconnecting = false;
        int64_t monotonic_pts_floor_us = 0;

        while (!stop_requested.load(std::memory_order_acquire)) {
            AVFormatContext *fmt_ctx = avformat_alloc_context();
            AVBSFContext *bsf_ctx = nullptr;
            AVPacket *demux_pkt = nullptr;
            AVPacket *bsf_pkt = nullptr;
            VideoIngestPipeline pipeline;

            auto cleanup_session = [&]() noexcept {
                pipeline.close();
                clear_backend_status();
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
            };

            if (fmt_ctx == nullptr) {
                RDX_WARN_PRODUCTION(owner, __func__, "{}", "IpCameraVideoReader: avformat_alloc_context failed");
            } else {
                fmt_ctx->interrupt_callback.callback = &avio_interrupt_callback;
                fmt_ctx->interrupt_callback.opaque = interrupt_state.get();

                AVDictionary *opts = nullptr;
                av_dict_set(&opts, "rtsp_transport", normalized_transport.c_str(), 0);
                const int64_t connect_us = static_cast<int64_t>(init_cfg.connect_timeout_ms) * 1000LL;
                av_dict_set(&opts, "stimeout", std::to_string(connect_us).c_str(), 0);
                av_dict_set(&opts, "fflags", "nobuffer", 0);
                av_dict_set(&opts, "flags", "low_delay", 0);
                av_dict_set(&opts, "max_delay", "500000", 0);
                av_dict_set(&opts, "probesize", "1000000", 0);
                av_dict_set(&opts, "analyzeduration", "1000000", 0);

                interrupt_state->deadline_steady_ns.store(
                    steady_now_ns() + static_cast<int64_t>(init_cfg.connect_timeout_ms) * 1000000LL,
                    std::memory_order_release);

                int ret = avformat_open_input(&fmt_ctx, init_cfg.stream_url.c_str(), nullptr, &opts);
                av_dict_free(&opts);

                if (ret == 0) {
                    interrupt_state->deadline_steady_ns.store(
                        steady_now_ns() + static_cast<int64_t>(init_cfg.connect_timeout_ms) * 1000000LL,
                        std::memory_order_release);
                    ret = avformat_find_stream_info(fmt_ctx, nullptr);
                }

                if (ret < 0) {
                    if (!stop_requested.load(std::memory_order_acquire)) {
                        RDX_WARN_PRODUCTION(owner, __func__,
                                            "IpCameraVideoReader: failed to open RTSP stream '{}' ({}): {}",
                                            init_cfg.stream_url, normalized_transport, av_err_string(ret));
                    }
                    cleanup_session();
                } else {
                    const int video_stream_idx = av_find_best_stream(
                        fmt_ctx, AVMEDIA_TYPE_VIDEO, -1, -1, nullptr, 0);
                    if (video_stream_idx < 0) {
                        RDX_WARN_PRODUCTION(owner, __func__,
                                            "IpCameraVideoReader: no video stream in '{}'", init_cfg.stream_url);
                        cleanup_session();
                    } else {
                        AVStream *stream = fmt_ctx->streams[video_stream_idx];
                        AVCodecParameters *codecpar = stream->codecpar;
                        const VideoCodecId codec_id = map_av_codec_id(codecpar->codec_id);

                        const AVCodecParameters *effective_codecpar = codecpar;
                        bool bsf_ok = true;
                        if (needs_mp4_to_annexb_bsf(codec_id, codecpar->extradata, codecpar->extradata_size)) {
                            const char *bsf_name = (codec_id == VideoCodecId::H264)
                                                       ? "h264_mp4toannexb"
                                                       : "hevc_mp4toannexb";
                            const AVBitStreamFilter *bsf = av_bsf_get_by_name(bsf_name);
                            if (bsf != nullptr && av_bsf_alloc(bsf, &bsf_ctx) == 0 && bsf_ctx != nullptr &&
                                avcodec_parameters_copy(bsf_ctx->par_in, codecpar) == 0) {
                                bsf_ctx->time_base_in = stream->time_base;
                                if (av_bsf_init(bsf_ctx) == 0) {
                                    effective_codecpar = bsf_ctx->par_out;
                                } else {
                                    bsf_ok = false;
                                }
                            } else {
                                bsf_ok = false;
                            }
                        }

                        cv::Size out_size;
                        std::string out_enc;
                        {
                            std::lock_guard<std::mutex> lock(state_mutex);
                            out_size = runtime_output_size;
                            out_enc = runtime_output_encoding;
                        }

                        VideoIngestPipelineConfig pipe_cfg;
                        pipe_cfg.decoder_mode = decoder_mode;
                        pipe_cfg.scaler_mode = scaler_mode;
                        static_cast<DecoderOptions &>(pipe_cfg.decoder_config) = init_cfg.decoder_options;
                        pipe_cfg.scaler_options = init_cfg.scaler_options;
                        pipe_cfg.output_image_size = out_size;
                        pipe_cfg.output_image_encoding = out_enc;
                        pipe_cfg.use_decoder = true;
                        pipe_cfg.decoder_config.codec = codec_id;
                        pipe_cfg.decoder_config.coded_width = effective_codecpar->width;
                        pipe_cfg.decoder_config.coded_height = effective_codecpar->height;
                        pipe_cfg.decoder_config.av_codec_id = static_cast<int>(effective_codecpar->codec_id);
                        pipe_cfg.decoder_config.av_codecpar = effective_codecpar;
                        if (effective_codecpar->extradata != nullptr && effective_codecpar->extradata_size > 0) {
                            pipe_cfg.decoder_config.extradata.assign(
                                effective_codecpar->extradata,
                                effective_codecpar->extradata + effective_codecpar->extradata_size);
                        }

                        std::string pipe_err;
                        std::string pipe_warn;
                        const int pipe_ret = bsf_ok ? pipeline.open(pipe_cfg, &pipe_err, &pipe_warn) : -1;
                        if (pipe_ret != 0) {
                            RDX_WARN_PRODUCTION(owner, __func__,
                                                "IpCameraVideoReader: failed to open ingest pipeline for '{}': {}",
                                                init_cfg.stream_url,
                                                pipe_err.empty() ? "BSF initialization failed" : pipe_err);
                            cleanup_session();
                            if (pipe_ret == -EINVAL) {
                                RDX_LOG_ERROR(owner, __func__, "Invalid ingest configuration: {}", pipe_err);
                                stream_exhausted.store(true, std::memory_order_release);
                                queue_cv.notify_all();
                                break;
                            }
                        } else {
                            if (!pipe_warn.empty()) {
                                RDX_WARN_PRODUCTION(owner, __func__, "IpCameraVideoReader: {}", pipe_warn);
                            }
                            update_backend_status(pipeline);

                            demux_pkt = av_packet_alloc();
                            bsf_pkt = av_packet_alloc();

                            // Preserve Annex-B SDP parameter sets (SPS/PPS/VPS) so hardware VPU locks
                            // immediately even if the RTSP server omits in-band SPS/PPS on the first IDR.
                            std::vector<uint8_t> annexb_extradata;
                            if (bsf_ctx == nullptr &&
                                (codec_id == VideoCodecId::H264 || codec_id == VideoCodecId::H265) &&
                                is_annexb_extradata(effective_codecpar->extradata, effective_codecpar->extradata_size)) {
                                annexb_extradata.assign(
                                    effective_codecpar->extradata,
                                    effective_codecpar->extradata + effective_codecpar->extradata_size);
                            }

                            RDX_INFO_PRODUCTION(owner, __func__,
                                                "IpCameraVideoReader connected to '{}' ({}, {}x{}, codec={}, decoder={}, scaler={})",
                                                init_cfg.stream_url,
                                                normalized_transport,
                                                effective_codecpar->width,
                                                effective_codecpar->height,
                                                video_codec_id_to_string(codec_id),
                                                pipeline.active_decoder_name(),
                                                pipeline.active_scaler_name());

                            bool session_delivered_frame = false;
                            bool sent_extradata_prefix = false;
                            bool has_base_pts = false;
                            int64_t base_pts_us = 0;
                            int64_t session_pkt_idx = 0;
                            uint64_t scaler_config_revision = pipeline.scaler_config_revision();
                            std::vector<uint8_t> merged_pkt_buf;

                            auto dispatch_packet = [&](const AVPacket *pkt) -> bool {
                                // Sync latest runtime output format if updated dynamically.
                                {
                                    std::lock_guard<std::mutex> lock(state_mutex);
                                    pipeline.set_output_format(runtime_output_size, runtime_output_encoding);
                                }

                                int64_t pts_us = monotonic_pts_floor_us;
                                const int64_t raw_ts = (pkt->pts != AV_NOPTS_VALUE) ? pkt->pts : pkt->dts;
                                if (raw_ts != AV_NOPTS_VALUE) {
                                    const int64_t raw_us = av_rescale_q(raw_ts, stream->time_base, AVRational{1, 1000000});
                                    if (!has_base_pts) {
                                        base_pts_us = raw_us;
                                        has_base_pts = true;
                                    }
                                    pts_us = monotonic_pts_floor_us + std::max<int64_t>(0, raw_us - base_pts_us);
                                } else {
                                    pts_us = monotonic_pts_floor_us + session_pkt_idx * 33333LL;
                                }

                                const uint8_t *payload_ptr = pkt->data;
                                std::size_t payload_size = static_cast<std::size_t>(std::max(0, pkt->size));
                                const bool is_key = (pkt->flags & AV_PKT_FLAG_KEY) != 0;

                                if (!annexb_extradata.empty() && payload_ptr != nullptr && payload_size > 0 &&
                                    (!sent_extradata_prefix || is_key)) {
                                    const bool already_prefixed =
                                        payload_size >= annexb_extradata.size() &&
                                        std::memcmp(payload_ptr, annexb_extradata.data(), annexb_extradata.size()) == 0;
                                    if (!already_prefixed) {
                                        merged_pkt_buf.resize(annexb_extradata.size() + payload_size);
                                        std::memcpy(merged_pkt_buf.data(), annexb_extradata.data(), annexb_extradata.size());
                                        std::memcpy(merged_pkt_buf.data() + annexb_extradata.size(), payload_ptr, payload_size);
                                        payload_ptr = merged_pkt_buf.data();
                                        payload_size = merged_pkt_buf.size();
                                    }
                                    sent_extradata_prefix = true;
                                }

                                EncodedPacket ep;
                                ep.data = payload_ptr;
                                ep.size = payload_size;
                                ep.pts_us = pts_us;
                                ep.dts_us = pts_us;
                                ep.source_frame_index = session_pkt_idx++;
                                ep.is_keyframe = is_key;

                                std::vector<VideoIngestOutputFrame> produced;
                                std::string dec_err;
                                if (pipeline.process_encoded_packet(ep, produced, &dec_err) != 0) {
                                    RDX_WARN_PRODUCTION(owner, __func__,
                                                        "IpCameraVideoReader: decode error on '{}': {}",
                                                        init_cfg.stream_url, dec_err);
                                    return false;
                                }
                                if (scaler_config_revision != pipeline.scaler_config_revision()) {
                                    scaler_config_revision = pipeline.scaler_config_revision();
                                    update_backend_status(pipeline);
                                }

                                for (auto &f : produced) {
                                    if (!session_delivered_frame) {
                                        session_delivered_frame = true;
                                        if (is_reconnecting) {
                                            reconnect_success_count.fetch_add(1, std::memory_order_relaxed);
                                            is_reconnecting = false;
                                        }
                                        had_connected_once = true;
                                        consecutive_failures = 0;
                                        current_delay_ms = init_cfg.reconnect_initial_delay_ms;
                                    }
                                    if (f.pts_us >= monotonic_pts_floor_us) {
                                        monotonic_pts_floor_us = f.pts_us + 1;
                                    }
                                    push_live_frame(std::move(f),
                                                    init_cfg.live_queue_capacity,
                                                    init_cfg.drop_stale_frames);
                                }
                                return true;
                            };

                            while (!stop_requested.load(std::memory_order_acquire)) {
                                interrupt_state->deadline_steady_ns.store(
                                    steady_now_ns() + static_cast<int64_t>(init_cfg.read_timeout_ms) * 1000000LL,
                                    std::memory_order_release);

                                int read_ret = 0;
                                {
                                    RDX_PERF_SCOPE("video_demux_packet");
                                    av_packet_unref(demux_pkt);
                                    read_ret = av_read_frame(fmt_ctx, demux_pkt);
                                }

                                if (stop_requested.load(std::memory_order_acquire)) {
                                    av_packet_unref(demux_pkt);
                                    break;
                                }

                                if (read_ret < 0) {
                                    RDX_WARN_PRODUCTION(owner, __func__,
                                                        "IpCameraVideoReader: RTSP read ended/timed out on '{}': {}",
                                                        init_cfg.stream_url, av_err_string(read_ret));
                                    break;
                                }

                                if (demux_pkt->stream_index != video_stream_idx) {
                                    av_packet_unref(demux_pkt);
                                    continue;
                                }

                                bool ok = true;
                                if (bsf_ctx != nullptr) {
                                    if (av_bsf_send_packet(bsf_ctx, demux_pkt) == 0) {
                                        while (av_bsf_receive_packet(bsf_ctx, bsf_pkt) == 0) {
                                            ok = dispatch_packet(bsf_pkt);
                                            av_packet_unref(bsf_pkt);
                                            if (!ok) {
                                                break;
                                            }
                                        }
                                    } else {
                                        ok = false;
                                    }
                                    av_packet_unref(demux_pkt);
                                } else {
                                    ok = dispatch_packet(demux_pkt);
                                    av_packet_unref(demux_pkt);
                                }

                                if (!ok) {
                                    break;
                                }
                            }

                            cleanup_session();
                        }
                    }
                }
            }

            if (stop_requested.load(std::memory_order_acquire)) {
                break;
            }

            if (!init_cfg.reconnect_enabled) {
                RDX_WARN_PRODUCTION(owner, __func__,
                                    "IpCameraVideoReader: reconnect disabled for '{}'; ending stream",
                                    init_cfg.stream_url);
                stream_exhausted.store(true, std::memory_order_release);
                queue_cv.notify_all();
                break;
            }

            ++consecutive_failures;
            if (init_cfg.max_reconnect_attempts > 0 && consecutive_failures > init_cfg.max_reconnect_attempts) {
                RDX_WARN_PRODUCTION(owner, __func__,
                                    "IpCameraVideoReader: exceeded max_reconnect_attempts ({}) for '{}'; ending stream",
                                    init_cfg.max_reconnect_attempts, init_cfg.stream_url);
                stream_exhausted.store(true, std::memory_order_release);
                queue_cv.notify_all();
                break;
            }

            if (had_connected_once) {
                is_reconnecting = true;
            }
            reconnect_attempt_count.fetch_add(1, std::memory_order_relaxed);
            RDX_WARN_PRODUCTION(owner, __func__,
                                "IpCameraVideoReader: reconnecting '{}' in {} ms (attempt {})",
                                init_cfg.stream_url, current_delay_ms, consecutive_failures);

            if (!wait_backoff_ms(current_delay_ms)) {
                break;
            }
            current_delay_ms = static_cast<int>(
                std::min<int64_t>(max_delay_ms, static_cast<int64_t>(current_delay_ms) * 2));
        }
#else
        (void)owner;
        (void)init_cfg;
        stream_exhausted.store(true, std::memory_order_release);
        queue_cv.notify_all();
#endif
    }
};

void IpCameraVideoReader::ImplDeleter::operator()(Impl *ptr) const noexcept
{
    delete ptr;
}

IpCameraVideoReader::~IpCameraVideoReader() noexcept
{
    if (m_ip_impl) {
        m_ip_impl->signal_stop();
    }
    _stop_step_thread();
    if (m_ip_impl) {
        m_ip_impl->join_worker();
    }
}

std::string IpCameraVideoReader::get_stream_url() const
{
    auto init_config = std::dynamic_pointer_cast<InitConfig_t>(m_init_config);
    return init_config ? init_config->stream_url : std::string();
}

std::string IpCameraVideoReader::get_active_decoder_name() const
{
    if (!m_ip_impl) {
        return {};
    }
    std::lock_guard<std::mutex> lock(m_ip_impl->state_mutex);
    return m_ip_impl->active_decoder_name;
}

std::string IpCameraVideoReader::get_active_scaler_name() const
{
    if (!m_ip_impl) {
        return {};
    }
    std::lock_guard<std::mutex> lock(m_ip_impl->state_mutex);
    return m_ip_impl->active_scaler_name;
}

EffectiveVideoBackendConfig IpCameraVideoReader::get_effective_backend_config() const
{
    if (!m_ip_impl) {
        return {};
    }
    std::lock_guard<std::mutex> lock(m_ip_impl->state_mutex);
    return m_ip_impl->effective_backend_config;
}

bool IpCameraVideoReader::is_decoder_hardware() const noexcept
{
    if (!m_ip_impl) {
        return false;
    }
    std::lock_guard<std::mutex> lock(m_ip_impl->state_mutex);
    return m_ip_impl->decoder_is_hardware;
}

bool IpCameraVideoReader::is_scaler_hardware() const noexcept
{
    if (!m_ip_impl) {
        return false;
    }
    std::lock_guard<std::mutex> lock(m_ip_impl->state_mutex);
    return m_ip_impl->scaler_is_hardware;
}

uint64_t IpCameraVideoReader::get_reconnect_attempt_count() const noexcept
{
    return m_ip_impl ? m_ip_impl->reconnect_attempt_count.load(std::memory_order_relaxed) : 0;
}

uint64_t IpCameraVideoReader::get_reconnect_success_count() const noexcept
{
    return m_ip_impl ? m_ip_impl->reconnect_success_count.load(std::memory_order_relaxed) : 0;
}

uint64_t IpCameraVideoReader::get_dropped_stale_frame_count() const noexcept
{
    return m_ip_impl ? m_ip_impl->dropped_stale_frame_count.load(std::memory_order_relaxed) : 0;
}

int IpCameraVideoReader::_open()
{
    const int base_ret = RedoxiVideoReaderBase::_open();
    if (base_ret != 0) {
        return base_ret;
    }

    auto init_config = std::dynamic_pointer_cast<InitConfig_t>(m_init_config);
    auto runtime_config = std::dynamic_pointer_cast<RuntimeConfig_t>(m_runtime_config);
    if (!init_config || !runtime_config) {
        RDX_LOG_ERROR(this, __func__, "{}", "IpCameraVideoReader: missing init or runtime configuration");
        return -1;
    }
    if (const char *error = video_output_format_error(runtime_config->output_image_size,
                                                       runtime_config->output_image_encoding)) {
        RDX_LOG_ERROR(this, __func__, "IpCameraVideoReader: {}", error);
        return -1;
    }
    if (const char *error = init_config->decoder_options.validation_error()) {
        RDX_LOG_ERROR(this, __func__, "IpCameraVideoReader: {}", error);
        return -1;
    }
    if (const char *error = init_config->scaler_options.validation_error()) {
        RDX_LOG_ERROR(this, __func__, "IpCameraVideoReader: {}", error);
        return -1;
    }

    if (init_config->stream_url.find_first_not_of(" \t\r\n\f\v") == std::string::npos) {
        RDX_LOG_ERROR(this, __func__, "{}", "IpCameraVideoReader: stream_url must not be empty");
        return -1;
    }

    const std::string proto = to_lower_copy(init_config->protocol);
    if (proto != "rtsp") {
        RDX_LOG_ERROR(this, __func__, "IpCameraVideoReader: unsupported protocol '{}' (expected 'rtsp')",
                      init_config->protocol);
        return -1;
    }

    const std::string transport = to_lower_copy(init_config->rtsp_transport);
    if (transport != "tcp" && transport != "udp") {
        RDX_LOG_ERROR(this, __func__, "IpCameraVideoReader: invalid rtsp_transport '{}' (expected 'tcp' or 'udp')",
                      init_config->rtsp_transport);
        return -1;
    }

    const std::pair<bool, const char *> invalid_fields[] = {
        {init_config->connect_timeout_ms <= 0, "connect_timeout_ms must be positive"},
        {init_config->read_timeout_ms <= 0, "read_timeout_ms must be positive"},
        {init_config->live_queue_capacity < 1, "live_queue_capacity must be positive"},
        {init_config->reconnect_initial_delay_ms <= 0, "reconnect_initial_delay_ms must be positive"},
        {init_config->reconnect_max_delay_ms < init_config->reconnect_initial_delay_ms,
         "reconnect_max_delay_ms must be >= reconnect_initial_delay_ms"},
        {init_config->max_reconnect_attempts < 0, "max_reconnect_attempts must be non-negative"},
    };
    for (const auto &[invalid, message] : invalid_fields) {
        if (invalid) {
            RDX_LOG_ERROR(this, __func__, "IpCameraVideoReader: {}", message);
            return -1;
        }
    }

    if (!m_ip_impl) {
        m_ip_impl.reset(new Impl());
    }
    m_ip_impl->normalized_protocol = proto;
    m_ip_impl->normalized_transport = transport;

    if (!parse_video_backend_mode(init_config->decoder_backend, m_ip_impl->decoder_mode)) {
        RDX_LOG_ERROR(this, __func__, "IpCameraVideoReader: invalid decoder_backend '{}'",
                      init_config->decoder_backend);
        return -1;
    }
    if (!parse_video_backend_mode(init_config->scaler_backend, m_ip_impl->scaler_mode)) {
        RDX_LOG_ERROR(this, __func__, "IpCameraVideoReader: invalid scaler_backend '{}'",
                      init_config->scaler_backend);
        return -1;
    }

    // Eagerly validate explicit RDK backend requests during _open() so missing plugins fail deterministically.
    auto &loader = VideoBackendLoader::instance();
    if (m_ip_impl->decoder_mode == VideoBackendMode::RDK) {
        std::string dec_err;
        if (!loader.create_decoder(VideoBackendMode::RDK, VideoCodecId::H264, &dec_err)) {
            RDX_LOG_ERROR(this, __func__, "IpCameraVideoReader: {}", dec_err);
            return -1;
        }
    }
    if (m_ip_impl->scaler_mode == VideoBackendMode::RDK) {
        std::string sc_err;
        if (!loader.create_scaler(VideoBackendMode::RDK, &sc_err)) {
            RDX_LOG_ERROR(this, __func__, "IpCameraVideoReader: {}", sc_err);
            return -1;
        }
    }

#if !RDX_HAVE_LIBAV
    RDX_LOG_ERROR(this, __func__, "{}",
                  "IpCameraVideoReader requires libavformat/libavcodec (built with RDX_HAVE_LIBAV=0)");
    return -1;
#else
    {
        std::lock_guard<std::mutex> lock(m_ip_impl->state_mutex);
        m_ip_impl->runtime_output_size = runtime_config->output_image_size;
        m_ip_impl->runtime_output_encoding = runtime_config->output_image_encoding;
    }
    return 0;
#endif
}

int IpCameraVideoReader::_start()
{
    const int base_ret = RedoxiVideoReaderBase::_start();
    if (base_ret != 0) {
        return base_ret;
    }

    if (!m_ip_impl) {
        return -1;
    }
    auto init_config = std::dynamic_pointer_cast<InitConfig_t>(m_init_config);
    if (!init_config) {
        return -1;
    }

    m_ip_impl->join_worker();
    m_ip_impl->stop_requested.store(false, std::memory_order_release);
    m_ip_impl->stream_exhausted.store(false, std::memory_order_release);
    m_ip_impl->reconnect_attempt_count.store(0, std::memory_order_relaxed);
    m_ip_impl->reconnect_success_count.store(0, std::memory_order_relaxed);
    m_ip_impl->dropped_stale_frame_count.store(0, std::memory_order_relaxed);
#if RDX_HAVE_LIBAV
    if (m_ip_impl->interrupt_state) {
        m_ip_impl->interrupt_state->stop_requested.store(false, std::memory_order_release);
        m_ip_impl->interrupt_state->deadline_steady_ns.store(0, std::memory_order_release);
    }
#endif

    InitConfig_t cfg_copy = *init_config;
    m_ip_impl->capture_thread = std::thread([this, cfg_copy]() mutable {
        m_ip_impl->capture_loop(this, std::move(cfg_copy));
    });
    return 0;
}

void IpCameraVideoReader::_on_before_stop_step_thread()
{
    if (m_ip_impl) {
        m_ip_impl->signal_stop();
    }
    RedoxiVideoReaderBase::_on_before_stop_step_thread();
}

int IpCameraVideoReader::_stop()
{
    if (m_ip_impl) {
        m_ip_impl->join_worker();
    }
    return RedoxiVideoReaderBase::_stop();
}

int IpCameraVideoReader::_close()
{
    if (m_ip_impl) {
        m_ip_impl->join_worker();
        m_ip_impl->clear_backend_status();
    }
    return RedoxiVideoReaderBase::_close();
}

int IpCameraVideoReader::_update_runtime_config(std::shared_ptr<RootRuntimeConfig_t> config)
{
    const int ret = RedoxiVideoReaderBase::_update_runtime_config(config);
    if (ret != 0) {
        return ret;
    }
    auto runtime_config = std::dynamic_pointer_cast<RuntimeConfig_t>(m_runtime_config);
    if (m_ip_impl && runtime_config) {
        std::lock_guard<std::mutex> lock(m_ip_impl->state_mutex);
        m_ip_impl->runtime_output_size = runtime_config->output_image_size;
        m_ip_impl->runtime_output_encoding = runtime_config->output_image_encoding;
    }
    return 0;
}

IpCameraVideoReader::ReadFrameResult IpCameraVideoReader::_read_frame(SourceData_t &source_data,
                                                                      std::atomic<int64_t> &frame_number)
{
    if (!m_ip_impl) {
        return ReadFrameResult::ERROR;
    }

    VideoIngestOutputFrame out;
    bool got_frame = false;
    {
        std::unique_lock<std::mutex> lock(m_ip_impl->queue_mutex);
        m_ip_impl->queue_cv.wait_for(lock, std::chrono::milliseconds(20), [&]() {
            return !m_ip_impl->live_queue.empty() ||
                   m_ip_impl->stop_requested.load(std::memory_order_acquire) ||
                   m_ip_impl->stream_exhausted.load(std::memory_order_acquire);
        });

        if (!m_ip_impl->live_queue.empty()) {
            out = std::move(m_ip_impl->live_queue.front());
            m_ip_impl->live_queue.pop_front();
            got_frame = true;
        }
    }

    if (got_frame) {
        m_ip_impl->queue_cv.notify_one();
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
    }

    if (m_ip_impl->stream_exhausted.load(std::memory_order_acquire)) {
        return ReadFrameResult::END_OF_VIDEO;
    }

    return ReadFrameResult::NO_FRAME_DATA;
}

} // namespace redoxi_works::video_readers
