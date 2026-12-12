#include <redoxi_video_reader/backends/CpuVideoBackends.hpp>
#include <redoxi_video_reader/backends/Nv12ColorConvert.hpp>

#include <algorithm>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#if RDX_HAVE_LIBYUV
#    include <libyuv.h>
#endif

#if RDX_HAVE_LIBAV
extern "C" {
#    include <libavcodec/avcodec.h>
#    include <libavutil/avutil.h>
#    include <libavutil/error.h>
#    include <libavutil/frame.h>
#    include <libavutil/mem.h>
#    include <libavutil/pixdesc.h>
}
#endif

namespace redoxi_works::video_readers
{

namespace
{

void set_error(std::string *error_out, const std::string &msg)
{
    if (error_out != nullptr) {
        *error_out = msg;
    }
}

#if RDX_HAVE_LIBAV

std::string av_err_string(int errnum)
{
    char buf[AV_ERROR_MAX_STRING_SIZE] = {};
    av_strerror(errnum, buf, sizeof(buf));
    return std::string(buf);
}

AVCodecID map_codec_id(const DecoderOpenConfig &config)
{
    if (config.av_codecpar != nullptr) {
        const auto *codecpar = static_cast<const AVCodecParameters *>(config.av_codecpar);
        return codecpar->codec_id;
    }
    if (config.av_codec_id != 0) {
        return static_cast<AVCodecID>(config.av_codec_id);
    }
    switch (config.codec) {
        case VideoCodecId::H264:
            return AV_CODEC_ID_H264;
        case VideoCodecId::H265:
            return AV_CODEC_ID_HEVC;
        case VideoCodecId::MJPEG:
        case VideoCodecId::JPEG:
            return AV_CODEC_ID_MJPEG;
        case VideoCodecId::MPEG4:
            return AV_CODEC_ID_MPEG4;
        case VideoCodecId::OTHER:
        case VideoCodecId::UNKNOWN:
        default:
            return AV_CODEC_ID_NONE;
    }
}

int convert_avframe_to_nv12(const AVFrame *frame,
                            int64_t fallback_pts_us,
                            int64_t source_frame_index,
                            Nv12FrameHandle &out_nv12,
                            std::string *error_out)
{
    if (frame == nullptr || frame->width <= 0 || frame->height <= 0) {
        set_error(error_out, "CpuVideoDecoder: received empty AVFrame");
        return -1;
    }

    int64_t pts_us = fallback_pts_us;
    if (frame->pts != AV_NOPTS_VALUE) {
        pts_us = frame->pts;
    } else if (frame->best_effort_timestamp != AV_NOPTS_VALUE) {
        pts_us = frame->best_effort_timestamp;
    }

    const int w = frame->width;
    const int h = frame->height;
    const auto pix_fmt = static_cast<AVPixelFormat>(frame->format);

    if (pix_fmt == AV_PIX_FMT_NV12) {
        AVFrame *cloned = av_frame_clone(frame);
        if (cloned == nullptr) {
            set_error(error_out, "CpuVideoDecoder: av_frame_clone failed");
            return -1;
        }
        auto owner = std::shared_ptr<AVFrame>(cloned, [](AVFrame *p) {
            if (p != nullptr) {
                av_frame_free(&p);
            }
        });
        out_nv12.reset();
        out_nv12.width = w;
        out_nv12.height = h;
        out_nv12.y_plane = cloned->data[0];
        out_nv12.uv_plane = cloned->data[1];
        out_nv12.y_stride = cloned->linesize[0];
        out_nv12.uv_stride = cloned->linesize[1];
        out_nv12.pts_us = pts_us;
        out_nv12.source_frame_index = source_frame_index;
        out_nv12.native_kind = Nv12NativeBufferKind::NONE;
        out_nv12.is_hardware_backed = false;
        out_nv12.owner = std::move(owner);
        return 0;
    }

    out_nv12 = allocate_cpu_nv12_frame(w, h, pts_us, source_frame_index, 16);
    if (!out_nv12.is_valid()) {
        set_error(error_out, "CpuVideoDecoder: failed to allocate NV12 buffer");
        return -1;
    }
    uint8_t *dst_y = const_cast<uint8_t *>(out_nv12.y_plane);
    uint8_t *dst_uv = const_cast<uint8_t *>(out_nv12.uv_plane);

    if (pix_fmt == AV_PIX_FMT_YUV420P || pix_fmt == AV_PIX_FMT_YUVJ420P) {
#    if RDX_HAVE_LIBYUV
        const int ret = libyuv::I420ToNV12(frame->data[0],
                                           frame->linesize[0],
                                           frame->data[1],
                                           frame->linesize[1],
                                           frame->data[2],
                                           frame->linesize[2],
                                           dst_y,
                                           out_nv12.y_stride,
                                           dst_uv,
                                           out_nv12.uv_stride,
                                           w,
                                           h);
        if (ret != 0) {
            set_error(error_out, "CpuVideoDecoder: libyuv::I420ToNV12 failed");
            return -1;
        }
        return 0;
#    else
        for (int r = 0; r < h; ++r) {
            std::memcpy(dst_y + static_cast<std::ptrdiff_t>(r) * out_nv12.y_stride,
                        frame->data[0] + static_cast<std::ptrdiff_t>(r) * frame->linesize[0],
                        static_cast<std::size_t>(w));
        }
        const int uv_w = (w + 1) / 2;
        const int uv_h = (h + 1) / 2;
        for (int r = 0; r < uv_h; ++r) {
            const uint8_t *u_row = frame->data[1] + static_cast<std::ptrdiff_t>(r) * frame->linesize[1];
            const uint8_t *v_row = frame->data[2] + static_cast<std::ptrdiff_t>(r) * frame->linesize[2];
            uint8_t *uv_row = dst_uv + static_cast<std::ptrdiff_t>(r) * out_nv12.uv_stride;
            for (int c = 0; c < uv_w; ++c) {
                uv_row[c * 2] = u_row[c];
                uv_row[c * 2 + 1] = v_row[c];
            }
        }
        return 0;
#    endif
    }

    if (pix_fmt == AV_PIX_FMT_YUV422P || pix_fmt == AV_PIX_FMT_YUVJ422P) {
        for (int r = 0; r < h; ++r) {
            std::memcpy(dst_y + static_cast<std::ptrdiff_t>(r) * out_nv12.y_stride,
                        frame->data[0] + static_cast<std::ptrdiff_t>(r) * frame->linesize[0],
                        static_cast<std::size_t>(w));
        }
        const int uv_w = (w + 1) / 2;
        const int uv_h = (h + 1) / 2;
        for (int r = 0; r < uv_h; ++r) {
            const int r0 = r * 2;
            const int r1 = std::min(r0 + 1, h - 1);
            const uint8_t *u0 = frame->data[1] + static_cast<std::ptrdiff_t>(r0) * frame->linesize[1];
            const uint8_t *u1 = frame->data[1] + static_cast<std::ptrdiff_t>(r1) * frame->linesize[1];
            const uint8_t *v0 = frame->data[2] + static_cast<std::ptrdiff_t>(r0) * frame->linesize[2];
            const uint8_t *v1 = frame->data[2] + static_cast<std::ptrdiff_t>(r1) * frame->linesize[2];
            uint8_t *uv_row = dst_uv + static_cast<std::ptrdiff_t>(r) * out_nv12.uv_stride;
            for (int c = 0; c < uv_w; ++c) {
                uv_row[c * 2] = static_cast<uint8_t>((static_cast<int>(u0[c]) + static_cast<int>(u1[c]) + 1) >> 1);
                uv_row[c * 2 + 1] = static_cast<uint8_t>((static_cast<int>(v0[c]) + static_cast<int>(v1[c]) + 1) >> 1);
            }
        }
        return 0;
    }

    if (pix_fmt == AV_PIX_FMT_YUV444P || pix_fmt == AV_PIX_FMT_YUVJ444P) {
        for (int r = 0; r < h; ++r) {
            std::memcpy(dst_y + static_cast<std::ptrdiff_t>(r) * out_nv12.y_stride,
                        frame->data[0] + static_cast<std::ptrdiff_t>(r) * frame->linesize[0],
                        static_cast<std::size_t>(w));
        }
        const int uv_w = (w + 1) / 2;
        const int uv_h = (h + 1) / 2;
        for (int r = 0; r < uv_h; ++r) {
            const int r0 = r * 2;
            const int r1 = std::min(r0 + 1, h - 1);
            const uint8_t *u0 = frame->data[1] + static_cast<std::ptrdiff_t>(r0) * frame->linesize[1];
            const uint8_t *u1 = frame->data[1] + static_cast<std::ptrdiff_t>(r1) * frame->linesize[1];
            const uint8_t *v0 = frame->data[2] + static_cast<std::ptrdiff_t>(r0) * frame->linesize[2];
            const uint8_t *v1 = frame->data[2] + static_cast<std::ptrdiff_t>(r1) * frame->linesize[2];
            uint8_t *uv_row = dst_uv + static_cast<std::ptrdiff_t>(r) * out_nv12.uv_stride;
            for (int c = 0; c < uv_w; ++c) {
                const int c0 = c * 2;
                const int c1 = std::min(c0 + 1, w - 1);
                const int u_sum = static_cast<int>(u0[c0]) + static_cast<int>(u0[c1]) +
                                  static_cast<int>(u1[c0]) + static_cast<int>(u1[c1]);
                const int v_sum = static_cast<int>(v0[c0]) + static_cast<int>(v0[c1]) +
                                  static_cast<int>(v1[c0]) + static_cast<int>(v1[c1]);
                uv_row[c * 2] = static_cast<uint8_t>((u_sum + 2) >> 2);
                uv_row[c * 2 + 1] = static_cast<uint8_t>((v_sum + 2) >> 2);
            }
        }
        return 0;
    }

    if (pix_fmt == AV_PIX_FMT_NV21) {
        for (int r = 0; r < h; ++r) {
            std::memcpy(dst_y + static_cast<std::ptrdiff_t>(r) * out_nv12.y_stride,
                        frame->data[0] + static_cast<std::ptrdiff_t>(r) * frame->linesize[0],
                        static_cast<std::size_t>(w));
        }
        const int uv_w = (w + 1) / 2;
        const int uv_h = (h + 1) / 2;
        for (int r = 0; r < uv_h; ++r) {
            const uint8_t *src_vu = frame->data[1] + static_cast<std::ptrdiff_t>(r) * frame->linesize[1];
            uint8_t *uv_row = dst_uv + static_cast<std::ptrdiff_t>(r) * out_nv12.uv_stride;
            for (int c = 0; c < uv_w; ++c) {
                uv_row[c * 2] = src_vu[c * 2 + 1];
                uv_row[c * 2 + 1] = src_vu[c * 2];
            }
        }
        return 0;
    }

    if (pix_fmt == AV_PIX_FMT_GRAY8) {
        for (int r = 0; r < h; ++r) {
            std::memcpy(dst_y + static_cast<std::ptrdiff_t>(r) * out_nv12.y_stride,
                        frame->data[0] + static_cast<std::ptrdiff_t>(r) * frame->linesize[0],
                        static_cast<std::size_t>(w));
        }
        const int uv_h = (h + 1) / 2;
        std::memset(dst_uv, 128, static_cast<std::size_t>(out_nv12.uv_stride) * static_cast<std::size_t>(uv_h));
        return 0;
    }

    const char *fmt_name = av_get_pix_fmt_name(pix_fmt);
    set_error(error_out,
              std::string("CpuVideoDecoder: unsupported decoded pixel format: ") +
                  (fmt_name != nullptr ? fmt_name : std::to_string(frame->format)));
    return -1;
}

#endif // RDX_HAVE_LIBAV

} // namespace

struct CpuVideoDecoder::Impl {
    bool is_open{false};
    DecoderOpenConfig config{};
    int64_t next_output_index{0};
#if RDX_HAVE_LIBAV
    AVCodecContext *codec_ctx{nullptr};
    AVPacket *packet{nullptr};
    AVFrame *frame{nullptr};
#endif

    void release() noexcept
    {
#if RDX_HAVE_LIBAV
        if (frame != nullptr) {
            av_frame_free(&frame);
        }
        if (packet != nullptr) {
            av_packet_free(&packet);
        }
        if (codec_ctx != nullptr) {
            avcodec_free_context(&codec_ctx);
        }
#endif
        is_open = false;
        next_output_index = 0;
    }
};

CpuVideoDecoder::CpuVideoDecoder()
    : m_impl(std::make_unique<Impl>())
{
}

CpuVideoDecoder::~CpuVideoDecoder() noexcept
{
    close();
}

std::string CpuVideoDecoder::backend_name() const
{
#if RDX_HAVE_LIBAV
    return "cpu_libavcodec";
#else
    return "cpu_opencv";
#endif
}

bool CpuVideoDecoder::is_hardware() const noexcept
{
    return false;
}

bool CpuVideoDecoder::is_available(std::string *reason_out) const noexcept
{
    (void)reason_out;
    return true;
}

bool CpuVideoDecoder::supports_codec(VideoCodecId codec) const noexcept
{
#if RDX_HAVE_LIBAV
    return codec != VideoCodecId::UNKNOWN;
#else
    return codec == VideoCodecId::MJPEG || codec == VideoCodecId::JPEG;
#endif
}

int CpuVideoDecoder::open(const DecoderOpenConfig &config, std::string *error_out)
{
    close();
    if (const char *error = config.validation_error()) {
        set_error(error_out, error);
        return -1;
    }
    if (const char *error = cpu_decoder_options_error(config.codec, config)) {
        set_error(error_out, error);
        return -1;
    }
    m_impl->config = config;

#if RDX_HAVE_LIBAV
    const AVCodecID codec_id = map_codec_id(config);
    if (codec_id == AV_CODEC_ID_NONE) {
        set_error(error_out,
                  std::string("CpuVideoDecoder: unable to map codec '") +
                      video_codec_id_to_string(config.codec) + "' to an AVCodecID");
        return -1;
    }

    const AVCodec *codec = avcodec_find_decoder(codec_id);
    if (codec == nullptr) {
        set_error(error_out,
                  "CpuVideoDecoder: libavcodec decoder not found for AVCodecID=" +
                      std::to_string(static_cast<int>(codec_id)));
        return -1;
    }

    m_impl->codec_ctx = avcodec_alloc_context3(codec);
    if (m_impl->codec_ctx == nullptr) {
        set_error(error_out, "CpuVideoDecoder: avcodec_alloc_context3 failed");
        close();
        return -1;
    }

    if (config.av_codecpar != nullptr) {
        const auto *codecpar = static_cast<const AVCodecParameters *>(config.av_codecpar);
        const int ret = avcodec_parameters_to_context(m_impl->codec_ctx, codecpar);
        if (ret < 0) {
            set_error(error_out, "CpuVideoDecoder: avcodec_parameters_to_context failed: " + av_err_string(ret));
            close();
            return -1;
        }
    } else {
        if (config.coded_width > 0) {
            m_impl->codec_ctx->width = config.coded_width;
        }
        if (config.coded_height > 0) {
            m_impl->codec_ctx->height = config.coded_height;
        }
        if (!config.extradata.empty()) {
            m_impl->codec_ctx->extradata = static_cast<uint8_t *>(
                av_mallocz(config.extradata.size() + AV_INPUT_BUFFER_PADDING_SIZE));
            if (m_impl->codec_ctx->extradata == nullptr) {
                set_error(error_out, "CpuVideoDecoder: failed to allocate extradata buffer");
                close();
                return -1;
            }
            std::memcpy(m_impl->codec_ctx->extradata, config.extradata.data(), config.extradata.size());
            m_impl->codec_ctx->extradata_size = static_cast<int>(config.extradata.size());
        }
    }

    if (config.codec == VideoCodecId::MJPEG || config.codec == VideoCodecId::JPEG) {
        // Keep MJPEG/JPEG decoding synchronous (1 packet -> 1 frame without frame-thread delay).
        m_impl->codec_ctx->thread_count = 1;
    } else if (config.thread_count > 0) {
        m_impl->codec_ctx->thread_count = config.thread_count;
    }

    const int open_ret = avcodec_open2(m_impl->codec_ctx, codec, nullptr);
    if (open_ret < 0) {
        set_error(error_out, "CpuVideoDecoder: avcodec_open2 failed: " + av_err_string(open_ret));
        close();
        return -1;
    }

    m_impl->packet = av_packet_alloc();
    m_impl->frame = av_frame_alloc();
    if (m_impl->packet == nullptr || m_impl->frame == nullptr) {
        set_error(error_out, "CpuVideoDecoder: failed to allocate AVPacket/AVFrame");
        close();
        return -1;
    }

    m_impl->next_output_index = 0;
    m_impl->is_open = true;
    return 0;
#else
    if (!supports_codec(config.codec)) {
        set_error(error_out,
                  std::string("CpuVideoDecoder built without libavcodec (RDX_HAVE_LIBAV=0); codec '") +
                      video_codec_id_to_string(config.codec) + "' is unsupported (only MJPEG/JPEG via OpenCV)");
        return -1;
    }
    m_impl->next_output_index = 0;
    m_impl->is_open = true;
    return 0;
#endif
}

bool CpuVideoDecoder::is_open() const noexcept
{
    return m_impl && m_impl->is_open;
}

EffectiveDecoderConfig CpuVideoDecoder::effective_config() const
{
    auto effective = IVideoDecoder::effective_config();
    if (is_open()) {
#if RDX_HAVE_LIBAV
        effective.thread_count = m_impl->codec_ctx->thread_count;
#else
        effective.thread_count = 1;
#endif
    }
    return effective;
}

int CpuVideoDecoder::decode(const EncodedPacket &packet,
                            std::vector<Nv12FrameHandle> &out_frames,
                            std::string *error_out)
{
    if (!is_open()) {
        set_error(error_out, "CpuVideoDecoder::decode called while closed");
        return -1;
    }

    if (packet.is_eos) {
        return flush(out_frames, error_out);
    }

    if (packet.data == nullptr || packet.size == 0) {
        return 0;
    }

#if RDX_HAVE_LIBAV
    auto drain_available = [&]() -> int {
        while (true) {
            const int r = avcodec_receive_frame(m_impl->codec_ctx, m_impl->frame);
            if (r == AVERROR(EAGAIN) || r == AVERROR_EOF) {
                return 0;
            }
            if (r < 0) {
                set_error(error_out, "CpuVideoDecoder: avcodec_receive_frame failed: " + av_err_string(r));
                return -1;
            }
            Nv12FrameHandle handle;
            const int64_t frame_idx = m_impl->next_output_index++;
            const int conv_ret = convert_avframe_to_nv12(m_impl->frame, packet.pts_us, frame_idx, handle, error_out);
            av_frame_unref(m_impl->frame);
            if (conv_ret != 0) {
                return conv_ret;
            }
            out_frames.push_back(std::move(handle));
        }
    };

    av_packet_unref(m_impl->packet);
    if (av_new_packet(m_impl->packet, static_cast<int>(packet.size)) < 0) {
        set_error(error_out, "CpuVideoDecoder: av_new_packet failed");
        return -1;
    }
    std::memcpy(m_impl->packet->data, packet.data, packet.size);
    m_impl->packet->pts = packet.pts_us;
    m_impl->packet->dts = packet.dts_us;
    m_impl->packet->pos = packet.source_frame_index;
    if (packet.is_keyframe) {
        m_impl->packet->flags |= AV_PKT_FLAG_KEY;
    }

    int send_ret = avcodec_send_packet(m_impl->codec_ctx, m_impl->packet);
    if (send_ret == AVERROR(EAGAIN)) {
        if (drain_available() != 0) {
            av_packet_unref(m_impl->packet);
            return -1;
        }
        send_ret = avcodec_send_packet(m_impl->codec_ctx, m_impl->packet);
    }
    av_packet_unref(m_impl->packet);

    if (send_ret < 0 && send_ret != AVERROR(EAGAIN)) {
        set_error(error_out, "CpuVideoDecoder: avcodec_send_packet failed: " + av_err_string(send_ret));
        return -1;
    }

    return drain_available();
#else
    cv::Mat raw_buf(1,
                    static_cast<int>(packet.size),
                    CV_8UC1,
                    const_cast<uint8_t *>(packet.data));
    cv::Mat bgr = cv::imdecode(raw_buf, cv::IMREAD_COLOR);
    if (bgr.empty()) {
        set_error(error_out, "CpuVideoDecoder: cv::imdecode failed to decode JPEG/MJPEG frame");
        return -1;
    }
    Nv12FrameHandle handle;
    const int64_t frame_idx = (packet.source_frame_index >= 0) ? packet.source_frame_index : m_impl->next_output_index++;
    const int ret = convert_bgr_to_nv12(bgr, packet.pts_us, frame_idx, handle, error_out);
    if (ret != 0) {
        return ret;
    }
    out_frames.push_back(std::move(handle));
    return 0;
#endif
}

int CpuVideoDecoder::flush(std::vector<Nv12FrameHandle> &out_frames, std::string *error_out)
{
    if (!is_open()) {
        return 0;
    }

#if RDX_HAVE_LIBAV
    const int send_ret = avcodec_send_packet(m_impl->codec_ctx, nullptr);
    if (send_ret < 0 && send_ret != AVERROR_EOF) {
        set_error(error_out, "CpuVideoDecoder::flush avcodec_send_packet(NULL) failed: " + av_err_string(send_ret));
        return -1;
    }

    while (true) {
        const int r = avcodec_receive_frame(m_impl->codec_ctx, m_impl->frame);
        if (r == AVERROR_EOF || r == AVERROR(EAGAIN)) {
            break;
        }
        if (r < 0) {
            set_error(error_out, "CpuVideoDecoder::flush avcodec_receive_frame failed: " + av_err_string(r));
            return -1;
        }
        Nv12FrameHandle handle;
        const int64_t frame_idx = m_impl->next_output_index++;
        const int conv_ret = convert_avframe_to_nv12(m_impl->frame, 0, frame_idx, handle, error_out);
        av_frame_unref(m_impl->frame);
        if (conv_ret != 0) {
            return conv_ret;
        }
        out_frames.push_back(std::move(handle));
    }

    avcodec_flush_buffers(m_impl->codec_ctx);
    return 0;
#else
    (void)out_frames;
    (void)error_out;
    return 0;
#endif
}

void CpuVideoDecoder::close() noexcept
{
    if (m_impl) {
        m_impl->release();
    }
}

std::string CpuFrameScaler::backend_name() const
{
#if RDX_HAVE_LIBYUV && RDX_HAVE_LIBYUV_NV12_SCALE
    return "cpu_libyuv";
#else
    return "cpu_opencv";
#endif
}

bool CpuFrameScaler::is_hardware() const noexcept
{
    return false;
}

bool CpuFrameScaler::is_available(std::string *reason_out) const noexcept
{
    (void)reason_out;
    return true;
}

bool CpuFrameScaler::can_scale(int in_width,
                               int in_height,
                               int out_width,
                               int out_height,
                               std::string *reason_out) const noexcept
{
    if (in_width <= 0 || in_height <= 0 || out_width <= 0 || out_height <= 0) {
        if (reason_out != nullptr) {
            *reason_out = "CpuFrameScaler requires positive input and output dimensions";
        }
        return false;
    }
    return true;
}

int CpuFrameScaler::open(const ScalerOpenConfig &config, std::string *error_out)
{
    if (const char *error = config.validation_error()) {
        set_error(error_out, error);
        return -1;
    }
    std::string reason;
    if (!can_scale(config.input_width, config.input_height, config.output_width, config.output_height, &reason)) {
        set_error(error_out, reason);
        return -1;
    }
    m_config = config;
    m_is_open = true;
    return 0;
}

bool CpuFrameScaler::is_open() const noexcept
{
    return m_is_open;
}

EffectiveScalerConfig CpuFrameScaler::effective_config() const
{
    auto effective = IFrameScaler::effective_config();
    if (is_open()) {
        effective.input_size = cv::Size(m_config.input_width, m_config.input_height);
        effective.output_size = cv::Size(m_config.output_width, m_config.output_height);
    }
    return effective;
}

int CpuFrameScaler::scale(const Nv12FrameHandle &input,
                          Nv12FrameHandle &output,
                          std::string *error_out)
{
    if (!m_is_open) {
        set_error(error_out, "CpuFrameScaler::scale called while closed");
        return -1;
    }
    if (!input.is_valid()) {
        set_error(error_out, "CpuFrameScaler::scale received invalid NV12 input frame");
        return -1;
    }

    input.ensure_cpu_readable();

    output = allocate_cpu_nv12_frame(m_config.output_width,
                                     m_config.output_height,
                                     input.pts_us,
                                     input.source_frame_index,
                                     16);
    if (!output.is_valid()) {
        set_error(error_out, "CpuFrameScaler::scale failed to allocate output NV12 buffer");
        return -1;
    }

    uint8_t *dst_y = const_cast<uint8_t *>(output.y_plane);
    uint8_t *dst_uv = const_cast<uint8_t *>(output.uv_plane);

#if RDX_HAVE_LIBYUV && RDX_HAVE_LIBYUV_NV12_SCALE
    const int ret = libyuv::NV12Scale(input.y_plane,
                                       input.y_stride,
                                       input.uv_plane,
                                       input.uv_stride,
                                       input.width,
                                       input.height,
                                       dst_y,
                                       output.y_stride,
                                       dst_uv,
                                       output.uv_stride,
                                       output.width,
                                       output.height,
                                       libyuv::kFilterBilinear);
    if (ret != 0) {
        set_error(error_out, "CpuFrameScaler: libyuv::NV12Scale failed with code " + std::to_string(ret));
        return -1;
    }
    return 0;
#else
    cv::Mat src_y(input.height,
                  input.width,
                  CV_8UC1,
                  const_cast<uint8_t *>(input.y_plane),
                  static_cast<std::size_t>(input.y_stride));
    cv::Mat dst_y_mat(output.height,
                      output.width,
                      CV_8UC1,
                      dst_y,
                      static_cast<std::size_t>(output.y_stride));
    cv::resize(src_y, dst_y_mat, cv::Size(output.width, output.height), 0.0, 0.0, cv::INTER_LINEAR);

    const int src_uv_w = (input.width + 1) / 2;
    const int src_uv_h = (input.height + 1) / 2;
    const int dst_uv_w = (output.width + 1) / 2;
    const int dst_uv_h = (output.height + 1) / 2;

    cv::Mat src_uv(src_uv_h,
                   src_uv_w,
                   CV_8UC2,
                   const_cast<uint8_t *>(input.uv_plane),
                   static_cast<std::size_t>(input.uv_stride));
    cv::Mat dst_uv_mat(dst_uv_h,
                       dst_uv_w,
                       CV_8UC2,
                       dst_uv,
                       static_cast<std::size_t>(output.uv_stride));
    cv::resize(src_uv, dst_uv_mat, cv::Size(dst_uv_w, dst_uv_h), 0.0, 0.0, cv::INTER_LINEAR);
    return 0;
#endif
}

void CpuFrameScaler::close() noexcept
{
    m_is_open = false;
    m_config = ScalerOpenConfig{};
}

} // namespace redoxi_works::video_readers
