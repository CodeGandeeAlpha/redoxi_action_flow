#include <redoxi_video_reader/UsbCameraVideoReader.hpp>
#include <redoxi_video_reader/backends/VideoBackendLoader.hpp>
#include <redoxi_video_reader/backends/VideoIngestPipeline.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <redoxi_basic_cpp/logging/ros_logging.hpp>
#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <redoxi_common_cpp/image_proc/FrameMediator.hpp>
#include <redoxi_common_cpp/ros_utils/common.hpp>

namespace redoxi_works::video_readers
{

namespace
{

int xioctl(int fd, unsigned long request, void *arg) noexcept
{
    int ret = 0;
    do {
        ret = ::ioctl(fd, request, arg);
    } while (ret == -1 && errno == EINTR);
    return ret;
}

std::string to_lower_copy(std::string_view text)
{
    std::string out;
    out.reserve(text.size());
    for (char ch : text) {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    return out;
}

std::string fourcc_to_string(uint32_t fourcc)
{
    char buf[5] = {
        static_cast<char>(fourcc & 0xFFU),
        static_cast<char>((fourcc >> 8) & 0xFFU),
        static_cast<char>((fourcc >> 16) & 0xFFU),
        static_cast<char>((fourcc >> 24) & 0xFFU),
        '\0',
    };
    return std::string(buf);
}

std::string canonical_fourcc_name(uint32_t fourcc)
{
    switch (fourcc) {
        case V4L2_PIX_FMT_MJPEG:
            return "mjpg";
        case V4L2_PIX_FMT_H264:
            return "h264";
        case V4L2_PIX_FMT_YUYV:
            return "yuyv";
        case V4L2_PIX_FMT_NV12:
            return "nv12";
        default:
            return to_lower_copy(fourcc_to_string(fourcc));
    }
}

bool parse_requested_pixel_format(std::string_view format_str, bool &is_auto, uint32_t &out_fourcc) noexcept
{
    const std::string lower = to_lower_copy(format_str);
    if (lower.empty() || lower == "auto") {
        is_auto = true;
        out_fourcc = 0;
        return true;
    }
    is_auto = false;
    if (lower == "mjpg" || lower == "mjpeg") {
        out_fourcc = V4L2_PIX_FMT_MJPEG;
        return true;
    }
    if (lower == "h264") {
        out_fourcc = V4L2_PIX_FMT_H264;
        return true;
    }
    if (lower == "yuyv" || lower == "yuy2") {
        out_fourcc = V4L2_PIX_FMT_YUYV;
        return true;
    }
    if (lower == "nv12") {
        out_fourcc = V4L2_PIX_FMT_NV12;
        return true;
    }
    return false;
}

bool is_supported_v4l2_fourcc(uint32_t fourcc) noexcept
{
    return fourcc == V4L2_PIX_FMT_MJPEG ||
           fourcc == V4L2_PIX_FMT_H264 ||
           fourcc == V4L2_PIX_FMT_YUYV ||
           fourcc == V4L2_PIX_FMT_NV12;
}

bool is_disconnect_errno(int err) noexcept
{
    return err == ENODEV || err == ENXIO || err == EIO || err == EBADF;
}

struct MmapBuffer {
    void *data{nullptr};
    std::size_t length{0};
};

} // namespace

struct UsbCameraVideoReader::Impl {
    VideoBackendMode decoder_mode{VideoBackendMode::AUTO};
    VideoBackendMode scaler_mode{VideoBackendMode::AUTO};
    bool requested_format_is_auto{true};
    uint32_t requested_fourcc{0};

    int fd{-1};
    bool is_streaming{false};
    std::vector<MmapBuffer> mmap_buffers;

    uint32_t negotiated_fourcc{0};
    int negotiated_width{0};
    int negotiated_height{0};
    int negotiated_bytesperline{0};
    double negotiated_fps{0.0};

    VideoIngestPipeline pipeline;
    std::deque<VideoIngestOutputFrame> ready_frames;
    int64_t capture_counter{0};
    int consecutive_decode_errors{0};

    std::atomic<bool> stop_requested{false};
    bool disconnected{false};
    std::chrono::steady_clock::time_point next_reconnect_time{};

    void stop_streaming_only() noexcept
    {
        if (fd >= 0 && is_streaming) {
            v4l2_buf_type buf_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            (void)xioctl(fd, VIDIOC_STREAMOFF, &buf_type);
            is_streaming = false;
        }
    }

    void close_v4l2_only() noexcept
    {
        stop_streaming_only();
        for (auto &buf : mmap_buffers) {
            if (buf.data != nullptr && buf.data != MAP_FAILED && buf.length > 0) {
                ::munmap(buf.data, buf.length);
            }
            buf.data = nullptr;
            buf.length = 0;
        }
        mmap_buffers.clear();
        if (fd >= 0) {
            ::close(fd);
            fd = -1;
        }
    }

    void close_all() noexcept
    {
        close_v4l2_only();
        pipeline.close();
        ready_frames.clear();
        negotiated_fourcc = 0;
        negotiated_width = 0;
        negotiated_height = 0;
        negotiated_bytesperline = 0;
        negotiated_fps = 0.0;
        capture_counter = 0;
        consecutive_decode_errors = 0;
        disconnected = false;
    }

    int start_streaming(const UsbCameraVideoReader *owner)
    {
        if (fd < 0 || mmap_buffers.empty()) {
            RDX_LOG_ERROR(owner, __func__, "{}", "UsbCameraVideoReader: V4L2 device not open");
            return -1;
        }
        if (is_streaming) {
            return 0;
        }

        for (std::size_t i = 0; i < mmap_buffers.size(); ++i) {
            v4l2_buffer buf{};
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = static_cast<uint32_t>(i);
            if (xioctl(fd, VIDIOC_QBUF, &buf) != 0) {
                RDX_LOG_ERROR(owner, __func__, "UsbCameraVideoReader: VIDIOC_QBUF[{}] failed: {}",
                              i, std::strerror(errno));
                return -1;
            }
        }

        v4l2_buf_type buf_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (xioctl(fd, VIDIOC_STREAMON, &buf_type) != 0) {
            RDX_LOG_ERROR(owner, __func__, "UsbCameraVideoReader: VIDIOC_STREAMON failed: {}",
                          std::strerror(errno));
            return -1;
        }
        is_streaming = true;
        return 0;
    }

    int open_v4l2_and_pipeline(const UsbCameraVideoReader *owner,
                               const InitConfig_t &init_cfg,
                               const RuntimeConfig_t &rt_cfg,
                               bool log_errors)
    {
        close_all();

        fd = ::open(init_cfg.device_path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) {
            if (log_errors) {
                RDX_LOG_ERROR(owner, __func__, "UsbCameraVideoReader: failed to open '{}': {}",
                              init_cfg.device_path, std::strerror(errno));
            }
            return -1;
        }

        v4l2_capability cap{};
        if (xioctl(fd, VIDIOC_QUERYCAP, &cap) != 0) {
            if (log_errors) {
                RDX_LOG_ERROR(owner, __func__, "UsbCameraVideoReader: VIDIOC_QUERYCAP failed on '{}': {}",
                              init_cfg.device_path, std::strerror(errno));
            }
            close_all();
            return -1;
        }

        const uint32_t effective_caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS)
                                            ? cap.device_caps
                                            : cap.capabilities;
        if ((effective_caps & V4L2_CAP_VIDEO_CAPTURE) == 0 || (effective_caps & V4L2_CAP_STREAMING) == 0) {
            if (log_errors) {
                RDX_LOG_ERROR(owner, __func__,
                              "UsbCameraVideoReader: '{}' does not support V4L2_CAP_VIDEO_CAPTURE + STREAMING",
                              init_cfg.device_path);
            }
            close_all();
            return -1;
        }

        // Enumerate advertised pixel formats.
        std::vector<uint32_t> device_fourccs;
        for (uint32_t idx = 0;; ++idx) {
            v4l2_fmtdesc desc{};
            desc.index = idx;
            desc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            if (xioctl(fd, VIDIOC_ENUM_FMT, &desc) != 0) {
                break;
            }
            device_fourccs.push_back(desc.pixelformat);
        }

        auto has_fourcc = [&](uint32_t f) -> bool {
            return std::find(device_fourccs.begin(), device_fourccs.end(), f) != device_fourccs.end();
        };

        uint32_t selected_fourcc = requested_fourcc;
        if (requested_format_is_auto) {
            bool prefer_hw_mjpg = false;
            if (decoder_mode != VideoBackendMode::CPU) {
                auto probe_dec = VideoBackendLoader::instance().create_decoder(
                    decoder_mode, VideoCodecId::MJPEG);
                prefer_hw_mjpg = (probe_dec != nullptr && probe_dec->is_hardware());
            }

            const std::vector<uint32_t> preference_order =
                prefer_hw_mjpg
                    ? std::vector<uint32_t>{V4L2_PIX_FMT_MJPEG, V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_YUYV, V4L2_PIX_FMT_H264}
                    : std::vector<uint32_t>{V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_YUYV, V4L2_PIX_FMT_MJPEG, V4L2_PIX_FMT_H264};

            selected_fourcc = 0;
            for (uint32_t candidate : preference_order) {
                if (has_fourcc(candidate)) {
                    selected_fourcc = candidate;
                    break;
                }
            }
            if (selected_fourcc == 0) {
                if (log_errors) {
                    RDX_LOG_ERROR(owner, __func__,
                                  "UsbCameraVideoReader: no supported pixel format (MJPG/H264/YUYV/NV12) advertised by '{}'",
                                  init_cfg.device_path);
                }
                close_all();
                return -1;
            }
        }

        v4l2_format fmt{};
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix.width = static_cast<uint32_t>(init_cfg.capture_width);
        fmt.fmt.pix.height = static_cast<uint32_t>(init_cfg.capture_height);
        fmt.fmt.pix.pixelformat = selected_fourcc;
        fmt.fmt.pix.field = V4L2_FIELD_NONE;

        if (xioctl(fd, VIDIOC_S_FMT, &fmt) != 0) {
            fmt.fmt.pix.field = V4L2_FIELD_ANY;
            if (xioctl(fd, VIDIOC_S_FMT, &fmt) != 0) {
                if (log_errors) {
                    RDX_LOG_ERROR(owner, __func__,
                                  "UsbCameraVideoReader: VIDIOC_S_FMT ({} {}x{}) failed on '{}': {}",
                                  fourcc_to_string(selected_fourcc),
                                  init_cfg.capture_width,
                                  init_cfg.capture_height,
                                  init_cfg.device_path,
                                  std::strerror(errno));
                }
                close_all();
                return -1;
            }
        }

        if (!requested_format_is_auto && fmt.fmt.pix.pixelformat != requested_fourcc) {
            if (log_errors) {
                RDX_LOG_ERROR(owner, __func__,
                              "UsbCameraVideoReader: requested pixel_format '{}' ({}) but '{}' negotiated '{}'",
                              init_cfg.pixel_format,
                              fourcc_to_string(requested_fourcc),
                              init_cfg.device_path,
                              fourcc_to_string(fmt.fmt.pix.pixelformat));
            }
            close_all();
            return -1;
        }
        if (!is_supported_v4l2_fourcc(fmt.fmt.pix.pixelformat)) {
            if (log_errors) {
                RDX_LOG_ERROR(owner, __func__,
                              "UsbCameraVideoReader: negotiated unsupported V4L2 format '{}' on '{}'",
                              fourcc_to_string(fmt.fmt.pix.pixelformat),
                              init_cfg.device_path);
            }
            close_all();
            return -1;
        }

        negotiated_fourcc = fmt.fmt.pix.pixelformat;
        negotiated_width = static_cast<int>(fmt.fmt.pix.width);
        negotiated_height = static_cast<int>(fmt.fmt.pix.height);
        negotiated_bytesperline = static_cast<int>(fmt.fmt.pix.bytesperline);
        if (negotiated_fourcc == V4L2_PIX_FMT_YUYV) {
            negotiated_bytesperline = std::max(negotiated_bytesperline, negotiated_width * 2);
        } else if (negotiated_fourcc == V4L2_PIX_FMT_NV12) {
            negotiated_bytesperline = std::max(negotiated_bytesperline, negotiated_width);
        }

        // Best-effort FPS negotiation.
        v4l2_streamparm parm{};
        parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        parm.parm.capture.timeperframe.numerator = 1;
        parm.parm.capture.timeperframe.denominator = static_cast<uint32_t>(init_cfg.capture_fps);
        if (xioctl(fd, VIDIOC_S_PARM, &parm) == 0 &&
            parm.parm.capture.timeperframe.numerator > 0 &&
            parm.parm.capture.timeperframe.denominator > 0) {
            negotiated_fps = static_cast<double>(parm.parm.capture.timeperframe.denominator) /
                             static_cast<double>(parm.parm.capture.timeperframe.numerator);
        } else {
            negotiated_fps = static_cast<double>(init_cfg.capture_fps);
        }

        // Request and mmap V4L2 ring buffers.
        v4l2_requestbuffers req{};
        req.count = static_cast<uint32_t>(init_cfg.v4l2_buffer_count);
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd, VIDIOC_REQBUFS, &req) != 0 || req.count < 2) {
            if (log_errors) {
                RDX_LOG_ERROR(owner, __func__,
                              "UsbCameraVideoReader: VIDIOC_REQBUFS(count={}) failed on '{}' (got {}): {}",
                              init_cfg.v4l2_buffer_count, init_cfg.device_path, req.count, std::strerror(errno));
            }
            close_all();
            return -1;
        }

        mmap_buffers.resize(req.count);
        for (uint32_t i = 0; i < req.count; ++i) {
            v4l2_buffer buf{};
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = i;
            if (xioctl(fd, VIDIOC_QUERYBUF, &buf) != 0) {
                if (log_errors) {
                    RDX_LOG_ERROR(owner, __func__, "UsbCameraVideoReader: VIDIOC_QUERYBUF[{}] failed: {}",
                                  i, std::strerror(errno));
                }
                close_all();
                return -1;
            }
            void *ptr = ::mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, buf.m.offset);
            if (ptr == MAP_FAILED) {
                if (log_errors) {
                    RDX_LOG_ERROR(owner, __func__, "UsbCameraVideoReader: mmap[{}] failed: {}",
                                  i, std::strerror(errno));
                }
                close_all();
                return -1;
            }
            mmap_buffers[i].data = ptr;
            mmap_buffers[i].length = buf.length;
        }

        // Open shared NV12/BGR ingest pipeline.
        VideoIngestPipelineConfig pipe_cfg;
        pipe_cfg.decoder_mode = decoder_mode;
        pipe_cfg.scaler_mode = scaler_mode;
        static_cast<DecoderOptions &>(pipe_cfg.decoder_config) = init_cfg.decoder_options;
        pipe_cfg.scaler_options = init_cfg.scaler_options;
        pipe_cfg.output_image_size = rt_cfg.output_image_size;
        pipe_cfg.output_image_encoding = rt_cfg.output_image_encoding;
        if (negotiated_fourcc == V4L2_PIX_FMT_MJPEG) {
            pipe_cfg.use_decoder = true;
            pipe_cfg.decoder_config.codec = VideoCodecId::MJPEG;
        } else if (negotiated_fourcc == V4L2_PIX_FMT_H264) {
            pipe_cfg.use_decoder = true;
            pipe_cfg.decoder_config.codec = VideoCodecId::H264;
        } else {
            pipe_cfg.use_decoder = false;
        }
        pipe_cfg.decoder_config.coded_width = negotiated_width;
        pipe_cfg.decoder_config.coded_height = negotiated_height;
        pipe_cfg.decoder_config.fps = negotiated_fps;

        std::string pipe_err;
        std::string pipe_warn;
        if (pipeline.open(pipe_cfg, &pipe_err, &pipe_warn) != 0) {
            if (log_errors) {
                RDX_LOG_ERROR(owner, __func__, "UsbCameraVideoReader: failed to open ingest pipeline: {}", pipe_err);
            }
            close_all();
            return -1;
        }
        if (!pipe_warn.empty()) {
            RDX_WARN_PRODUCTION(owner, __func__, "UsbCameraVideoReader: {}", pipe_warn);
        }

        RDX_INFO_PRODUCTION(owner, __func__,
                            "UsbCameraVideoReader opened '{}' ({} {}x{}@{:.1f}fps, bufs={}, requested_bufs={}, decoder={}, scaler={})",
                            init_cfg.device_path,
                            fourcc_to_string(negotiated_fourcc),
                            negotiated_width,
                            negotiated_height,
                            negotiated_fps,
                            mmap_buffers.size(),
                            init_cfg.v4l2_buffer_count,
                            pipeline.active_decoder_name().empty() ? "none(raw)" : pipeline.active_decoder_name(),
                            pipeline.active_scaler_name());
        return 0;
    }
};

void UsbCameraVideoReader::ImplDeleter::operator()(Impl *ptr) const noexcept
{
    delete ptr;
}

UsbCameraVideoReader::~UsbCameraVideoReader() noexcept
{
    if (m_usb_impl) {
        m_usb_impl->stop_requested.store(true, std::memory_order_release);
    }
    _stop_step_thread();
    if (m_usb_impl) {
        m_usb_impl->close_all();
    }
}

std::string UsbCameraVideoReader::get_device_path() const
{
    auto init_config = std::dynamic_pointer_cast<InitConfig_t>(m_init_config);
    return init_config ? init_config->device_path : std::string();
}

std::string UsbCameraVideoReader::get_negotiated_pixel_format() const
{
    if (!m_usb_impl || m_usb_impl->negotiated_fourcc == 0) {
        return {};
    }
    return canonical_fourcc_name(m_usb_impl->negotiated_fourcc);
}

cv::Size UsbCameraVideoReader::get_negotiated_capture_size() const noexcept
{
    if (!m_usb_impl) {
        return cv::Size(0, 0);
    }
    return cv::Size(m_usb_impl->negotiated_width, m_usb_impl->negotiated_height);
}

double UsbCameraVideoReader::get_negotiated_fps() const noexcept
{
    return m_usb_impl ? m_usb_impl->negotiated_fps : 0.0;
}

std::string UsbCameraVideoReader::get_active_decoder_name() const
{
    return m_usb_impl ? m_usb_impl->pipeline.active_decoder_name() : std::string();
}

std::string UsbCameraVideoReader::get_active_scaler_name() const
{
    return m_usb_impl ? m_usb_impl->pipeline.active_scaler_name() : std::string();
}

EffectiveVideoBackendConfig UsbCameraVideoReader::get_effective_backend_config() const
{
    return m_usb_impl ? m_usb_impl->pipeline.effective_config() : EffectiveVideoBackendConfig{};
}

bool UsbCameraVideoReader::is_decoder_hardware() const noexcept
{
    return m_usb_impl ? m_usb_impl->pipeline.is_decoder_hardware() : false;
}

bool UsbCameraVideoReader::is_scaler_hardware() const noexcept
{
    return m_usb_impl ? m_usb_impl->pipeline.is_scaler_hardware() : false;
}

int UsbCameraVideoReader::_open()
{
    const int base_ret = RedoxiVideoReaderBase::_open();
    if (base_ret != 0) {
        return base_ret;
    }

    auto init_config = std::dynamic_pointer_cast<InitConfig_t>(m_init_config);
    auto runtime_config = std::dynamic_pointer_cast<RuntimeConfig_t>(m_runtime_config);
    if (!init_config || !runtime_config) {
        RDX_LOG_ERROR(this, __func__, "{}", "UsbCameraVideoReader: missing init or runtime configuration");
        return -1;
    }
    if (const char *error = video_output_format_error(runtime_config->output_image_size,
                                                       runtime_config->output_image_encoding)) {
        RDX_LOG_ERROR(this, __func__, "UsbCameraVideoReader: {}", error);
        return -1;
    }
    if (const char *error = init_config->decoder_options.validation_error()) {
        RDX_LOG_ERROR(this, __func__, "UsbCameraVideoReader: {}", error);
        return -1;
    }
    if (const char *error = init_config->scaler_options.validation_error()) {
        RDX_LOG_ERROR(this, __func__, "UsbCameraVideoReader: {}", error);
        return -1;
    }

    const std::pair<bool, const char *> invalid_fields[] = {
        {init_config->device_path.find_first_not_of(" \t\r\n\f\v") == std::string::npos,
         "device_path must not be empty"},
        {init_config->capture_width <= 0, "capture_width must be positive"},
        {init_config->capture_height <= 0, "capture_height must be positive"},
        {init_config->capture_fps <= 0, "capture_fps must be positive"},
        {init_config->v4l2_buffer_count < 2, "v4l2_buffer_count must be >= 2"},
        {init_config->read_timeout_ms <= 0, "read_timeout_ms must be positive"},
        {init_config->reconnect_delay_ms <= 0, "reconnect_delay_ms must be positive"},
    };
    for (const auto &[invalid, message] : invalid_fields) {
        if (invalid) {
            RDX_LOG_ERROR(this, __func__, "UsbCameraVideoReader: {}", message);
            return -1;
        }
    }

    if (!m_usb_impl) {
        m_usb_impl.reset(new Impl());
    }
    m_usb_impl->stop_requested.store(false, std::memory_order_release);

    if (!parse_requested_pixel_format(init_config->pixel_format,
                                      m_usb_impl->requested_format_is_auto,
                                      m_usb_impl->requested_fourcc)) {
        RDX_LOG_ERROR(this, __func__,
                      "UsbCameraVideoReader: invalid pixel_format '{}' (expected auto, mjpg, h264, yuyv, or nv12)",
                      init_config->pixel_format);
        return -1;
    }
    if (!parse_video_backend_mode(init_config->decoder_backend, m_usb_impl->decoder_mode)) {
        RDX_LOG_ERROR(this, __func__, "UsbCameraVideoReader: invalid decoder_backend '{}'",
                      init_config->decoder_backend);
        return -1;
    }
    if (!parse_video_backend_mode(init_config->scaler_backend, m_usb_impl->scaler_mode)) {
        RDX_LOG_ERROR(this, __func__, "UsbCameraVideoReader: invalid scaler_backend '{}'",
                      init_config->scaler_backend);
        return -1;
    }
    if (m_usb_impl->decoder_mode == VideoBackendMode::CPU &&
        m_usb_impl->requested_fourcc == V4L2_PIX_FMT_MJPEG) {
        if (const char *error = cpu_decoder_options_error(VideoCodecId::MJPEG, init_config->decoder_options)) {
            RDX_LOG_ERROR(this, __func__, "UsbCameraVideoReader: {}", error);
            return -1;
        }
    }

    return m_usb_impl->open_v4l2_and_pipeline(this, *init_config, *runtime_config, true);
}

int UsbCameraVideoReader::_start()
{
    if (!m_usb_impl) {
        return -1;
    }
    m_usb_impl->stop_requested.store(false, std::memory_order_release);
    m_usb_impl->ready_frames.clear();
    m_usb_impl->consecutive_decode_errors = 0;

    if (m_usb_impl->start_streaming(this) != 0) {
        return -1;
    }
    return RedoxiVideoReaderBase::_start();
}

void UsbCameraVideoReader::_on_before_stop_step_thread()
{
    if (m_usb_impl) {
        m_usb_impl->stop_requested.store(true, std::memory_order_release);
    }
    RedoxiVideoReaderBase::_on_before_stop_step_thread();
}

int UsbCameraVideoReader::_stop()
{
    if (m_usb_impl) {
        m_usb_impl->stop_requested.store(true, std::memory_order_release);
        m_usb_impl->stop_streaming_only();
        m_usb_impl->ready_frames.clear();
    }
    return RedoxiVideoReaderBase::_stop();
}

int UsbCameraVideoReader::_close()
{
    if (m_usb_impl) {
        m_usb_impl->close_all();
    }
    return RedoxiVideoReaderBase::_close();
}

int UsbCameraVideoReader::_update_runtime_config(std::shared_ptr<RootRuntimeConfig_t> config)
{
    const int ret = RedoxiVideoReaderBase::_update_runtime_config(config);
    if (ret != 0) {
        return ret;
    }
    auto runtime_config = std::dynamic_pointer_cast<RuntimeConfig_t>(m_runtime_config);
    if (m_usb_impl && runtime_config && m_usb_impl->pipeline.is_open()) {
        m_usb_impl->pipeline.set_output_format(runtime_config->output_image_size,
                                               runtime_config->output_image_encoding);
    }
    return 0;
}

UsbCameraVideoReader::ReadFrameResult UsbCameraVideoReader::_read_frame(SourceData_t &source_data,
                                                                        std::atomic<int64_t> &frame_number)
{
    if (!m_usb_impl) {
        return ReadFrameResult::ERROR;
    }

    auto init_config = std::dynamic_pointer_cast<InitConfig_t>(m_init_config);
    auto runtime_config = std::dynamic_pointer_cast<RuntimeConfig_t>(m_runtime_config);
    if (!init_config || !runtime_config) {
        return ReadFrameResult::ERROR;
    }

    auto emit_ready_frame = [&](VideoIngestOutputFrame &&out) -> ReadFrameResult {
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
    };

    if (!m_usb_impl->ready_frames.empty()) {
        VideoIngestOutputFrame out = std::move(m_usb_impl->ready_frames.front());
        m_usb_impl->ready_frames.pop_front();
        return emit_ready_frame(std::move(out));
    }

    if (m_usb_impl->stop_requested.load(std::memory_order_acquire)) {
        return ReadFrameResult::NO_FRAME_DATA;
    }

    // Handle USB disconnect recovery without blocking _stop().
    if (m_usb_impl->disconnected) {
        if (!init_config->reconnect_enabled) {
            return ReadFrameResult::END_OF_VIDEO;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now < m_usb_impl->next_reconnect_time) {
            return ReadFrameResult::NO_FRAME_DATA;
        }
        if (m_usb_impl->open_v4l2_and_pipeline(this, *init_config, *runtime_config, false) == 0 &&
            m_usb_impl->start_streaming(this) == 0) {
            m_usb_impl->disconnected = false;
            RDX_INFO_PRODUCTION(this, __func__, "UsbCameraVideoReader: reconnected to '{}'",
                                init_config->device_path);
        } else {
            m_usb_impl->close_v4l2_only();
            m_usb_impl->next_reconnect_time =
                std::chrono::steady_clock::now() + std::chrono::milliseconds(init_config->reconnect_delay_ms);
            return ReadFrameResult::NO_FRAME_DATA;
        }
    }

    if (m_usb_impl->fd < 0 || !m_usb_impl->is_streaming) {
        return ReadFrameResult::ERROR;
    }

    auto handle_disconnect = [&](const char *reason) -> ReadFrameResult {
        RDX_WARN_PRODUCTION(this, __func__,
                            "UsbCameraVideoReader: device '{}' disconnected ({})",
                            init_config->device_path, reason);
        m_usb_impl->close_v4l2_only();
        m_usb_impl->pipeline.close();
        m_usb_impl->ready_frames.clear();
        m_usb_impl->disconnected = true;
        m_usb_impl->next_reconnect_time =
            std::chrono::steady_clock::now() + std::chrono::milliseconds(init_config->reconnect_delay_ms);
        return init_config->reconnect_enabled ? ReadFrameResult::NO_FRAME_DATA : ReadFrameResult::END_OF_VIDEO;
    };

    // Poll in short slices (<= 50 ms) so _stop() wakes promptly even with a large read_timeout_ms.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(init_config->read_timeout_ms);
    bool readable = false;
    while (!m_usb_impl->stop_requested.load(std::memory_order_acquire)) {
        const auto remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                      deadline - std::chrono::steady_clock::now())
                                      .count();
        if (remaining_ms <= 0) {
            break;
        }
        const int slice_ms = static_cast<int>(std::min<int64_t>(remaining_ms, 50));
        pollfd pfd{};
        pfd.fd = m_usb_impl->fd;
        pfd.events = POLLIN | POLLERR | POLLHUP;
        const int poll_ret = ::poll(&pfd, 1, slice_ms);
        if (poll_ret < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (is_disconnect_errno(errno)) {
                return handle_disconnect(std::strerror(errno));
            }
            RDX_WARN_PRODUCTION(this, __func__, "UsbCameraVideoReader: poll error: {}", std::strerror(errno));
            return ReadFrameResult::NO_FRAME_DATA;
        }
        if (poll_ret == 0) {
            continue;
        }
        if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
            return handle_disconnect("poll error/hangup");
        }
        if ((pfd.revents & POLLIN) != 0) {
            readable = true;
            break;
        }
    }

    if (!readable || m_usb_impl->stop_requested.load(std::memory_order_acquire)) {
        return ReadFrameResult::NO_FRAME_DATA;
    }

    v4l2_buffer buf{};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    {
        RDX_PERF_SCOPE("video_v4l2_capture");
        if (xioctl(m_usb_impl->fd, VIDIOC_DQBUF, &buf) != 0) {
            if (errno == EAGAIN) {
                return ReadFrameResult::NO_FRAME_DATA;
            }
            if (is_disconnect_errno(errno)) {
                return handle_disconnect(std::strerror(errno));
            }
            RDX_WARN_PRODUCTION(this, __func__, "UsbCameraVideoReader: VIDIOC_DQBUF failed: {}",
                                std::strerror(errno));
            return ReadFrameResult::NO_FRAME_DATA;
        }
    }

    // RAII guard ensures the dequeued V4L2 MMAP buffer is always re-queued before returning.
    bool requeue_disconnect = false;
    struct QbufGuard {
        int fd{-1};
        v4l2_buffer *buf{nullptr};
        bool *disconnect_flag{nullptr};
        ~QbufGuard() noexcept
        {
            if (fd >= 0 && buf != nullptr) {
                if (xioctl(fd, VIDIOC_QBUF, buf) != 0 && is_disconnect_errno(errno)) {
                    if (disconnect_flag != nullptr) {
                        *disconnect_flag = true;
                    }
                }
            }
        }
    };

    const uint32_t buf_idx = buf.index;
    const uint32_t bytes_used = buf.bytesused;
    const uint32_t buf_flags = buf.flags;
    const int64_t pts_us = static_cast<int64_t>(buf.timestamp.tv_sec) * 1000000LL +
                           static_cast<int64_t>(buf.timestamp.tv_usec);

    ReadFrameResult result = ReadFrameResult::NO_FRAME_DATA;
    {
        QbufGuard qbuf_guard{m_usb_impl->fd, &buf, &requeue_disconnect};

        if (buf_idx >= m_usb_impl->mmap_buffers.size() ||
            (buf_flags & V4L2_BUF_FLAG_ERROR) != 0 ||
            bytes_used == 0) {
            RDX_WARN_DEV(this, __func__,
                         "UsbCameraVideoReader: skipping empty/errored V4L2 buffer (idx={}, bytes={}, flags={:#x})",
                         buf_idx, bytes_used, buf_flags);
            result = ReadFrameResult::NO_FRAME_DATA;
        } else {
            const auto *data_ptr = static_cast<const uint8_t *>(m_usb_impl->mmap_buffers[buf_idx].data);
            const int64_t cap_idx = m_usb_impl->capture_counter++;
            std::string pipe_err;

            if (m_usb_impl->negotiated_fourcc == V4L2_PIX_FMT_MJPEG ||
                m_usb_impl->negotiated_fourcc == V4L2_PIX_FMT_H264) {
                EncodedPacket ep;
                ep.data = data_ptr;
                ep.size = bytes_used;
                ep.pts_us = pts_us;
                ep.dts_us = pts_us;
                ep.source_frame_index = cap_idx;
                ep.is_keyframe = (m_usb_impl->negotiated_fourcc == V4L2_PIX_FMT_MJPEG);

                std::vector<VideoIngestOutputFrame> produced;
                if (m_usb_impl->pipeline.process_encoded_packet(ep, produced, &pipe_err) != 0) {
                    ++m_usb_impl->consecutive_decode_errors;
                    RDX_WARN_PRODUCTION(this, __func__,
                                        "UsbCameraVideoReader: skipping frame that failed decode ({}): {}",
                                        m_usb_impl->consecutive_decode_errors, pipe_err);
                    result = (m_usb_impl->consecutive_decode_errors >= 16)
                                 ? ReadFrameResult::ERROR
                                 : ReadFrameResult::NO_FRAME_DATA;
                } else {
                    m_usb_impl->consecutive_decode_errors = 0;
                    for (auto &f : produced) {
                        m_usb_impl->ready_frames.push_back(std::move(f));
                    }
                    if (!m_usb_impl->ready_frames.empty()) {
                        VideoIngestOutputFrame out = std::move(m_usb_impl->ready_frames.front());
                        m_usb_impl->ready_frames.pop_front();
                        result = emit_ready_frame(std::move(out));
                    }
                }
            } else if (m_usb_impl->negotiated_fourcc == V4L2_PIX_FMT_YUYV) {
                const std::size_t required_bytes =
                    static_cast<std::size_t>(m_usb_impl->negotiated_bytesperline) *
                    static_cast<std::size_t>(m_usb_impl->negotiated_height);
                if (bytes_used < required_bytes) {
                    RDX_WARN_DEV(this, __func__,
                                 "UsbCameraVideoReader: truncated YUYV frame ({} < {} bytes)",
                                 bytes_used, required_bytes);
                    result = ReadFrameResult::NO_FRAME_DATA;
                } else {
                    VideoIngestOutputFrame out;
                    if (m_usb_impl->pipeline.process_yuyv_frame(data_ptr,
                                                                m_usb_impl->negotiated_bytesperline,
                                                                m_usb_impl->negotiated_width,
                                                                m_usb_impl->negotiated_height,
                                                                pts_us,
                                                                cap_idx,
                                                                out,
                                                                &pipe_err) != 0) {
                        RDX_LOG_ERROR(this, __func__, "UsbCameraVideoReader: YUYV processing failed: {}", pipe_err);
                        result = ReadFrameResult::ERROR;
                    } else {
                        result = emit_ready_frame(std::move(out));
                    }
                }
            } else if (m_usb_impl->negotiated_fourcc == V4L2_PIX_FMT_NV12) {
                const std::size_t y_bytes =
                    static_cast<std::size_t>(m_usb_impl->negotiated_bytesperline) *
                    static_cast<std::size_t>(m_usb_impl->negotiated_height);
                const std::size_t uv_bytes =
                    static_cast<std::size_t>(m_usb_impl->negotiated_bytesperline) *
                    static_cast<std::size_t>((m_usb_impl->negotiated_height + 1) / 2);
                if (bytes_used < y_bytes + uv_bytes) {
                    RDX_WARN_DEV(this, __func__,
                                 "UsbCameraVideoReader: truncated NV12 frame ({} < {} bytes)",
                                 bytes_used, y_bytes + uv_bytes);
                    result = ReadFrameResult::NO_FRAME_DATA;
                } else {
                    Nv12FrameHandle nv12;
                    nv12.width = m_usb_impl->negotiated_width;
                    nv12.height = m_usb_impl->negotiated_height;
                    nv12.y_plane = data_ptr;
                    nv12.uv_plane = data_ptr + y_bytes;
                    nv12.y_stride = m_usb_impl->negotiated_bytesperline;
                    nv12.uv_stride = m_usb_impl->negotiated_bytesperline;
                    nv12.pts_us = pts_us;
                    nv12.source_frame_index = cap_idx;
                    nv12.native_kind = Nv12NativeBufferKind::NONE;
                    nv12.is_hardware_backed = false;

                    VideoIngestOutputFrame out;
                    if (m_usb_impl->pipeline.process_nv12_frame(nv12, out, &pipe_err) != 0) {
                        RDX_LOG_ERROR(this, __func__, "UsbCameraVideoReader: NV12 processing failed: {}", pipe_err);
                        result = ReadFrameResult::ERROR;
                    } else {
                        result = emit_ready_frame(std::move(out));
                    }
                }
            }
        }
    }

    if (requeue_disconnect) {
        return handle_disconnect("VIDIOC_QBUF ENODEV");
    }
    return result;
}

} // namespace redoxi_works::video_readers
