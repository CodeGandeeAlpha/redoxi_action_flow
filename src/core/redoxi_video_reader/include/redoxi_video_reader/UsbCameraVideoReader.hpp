#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

#include <opencv2/core.hpp>

#include <redoxi_video_reader/backends/VideoCodecTypes.hpp>
#include <redoxi_video_reader/base/VideoReaderBackendOptions.hpp>
#include <redoxi_video_reader/base/VideoReaderBase.hpp>
#include <redoxi_video_reader/visibility_control.h>

namespace redoxi_works::video_readers
{

namespace usb_camera_video_reader_types
{

/**
 * @brief Initialization configuration for UsbCameraVideoReader.
 */
struct InitConfig : public RedoxiVideoReaderBase::InitConfig_t {
    //! Linux V4L2 device path (e.g., "/dev/video0" or "/dev/v4l/by-id/...").
    std::string device_path = "/dev/video0";

    //! Requested V4L2 capture width in pixels.
    int capture_width = 1280;

    //! Requested V4L2 capture height in pixels.
    int capture_height = 720;

    //! Requested V4L2 capture frame rate in frames per second.
    int capture_fps = 30;

    //! Requested V4L2 pixel format ("auto", "mjpg", "h264", "yuyv", or "nv12").
    std::string pixel_format = "auto";

    //! Number of V4L2 MMAP capture ring buffers (>= 2).
    int v4l2_buffer_count = 4;

    //! Frame dequeue poll timeout in milliseconds.
    int read_timeout_ms = 2000;

    //! Enable automatic reconnect retries after USB camera disconnect (`ENODEV`).
    bool reconnect_enabled = true;

    //! Delay between USB reconnect attempts in milliseconds.
    int reconnect_delay_ms = 1000;

    //! Decoder backend selection policy ("auto", "rdk", or "cpu") for MJPG/H264 capture.
    std::string decoder_backend = "auto";

    //! Frame scaler backend selection policy ("auto", "rdk", or "cpu").
    std::string scaler_backend = "auto";

    //! Optional decoder tuning, independent of stream metadata.
    DecoderOptions decoder_options;

    //! Optional scaler tuning, independent of negotiated geometry.
    ScalerOptions scaler_options;

    /** @brief Parse source-specific settings from the node's JSON parameter. */
    static void parse_from_node_parameters(InitConfig *config, const common_nodes::BaseRosNode *node)
    {
        validate_video_reader_node_json(node->get_json_parameters(), VideoReaderSource::Usb);
        RedoxiVideoReaderBase::InitConfig_t::parse_from_node_parameters(config, node);
    }

    JS_OBJECT_WITH_SUPER(
        JS_SUPER(RedoxiVideoReaderBase::InitConfig_t),
        JS_MEMBER(device_path),
        JS_MEMBER(capture_width),
        JS_MEMBER(capture_height),
        JS_MEMBER(capture_fps),
        JS_MEMBER(pixel_format),
        JS_MEMBER(v4l2_buffer_count),
        JS_MEMBER(read_timeout_ms),
        JS_MEMBER(reconnect_enabled),
        JS_MEMBER(reconnect_delay_ms),
        JS_MEMBER(decoder_backend),
        JS_MEMBER(decoder_options),
        JS_MEMBER(scaler_options),
        JS_MEMBER(scaler_backend));
};

/** @brief Runtime configuration alias for UsbCameraVideoReader. */
using RuntimeConfig = RedoxiVideoReaderBase::RuntimeConfig_t;

} // namespace usb_camera_video_reader_types

/**
 * @brief Composable Layer 1 Linux V4L2/UVC USB camera video reader.
 *
 * Captures frames via Linux V4L2 `MMAP` ring buffers, negotiates resolution/FPS/FourCC
 * (`MJPG`, `H264`, `YUYV`, or `NV12`), routes compressed streams (`MJPG` -> `/dev/jpu`,
 * `H264` -> `/dev/vpu`, or CPU fallback) and raw streams (`YUYV` / `NV12`) through
 * `VideoIngestPipeline`, and cleanly recovers or shuts down on USB unplug (`ENODEV`).
 */
class REDOXI_VIDEO_READER_PUBLIC UsbCameraVideoReader : public RedoxiVideoReaderBase
{
  public:
    using InitConfig_t = usb_camera_video_reader_types::InitConfig;
    using RuntimeConfig_t = usb_camera_video_reader_types::RuntimeConfig;

    using RedoxiVideoReaderBase::RedoxiVideoReaderBase;

    /** @brief Destructor ensuring V4L2 mappings and file descriptors are released cleanly. */
    ~UsbCameraVideoReader() noexcept override;

    /** @brief Return the configured V4L2 device path. */
    std::string get_device_path() const;

    /** @brief Return the negotiated V4L2 pixel format string ("mjpg", "h264", "yuyv", "nv12", or empty). */
    std::string get_negotiated_pixel_format() const;

    /** @brief Return the actual negotiated V4L2 capture dimensions. */
    cv::Size get_negotiated_capture_size() const noexcept;

    /** @brief Return the actual negotiated V4L2 capture frame rate (0 if unknown). */
    double get_negotiated_fps() const noexcept;

    /** @brief Return the active decoder backend identifier (empty for raw YUYV/NV12 or closed). */
    std::string get_active_decoder_name() const;

    /** @brief Return the active primary scaler backend identifier (empty if closed). */
    std::string get_active_scaler_name() const;

    /** @brief Inspect the tuning applied by the reader's latest decoder and scaler opens. */
    EffectiveVideoBackendConfig get_effective_backend_config() const;

    /** @brief Return true when the active decoder is hardware-accelerated. */
    bool is_decoder_hardware() const noexcept;

    /** @brief Return true when the active primary scaler is hardware-accelerated. */
    bool is_scaler_hardware() const noexcept;

  protected:
    int _open() override;
    int _start() override;
    int _stop() override;
    int _close() override;
    void _on_before_stop_step_thread() override;
    int _update_runtime_config(std::shared_ptr<RootRuntimeConfig_t> config) override;
    ReadFrameResult _read_frame(SourceData_t &source_data, std::atomic<int64_t> &frame_number) override;

    DEFAULT_CONFIG_LOADER_IMPL(InitConfig_t, RuntimeConfig_t);

  private:
    struct Impl;
    struct REDOXI_VIDEO_READER_PUBLIC ImplDeleter {
        void operator()(Impl *ptr) const noexcept;
    };
    std::unique_ptr<Impl, ImplDeleter> m_usb_impl;
};

} // namespace redoxi_works::video_readers
