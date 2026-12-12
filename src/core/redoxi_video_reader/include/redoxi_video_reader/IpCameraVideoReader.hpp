#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

#include <redoxi_video_reader/backends/VideoCodecTypes.hpp>
#include <redoxi_video_reader/base/VideoReaderBackendOptions.hpp>
#include <redoxi_video_reader/base/VideoReaderBase.hpp>
#include <redoxi_video_reader/visibility_control.h>

namespace redoxi_works::video_readers
{

namespace ip_camera_video_reader_types
{

/**
 * @brief Initialization configuration for IpCameraVideoReader.
 */
struct InitConfig : public RedoxiVideoReaderBase::InitConfig_t {
    //! Network stream URL (e.g., "rtsp://192.168.1.100:554/stream").
    std::string stream_url;

    //! Network streaming protocol ("rtsp").
    std::string protocol = "rtsp";

    //! RTSP RTP transport mode ("tcp" or "udp").
    std::string rtsp_transport = "tcp";

    //! Connection/open timeout in milliseconds.
    int connect_timeout_ms = 5000;

    //! Per-packet read timeout in milliseconds.
    int read_timeout_ms = 5000;

    //! Enable automatic exponential-backoff reconnection on transient stream drops.
    bool reconnect_enabled = true;

    //! Initial reconnect backoff delay in milliseconds.
    int reconnect_initial_delay_ms = 500;

    //! Maximum reconnect backoff delay in milliseconds.
    int reconnect_max_delay_ms = 5000;

    //! Maximum consecutive reconnect attempts (0 = unlimited).
    int max_reconnect_attempts = 0;

    //! Bounded capacity of the live latest-frame handoff queue (>= 1).
    int live_queue_capacity = 2;

    //! When true, drop the oldest queued frame when downstream lags instead of blocking capture.
    bool drop_stale_frames = true;

    //! Decoder backend selection policy ("auto", "rdk", or "cpu").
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
        validate_video_reader_node_json(node->get_json_parameters(), VideoReaderSource::Rtsp);
        RedoxiVideoReaderBase::InitConfig_t::parse_from_node_parameters(config, node);
    }

    JS_OBJECT_WITH_SUPER(
        JS_SUPER(RedoxiVideoReaderBase::InitConfig_t),
        JS_MEMBER(stream_url),
        JS_MEMBER(protocol),
        JS_MEMBER(rtsp_transport),
        JS_MEMBER(connect_timeout_ms),
        JS_MEMBER(read_timeout_ms),
        JS_MEMBER(reconnect_enabled),
        JS_MEMBER(reconnect_initial_delay_ms),
        JS_MEMBER(reconnect_max_delay_ms),
        JS_MEMBER(max_reconnect_attempts),
        JS_MEMBER(live_queue_capacity),
        JS_MEMBER(drop_stale_frames),
        JS_MEMBER(decoder_backend),
        JS_MEMBER(decoder_options),
        JS_MEMBER(scaler_options),
        JS_MEMBER(scaler_backend));
};

/** @brief Runtime configuration alias for IpCameraVideoReader. */
using RuntimeConfig = RedoxiVideoReaderBase::RuntimeConfig_t;

} // namespace ip_camera_video_reader_types

/**
 * @brief Composable Layer 1 IP-camera (RTSP) video reader with bounded low-latency queuing and auto-reconnect.
 *
 * Runs a dedicated capture/demux/decode worker thread with `AVIOInterruptCB` tied to an atomic stop
 * flag and per-operation deadlines so `_stop()` unblocks network waits promptly. Transient stream
 * disconnects trigger bounded exponential-backoff reconnection without emitting spurious pipeline
 * `Flush` or `Terminate` signals.
 */
class REDOXI_VIDEO_READER_PUBLIC IpCameraVideoReader : public RedoxiVideoReaderBase
{
  public:
    using InitConfig_t = ip_camera_video_reader_types::InitConfig;
    using RuntimeConfig_t = ip_camera_video_reader_types::RuntimeConfig;

    using RedoxiVideoReaderBase::RedoxiVideoReaderBase;

    /** @brief Destructor ensuring worker thread and stream resources stop cleanly. */
    ~IpCameraVideoReader() noexcept override;

    /** @brief Return the configured stream URL. */
    std::string get_stream_url() const;

    /** @brief Return the active decoder backend identifier (empty if not connected). */
    std::string get_active_decoder_name() const;

    /** @brief Return the active primary scaler backend identifier (empty if not connected). */
    std::string get_active_scaler_name() const;

    /** @brief Inspect the tuning applied by the reader's latest decoder and scaler opens. */
    EffectiveVideoBackendConfig get_effective_backend_config() const;

    /** @brief Return true when the active decoder is hardware-accelerated. */
    bool is_decoder_hardware() const noexcept;

    /** @brief Return true when the active primary scaler is hardware-accelerated. */
    bool is_scaler_hardware() const noexcept;

    /** @brief Return the number of reconnect attempts initiated after stream drops since `_start()`. */
    uint64_t get_reconnect_attempt_count() const noexcept;

    /** @brief Return the number of successful reconnections after stream drops since `_start()`. */
    uint64_t get_reconnect_success_count() const noexcept;

    /** @brief Return the number of stale frames dropped by the bounded live queue since `_start()`. */
    uint64_t get_dropped_stale_frame_count() const noexcept;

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
    std::unique_ptr<Impl, ImplDeleter> m_ip_impl;
};

} // namespace redoxi_works::video_readers
