#pragma once

#include <string>

#include <redoxi_video_reader/backends/VideoCodecTypes.hpp>
#include <redoxi_video_reader/visibility_control.h>

namespace redoxi_works::video_readers
{

/**
 * @brief Abstract pluginlib interface for NV12-to-NV12 frame scalers.
 *
 * Registered under package `"redoxi_video_reader"` with base class name
 * `"redoxi_works::video_readers::IFrameScaler"`. Concrete implementations include
 * the built-in portable CPU fallback (`CpuFrameScaler`) and hardware plugins such as
 * S100P `RdkPymFrameScaler` (`HB_PYM` zero-copy ION feedback downscaling).
 */
class REDOXI_VIDEO_READER_PUBLIC IFrameScaler
{
  public:
    /** @brief Default constructor required for pluginlib instantiation. */
    IFrameScaler() = default;

    /** @brief Virtual destructor. */
    virtual ~IFrameScaler() noexcept = default;

    /**
     * @brief Return a human-readable backend identifier (e.g., "rdk_pym", "cpu_libyuv", "cpu_opencv").
     * @return Backend name string.
     */
    virtual std::string backend_name() const = 0;

    /**
     * @brief Indicate whether this scaler executes on dedicated hardware accelerators.
     * @return True for hardware backends (e.g., HB_PYM), false for CPU software scalers.
     */
    virtual bool is_hardware() const noexcept = 0;

    /**
     * @brief Check whether this backend's runtime environment and hardware devices are accessible.
     * @param reason_out Optional diagnostic reason populated when returning false.
     * @return True if the backend is usable in the current process/host environment.
     */
    virtual bool is_available(std::string *reason_out = nullptr) const noexcept
    {
        (void)reason_out;
        return true;
    }

    /**
     * @brief Query whether this scaler supports the requested input-to-output NV12 resize.
     *
     * Hardware scalers with geometric constraints (such as HB_PYM requiring downscale-only,
     * even dimensions >= 32x32, and ratios in (1/64, 1.0]) return false here so callers can
     * fall back cleanly to software NV12 scaling without treating the geometry as a fatal error.
     *
     * @param in_width Input NV12 frame width in pixels.
     * @param in_height Input NV12 frame height in pixels.
     * @param out_width Target NV12 frame width in pixels.
     * @param out_height Target NV12 frame height in pixels.
     * @param reason_out Optional explanation populated when returning false.
     * @return True if this scaler can perform the requested resize.
     */
    virtual bool can_scale(int in_width, int in_height,
                           int out_width, int out_height,
                           std::string *reason_out = nullptr) const noexcept = 0;

    /**
     * @brief Open and configure the scaler for the specified input and output dimensions.
     * @param config Input/output dimensions and buffer options.
     * @param error_out Optional diagnostic error description populated on failure.
     * @return 0 on success, negative error code on failure.
     */
    virtual int open(const ScalerOpenConfig &config, std::string *error_out = nullptr) = 0;

    /**
     * @brief Query whether the scaler is currently open.
     * @return True if open and ready to scale frames.
     */
    virtual bool is_open() const noexcept = 0;

    /** @brief Inspect the settings consumed by the active scaler. */
    virtual EffectiveScalerConfig effective_config() const
    {
        EffectiveScalerConfig config;
        if (is_open()) {
            config.backend = backend_name();
        }
        return config;
    }

    /**
     * @brief Scale one NV12 frame to the configured output dimensions.
     *
     * Implementations preserve @c pts_us and @c source_frame_index from @p input on @p output.
     * Hardware scalers may consume @p input.native_buffer zero-copy when @p input.native_kind
     * matches their native ION buffer format, or upload host planes when CPU-backed.
     *
     * @param input Valid input NV12 frame handle.
     * @param output Destination NV12 frame handle populated on success.
     * @param error_out Optional diagnostic error description populated on failure.
     * @return 0 on success, negative error code on failure.
     */
    virtual int scale(const Nv12FrameHandle &input,
                      Nv12FrameHandle &output,
                      std::string *error_out = nullptr) = 0;

    /**
     * @brief Close the scaler and release hardware/software buffer resources.
     *
     * Any previously returned Nv12FrameHandle instances must remain safely destructible
     * after close() has been called.
     */
    virtual void close() noexcept = 0;
};

} // namespace redoxi_works::video_readers
