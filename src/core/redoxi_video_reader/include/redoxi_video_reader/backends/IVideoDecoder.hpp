#pragma once

#include <string>
#include <vector>

#include <redoxi_video_reader/backends/VideoCodecTypes.hpp>
#include <redoxi_video_reader/visibility_control.h>

namespace redoxi_works::video_readers
{

/**
 * @brief Abstract pluginlib interface for NV12-native compressed video decoders.
 *
 * Registered under package `"redoxi_video_reader"` with base class name
 * `"redoxi_works::video_readers::IVideoDecoder"`. Concrete implementations include
 * the built-in portable CPU fallback (`CpuVideoDecoder`) and hardware plugins such as
 * S100P `RdkMediaCodecDecoder` (`/dev/vpu` H.264/H.265 and `/dev/jpu` MJPEG/JPEG).
 */
class REDOXI_VIDEO_READER_PUBLIC IVideoDecoder
{
  public:
    /** @brief Default constructor required for pluginlib instantiation. */
    IVideoDecoder() = default;

    /** @brief Virtual destructor. */
    virtual ~IVideoDecoder() noexcept = default;

    /**
     * @brief Return a human-readable backend identifier (e.g., "rdk_mediacodec", "cpu_libavcodec").
     * @return Backend name string.
     */
    virtual std::string backend_name() const = 0;

    /**
     * @brief Indicate whether this decoder executes on dedicated hardware accelerators.
     * @return True for hardware backends (VPU/JPU), false for CPU software decoders.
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
     * @brief Check whether this decoder supports the specified compressed codec.
     * @param codec Compressed video codec identifier.
     * @return True if supported by this backend, false otherwise.
     */
    virtual bool supports_codec(VideoCodecId codec) const noexcept = 0;

    /**
     * @brief Open and initialize the decoder for the specified stream configuration.
     * @param config Stream codec, dimensions, extradata, and buffer hints.
     * @param error_out Optional diagnostic error description populated on failure.
     * @return 0 on success, negative error code on failure.
     */
    virtual int open(const DecoderOpenConfig &config, std::string *error_out = nullptr) = 0;

    /**
     * @brief Query whether the decoder is currently open.
     * @return True if open and ready to decode packets.
     */
    virtual bool is_open() const noexcept = 0;

    /** @brief Inspect the settings consumed by the active decoder. */
    virtual EffectiveDecoderConfig effective_config() const
    {
        EffectiveDecoderConfig config;
        if (is_open()) {
            config.backend = backend_name();
        }
        return config;
    }

    /**
     * @brief Submit one compressed packet and append decoded NV12 frames to @p out_frames.
     *
     * For reordered bitstreams (e.g., H.264/H.265 with B-frames), submitting a packet may
     * legitimately append 0 frames while filling the decoder picture buffer, or multiple frames
     * once pictures become ready. Callers should consume/release returned handles promptly so
     * hardware output buffer pools can recycle slots.
     *
     * @param packet Non-owning compressed bitstream packet.
     * @param out_frames Destination vector to which decoded NV12 frame handles are appended.
     * @param error_out Optional diagnostic error description populated on fatal error.
     * @return 0 on success, negative error code on fatal decode failure.
     */
    virtual int decode(const EncodedPacket &packet,
                       std::vector<Nv12FrameHandle> &out_frames,
                       std::string *error_out = nullptr) = 0;

    /**
     * @brief Signal end-of-stream and drain all remaining buffered/reordered NV12 frames.
     *
     * Must always terminate within bounded wait timeouts and never hang indefinitely.
     *
     * @param out_frames Destination vector to which drained NV12 frame handles are appended.
     * @param error_out Optional diagnostic error description populated on error.
     * @return 0 on success, negative error code on fatal failure.
     */
    virtual int flush(std::vector<Nv12FrameHandle> &out_frames,
                      std::string *error_out = nullptr) = 0;

    /**
     * @brief Close the decoder and release codec resources. Safe to call multiple times.
     *
     * Any previously returned Nv12FrameHandle instances must remain safely destructible
     * after close() has been called.
     */
    virtual void close() noexcept = 0;
};

} // namespace redoxi_works::video_readers
