#pragma once

#include <memory>
#include <string>
#include <vector>

#include <redoxi_video_reader/backends/IVideoDecoder.hpp>
#include <redoxi_video_reader_rdk/visibility_control.h>

namespace redoxi_works::video_readers::rdk
{

/**
 * @brief S100P RDK hardware video decoder plugin using Hobot `libmultimedia` and `libhbmem`.
 *
 * Accelerates Annex-B H.264 and H.265 streams on `/dev/vpu` and MJPEG/JPEG streams on `/dev/jpu`,
 * outputting ION-backed `NV12` `Nv12FrameHandle` instances with native `hb_mem_graphic_buf_t`
 * descriptors for zero-copy handoff into `RdkPymFrameScaler`.
 *
 * Returned frame handles carry RAII shared session ownership so each decoded buffer is recycled
 * via `hb_mm_mc_queue_output_buffer()` on handle destruction and remains safely readable and
 * destructible even if `close()` is called before the handle drops.
 */
class REDOXI_VIDEO_READER_RDK_PUBLIC RdkMediaCodecDecoder final : public IVideoDecoder
{
  public:
    /** @brief Construct an unopened RDK hardware video decoder. */
    RdkMediaCodecDecoder();

    /** @brief Close the decoder cleanly on destruction. */
    ~RdkMediaCodecDecoder() noexcept override;

    RdkMediaCodecDecoder(const RdkMediaCodecDecoder &) = delete;
    RdkMediaCodecDecoder &operator=(const RdkMediaCodecDecoder &) = delete;

    /** @brief Return `"rdk_mediacodec"`. */
    std::string backend_name() const override;

    /** @brief Return true (uses S100P `/dev/vpu` or `/dev/jpu` hardware). */
    bool is_hardware() const noexcept override { return true; }

    /**
     * @brief Check read/write accessibility of `/dev/ion` and `/dev/vpu` or `/dev/jpu`.
     * @param reason_out Optional diagnostic reason when unavailable.
     * @return True if RDK hardware codec devices are accessible.
     */
    bool is_available(std::string *reason_out = nullptr) const noexcept override;

    /**
     * @brief Check whether S100P VPU/JPU hardware supports @p codec.
     * @param codec Compressed video codec identifier.
     * @return True for `H264`, `H265`, `MJPEG`, and `JPEG`; false otherwise.
     */
    bool supports_codec(VideoCodecId codec) const noexcept override;

    /**
     * @brief Open, configure, and start the S100P MediaCodec hardware decoder.
     * @param config Codec identifier, coded dimensions hint, extradata, and buffer hints.
     * @param error_out Optional diagnostic error string on failure.
     * @return 0 on success, negative error code on failure.
     */
    int open(const DecoderOpenConfig &config, std::string *error_out = nullptr) override;

    /**
     * @brief Query whether a hardware decoder session is currently open.
     * @return True if open and ready to decode packets.
     */
    bool is_open() const noexcept override;
    /** @brief Inspect tuning consumed by the active decoder. */
    EffectiveDecoderConfig effective_config() const override;

    /**
     * @brief Submit one compressed bitstream packet and append decoded ION NV12 frames.
     * @param packet Non-owning compressed bitstream packet (Annex-B for H.264/H.265).
     * @param out_frames Destination vector to which decoded NV12 frame handles are appended.
     * @param error_out Optional diagnostic error string on fatal failure.
     * @return 0 on success, negative error code on fatal decode failure.
     */
    int decode(const EncodedPacket &packet,
               std::vector<Nv12FrameHandle> &out_frames,
               std::string *error_out = nullptr) override;

    /**
     * @brief Send an explicit `stream_end` EOS marker and drain all remaining reorder frames.
     *
     * Uses bounded wait timeouts and status checks so flushing never hangs indefinitely.
     *
     * @param out_frames Destination vector to which drained NV12 frame handles are appended.
     * @param error_out Optional diagnostic error string on fatal error.
     * @return 0 on success, negative error code on fatal error.
     */
    int flush(std::vector<Nv12FrameHandle> &out_frames,
              std::string *error_out = nullptr) override;

    /**
     * @brief Close the active decoder session. Safe to call repeatedly.
     *
     * Previously returned `Nv12FrameHandle` instances keep the underlying session alive until
     * released, ensuring zero use-after-free while releasing hardware immediately when no output
     * handles remain outstanding.
     */
    void close() noexcept override;

  private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace redoxi_works::video_readers::rdk
