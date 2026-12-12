#pragma once

#include <memory>
#include <string>

#include <redoxi_video_reader/backends/IFrameScaler.hpp>
#include <redoxi_video_reader_rdk/visibility_control.h>

namespace redoxi_works::video_readers::rdk
{

/**
 * @brief S100P RDK hardware NV12 frame downscaler plugin using Hobot `libvpf` `HB_PYM` feedback mode.
 *
 * Supports arbitrary hardware downscaling in `(1/64, 1.0]` by selecting an appropriate pyramid
 * octave (`SRC` or `BL0..BL4`, downscale factors `1, 2, 4, 8, 16, 32`) combined with a `DS` ROI
 * ratio strictly within `(0.5, 1.0]`, subject to even dimensions in `[32, 4096]` and 16-byte
 * stride alignment.
 *
 * When given an ION-backed `Nv12FrameHandle` (`Nv12NativeBufferKind::RDK_HBMEM_GRAPHIC_BUF`) with
 * compatible 16-byte-aligned strides, submits the input zero-copy to `hbn_vnode_sendframe()`.
 * For CPU-backed or unaligned inputs, uploads planes into a reusable feedback ION buffer and
 * flushes CPU caches via `hb_mem_flush_buf_with_vaddr()` prior to hardware submission. Cached
 * output ION buffers are invalidated via `hb_mem_invalidate_buf_with_vaddr()` before returning
 * so CPU `libyuv` conversion runs at full cached speed.
 */
class REDOXI_VIDEO_READER_RDK_PUBLIC RdkPymFrameScaler final : public IFrameScaler
{
  public:
    /** @brief Construct an unopened RDK PYM hardware scaler. */
    RdkPymFrameScaler();

    /** @brief Close the PYM scaler and release hardware resources on destruction. */
    ~RdkPymFrameScaler() noexcept override;

    RdkPymFrameScaler(const RdkPymFrameScaler &) = delete;
    RdkPymFrameScaler &operator=(const RdkPymFrameScaler &) = delete;

    /** @brief Return `"rdk_pym"`. */
    std::string backend_name() const override;

    /** @brief Return true (uses S100P `HB_PYM` hardware). */
    bool is_hardware() const noexcept override { return true; }

    /**
     * @brief Check read/write accessibility of `/dev/ion`, `/dev/pym0_src`, and `/dev/pym0_cap`.
     * @param reason_out Optional diagnostic reason when unavailable.
     * @return True if S100P PYM hardware devices are accessible.
     */
    bool is_available(std::string *reason_out = nullptr) const noexcept override;

    /**
     * @brief Validate whether `HB_PYM` can perform the requested NV12 resize.
     *
     * Returns false cleanly for upscaling (`out > in`), odd dimensions, sizes outside
     * `[32, 4096]`, or aspect-ratio combinations that cannot be mapped onto one `SRC`/`BL0..BL4`
     * octave with DS ROI ratio in `(0.5, 1.0]`, enabling automatic software fallback.
     *
     * @param in_width Input NV12 width in pixels.
     * @param in_height Input NV12 height in pixels.
     * @param out_width Target NV12 width in pixels.
     * @param out_height Target NV12 height in pixels.
     * @param reason_out Optional explanation populated when returning false.
     * @return True if `HB_PYM` can execute this resize, false otherwise.
     */
    bool can_scale(int in_width, int in_height,
                   int out_width, int out_height,
                   std::string *reason_out = nullptr) const noexcept override;

    /**
     * @brief Open, configure, and start an `HB_PYM` offline feedback (`PYM_M2M_MODE`) vnode.
     * @param config Input/output dimensions, output buffer count, timeout, and cache policy.
     * @param error_out Optional diagnostic error string populated on failure.
     * @return 0 on success, negative error code on failure.
     */
    int open(const ScalerOpenConfig &config, std::string *error_out = nullptr) override;

    /**
     * @brief Query whether the PYM scaler vnode is currently open and started.
     * @return True if open and ready to scale frames.
     */
    bool is_open() const noexcept override;
    /** @brief Inspect tuning consumed by the active scaler. */
    EffectiveScalerConfig effective_config() const override;

    /**
     * @brief Scale one NV12 frame via `HB_PYM` hardware feedback mode.
     *
     * Preserves `pts_us` and `source_frame_index` from @p input on @p output. Returned handles
     * hold RAII shared ownership of the underlying PYM vnode session so `hbn_vnode_releaseframe_group()`
     * executes safely even if `close()` or reconfiguration occurs before @p output drops.
     *
     * @param input Valid input NV12 frame handle (ION-backed or CPU-backed).
     * @param output Destination NV12 frame handle populated on success.
     * @param error_out Optional diagnostic error string populated on failure.
     * @return 0 on success, negative error code on failure.
     */
    int scale(const Nv12FrameHandle &input,
              Nv12FrameHandle &output,
              std::string *error_out = nullptr) override;

    /**
     * @brief Close the active PYM vnode and free any reusable feedback ION buffer.
     *
     * Previously returned `Nv12FrameHandle` instances remain safely destructible until released.
     */
    void close() noexcept override;

  private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace redoxi_works::video_readers::rdk
