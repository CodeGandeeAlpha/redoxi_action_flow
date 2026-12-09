#pragma once

#include <cstddef>
#include <string>

#include <redoxi_video_reader_rdk/visibility_control.h>

namespace redoxi_works::video_readers::rdk
{

/**
 * @brief Process-wide reference-counted RAII guard for Hobot `hb_mem_module_open()` / `hb_mem_module_close()`.
 *
 * Multiple RDK decoders, PYM scalers, and live `Nv12FrameHandle` owners may coexist concurrently
 * across threads and repeated open/close cycles. This guard ensures `hb_mem_module_open()` is
 * invoked on the 0 -> 1 reference transition and `hb_mem_module_close()` is invoked only when the
 * last active guard in the process releases (1 -> 0 transition).
 */
class REDOXI_VIDEO_READER_RDK_PUBLIC HbMemModuleGuard
{
  public:
    /** @brief Construct an empty (unacquired) guard. */
    HbMemModuleGuard() noexcept = default;

    /** @brief Release the held reference, closing the hbmem module if this was the last guard. */
    ~HbMemModuleGuard() noexcept;

    /**
     * @brief Copy-construct a guard, incrementing the process-wide reference count when active.
     * @param other Source guard to share ownership with.
     */
    HbMemModuleGuard(const HbMemModuleGuard &other) noexcept;

    /**
     * @brief Copy-assign a guard, updating process-wide reference counts safely.
     * @param other Source guard.
     * @return Reference to this guard.
     */
    HbMemModuleGuard &operator=(const HbMemModuleGuard &other) noexcept;

    /**
     * @brief Move-construct a guard without modifying the process-wide reference count.
     * @param other Source guard (left unacquired).
     */
    HbMemModuleGuard(HbMemModuleGuard &&other) noexcept;

    /**
     * @brief Move-assign a guard, releasing any currently held reference first.
     * @param other Source guard (left unacquired).
     * @return Reference to this guard.
     */
    HbMemModuleGuard &operator=(HbMemModuleGuard &&other) noexcept;

    /**
     * @brief Acquire a process-wide hbmem module reference into @p guard.
     *
     * If @p guard already holds a reference, this function succeeds immediately without acquiring
     * a duplicate reference.
     *
     * @param guard Target guard populated on success.
     * @param error_out Optional diagnostic error string populated on failure.
     * @return 0 on success, negative error code on failure.
     */
    static int acquire(HbMemModuleGuard &guard, std::string *error_out = nullptr) noexcept;

    /**
     * @brief Release this guard's reference if currently acquired. Safe to call repeatedly.
     */
    void release() noexcept;

    /**
     * @brief Query whether this guard currently holds a live hbmem module reference.
     * @return True if acquired, false otherwise.
     */
    bool is_acquired() const noexcept { return m_acquired; }

    /**
     * @brief Query the current process-wide hbmem guard reference count.
     * @return Number of active acquired HbMemModuleGuard instances.
     */
    static std::size_t active_ref_count() noexcept;

  private:
    bool m_acquired{false};
};

} // namespace redoxi_works::video_readers::rdk
