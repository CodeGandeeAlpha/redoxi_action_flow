#pragma once

/**
 * @file PosixShmLeaseScope.hpp
 * @brief Thread-local RAII lease collector for POSIX shared-memory action goal construction.
 */

#include <utility>
#include <vector>
#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#include <redoxi_common_cpp/visibility_control.h>
#include <redoxi_shared_memory/PosixShmManager.hpp>

namespace redoxi_works::posix_shm
{

#if RDX_ENABLE_INTER_PROCESS

/**
 * @brief Alias for the shared RAII POSIX shared-memory frame lease handle.
 */
using PosixShmFrameLease = shared_memory::PosixShmFrameLease;

/**
 * @brief Thread-local RAII lease collector activated while building inter-process POSIX SHM goals.
 * @details Supports arbitrarily nested scopes safely. All thread-local pointer accesses are
 *          implemented out-of-line in libredoxi_common_cpp.so so callers across distinct dlopen'd
 *          ROS 2 component plugin shared libraries observe the exact same active scope stack.
 */
class REDOXI_COMMON_CPP_PUBLIC PosixShmLeaseScope
{
  public:
    /**
     * @brief Push this scope onto the current thread's active POSIX SHM lease scope stack.
     * @param fail_on_slab_full When true, FrameMediator::to_frame_msg() returns RDX_SHM_ERR_SLAB_FULL
     *        on transient slab saturation instead of immediately falling back to inline RosSerialized,
     *        allowing AsyncActionOutputPort to backpressure cleanly until a downstream lease releases.
     *        Defaults to false so direct callers automatically fall back without corrupting metadata.
     */
    explicit PosixShmLeaseScope(bool fail_on_slab_full = false) noexcept;

    /**
     * @brief Pop this scope from the current thread's active POSIX SHM lease scope stack.
     */
    ~PosixShmLeaseScope() noexcept;

    PosixShmLeaseScope(const PosixShmLeaseScope &) = delete;
    PosixShmLeaseScope &operator=(const PosixShmLeaseScope &) = delete;
    PosixShmLeaseScope(PosixShmLeaseScope &&) = delete;
    PosixShmLeaseScope &operator=(PosixShmLeaseScope &&) = delete;

    /**
     * @brief Check whether a PosixShmLeaseScope is currently active on the calling thread.
     * @return True if active, false otherwise.
     */
    static bool is_active() noexcept;

    /**
     * @brief Check whether the active PosixShmLeaseScope requests failing on RDX_SHM_ERR_SLAB_FULL.
     * @return True if an active scope enabled caller-managed slab-full backpressure, false otherwise.
     */
    static bool should_fail_on_slab_full() noexcept;

    /**
     * @brief Mark the active PosixShmLeaseScope as having fallen back to inline RosSerialized storage.
     */
    static void mark_fallback_to_inline() noexcept;

    /**
     * @brief Query whether any conversion within this scope fell back from POSIX SHM to inline storage.
     * @return True if mark_fallback_to_inline() was recorded on this scope, false otherwise.
     */
    bool did_fallback_to_inline() const noexcept
    {
        return m_fell_back_to_inline;
    }

    /**
     * @brief Record a lease into the currently active thread-local PosixShmLeaseScope, if any.
     * @param lease Lease to retain in the active scope (ignored if null or no scope is active).
     */
    static void record(PosixShmFrameLease lease);

    /**
     * @brief Inspect the deduplicated leases collected by this scope.
     * @return Const reference to the collected lease vector.
     */
    const std::vector<PosixShmFrameLease> &leases() const noexcept
    {
        return m_leases;
    }

    /**
     * @brief Move out the deduplicated leases collected by this scope.
     * @return Vector of collected PosixShmFrameLease handles.
     */
    std::vector<PosixShmFrameLease> take_leases() noexcept
    {
        return std::move(m_leases);
    }

    /**
     * @brief Add a lease directly to this scope, deduplicating by (region_key, object_id).
     * @param lease Lease to add (ignored if null or already present).
     */
    void add_lease(PosixShmFrameLease lease);

    /**
     * @brief Release all leases currently held by this scope.
     */
    void clear() noexcept
    {
        m_leases.clear();
    }

  private:
    PosixShmLeaseScope *m_previous{nullptr};
    bool m_fail_on_slab_full{false};
    bool m_fell_back_to_inline{false};
    std::vector<PosixShmFrameLease> m_leases;
};

#endif // RDX_ENABLE_INTER_PROCESS

} // namespace redoxi_works::posix_shm
