#include <redoxi_common_cpp/_pch.hpp>

#include <redoxi_common_cpp/posix_shm/PosixShmLeaseScope.hpp>

#include <utility>

namespace redoxi_works::posix_shm
{

#if RDX_ENABLE_INTER_PROCESS

namespace
{
thread_local PosixShmLeaseScope *g_active_posix_shm_lease_scope = nullptr;
} // namespace

PosixShmLeaseScope::PosixShmLeaseScope(bool fail_on_slab_full) noexcept
    : m_previous(g_active_posix_shm_lease_scope),
      m_fail_on_slab_full(fail_on_slab_full)
{
    g_active_posix_shm_lease_scope = this;
}

PosixShmLeaseScope::~PosixShmLeaseScope() noexcept
{
    g_active_posix_shm_lease_scope = m_previous;
}

bool PosixShmLeaseScope::is_active() noexcept
{
    return g_active_posix_shm_lease_scope != nullptr;
}

bool PosixShmLeaseScope::should_fail_on_slab_full() noexcept
{
    return g_active_posix_shm_lease_scope != nullptr &&
           g_active_posix_shm_lease_scope->m_fail_on_slab_full;
}

void PosixShmLeaseScope::mark_fallback_to_inline() noexcept
{
    if (g_active_posix_shm_lease_scope != nullptr) {
        g_active_posix_shm_lease_scope->m_fell_back_to_inline = true;
    }
}

void PosixShmLeaseScope::record(PosixShmFrameLease lease)
{
    if (g_active_posix_shm_lease_scope != nullptr && lease != nullptr) {
        g_active_posix_shm_lease_scope->add_lease(std::move(lease));
    }
}

void PosixShmLeaseScope::add_lease(PosixShmFrameLease lease)
{
    if (!lease) {
        return;
    }
    for (const auto &existing : m_leases) {
        if (existing &&
            existing->object_id() == lease->object_id() &&
            existing->region_key() == lease->region_key()) {
            return;
        }
    }
    m_leases.push_back(std::move(lease));
}

#endif // RDX_ENABLE_INTER_PROCESS

} // namespace redoxi_works::posix_shm
