#include <redoxi_video_reader_rdk/HbMemModuleGuard.hpp>

#include <hb_mem_mgr.h>

#include <mutex>
#include <string>

namespace redoxi_works::video_readers::rdk
{

namespace
{

struct HbMemGlobalState {
    std::mutex mutex;
    std::size_t ref_count{0};
    bool opened{false};
};

HbMemGlobalState &global_state() noexcept
{
    static HbMemGlobalState state;
    return state;
}

} // namespace

HbMemModuleGuard::~HbMemModuleGuard() noexcept
{
    release();
}

HbMemModuleGuard::HbMemModuleGuard(const HbMemModuleGuard &other) noexcept
{
    auto &state = global_state();
    std::lock_guard<std::mutex> lock(state.mutex);
    if (other.m_acquired && state.opened) {
        ++state.ref_count;
        m_acquired = true;
    }
}

HbMemModuleGuard &HbMemModuleGuard::operator=(const HbMemModuleGuard &other) noexcept
{
    if (this == &other) {
        return *this;
    }
    release();
    auto &state = global_state();
    std::lock_guard<std::mutex> lock(state.mutex);
    if (other.m_acquired && state.opened) {
        ++state.ref_count;
        m_acquired = true;
    }
    return *this;
}

HbMemModuleGuard::HbMemModuleGuard(HbMemModuleGuard &&other) noexcept
    : m_acquired(other.m_acquired)
{
    other.m_acquired = false;
}

HbMemModuleGuard &HbMemModuleGuard::operator=(HbMemModuleGuard &&other) noexcept
{
    if (this == &other) {
        return *this;
    }
    release();
    m_acquired = other.m_acquired;
    other.m_acquired = false;
    return *this;
}

int HbMemModuleGuard::acquire(HbMemModuleGuard &guard, std::string *error_out) noexcept
{
    if (guard.m_acquired) {
        return 0;
    }

    auto &state = global_state();
    std::lock_guard<std::mutex> lock(state.mutex);
    if (!state.opened) {
        const int32_t ret = hb_mem_module_open();
        if (ret < 0) {
            if (error_out != nullptr) {
                *error_out = "hb_mem_module_open() failed with error code " + std::to_string(ret);
            }
            return static_cast<int>(ret);
        }
        state.opened = true;
    }
    ++state.ref_count;
    guard.m_acquired = true;
    return 0;
}

void HbMemModuleGuard::release() noexcept
{
    if (!m_acquired) {
        return;
    }

    auto &state = global_state();
    std::lock_guard<std::mutex> lock(state.mutex);
    m_acquired = false;
    if (state.ref_count > 0) {
        --state.ref_count;
    }
    if (state.ref_count == 0 && state.opened) {
        (void)hb_mem_module_close();
        state.opened = false;
    }
}

std::size_t HbMemModuleGuard::active_ref_count() noexcept
{
    auto &state = global_state();
    std::lock_guard<std::mutex> lock(state.mutex);
    return state.ref_count;
}

} // namespace redoxi_works::video_readers::rdk
