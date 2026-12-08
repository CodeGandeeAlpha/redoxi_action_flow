#include <redoxi_common_nodes/_pch.hpp>
#include <redoxi_common_nodes/async_action_port/InProcActionRegistry.hpp>

#include <redoxi_basic_cpp/logging/ros_logging.hpp>

namespace redoxi_works::inproc
{

REDOXI_COMMON_NODES_PUBLIC std::string resolve_action_name(
    const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr &base_interface,
    const std::string &action_name)
{
    if (!base_interface || action_name.empty()) {
        return action_name;
    }
    return base_interface->resolve_topic_or_service_name(action_name, false);
}

#if RDX_ENABLE_INTRA_PROCESS

InProcActionRegistry &InProcActionRegistry::instance()
{
    static InProcActionRegistry s_instance;
    return s_instance;
}

void InProcActionRegistry::register_endpoint(
    const std::string &resolved_action_name,
    std::shared_ptr<InProcActionEndpointBase> endpoint)
{
    if (resolved_action_name.empty() || !endpoint) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_endpoints[resolved_action_name] = std::move(endpoint);
        m_epoch.fetch_add(1, std::memory_order_acq_rel);
    }
    m_cv.notify_all();
}

void InProcActionRegistry::unregister_endpoint(
    const std::string &resolved_action_name,
    const std::shared_ptr<InProcActionEndpointBase> &endpoint)
{
    if (resolved_action_name.empty()) {
        return;
    }
    std::lock_guard<std::mutex> lock(m_mutex);
    auto it = m_endpoints.find(resolved_action_name);
    if (it == m_endpoints.end()) {
        return;
    }
    auto current = it->second.lock();
    if (!current || current == endpoint) {
        m_endpoints.erase(it);
        m_epoch.fetch_add(1, std::memory_order_acq_rel);
    }
}

std::shared_ptr<InProcActionEndpointBase> InProcActionRegistry::lookup_raw(
    const std::string &resolved_action_name,
    uint64_t *out_epoch) const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    if (out_epoch != nullptr) {
        *out_epoch = m_epoch.load(std::memory_order_acquire);
    }
    auto it = m_endpoints.find(resolved_action_name);
    if (it == m_endpoints.end()) {
        return nullptr;
    }
    auto ep = it->second.lock();
    if (!ep || !ep->is_alive()) {
        return nullptr;
    }
    return ep;
}

std::shared_ptr<InProcActionEndpointBase> InProcActionRegistry::lookup_checked(
    const std::string &resolved_action_name,
    const std::string &expected_goal_type,
    uint64_t *out_epoch) const
{
    std::string mismatched_type;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (out_epoch != nullptr) {
            *out_epoch = m_epoch.load(std::memory_order_acquire);
        }
        auto it = m_endpoints.find(resolved_action_name);
        if (it == m_endpoints.end()) {
            return nullptr;
        }
        auto ep = it->second.lock();
        if (!ep || !ep->is_alive()) {
            return nullptr;
        }
        if (ep->action_goal_type() == expected_goal_type) {
            return ep;
        }
        mismatched_type = ep->action_goal_type();
    }

    RDX_LOG_WARN(nullptr, __func__, false,
                 "InProcActionRegistry type mismatch for action '{}': registered goal type '{}' != requested goal type '{}'",
                 resolved_action_name, mismatched_type, expected_goal_type);
    return nullptr;
}

bool InProcActionRegistry::wait_for_endpoint(
    const std::string &resolved_action_name,
    const std::string &expected_goal_type,
    std::chrono::milliseconds timeout,
    const std::function<bool()> &should_abort) const
{
    std::unique_lock<std::mutex> lock(m_mutex);
    auto is_ready_locked = [&]() -> bool {
        auto it = m_endpoints.find(resolved_action_name);
        if (it == m_endpoints.end()) {
            return false;
        }
        auto ep = it->second.lock();
        if (!ep || !ep->is_alive()) {
            return false;
        }
        return expected_goal_type.empty() || ep->action_goal_type() == expected_goal_type;
    };

    if (is_ready_locked()) {
        return true;
    }
    if ((should_abort && should_abort()) || timeout <= std::chrono::milliseconds::zero()) {
        return false;
    }

    m_cv.wait_for(lock, timeout, [&]() {
        return is_ready_locked() || (should_abort && should_abort());
    });
    return is_ready_locked();
}

bool InProcActionRegistry::has_endpoint(
    const std::string &resolved_action_name) const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    auto it = m_endpoints.find(resolved_action_name);
    if (it == m_endpoints.end()) {
        return false;
    }
    auto ep = it->second.lock();
    return ep && ep->is_alive();
}

std::size_t InProcActionRegistry::size() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    std::size_t count = 0;
    for (const auto &kv : m_endpoints) {
        auto ep = kv.second.lock();
        if (ep && ep->is_alive()) {
            ++count;
        }
    }
    return count;
}

void InProcActionRegistry::clear()
{
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_endpoints.clear();
        m_epoch.fetch_add(1, std::memory_order_acq_rel);
    }
    m_cv.notify_all();
}

#endif // RDX_ENABLE_INTRA_PROCESS

} // namespace redoxi_works::inproc
