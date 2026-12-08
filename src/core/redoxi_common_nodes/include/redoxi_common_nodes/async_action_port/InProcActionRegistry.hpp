#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rclcpp/node_interfaces/node_base_interface.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rosidl_runtime_cpp/traits.hpp>

#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#include <redoxi_common_cpp/inproc/InProcFrameStore.hpp>
#include <redoxi_common_cpp/ros_utils/common.hpp>
#include <redoxi_common_nodes/async_action_port/PortServerGoalHandle.hpp>
#include <redoxi_common_nodes/visibility_control.h>

namespace redoxi_works::inproc
{

/**
 * @brief Resolve a ROS action name against a node's namespace and remapping rules.
 * @details Calls base_interface->resolve_topic_or_service_name(action_name, false) so relative
 *          names (such as "in/action" under namespace "/psg_master_node") normalize to the exact
 *          same canonical key as fully qualified names ("/psg_master_node/in/action").
 * @param base_interface Node base interface from rclcpp::Node or rclcpp_lifecycle::LifecycleNode.
 * @param action_name Configured ROS action name (relative, private, or absolute).
 * @return Fully resolved canonical ROS action name, or action_name unchanged if base_interface is null
 *         or action_name is empty.
 */
REDOXI_COMMON_NODES_PUBLIC std::string resolve_action_name(
    const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr &base_interface,
    const std::string &action_name);

/**
 * @brief Resolve a ROS action name using a raw Node or LifecycleNode pointer.
 * @tparam NodeT rclcpp::Node or rclcpp_lifecycle::LifecycleNode (or derived type).
 * @param node Parent node pointer (may be nullptr).
 * @param action_name Configured ROS action name.
 * @return Fully resolved canonical ROS action name.
 */
template <typename NodeT>
inline std::string resolve_action_name(NodeT *node, const std::string &action_name)
{
    if (node == nullptr) {
        return action_name;
    }
    return resolve_action_name(node->get_node_base_interface(), action_name);
}

#if RDX_ENABLE_INTRA_PROCESS

/**
 * @brief Type-erased base class for registered in-process action input port endpoints.
 * @details Carries the canonical ROS IDL goal type string (rosidl_generator_traits::name<Goal>())
 *          so cross-DSO lookup verifies exact action type compatibility without relying on
 *          RTLD_LOCAL typeid pointer identity.
 */
class REDOXI_COMMON_NODES_PUBLIC InProcActionEndpointBase
{
  public:
    /**
     * @brief Construct an endpoint base with its canonical ROS IDL goal type name.
     * @param action_goal_type Result of rosidl_generator_traits::name<typename ActionT::Goal>().
     */
    explicit InProcActionEndpointBase(std::string action_goal_type)
        : m_action_goal_type(std::move(action_goal_type))
    {
    }

    virtual ~InProcActionEndpointBase() = default;

    /**
     * @brief Get the registered ROS IDL action goal type name.
     * @return Const reference to the action goal type string.
     */
    const std::string &action_goal_type() const noexcept
    {
        return m_action_goal_type;
    }

    /**
     * @brief Check whether the backing AsyncActionInputPort is still alive.
     * @return True if active and accepting dispatch attempts, false after deactivate().
     */
    virtual bool is_alive() const noexcept = 0;

  private:
    std::string m_action_goal_type;
};

/**
 * @brief Typed teardown-safe intra-process action endpoint bound to an AsyncActionInputPort.
 * @details Guards concurrent try_send_goal() calls against input port destruction using a
 *          std::shared_mutex lifecycle barrier: senders acquire a shared lock while ~AsyncActionInputPort()
 *          unregisters from InProcActionRegistry and acquires a unique lock in deactivate() before
 *          destroying port members.
 * @tparam ActionT ROS 2 action type.
 */
template <typename ActionT>
class InProcActionEndpoint : public InProcActionEndpointBase
{
  public:
    using ActionType_t = ActionT;
    using Goal_t = typename ActionT::Goal;
    using GoalState_t = InProcGoalState<ActionT>;
    using CompletionCallback_t = typename GoalState_t::CompletionCallback_t;
    using FeedbackCallback_t = typename GoalState_t::FeedbackCallback_t;

    /**
     * @brief Callback invoked under shared lifecycle lock to deliver an in-process goal.
     */
    using SendHandler_t = std::function<ActionDownstreamResponse(
        const rclcpp_action::GoalUUID &goal_id,
        std::shared_ptr<const Goal_t> goal,
        CompletionCallback_t on_complete,
        const std::vector<InProcFrameLease> &frame_leases,
        FeedbackCallback_t on_feedback,
        std::weak_ptr<GoalState_t> *out_goal_state)>;

    /**
     * @brief Construct a live typed endpoint wrapping an input port's goal handler.
     * @param send_handler Callable implementing AsyncActionInputPort::_on_inproc_goal_received().
     */
    explicit InProcActionEndpoint(SendHandler_t send_handler)
        : InProcActionEndpointBase(rosidl_generator_traits::name<Goal_t>()),
          m_send_handler(std::move(send_handler))
    {
    }

    InProcActionEndpoint(const InProcActionEndpoint &) = delete;
    InProcActionEndpoint &operator=(const InProcActionEndpoint &) = delete;
    InProcActionEndpoint(InProcActionEndpoint &&) = delete;
    InProcActionEndpoint &operator=(InProcActionEndpoint &&) = delete;

    /**
     * @brief Attempt to deliver an immutable shared goal directly to the backing input port.
     * @param goal_id Unique goal identifier.
     * @param goal Shared pointer to immutable goal payload.
     * @param on_complete Callback invoked once when the goal completes (only attached if accepted).
     * @param frame_leases Frame leases pinned by the goal state if accepted.
     * @param on_feedback Optional feedback callback.
     * @param out_goal_state Optional weak_ptr populated with the created InProcGoalState on acceptance.
     * @return ActionDownstreamResponse::ACCEPTED or ActionDownstreamResponse::REJECTED.
     */
    ActionDownstreamResponse try_send_goal(
        const rclcpp_action::GoalUUID &goal_id,
        std::shared_ptr<const Goal_t> goal,
        CompletionCallback_t on_complete,
        const std::vector<InProcFrameLease> &frame_leases = {},
        FeedbackCallback_t on_feedback = nullptr,
        std::weak_ptr<GoalState_t> *out_goal_state = nullptr) const
    {
        std::shared_lock<std::shared_mutex> lock(m_lifecycle_mutex);
        if (!m_alive || !m_send_handler) {
            return ActionDownstreamResponse::REJECTED;
        }
        return m_send_handler(
            goal_id,
            std::move(goal),
            std::move(on_complete),
            frame_leases,
            std::move(on_feedback),
            out_goal_state);
    }

    /**
     * @brief Permanently detach this endpoint from its backing input port during teardown.
     * @details Acquires exclusive ownership of m_lifecycle_mutex so all in-flight try_send_goal()
     *          calls finish before returning, preventing any dangling access to destroyed port members.
     */
    void deactivate() noexcept
    {
        std::unique_lock<std::shared_mutex> lock(m_lifecycle_mutex);
        m_alive = false;
        m_send_handler = nullptr;
    }

    /**
     * @brief Check whether this endpoint is still alive.
     * @return True until deactivate() is called.
     */
    bool is_alive() const noexcept override
    {
        std::shared_lock<std::shared_mutex> lock(m_lifecycle_mutex);
        return m_alive;
    }

  private:
    mutable std::shared_mutex m_lifecycle_mutex;
    bool m_alive{true};
    SendHandler_t m_send_handler;
};

/**
 * @brief Process-wide singleton registry mapping canonical ROS action names to local endpoints.
 * @details Exported from libredoxi_common_nodes.so so all dlopen'd rclcpp_components plugins share
 *          a single registry instance. Uses weak_ptr endpoint handles, ROS IDL goal type strings
 *          for cross-DSO type safety, a monotonic atomic epoch counter for lock-free steady-state
 *          sender caching, and a condition variable for interruptible registration wakeups.
 */
class REDOXI_COMMON_NODES_PUBLIC InProcActionRegistry
{
  public:
    /**
     * @brief Access the process-wide singleton registry instance.
     * @return Reference to the exported InProcActionRegistry singleton.
     */
    static InProcActionRegistry &instance();

    InProcActionRegistry(const InProcActionRegistry &) = delete;
    InProcActionRegistry &operator=(const InProcActionRegistry &) = delete;
    InProcActionRegistry(InProcActionRegistry &&) = delete;
    InProcActionRegistry &operator=(InProcActionRegistry &&) = delete;

    /**
     * @brief Read the current monotonic registry epoch counter (lock-free).
     * @details Incremented on every register_endpoint(), unregister_endpoint(), and clear() call.
     *          Senders compare their cached epoch against this value to skip locking on steady-state sends.
     * @return Current epoch value (>= 1).
     */
    uint64_t epoch() const noexcept
    {
        return m_epoch.load(std::memory_order_acquire);
    }

    /**
     * @brief Register an input port endpoint under its resolved canonical ROS action name.
     * @param resolved_action_name Fully resolved ROS action name.
     * @param endpoint Endpoint handle (stored as std::weak_ptr).
     */
    void register_endpoint(const std::string &resolved_action_name,
                           std::shared_ptr<InProcActionEndpointBase> endpoint);

    /**
     * @brief Unregister an input port endpoint if it is still the active entry for resolved_action_name.
     * @details Ignores the removal if a newer replacement endpoint has already registered on the
     *          same action name.
     * @param resolved_action_name Fully resolved ROS action name.
     * @param endpoint Endpoint being torn down.
     */
    void unregister_endpoint(const std::string &resolved_action_name,
                             const std::shared_ptr<InProcActionEndpointBase> &endpoint);

    /**
     * @brief Look up a live type-erased endpoint without type validation.
     * @param resolved_action_name Fully resolved ROS action name.
     * @param out_epoch Optional output receiving the registry epoch observed atomically with the lookup.
     * @return Live endpoint pointer, or nullptr if absent or expired.
     */
    std::shared_ptr<InProcActionEndpointBase> lookup_raw(
        const std::string &resolved_action_name,
        uint64_t *out_epoch = nullptr) const;

    /**
     * @brief Look up a live endpoint verifying exact ROS IDL goal type string equality.
     * @param resolved_action_name Fully resolved ROS action name.
     * @param expected_goal_type Expected result of rosidl_generator_traits::name<Goal>().
     * @param out_epoch Optional output receiving the registry epoch observed atomically with the lookup.
     * @return Live endpoint pointer if found and type-compatible, otherwise nullptr (logging a warning on mismatch).
     */
    std::shared_ptr<InProcActionEndpointBase> lookup_checked(
        const std::string &resolved_action_name,
        const std::string &expected_goal_type,
        uint64_t *out_epoch = nullptr) const;

    /**
     * @brief Look up a typed in-process action endpoint with cross-DSO type-safety verification.
     * @tparam ActionT Expected ROS 2 action type.
     * @param resolved_action_name Fully resolved ROS action name.
     * @param out_epoch Optional output receiving the registry epoch observed atomically with the lookup.
     * @return Shared pointer to InProcActionEndpoint<ActionT>, or nullptr if absent/expired/mismatched.
     */
    template <typename ActionT>
    std::shared_ptr<InProcActionEndpoint<ActionT>> lookup(
        const std::string &resolved_action_name,
        uint64_t *out_epoch = nullptr) const
    {
        auto base = lookup_checked(
            resolved_action_name,
            rosidl_generator_traits::name<typename ActionT::Goal>(),
            out_epoch);
        if (!base) {
            return nullptr;
        }
        return std::static_pointer_cast<InProcActionEndpoint<ActionT>>(std::move(base));
    }

    /**
     * @brief Wait up to timeout for a live type-compatible endpoint to register on resolved_action_name.
     * @param resolved_action_name Fully resolved ROS action name.
     * @param expected_goal_type Expected ROS IDL goal type string (empty string matches any type).
     * @param timeout Maximum wait duration for this slice.
     * @param should_abort Optional predicate returning true when waiting should abort promptly.
     * @return True if a matching live endpoint is present, false on timeout or abort.
     */
    bool wait_for_endpoint(const std::string &resolved_action_name,
                           const std::string &expected_goal_type,
                           std::chrono::milliseconds timeout,
                           const std::function<bool()> &should_abort = nullptr) const;

    /**
     * @brief Wait up to timeout for a live ActionT-compatible endpoint to register on resolved_action_name.
     * @tparam ActionT Expected ROS 2 action type.
     * @param resolved_action_name Fully resolved ROS action name.
     * @param timeout Maximum wait duration for this slice.
     * @param should_abort Optional predicate returning true when waiting should abort promptly.
     * @return True if a matching live endpoint is present, false on timeout or abort.
     */
    template <typename ActionT>
    bool wait_for_endpoint(const std::string &resolved_action_name,
                           std::chrono::milliseconds timeout,
                           const std::function<bool()> &should_abort = nullptr) const
    {
        return wait_for_endpoint(
            resolved_action_name,
            rosidl_generator_traits::name<typename ActionT::Goal>(),
            timeout,
            should_abort);
    }

    /**
     * @brief Check whether any live endpoint is currently registered on resolved_action_name.
     * @param resolved_action_name Fully resolved ROS action name.
     * @return True if a live endpoint is present.
     */
    bool has_endpoint(const std::string &resolved_action_name) const;

    /**
     * @brief Count the number of currently live registered endpoints.
     * @return Number of unexpired, alive endpoints in the registry.
     */
    std::size_t size() const;

    /**
     * @brief Clear all registered entries and increment the epoch counter (primarily for test isolation).
     */
    void clear();

  private:
    InProcActionRegistry() = default;
    ~InProcActionRegistry() = default;

    mutable std::mutex m_mutex;
    mutable std::condition_variable m_cv;
    std::atomic<uint64_t> m_epoch{1};
    std::unordered_map<std::string, std::weak_ptr<InProcActionEndpointBase>> m_endpoints;
};

#endif // RDX_ENABLE_INTRA_PROCESS

} // namespace redoxi_works::inproc
