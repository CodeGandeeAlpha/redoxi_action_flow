#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#include <redoxi_common_cpp/inproc/InProcFrameStore.hpp>

namespace redoxi_works
{

#if RDX_ENABLE_INTRA_PROCESS
namespace inproc
{

/**
 * @brief Shared in-memory execution state for a single intra-process action goal.
 * @details Tracks goal lifecycle state, cancellation flag, pinned InProcFrameLease handles,
 *          and the upstream completion/feedback callbacks. Guarantees exact-once terminal
 *          completion via atomic compare-exchange and releases pinned frame leases only after
 *          the completion callback returns. If destroyed while still EXECUTING (e.g., due to
 *          an unhandled server exception or abrupt queue drain), automatically completes with
 *          ResultCode::ABORTED so upstream sliding windows never deadlock.
 * @tparam ActionT ROS 2 action type.
 */
template <typename ActionT>
class InProcGoalState
{
  public:
    using ActionType_t = ActionT;
    using Goal_t = typename ActionT::Goal;
    using Result_t = typename ActionT::Result;
    using Feedback_t = typename ActionT::Feedback;
    using WrappedResult_t = typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult;
    using CompletionCallback_t = std::function<void(const WrappedResult_t &)>;
    using FeedbackCallback_t = std::function<void(std::shared_ptr<const Feedback_t>)>;

    /**
     * @brief Lifecycle states for an in-process action goal.
     */
    enum class State : uint8_t {
        EXECUTING = 0,
        SUCCEEDED = 1,
        ABORTED = 2,
        CANCELED = 3,
    };

    /**
     * @brief Construct an active in-process goal state.
     * @param goal_id Unique goal identifier assigned by the upstream sender.
     * @param goal Shared immutable action goal payload.
     * @param on_complete Completion callback invoked once on terminal transition (may be null).
     * @param frame_leases Frame leases pinned until after on_complete returns.
     * @param on_feedback Optional feedback callback invoked by publish_feedback().
     */
    InProcGoalState(const rclcpp_action::GoalUUID &goal_id,
                    std::shared_ptr<const Goal_t> goal,
                    CompletionCallback_t on_complete = nullptr,
                    std::vector<InProcFrameLease> frame_leases = {},
                    FeedbackCallback_t on_feedback = nullptr)
        : m_goal_id(goal_id),
          m_goal(std::move(goal)),
          m_on_complete(std::move(on_complete)),
          m_on_feedback(std::move(on_feedback)),
          m_frame_leases(std::move(frame_leases))
    {
    }

    InProcGoalState(const InProcGoalState &) = delete;
    InProcGoalState &operator=(const InProcGoalState &) = delete;
    InProcGoalState(InProcGoalState &&) = delete;
    InProcGoalState &operator=(InProcGoalState &&) = delete;

    /**
     * @brief Destructor abort guard ensuring unfinished goals release upstream window slots.
     */
    ~InProcGoalState() noexcept
    {
        if (m_state.load(std::memory_order_acquire) == State::EXECUTING) {
            try {
                _complete(State::ABORTED, rclcpp_action::ResultCode::ABORTED, nullptr);
            } catch (...) {
                // Destructor must not propagate exceptions.
            }
        }
    }

    /**
     * @brief Attach completion callback, frame leases, and feedback callback prior to enqueueing.
     * @details Used by AsyncActionInputPort after admission checks pass so rejected goals never
     *          trigger completion callbacks or copy leases unnecessarily.
     * @param on_complete Completion callback invoked once on terminal transition.
     * @param frame_leases Frame leases pinned for the goal's execution lifetime.
     * @param on_feedback Optional feedback callback.
     */
    void attach_delivery_state(CompletionCallback_t on_complete,
                               std::vector<InProcFrameLease> frame_leases = {},
                               FeedbackCallback_t on_feedback = nullptr)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_on_complete = std::move(on_complete);
        m_frame_leases = std::move(frame_leases);
        m_on_feedback = std::move(on_feedback);
    }

    /**
     * @brief Retrieve the goal UUID.
     * @return Const reference to the goal UUID.
     */
    const rclcpp_action::GoalUUID &get_goal_id() const noexcept
    {
        return m_goal_id;
    }

    /**
     * @brief Retrieve the immutable action goal pointer.
     * @return Shared pointer to the const goal payload.
     */
    const std::shared_ptr<const Goal_t> get_goal() const noexcept
    {
        return m_goal;
    }

    /**
     * @brief Transition the goal to SUCCEEDED and invoke the completion callback exactly once.
     * @param result_msg Action result payload (allocated empty if nullptr).
     */
    void succeed(std::shared_ptr<Result_t> result_msg)
    {
        _complete(State::SUCCEEDED, rclcpp_action::ResultCode::SUCCEEDED, std::move(result_msg));
    }

    /**
     * @brief Transition the goal to ABORTED and invoke the completion callback exactly once.
     * @param result_msg Action result payload (allocated empty if nullptr).
     */
    void abort(std::shared_ptr<Result_t> result_msg)
    {
        _complete(State::ABORTED, rclcpp_action::ResultCode::ABORTED, std::move(result_msg));
    }

    /**
     * @brief Transition the goal to CANCELED and invoke the completion callback exactly once.
     * @param result_msg Action result payload (allocated empty if nullptr).
     */
    void canceled(std::shared_ptr<Result_t> result_msg)
    {
        _complete(State::CANCELED, rclcpp_action::ResultCode::CANCELED, std::move(result_msg));
    }

    /**
     * @brief Deliver an in-memory feedback message if the goal is still active.
     * @param feedback_msg Feedback payload to forward to the sender's callback.
     */
    void publish_feedback(std::shared_ptr<Feedback_t> feedback_msg)
    {
        if (!is_active()) {
            return;
        }
        FeedbackCallback_t cb;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            cb = m_on_feedback;
        }
        if (cb) {
            cb(std::move(feedback_msg));
        }
    }

    /**
     * @brief Mark cancellation requested (e.g., by upstream watchdog or client cancel).
     */
    void request_cancel() noexcept
    {
        m_cancel_requested.store(true, std::memory_order_release);
    }

    /**
     * @brief Check whether cancellation has been requested while the goal is still active.
     * @return True if active and cancel_requested is set.
     */
    bool is_canceling() const noexcept
    {
        return is_active() && m_cancel_requested.load(std::memory_order_acquire);
    }

    /**
     * @brief Check whether the goal has not yet reached a terminal state.
     * @return True while in EXECUTING state.
     */
    bool is_active() const noexcept
    {
        return m_state.load(std::memory_order_acquire) == State::EXECUTING;
    }

    /**
     * @brief Check whether the goal is executing and not canceling.
     * @return True if active and not canceling.
     */
    bool is_executing() const noexcept
    {
        return is_active() && !m_cancel_requested.load(std::memory_order_acquire);
    }

    /**
     * @brief Read the current atomic goal lifecycle state.
     * @return Current State value.
     */
    State state() const noexcept
    {
        return m_state.load(std::memory_order_acquire);
    }

  private:
    bool _complete(State target_state,
                   rclcpp_action::ResultCode result_code,
                   std::shared_ptr<Result_t> result_msg)
    {
        State expected = State::EXECUTING;
        if (!m_state.compare_exchange_strong(expected, target_state, std::memory_order_acq_rel)) {
            return false;
        }

        CompletionCallback_t cb;
        std::vector<InProcFrameLease> leases_to_release;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            cb = std::move(m_on_complete);
            m_on_feedback = nullptr;
            leases_to_release = std::move(m_frame_leases);
        }

        if (cb) {
            WrappedResult_t wrapped;
            wrapped.goal_id = m_goal_id;
            wrapped.code = result_code;
            wrapped.result = result_msg ? std::move(result_msg) : std::make_shared<Result_t>();
            cb(wrapped);
        }
        // leases_to_release drops here, after on_complete finishes.
        return true;
    }

    rclcpp_action::GoalUUID m_goal_id{};
    std::shared_ptr<const Goal_t> m_goal;
    std::atomic<State> m_state{State::EXECUTING};
    std::atomic<bool> m_cancel_requested{false};

    mutable std::mutex m_mutex;
    CompletionCallback_t m_on_complete;
    FeedbackCallback_t m_on_feedback;
    std::vector<InProcFrameLease> m_frame_leases;
};

} // namespace inproc
#endif // RDX_ENABLE_INTRA_PROCESS

/**
 * @brief Transport-agnostic server goal handle wrapping either an in-process InProcGoalState
 *        or a ROS 2 DDS rclcpp_action::ServerGoalHandle.
 * @details Preserves the rclcpp_action::ServerGoalHandle consumer interface (get_goal(),
 *          get_goal_id(), succeed(), abort(), canceled(), publish_feedback(), is_canceling(),
 *          is_active(), is_executing()) so Layer 2 business logic nodes require zero transport
 *          conditionals across INTRA=1/INTER=0, INTRA=0/INTER=1, and INTRA=1/INTER=1 builds.
 * @tparam ActionT ROS 2 action type.
 */
template <typename ActionT>
class PortServerGoalHandle
{
  public:
    using ActionType_t = ActionT;
    using Goal_t = typename ActionT::Goal;
    using Result_t = typename ActionT::Result;
    using Feedback_t = typename ActionT::Feedback;
    using RosServerGoalHandle_t = rclcpp_action::ServerGoalHandle<ActionT>;

    /**
     * @brief Construct an empty (unbound) goal handle.
     */
    PortServerGoalHandle() = default;
    PortServerGoalHandle(const PortServerGoalHandle &) = default;
    PortServerGoalHandle &operator=(const PortServerGoalHandle &) = default;
    PortServerGoalHandle(PortServerGoalHandle &&) noexcept = default;
    PortServerGoalHandle &operator=(PortServerGoalHandle &&) noexcept = default;

    /**
     * @brief Destructor guarding against ROS 2 Humble ServerGoalHandle termination during shutdown.
     * @details When the last reference to an active DDS ServerGoalHandle drops after SIGINT
     *          flips rclcpp::ok() to false, rclcpp_action::ServerGoalHandle::~ServerGoalHandle()
     *          can throw RCLError("feedback publisher is invalid") from a noexcept destructor
     *          and call std::terminate(). Explicitly aborting inside a try/catch transitions the
     *          underlying handle out of EXECUTING before ~ServerGoalHandle() runs.
     */
    ~PortServerGoalHandle() noexcept
    {
#if RDX_ENABLE_INTER_PROCESS
        if (m_ros_handle && m_ros_handle.use_count() == 1 && !rclcpp::ok()) {
            try {
                if (m_ros_handle->is_active()) {
                    m_ros_handle->abort(std::make_shared<Result_t>());
                }
            } catch (...) {
                // Suppress shutdown-race RCLError so ~ServerGoalHandle() does not std::terminate().
            }
        }
#endif
    }

#if RDX_ENABLE_INTER_PROCESS
    /**
     * @brief Construct a goal handle backed by a ROS 2 DDS ServerGoalHandle.
     * @param ros_handle ROS 2 action server goal handle.
     */
    explicit PortServerGoalHandle(std::shared_ptr<RosServerGoalHandle_t> ros_handle)
        : m_ros_handle(std::move(ros_handle))
    {
    }
#endif

#if RDX_ENABLE_INTRA_PROCESS
    /**
     * @brief Construct a goal handle backed by an intra-process InProcGoalState.
     * @param inproc_state Shared in-process goal state.
     */
    explicit PortServerGoalHandle(std::shared_ptr<inproc::InProcGoalState<ActionT>> inproc_state)
        : m_inproc_state(std::move(inproc_state))
    {
    }
#endif

    /**
     * @brief Retrieve the immutable action goal associated with this handle.
     * @return Shared pointer to the const goal message, or nullptr if unbound.
     */
    const std::shared_ptr<const Goal_t> get_goal() const
    {
#if RDX_ENABLE_INTRA_PROCESS
        if (m_inproc_state) {
            return m_inproc_state->get_goal();
        }
#endif
#if RDX_ENABLE_INTER_PROCESS
        if (m_ros_handle) {
            return m_ros_handle->get_goal();
        }
#endif
        return nullptr;
    }

    /**
     * @brief Retrieve the ROS 2 goal UUID associated with this handle.
     * @return Const reference to the goal UUID (zero UUID if unbound).
     */
    const rclcpp_action::GoalUUID &get_goal_id() const
    {
#if RDX_ENABLE_INTRA_PROCESS
        if (m_inproc_state) {
            return m_inproc_state->get_goal_id();
        }
#endif
#if RDX_ENABLE_INTER_PROCESS
        if (m_ros_handle) {
            return m_ros_handle->get_goal_id();
        }
#endif
        static const rclcpp_action::GoalUUID kEmptyGoalId{};
        return kEmptyGoalId;
    }

    /**
     * @brief Complete the goal with SUCCEEDED status and result message.
     * @param result_msg Action result payload.
     */
    void succeed(std::shared_ptr<Result_t> result_msg)
    {
#if RDX_ENABLE_INTRA_PROCESS
        if (m_inproc_state) {
            m_inproc_state->succeed(std::move(result_msg));
            return;
        }
#endif
#if RDX_ENABLE_INTER_PROCESS
        if (m_ros_handle) {
            m_ros_handle->succeed(std::move(result_msg));
            return;
        }
#endif
    }

    /**
     * @brief Complete the goal with ABORTED status and result message.
     * @param result_msg Action result payload.
     */
    void abort(std::shared_ptr<Result_t> result_msg)
    {
#if RDX_ENABLE_INTRA_PROCESS
        if (m_inproc_state) {
            m_inproc_state->abort(std::move(result_msg));
            return;
        }
#endif
#if RDX_ENABLE_INTER_PROCESS
        if (m_ros_handle) {
            m_ros_handle->abort(std::move(result_msg));
            return;
        }
#endif
    }

    /**
     * @brief Complete the goal with CANCELED status and result message.
     * @param result_msg Action result payload.
     */
    void canceled(std::shared_ptr<Result_t> result_msg)
    {
#if RDX_ENABLE_INTRA_PROCESS
        if (m_inproc_state) {
            m_inproc_state->canceled(std::move(result_msg));
            return;
        }
#endif
#if RDX_ENABLE_INTER_PROCESS
        if (m_ros_handle) {
            m_ros_handle->canceled(std::move(result_msg));
            return;
        }
#endif
    }

    /**
     * @brief Publish intermediate feedback for this goal.
     * @param feedback_msg Feedback message payload.
     */
    void publish_feedback(std::shared_ptr<Feedback_t> feedback_msg)
    {
#if RDX_ENABLE_INTRA_PROCESS
        if (m_inproc_state) {
            m_inproc_state->publish_feedback(std::move(feedback_msg));
            return;
        }
#endif
#if RDX_ENABLE_INTER_PROCESS
        if (m_ros_handle) {
            m_ros_handle->publish_feedback(std::move(feedback_msg));
            return;
        }
#endif
    }

    /**
     * @brief Check whether cancellation has been requested for this goal.
     * @return True if the goal is currently canceling.
     */
    bool is_canceling() const
    {
#if RDX_ENABLE_INTRA_PROCESS
        if (m_inproc_state) {
            return m_inproc_state->is_canceling();
        }
#endif
#if RDX_ENABLE_INTER_PROCESS
        if (m_ros_handle) {
            return m_ros_handle->is_canceling();
        }
#endif
        return false;
    }

    /**
     * @brief Check whether this goal is still active (not yet succeeded/aborted/canceled).
     * @return True if active.
     */
    bool is_active() const
    {
#if RDX_ENABLE_INTRA_PROCESS
        if (m_inproc_state) {
            return m_inproc_state->is_active();
        }
#endif
#if RDX_ENABLE_INTER_PROCESS
        if (m_ros_handle) {
            return m_ros_handle->is_active();
        }
#endif
        return false;
    }

    /**
     * @brief Check whether this goal is currently executing.
     * @return True if executing.
     */
    bool is_executing() const
    {
#if RDX_ENABLE_INTRA_PROCESS
        if (m_inproc_state) {
            return m_inproc_state->is_executing();
        }
#endif
#if RDX_ENABLE_INTER_PROCESS
        if (m_ros_handle) {
            return m_ros_handle->is_executing();
        }
#endif
        return false;
    }

    /**
     * @brief Query whether this goal handle is backed by intra-process transport.
     * @return True if intra-process, false if DDS or unbound.
     */
    bool is_inproc() const noexcept
    {
#if RDX_ENABLE_INTRA_PROCESS
        return m_inproc_state != nullptr;
#else
        return false;
#endif
    }

#if RDX_ENABLE_INTER_PROCESS
    /**
     * @brief Access the underlying ROS 2 DDS ServerGoalHandle, if this goal arrived over DDS.
     * @return Shared pointer to the ROS 2 ServerGoalHandle, or nullptr for in-process goals.
     */
    std::shared_ptr<RosServerGoalHandle_t> get_ros_goal_handle() const noexcept
    {
        return m_ros_handle;
    }
#endif

#if RDX_ENABLE_INTRA_PROCESS
    /**
     * @brief Access the underlying InProcGoalState, if this goal arrived in-process.
     * @return Shared pointer to the InProcGoalState, or nullptr for DDS goals.
     */
    std::shared_ptr<inproc::InProcGoalState<ActionT>> get_inproc_state() const noexcept
    {
        return m_inproc_state;
    }
#endif

  private:
#if RDX_ENABLE_INTER_PROCESS
    std::shared_ptr<RosServerGoalHandle_t> m_ros_handle;
#endif
#if RDX_ENABLE_INTRA_PROCESS
    std::shared_ptr<inproc::InProcGoalState<ActionT>> m_inproc_state;
#endif
};

} // namespace redoxi_works
