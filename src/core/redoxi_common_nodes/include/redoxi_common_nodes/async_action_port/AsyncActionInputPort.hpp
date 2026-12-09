#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <utility>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <tbb/concurrent_hash_map.h>
#include <boost/uuid/uuid_io.hpp>
#include <boost/thread/synchronized_value.hpp>

#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#include <redoxi_common_nodes/visibility_control.h>
#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <redoxi_common_nodes/async_action_port/InProcActionRegistry.hpp>
#include <redoxi_common_nodes/async_action_port/PortServerGoalHandle.hpp>
#include <redoxi_common_nodes/async_action_port/input_port_concepts.hpp>
#include <redoxi_common_nodes/async_action_port/AsyncActionInputTypes.hpp>
#include <redoxi_common_cpp/redoxi_tbb_util.hpp>
#if RDX_ENABLE_INTER_PROCESS
#include <redoxi_shared_memory/PosixShmManager.hpp>
#include <redoxi_common_cpp/posix_shm/posix_shm_token_utils.hpp>
#endif

// #define ASYNC_INPUT_PORT_USE_TBB_HASH_MAP

#ifndef RDX_PERF_GOAL_HELPERS_DEFINED
#    define RDX_PERF_GOAL_HELPERS_DEFINED
namespace redoxi_works::perf_detail
{

/**
 * @brief Extract frame_num from an action goal if frame_bundle or document.frame_bundle exists.
 * @tparam GoalT Action goal message type.
 * @param goal Action goal message.
 * @return Frame sequence number, or -1 if unavailable.
 */
template <typename GoalT>
inline int64_t extract_goal_frame_num(const GoalT &goal) noexcept
{
    if constexpr (requires { goal.frame_bundle.primary_frame.metadata.frame_num; }) {
        return goal.frame_bundle.primary_frame.metadata.frame_num;
    } else if constexpr (requires { goal.document.frame_bundle.primary_frame.metadata.frame_num; }) {
        return goal.document.frame_bundle.primary_frame.metadata.frame_num;
    } else {
        return -1;
    }
}

/**
 * @brief Extract approximate raw image byte size from an action goal if present.
 * @tparam GoalT Action goal message type.
 * @param goal Action goal message.
 * @return Raw image byte count, or 0 if unavailable.
 */
template <typename GoalT>
inline int64_t extract_goal_approx_bytes(const GoalT &goal) noexcept
{
    if constexpr (requires { goal.frame_bundle.primary_frame.raw_image.data; }) {
        return static_cast<int64_t>(goal.frame_bundle.primary_frame.raw_image.data.size());
    } else if constexpr (requires { goal.document.frame_bundle.primary_frame.raw_image.data; }) {
        return static_cast<int64_t>(goal.document.frame_bundle.primary_frame.raw_image.data.size());
    } else {
        return 0;
    }
}

/**
 * @brief Extract frame_num from an output port delivery source data object if present.
 * @tparam SourceDataT DeliverySourceData type.
 * @param src Delivery source data object.
 * @return Frame sequence number, or -1 if unavailable.
 */
template <typename SourceDataT>
inline int64_t extract_source_data_frame_num(const SourceDataT &src) noexcept
{
    if constexpr (requires { src.get_primary_frame().get_metadata().frame_num; }) {
        return src.get_primary_frame().get_metadata().frame_num;
    } else if constexpr (requires { src.get_frame_bundle().primary_frame.metadata.frame_num; }) {
        return src.get_frame_bundle().primary_frame.metadata.frame_num;
    } else if constexpr (requires { src.get_document().frame_bundle.primary_frame.metadata.frame_num; }) {
        return src.get_document().frame_bundle.primary_frame.metadata.frame_num;
    } else {
        return -1;
    }
}

} // namespace redoxi_works::perf_detail
#endif

#ifdef RDX_ENABLE_PERF_PROFILE
namespace redoxi_works::common_nodes::perf_detail
{
REDOXI_COMMON_NODES_PUBLIC void mark_step_active() noexcept;
} // namespace redoxi_works::common_nodes::perf_detail
#endif

namespace redoxi_works
{
// using TSpec = input_port_types::AsyncActionInputPortSpec;

template <input_port_types::AsyncActionInputPortSpecConcept TSpec>
class AsyncActionInputPort : public IStartStopProtocol
{
  private:
    inline static constexpr auto PRINT_THREAD_ID = false;

    // initial size of the source data map, must be large enough to avoid rehashing
    inline static constexpr auto InitialSourceDataMapSize = 10000;
    inline static constexpr auto GoalHandleTimeout = DefaultParams::GoalHandleTimeout;

  public:
    AsyncActionInputPort(rclcpp::Node *parent_node)
        : m_parent_node(parent_node), m_node_logger(parent_node->get_logger())
    {
        m_ping_response = std::make_shared<ActionResult_t>();
    }

    AsyncActionInputPort(rclcpp_lifecycle::LifecycleNode *parent_node)
        : m_parent_lifecycle_node(parent_node), m_node_logger(parent_node->get_logger())
    {
        m_ping_response = std::make_shared<ActionResult_t>();
    }

    virtual ~AsyncActionInputPort() noexcept
    {
#if RDX_ENABLE_INTRA_PROCESS
        if (m_inproc_endpoint) {
            inproc::InProcActionRegistry::instance().unregister_endpoint(
                m_resolved_action_name, m_inproc_endpoint);
            m_inproc_endpoint->deactivate();
            m_inproc_endpoint.reset();
        }
#endif
        abort_pop();
        _reset_queue();
#if RDX_ENABLE_INTER_PROCESS
        m_action_server.reset();
#endif
    }

    // useful types
    using MasterSpec_t = TSpec; // master specification of this port
    using ActionType_t = typename TSpec::ActionType_t;
    using ActionGoal_t = typename TSpec::ActionGoal_t;
    using ActionResult_t = typename ActionType_t::Result;
    using ActionFeedback_t = typename ActionType_t::Feedback;
    using ActionDataTrait_t = typename TSpec::ActionDataTrait_t;
    using InitConfig_t = typename TSpec::InitConfig_t;
    using SourceData_t = typename TSpec::ReceiveSourceData_t;
    using GoalHandle_t = typename SourceData_t::GoalHandle_t;
    using GoalUUID_t = rclcpp_action::GoalUUID;
    using TimeUnit_t = typename TSpec::TimeUnit_t;

  public:
    //! Initialize the port, state transition: BEFORE_INIT -> STOPPED
    int init(std::shared_ptr<InitConfig_t> config)
    {
        // assert status must be before init
        if (m_status != NodeStatusCode::BEFORE_INIT) {
            RDX_RAISE_ERROR("[{}] Port is not in the correct status, got {}", __func__, NodeStatusCodeToString(m_status));
            return -1;
        }

        m_init_config = config;

        // create the action server
        auto action_name = m_init_config->get_action_name();
        if (action_name.empty()) {
            RDX_RAISE_ERROR("[{}] Action name is empty", __func__);
            return -1;
        }

        if (!m_parent_node && !m_parent_lifecycle_node) {
            RDX_RAISE_ERROR("[{}] No parent node or lifecycle node can be used (all nullptr)", __func__);
            return -1;
        }

        // initialize the queue before exposing the port to any transport
        {
            std::lock_guard<std::mutex> lock(m_queue_mutex);
            m_buffer_capacity = m_init_config->get_buffer_capacity();
            m_aborting = false;
        }

        // resolve canonical ROS action name (honoring node namespace and remappings)
        if (m_parent_node) {
            m_resolved_action_name = inproc::resolve_action_name(m_parent_node, action_name);
        } else {
            m_resolved_action_name = inproc::resolve_action_name(m_parent_lifecycle_node, action_name);
        }

#if RDX_ENABLE_INTRA_PROCESS
        // Register in-process endpoint BEFORE creating DDS server so co-located hybrid senders
        // never race ahead onto DDS discovery before the local endpoint is visible.
        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID,
                      "Registering in-process action endpoint [{}] (resolved: [{}])",
                      action_name, m_resolved_action_name);
        m_inproc_endpoint = std::make_shared<inproc::InProcActionEndpoint<ActionType_t>>(
            [this](const rclcpp_action::GoalUUID &goal_id,
                   std::shared_ptr<const ActionGoal_t> goal,
                   typename inproc::InProcGoalState<ActionType_t>::CompletionCallback_t on_complete,
                   const std::vector<inproc::InProcFrameLease> &frame_leases,
                   typename inproc::InProcGoalState<ActionType_t>::FeedbackCallback_t on_feedback,
                   std::weak_ptr<inproc::InProcGoalState<ActionType_t>> *out_goal_state) {
                return this->_on_inproc_goal_received(
                    goal_id,
                    std::move(goal),
                    std::move(on_complete),
                    frame_leases,
                    std::move(on_feedback),
                    out_goal_state);
            });
        inproc::InProcActionRegistry::instance().register_endpoint(m_resolved_action_name, m_inproc_endpoint);
#endif

#if RDX_ENABLE_INTER_PROCESS
        // create the ROS 2 DDS action server
        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "Creating action server [{}]", action_name);

        // override the default result timeout, otherwise there may be too many pending goals
        rcl_action_server_options_t server_options = rcl_action_server_get_default_options();
        std::chrono::nanoseconds timeout_ns = m_init_config->get_goal_result_expire_time();
        server_options.result_timeout.nanoseconds = timeout_ns.count();

        if (m_parent_node) {
            m_action_server = rclcpp_action::create_server<ActionType_t>(
                m_parent_node, action_name,
                std::bind(&AsyncActionInputPort::_on_goal_received, this, std::placeholders::_1, std::placeholders::_2),
                std::bind(&AsyncActionInputPort::_on_ros_goal_cancel_request, this, std::placeholders::_1),
                std::bind(&AsyncActionInputPort::_on_ros_goal_accepted, this, std::placeholders::_1),
                server_options);
        } else {
            m_action_server = rclcpp_action::create_server<ActionType_t>(
                m_parent_lifecycle_node, action_name,
                std::bind(&AsyncActionInputPort::_on_goal_received, this, std::placeholders::_1, std::placeholders::_2),
                std::bind(&AsyncActionInputPort::_on_ros_goal_cancel_request, this, std::placeholders::_1),
                std::bind(&AsyncActionInputPort::_on_ros_goal_accepted, this, std::placeholders::_1),
                server_options);
        }
#else
        m_action_server.reset();
        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID,
                      "Skipping DDS action server creation for [{}] (RDX_ENABLE_INTER_PROCESS=0)", action_name);
#endif

        // state transition: BEFORE_INIT -> STOPPED
        _set_status(NodeStatusCode::STOPPED);
        return 0;
    }

    //! Start the port, state transition: STOPPED -> STARTED
    //! @note the port will start receiving goals, otherwise it will reject all goals
    //! @return 0 if success, otherwise error
    int start() override
    {
        // already started?
        if (m_status == NodeStatusCode::STARTED) {
            return 0;
        }

        // assert status must be stopped
        if (m_status != NodeStatusCode::STOPPED) {
            RDX_RAISE_ERROR("[{}] Port is not in the correct status, got {}", __func__, NodeStatusCodeToString(m_status));
        }

        // Clear sticky abort before transitioning STOPPED -> STARTED.
        {
            std::lock_guard<std::mutex> lock(m_queue_mutex);
            m_aborting = false;
            _set_status(NodeStatusCode::STARTED);
        }

        return 0;
    }

    /**
     * @brief Abort any blocking pop_source_data() calls without throwing.
     * @details Sets the sticky abort flag under the queue mutex and wakes all waiting readers
     *          so they return nullptr promptly. Safe to call repeatedly or before pop_source_data()
     *          is entered; reset automatically on the next start().
     */
    void abort_pop()
    {
        {
            std::lock_guard<std::mutex> lock(m_queue_mutex);
            m_aborting = true;
        }
        m_queue_cv.notify_all();
    }

    //! Stop the port, state transition: STARTED -> STOPPED
    //! @note the port will reject all goals, but previously accepted goals will still be processed
    //! @return 0 if success, otherwise error
    int stop() override
    {
        // already stopped?
        if (m_status == NodeStatusCode::STOPPED) {
            abort_pop();
            return 0;
        }

        // assert status must be started
        if (m_status != NodeStatusCode::STARTED) {
            RDX_RAISE_ERROR("[{}] Port is not in the correct status, got {}", __func__, NodeStatusCodeToString(m_status));
        }

        // Transition STARTED -> STOPPED and wake waiting readers BEFORE draining.
        {
            std::lock_guard<std::mutex> lock(m_queue_mutex);
            _set_status(NodeStatusCode::STOPPED);
            m_aborting = true;
        }
        m_queue_cv.notify_all();

        // drain remaining queued requests
        _reset_queue();
        return 0;
    }

    //! Set the buffer size, non-positive value (<= 0) means unbounded
    //! @note you should only call this when stopped
    void set_buffer_capacity(int64_t size)
    {
        // assert status must be stopped
        if (m_status != NodeStatusCode::STOPPED) {
            RDX_RAISE_ERROR("[{}] Port is not in the correct status, got {}", __func__, NodeStatusCodeToString(m_status));
        }

        std::lock_guard<std::mutex> lock(m_queue_mutex);
        m_buffer_capacity = size;
    }

    //! Get the buffer capacity (<= 0 means unbounded)
    int64_t get_buffer_capacity() const
    {
        std::lock_guard<std::mutex> lock(m_queue_mutex);
        return m_buffer_capacity;
    }

    //! Get the number of buffered requests
    int64_t get_num_buffered_requests() const
    {
        std::lock_guard<std::mutex> lock(m_queue_mutex);
        return static_cast<int64_t>(m_source_data_queue.size());
    }

    //! try pop a source data from the queue, return nullptr if no data
    std::shared_ptr<SourceData_t> try_pop_source_data()
    {
        std::shared_ptr<SourceData_t> data;
        bool success = false;
        {
            std::lock_guard<std::mutex> lock(m_queue_mutex);
            if (!m_source_data_queue.empty() && !m_aborting &&
                m_status.load(std::memory_order_acquire) == NodeStatusCode::STARTED) {
                data = std::move(m_source_data_queue.front());
                m_source_data_queue.pop_front();
                success = true;
            }
        }
#ifdef RDX_ENABLE_PERF_PROFILE
        if (success && data) {
            RDX_PERF_NODE_SCOPE(_perf_node_name());
            ::redoxi_works::common_nodes::perf_detail::mark_step_active();
            const auto *goal_ptr = data->get_goal();
            const auto msg_uuid = goal_ptr ? ::redoxi_works::perf::to_uuid_array(ActionDataTrait_t::get_uuid(*goal_ptr))
                                           : std::array<uint8_t, 16>{};
            const auto task_id = goal_ptr ? ::redoxi_works::perf::to_uuid_array(ActionDataTrait_t::get_source_task_metadata(*goal_ptr).source_task_id)
                                          : std::array<uint8_t, 16>{};
            const int64_t frame_num = goal_ptr ? ::redoxi_works::perf_detail::extract_goal_frame_num(*goal_ptr) : -1;
            const auto goal_uuid = ::redoxi_works::perf::to_uuid_array(to_boost_uuid(data->get_goal_uuid()));
            ::redoxi_works::perf::PerfProfiler::record_event_with_meta(
                "in_pop", "-", ::redoxi_works::perf::PerfProfiler::now_ns(), 0,
                msg_uuid, task_id, frame_num, goal_uuid, 0);
        }
#endif
        return success ? data : nullptr;
    }

    /**
     * @brief Pop a source data item, blocking until one is available or the port aborts/stops.
     * @return Shared pointer to the oldest queued source data, or nullptr cleanly if aborted,
     *         stopped, or ROS shuts down. Never throws abort exceptions.
     */
    std::shared_ptr<SourceData_t> pop_source_data()
    {
        std::shared_ptr<SourceData_t> data;
        {
            std::unique_lock<std::mutex> lock(m_queue_mutex);
            while (m_source_data_queue.empty() && !m_aborting &&
                   m_status.load(std::memory_order_acquire) == NodeStatusCode::STARTED &&
                   rclcpp::ok()) {
                m_queue_cv.wait_for(lock, std::chrono::milliseconds(100));
            }
            if (m_source_data_queue.empty() || m_aborting ||
                m_status.load(std::memory_order_acquire) != NodeStatusCode::STARTED) {
                return nullptr;
            }
            data = std::move(m_source_data_queue.front());
            m_source_data_queue.pop_front();
        }
#ifdef RDX_ENABLE_PERF_PROFILE
        if (data) {
            RDX_PERF_NODE_SCOPE(_perf_node_name());
            ::redoxi_works::common_nodes::perf_detail::mark_step_active();
            const auto *goal_ptr = data->get_goal();
            const auto msg_uuid = goal_ptr ? ::redoxi_works::perf::to_uuid_array(ActionDataTrait_t::get_uuid(*goal_ptr))
                                           : std::array<uint8_t, 16>{};
            const auto task_id = goal_ptr ? ::redoxi_works::perf::to_uuid_array(ActionDataTrait_t::get_source_task_metadata(*goal_ptr).source_task_id)
                                          : std::array<uint8_t, 16>{};
            const int64_t frame_num = goal_ptr ? ::redoxi_works::perf_detail::extract_goal_frame_num(*goal_ptr) : -1;
            const auto goal_uuid = ::redoxi_works::perf::to_uuid_array(to_boost_uuid(data->get_goal_uuid()));
            ::redoxi_works::perf::PerfProfiler::record_event_with_meta(
                "in_pop", "-", ::redoxi_works::perf::PerfProfiler::now_ns(), 0,
                msg_uuid, task_id, frame_num, goal_uuid, 0);
        }
#endif
        return data;
    }

    //! Get the action server for custom usage (nullptr when RDX_ENABLE_INTER_PROCESS == 0)
    auto get_action_server() const
    {
        return m_action_server;
    }

    /**
     * @brief Get the canonical ROS-resolved action name registered by this input port.
     * @return Const reference to the resolved action name string.
     */
    const std::string &get_resolved_action_name() const noexcept
    {
        return m_resolved_action_name;
    }

    //! Get the current port configuration
    std::shared_ptr<InitConfig_t> get_config() const
    {
        return m_init_config;
    }

  protected:
    //! Reset the queue, clear all data and wake up all waiting threads
    void _reset_queue()
    {
        SourceDataQueue_t drained;
        {
            std::lock_guard<std::mutex> lock(m_queue_mutex);
            m_aborting = true;
            drained.swap(m_source_data_queue);
        }
        m_queue_cv.notify_all();
        // Remove drained unpopped items from m_source_data_map and drop their SHM leases outside m_queue_mutex.
        if (!drained.empty()) {
#ifdef ASYNC_INPUT_PORT_USE_TBB_HASH_MAP
            for (const auto &item : drained) {
                if (item) {
                    m_source_data_map.erase(to_boost_uuid(item->get_goal_uuid()));
                }
            }
#else
            {
                auto locked_map = m_source_data_map.synchronize();
                for (const auto &item : drained) {
                    if (item) {
                        locked_map->erase(to_boost_uuid(item->get_goal_uuid()));
                    }
                }
            }
#endif
#if RDX_ENABLE_INTER_PROCESS
            for (const auto &item : drained) {
                if (item) {
                    if constexpr (requires { item->clear_shm_leases(); }) {
                        item->clear_shm_leases();
                    }
                }
            }
#endif
        }
        // Destroy drained items (and any InProcGoalState destructor abort guards) outside m_queue_mutex.
        drained.clear();
    }

    //! Set the status
    void _set_status(int status)
    {
        m_status = status;
    }

#if RDX_ENABLE_INTRA_PROCESS
    /**
     * @brief Handle a direct in-process goal submission from a co-located output port.
     * @details Enforces full semantic parity with ROS 2 DDS goal handling: STARTED check,
     *          Ping capacity check + immediate abort reply, user admission/enqueued/accepted/rejected
     *          callbacks, bounded FIFO queue, immediate condition-variable wakeup, zero-promise
     *          PortServerGoalHandle attachment, and PerfProfiler in_goal_received/in_goal_accepted spans.
     * @param uuid Unique goal identifier generated by the sender.
     * @param goal Immutable shared goal pointer.
     * @param on_complete Upstream completion callback attached only upon acceptance.
     * @param frame_leases Frame leases pinned by the goal state if accepted.
     * @param on_feedback Optional feedback callback.
     * @param out_goal_state Optional weak_ptr receiving the accepted InProcGoalState.
     * @return ActionDownstreamResponse::ACCEPTED or ActionDownstreamResponse::REJECTED.
     */
    ActionDownstreamResponse _on_inproc_goal_received(
        const rclcpp_action::GoalUUID &uuid,
        std::shared_ptr<const ActionGoal_t> goal,
        typename inproc::InProcGoalState<ActionType_t>::CompletionCallback_t on_complete,
        const std::vector<inproc::InProcFrameLease> &frame_leases,
        typename inproc::InProcGoalState<ActionType_t>::FeedbackCallback_t on_feedback,
        std::weak_ptr<inproc::InProcGoalState<ActionType_t>> *out_goal_state)
    {
        if (!goal) {
            return ActionDownstreamResponse::REJECTED;
        }

        RDX_PERF_NODE_SCOPE(_perf_node_name());
#    if !defined(RDX_DISABLE_DEBUG) || defined(RDX_ENABLE_PERF_PROFILE)
        const auto msg_uuid = ActionDataTrait_t::get_uuid(*goal);
#    endif
#    ifndef RDX_DISABLE_DEBUG
        const auto msg_uuid_str = boost::uuids::to_string(msg_uuid);
        const std::string log_prefix = "[msg_uuid=" + msg_uuid_str + "]";
#    endif
        const bool is_ping = ActionDataTrait_t::get_control_signal_code(*goal) == ControlSignalCode::Ping;

#    ifdef RDX_ENABLE_PERF_PROFILE
        const auto _rdx_msg_uuid_arr = ::redoxi_works::perf::to_uuid_array(msg_uuid);
        const auto _rdx_task_id_arr = ::redoxi_works::perf::to_uuid_array(
            ActionDataTrait_t::get_source_task_metadata(*goal).source_task_id);
        const int64_t _rdx_frame_num = ::redoxi_works::perf_detail::extract_goal_frame_num(*goal);
        const auto _rdx_goal_uuid_arr = ::redoxi_works::perf::to_uuid_array(to_boost_uuid(uuid));
        ::redoxi_works::perf::PerfScope _rdx_perf_in_goal_rx(
            "in_goal_received",
            "-",
            _rdx_msg_uuid_arr,
            _rdx_task_id_arr,
            _rdx_frame_num,
            _rdx_goal_uuid_arr,
            get_num_buffered_requests());
#    endif

        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} InProc goal received, is_ping={}", log_prefix, is_ping);

        if (m_status.load(std::memory_order_acquire) != NodeStatusCode::STARTED) {
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} REJECTED, Port is not started", log_prefix);
            return ActionDownstreamResponse::REJECTED;
        }

        if (is_ping) {
            bool has_room = false;
            {
                std::lock_guard<std::mutex> lock(m_queue_mutex);
                has_room = (m_status.load(std::memory_order_acquire) == NodeStatusCode::STARTED) &&
                           !m_aborting &&
                           (m_buffer_capacity <= 0 ||
                            static_cast<int64_t>(m_source_data_queue.size()) < m_buffer_capacity);
            }
            if (!has_room) {
                return ActionDownstreamResponse::REJECTED;
            }
#    ifdef RDX_ENABLE_PERF_PROFILE
            ::redoxi_works::perf::PerfScope _rdx_perf_in_goal_acc(
                "in_goal_accepted",
                "-",
                _rdx_msg_uuid_arr,
                _rdx_task_id_arr,
                _rdx_frame_num,
                _rdx_goal_uuid_arr);
#    endif
            auto ping_state = std::make_shared<inproc::InProcGoalState<ActionType_t>>(
                uuid,
                std::move(goal),
                std::move(on_complete),
                std::vector<inproc::InProcFrameLease>{},
                std::move(on_feedback));
            if (out_goal_state != nullptr) {
                *out_goal_state = ping_state;
            }
            // Match DDS _on_goal_accepted(): terminate Ping immediately with abort().
            ping_state->abort(m_ping_response);
            return ActionDownstreamResponse::ACCEPTED;
        }

        if (m_on_goal_received_callback) {
            const int ret = m_on_goal_received_callback(uuid, goal);
            if (ret != 0) {
                RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID,
                              "{} REJECTED, User does not want to accept the goal", log_prefix);
                return ActionDownstreamResponse::REJECTED;
            }
        }

        auto goal_state = std::make_shared<inproc::InProcGoalState<ActionType_t>>(uuid, goal);
        auto goal_handle = std::make_shared<GoalHandle_t>(goal_state);
        auto source_data = std::make_shared<SourceData_t>();
        source_data->set_goal(goal);
        source_data->set_goal_uuid(uuid);
        source_data->set_goal_handle_ready(goal_handle);

#    if RDX_ENABLE_INTER_PROCESS
        if (posix_shm::goal_has_posix_shm_tokens(*goal)) {
            std::vector<shared_memory::PosixShmFrameLease> adopted_leases;
            if (!posix_shm::adopt_goal_shm_leases(*goal, adopted_leases)) {
                RDX_LOG_WARN(m_node_logger, __func__, false,
                             "{}", "REJECTED (inproc) goal carrying expired or invalid posix_shm token");
                if (m_on_goal_rejected_callback) {
                    m_on_goal_rejected_callback(uuid, goal);
                }
                return ActionDownstreamResponse::REJECTED;
            }
            if constexpr (requires { source_data->set_shm_leases(std::move(adopted_leases)); }) {
                source_data->set_shm_leases(std::move(adopted_leases));
            }
        }
#    endif

        bool enqueued = false;
        [[maybe_unused]] int64_t queue_size_after = 0;
#    ifdef RDX_ENABLE_PERF_PROFILE
        int64_t _rdx_acc_start_ns = 0;
#    endif
        {
            std::lock_guard<std::mutex> lock(m_queue_mutex);
            if (m_status.load(std::memory_order_acquire) == NodeStatusCode::STARTED &&
                !m_aborting &&
                (m_buffer_capacity <= 0 ||
                 static_cast<int64_t>(m_source_data_queue.size()) < m_buffer_capacity)) {
                goal_state->attach_delivery_state(
                    std::move(on_complete), frame_leases, std::move(on_feedback));
                m_source_data_queue.push_back(source_data);
                enqueued = true;
#    ifdef RDX_ENABLE_PERF_PROFILE
                _rdx_acc_start_ns = ::redoxi_works::perf::PerfProfiler::now_ns();
#    endif
            }
            queue_size_after = static_cast<int64_t>(m_source_data_queue.size());
        }
#    ifdef RDX_ENABLE_PERF_PROFILE
        _rdx_perf_in_goal_rx.set_extra(queue_size_after);
#    endif

        if (enqueued) {
            if (out_goal_state != nullptr) {
                *out_goal_state = goal_state;
            }
            if (m_on_goal_enqueued_callback) {
                m_on_goal_enqueued_callback(source_data);
            }
            if (m_on_goal_accepted_callback) {
                m_on_goal_accepted_callback(goal_handle);
            }
            m_queue_cv.notify_one();
#    ifdef RDX_ENABLE_PERF_PROFILE
            {
                const int64_t _rdx_acc_end_ns = ::redoxi_works::perf::PerfProfiler::now_ns();
                const int64_t _rdx_acc_dur_ns =
                    _rdx_acc_end_ns >= _rdx_acc_start_ns ? (_rdx_acc_end_ns - _rdx_acc_start_ns) : 0;
                ::redoxi_works::perf::PerfProfiler::record_event_with_meta(
                    "in_goal_accepted",
                    "-",
                    _rdx_acc_start_ns,
                    _rdx_acc_dur_ns,
                    _rdx_msg_uuid_arr,
                    _rdx_task_id_arr,
                    _rdx_frame_num,
                    _rdx_goal_uuid_arr,
                    0);
            }
#    endif
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID,
                          "{} ACCEPTED (inproc), Goal enqueued, num goals in the queue={}", log_prefix, queue_size_after);
            return ActionDownstreamResponse::ACCEPTED;
        }

        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID,
                      "{} REJECTED (inproc), Failed to enqueue goal", log_prefix);
        if (m_on_goal_rejected_callback) {
            m_on_goal_rejected_callback(uuid, goal);
        }
        return ActionDownstreamResponse::REJECTED;
    }
#endif // RDX_ENABLE_INTRA_PROCESS

#if RDX_ENABLE_INTER_PROCESS
    //! Adapter wrapping ROS 2 DDS ServerGoalHandle cancel requests into PortServerGoalHandle
    rclcpp_action::CancelResponse _on_ros_goal_cancel_request(
        std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionType_t>> ros_goal_handle)
    {
        return _on_goal_cancel_request(std::make_shared<GoalHandle_t>(std::move(ros_goal_handle)));
    }

    //! Adapter wrapping ROS 2 DDS ServerGoalHandle acceptance callbacks into PortServerGoalHandle
    void _on_ros_goal_accepted(
        std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionType_t>> ros_goal_handle)
    {
        _on_goal_accepted(std::make_shared<GoalHandle_t>(std::move(ros_goal_handle)));
    }
#endif

    //! Handle goal received
    virtual rclcpp_action::GoalResponse _on_goal_received(const rclcpp_action::GoalUUID &uuid,
                                                          std::shared_ptr<const ActionGoal_t> goal)
    {
        if (!goal) {
            return rclcpp_action::GoalResponse::REJECT;
        }
        RDX_PERF_NODE_SCOPE(_perf_node_name());
#ifndef RDX_DISABLE_DEBUG
        auto start_time = std::chrono::high_resolution_clock::now();
#endif
#if !defined(RDX_DISABLE_DEBUG) || defined(RDX_ENABLE_PERF_PROFILE)
        const auto msg_uuid = ActionDataTrait_t::get_uuid(*goal);
#endif
#ifndef RDX_DISABLE_DEBUG
        const auto msg_uuid_str = boost::uuids::to_string(msg_uuid);
        const std::string log_prefix = "[msg_uuid=" + msg_uuid_str + "]";
#endif
        const bool is_ping = ActionDataTrait_t::get_control_signal_code(*goal) == ControlSignalCode::Ping;

#ifdef RDX_ENABLE_PERF_PROFILE
        ::redoxi_works::perf::PerfScope _rdx_perf_in_goal_rx(
            "in_goal_received",
            "-",
            ::redoxi_works::perf::to_uuid_array(msg_uuid),
            ::redoxi_works::perf::to_uuid_array(ActionDataTrait_t::get_source_task_metadata(*goal).source_task_id),
            ::redoxi_works::perf_detail::extract_goal_frame_num(*goal),
            ::redoxi_works::perf::to_uuid_array(to_boost_uuid(uuid)),
            get_num_buffered_requests());
#endif

        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} Goal received, is_ping={}", log_prefix, is_ping);

        // if not started, reject everything
        if (m_status != NodeStatusCode::STARTED) {
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} REJECTED, Port is not started", log_prefix);
            return rclcpp_action::GoalResponse::REJECT;
        }

        // handle ping signal
        if (is_ping) {
            bool has_room = false;
            {
                std::lock_guard<std::mutex> lock(m_queue_mutex);
                has_room = !m_aborting &&
                           (m_buffer_capacity <= 0 ||
                            static_cast<int64_t>(m_source_data_queue.size()) < m_buffer_capacity);
            }
            if (has_room) {
                return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
            } else {
                return rclcpp_action::GoalResponse::REJECT;
            }
        }

        // non ping, do the normal processing

        // notify user first
        if (m_on_goal_received_callback) {
            int ret = m_on_goal_received_callback(uuid, goal);
            if (ret != 0) {
                RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} REJECTED, User does not want to accept the goal", log_prefix);
                return rclcpp_action::GoalResponse::REJECT;
            }
        }

        // create source data
        auto source_data = std::make_shared<SourceData_t>();

        // must fill the following before pushing to the queue
        // otherwise, it may get dequeued by other threads and processed while the goal is not set
        source_data->set_goal(goal);
        source_data->set_goal_uuid(uuid);
        source_data->set_goal_handle_promise(std::make_shared<typename SourceData_t::GoalHandlePromise_t>());

#if RDX_ENABLE_INTER_PROCESS
        // Adopt independent consumer-PID POSIX SHM leases BEFORE enqueueing source_data
        // and BEFORE returning ACCEPT_AND_EXECUTE so expired/corrupt tokens are rejected cleanly.
        if (posix_shm::goal_has_posix_shm_tokens(*goal)) {
            std::vector<shared_memory::PosixShmFrameLease> adopted_leases;
            if (!posix_shm::adopt_goal_shm_leases(*goal, adopted_leases)) {
                RDX_LOG_WARN(m_node_logger, __func__, false,
                             "{}", "REJECTED goal carrying expired or invalid posix_shm token");
                if (m_on_goal_rejected_callback) {
                    m_on_goal_rejected_callback(uuid, goal);
                }
                return rclcpp_action::GoalResponse::REJECT;
            }
            if constexpr (requires { source_data->set_shm_leases(std::move(adopted_leases)); }) {
                source_data->set_shm_leases(std::move(adopted_leases));
            }
        }
#endif

        // can we push it to the queue?
        bool enqueued = false;
        [[maybe_unused]] int64_t queue_size_after = 0;
        {
            std::lock_guard<std::mutex> lock(m_queue_mutex);
            if (m_status.load(std::memory_order_acquire) == NodeStatusCode::STARTED &&
                !m_aborting &&
                (m_buffer_capacity <= 0 ||
                 static_cast<int64_t>(m_source_data_queue.size()) < m_buffer_capacity)) {
                m_source_data_queue.push_back(source_data);
                enqueued = true;
            }
            queue_size_after = static_cast<int64_t>(m_source_data_queue.size());
        }
#ifdef RDX_ENABLE_PERF_PROFILE
        _rdx_perf_in_goal_rx.set_extra(queue_size_after);
#endif
        if (enqueued) {
            // enqueued successfully, set the goal data, and bookkeep the promise
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} ACCEPTED, Goal enqueued, num goals in the queue={}", log_prefix, queue_size_after);

            // save to map
            auto key = to_boost_uuid(uuid);
#ifdef ASYNC_INPUT_PORT_USE_TBB_HASH_MAP
            SourceDataMap_t::accessor acc;
            bool inserted_as_new = m_source_data_map.insert(acc, key);
            if (!inserted_as_new) {
                RDX_RAISE_ERROR("[msg_uuid={}] Failed to insert goal to map", boost::uuids::to_string(ActionDataTrait_t::get_uuid(*goal)));
            }
            acc->second = source_data;
#else
            m_source_data_map->insert({key, source_data});
#endif

            // notify user
            if (m_on_goal_enqueued_callback) {
                m_on_goal_enqueued_callback(source_data);
            }

            // wake up one waiting blocking reader
            m_queue_cv.notify_one();

            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} ACCEPTED, Goal enqueued, waiting for goal handle", log_prefix);

#ifndef RDX_DISABLE_DEBUG
            auto end_time = std::chrono::high_resolution_clock::now();
            auto elapsed_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
            RDX_INFO_DEV(m_node_logger, __func__, true, "[msg_uuid={}] goal enqueue time: {} ms", boost::uuids::to_string(msg_uuid),
                         elapsed_time.count());
#endif

            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        } else {
            // failed to push to queue, reject the goal
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} REJECTED, Failed to enqueue goal", log_prefix);
            if (m_on_goal_rejected_callback) {
                m_on_goal_rejected_callback(uuid, goal);
            }

#ifndef RDX_DISABLE_DEBUG
            auto end_time = std::chrono::high_resolution_clock::now();
            auto elapsed_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
            RDX_INFO_DEV(m_node_logger, __func__, true, "[msg_uuid={}] goal enqueue time: {} ms", boost::uuids::to_string(msg_uuid),
                         elapsed_time.count());
#endif

            return rclcpp_action::GoalResponse::REJECT;
        }
    }

    //! Handle cancel request
    virtual rclcpp_action::CancelResponse _on_goal_cancel_request(std::shared_ptr<GoalHandle_t> goal_handle)
    {
        RDX_PERF_NODE_SCOPE(_perf_node_name());
#ifndef RDX_DISABLE_DEBUG
        const auto msg_uuid = ActionDataTrait_t::get_uuid(*goal_handle->get_goal());
        const auto msg_uuid_str = boost::uuids::to_string(msg_uuid);
        const std::string log_prefix = "[msg_uuid=" + msg_uuid_str + "]";
#endif
        const bool is_ping = ActionDataTrait_t::get_control_signal_code(*goal_handle->get_goal()) == ControlSignalCode::Ping;

        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} Cancel request received, is_ping={}", log_prefix, is_ping);

        if (is_ping) {
            // ping signal, do nothing
            goal_handle->canceled(m_ping_response);
            return rclcpp_action::CancelResponse::ACCEPT;
        }

        // notify user
        if (m_on_goal_cancel_request_callback) {
            int ret = m_on_goal_cancel_request_callback(goal_handle);
            if (ret != 0) {
                // user does not want to cancel the goal
                RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} REJECTED, User does not want to cancel the goal", log_prefix);
                return rclcpp_action::CancelResponse::REJECT;
            }
        }

        // signal the goal handle promise
        _resolve_source_data(goal_handle);

        // always accept cancel request
        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} CANCELLED, removed goal from map", log_prefix);
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    //! Handle accepted goal
    virtual void _on_goal_accepted(std::shared_ptr<GoalHandle_t> goal_handle)
    {
        RDX_PERF_NODE_SCOPE(_perf_node_name());
#ifndef RDX_DISABLE_DEBUG
        auto start_time = std::chrono::high_resolution_clock::now();
#endif
#if !defined(RDX_DISABLE_DEBUG) || defined(RDX_ENABLE_PERF_PROFILE)
        const auto msg_uuid = ActionDataTrait_t::get_uuid(*goal_handle->get_goal());
#endif
#ifndef RDX_DISABLE_DEBUG
        const auto msg_uuid_str = boost::uuids::to_string(msg_uuid);
        const std::string log_prefix = "[msg_uuid=" + msg_uuid_str + "]";
#endif
        const bool is_ping = ActionDataTrait_t::get_control_signal_code(*goal_handle->get_goal()) == ControlSignalCode::Ping;

#ifdef RDX_ENABLE_PERF_PROFILE
        const auto *_rdx_goal = goal_handle->get_goal().get();
        ::redoxi_works::perf::PerfScope _rdx_perf_in_goal_acc(
            "in_goal_accepted",
            "-",
            _rdx_goal ? ::redoxi_works::perf::to_uuid_array(msg_uuid) : std::array<uint8_t, 16>{},
            _rdx_goal ? ::redoxi_works::perf::to_uuid_array(ActionDataTrait_t::get_source_task_metadata(*_rdx_goal).source_task_id) : std::array<uint8_t, 16>{},
            _rdx_goal ? ::redoxi_works::perf_detail::extract_goal_frame_num(*_rdx_goal) : -1,
            ::redoxi_works::perf::to_uuid_array(to_boost_uuid(goal_handle->get_goal_id())));
#endif

        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} Goal accepted, is_ping={}", log_prefix, is_ping);
        if (is_ping) {
            // ping signal, do nothing
            // goal_handle->succeed(m_ping_response);
            // use abort to terminate the goal immediately
            goal_handle->abort(m_ping_response);
            return;
        }

        // notify user
        if (m_on_goal_accepted_callback) {
            m_on_goal_accepted_callback(goal_handle);
        }

        _resolve_source_data(goal_handle);

#ifndef RDX_DISABLE_DEBUG
        auto end_time = std::chrono::high_resolution_clock::now();
        auto elapsed_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
        RDX_INFO_DEV(m_node_logger, __func__, true, "[msg_uuid={}] goal accepted time: {} ms", boost::uuids::to_string(msg_uuid),
                     elapsed_time.count());
#endif

        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} ACCEPTED, goal promise set, removed goal from map", log_prefix);
    }

#ifndef ASYNC_INPUT_PORT_USE_TBB_HASH_MAP
    virtual void _resolve_source_data(std::shared_ptr<GoalHandle_t> goal_handle)
    {
        const auto key = to_boost_uuid(goal_handle->get_goal_id());
#ifndef RDX_DISABLE_DEBUG
        const auto key_str = boost::uuids::to_string(key);
        const std::string log_prefix = "[msg_uuid=" + key_str + "]";
#endif

        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID,
                      "{} Resolving goal handle", log_prefix);

        // lock the map
        auto locked_map = m_source_data_map.synchronize();

        // look for the goal in the map
        auto it = locked_map->find(key);
        if (it == locked_map->end()) {
            // may have been cancelled, just return
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} COMPLETED, though goal is not in the map", log_prefix);
            return;
        }

        // set the result
        auto p = it->second->get_goal_handle_promise();
        if (p) {
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} COMPLETED, setting promise to wake up waiting threads", log_prefix);
            try {
                p->set_value(goal_handle);
            } catch (const std::future_error &e) {
                if (e.code() != std::future_errc::promise_already_satisfied) {
                    throw; // rethrow if it's not the promise already satisfied error
                }
                // Otherwise, ignore the exception as the promise is already set
            }
        }

        // remove the goal from the map
        locked_map->erase(it);
        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} COMPLETED, num of unresolved goals={}", log_prefix, locked_map->size());
    }
#else
    virtual void _resolve_source_data(std::shared_ptr<GoalHandle_t> goal_handle)
    {
        // get from the map
        SourceDataMap_t::accessor acc;
        const auto key = to_boost_uuid(goal_handle->get_goal_id());
#ifndef RDX_DISABLE_DEBUG
        const auto key_str = boost::uuids::to_string(key);
        const std::string log_prefix = "[msg_uuid=" + key_str + "]";
#endif

        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID,
                      "{} Resolving goal handle", log_prefix);

        bool found = m_source_data_map.find(acc, key);
        if (!found) {
            // may have been cancelled, just return
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} COMPLETED, though goal is not in the map", log_prefix);
            return;
        }

        // set the result
        auto p = acc->second->get_goal_handle_promise();
        if (p) {
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} COMPLETED, setting promise to wake up waiting threads", log_prefix);
            try {
                p->set_value(goal_handle);
            } catch (const std::future_error &e) {
                if (e.code() != std::future_errc::promise_already_satisfied) {
                    throw; // rethrow if it's not the promise already satisfied error
                }
                // Otherwise, ignore the exception as the promise is already set
            }
        }

        // remove the goal from the map
        m_source_data_map.erase(acc);
        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} COMPLETED, num of unresolved goals={}", log_prefix, m_source_data_map.size());
    }
#endif

  protected:
    rclcpp::Node *m_parent_node = nullptr;
    rclcpp_lifecycle::LifecycleNode *m_parent_lifecycle_node = nullptr;
    rclcpp::Logger m_node_logger;
    std::shared_ptr<InitConfig_t> m_init_config;

    // the action server (nullptr when RDX_ENABLE_INTER_PROCESS == 0)
    typename rclcpp_action::Server<ActionType_t>::SharedPtr m_action_server;

    // canonical ROS-resolved action name
    std::string m_resolved_action_name;

#if RDX_ENABLE_INTRA_PROCESS
    // registered process-local endpoint handle
    std::shared_ptr<inproc::InProcActionEndpoint<ActionType_t>> m_inproc_endpoint;
#endif

#ifdef ASYNC_INPUT_PORT_USE_TBB_HASH_MAP
    // buffer map for storing source data, unordered
    using SourceDataMap_t = tbb::concurrent_hash_map<boost::uuids::uuid,
                                                     std::shared_ptr<SourceData_t>,
                                                     TbbBoostUuidHash>;
    SourceDataMap_t m_source_data_map{InitialSourceDataMapSize};
#else
    using SourceDataMap_t = boost::synchronized_value<std::map<boost::uuids::uuid, std::shared_ptr<SourceData_t>>>;
    SourceDataMap_t m_source_data_map;
#endif
    // queue for storing source data, ordered FIFO
    using SourceDataQueue_t = std::deque<std::shared_ptr<SourceData_t>>;
    mutable std::mutex m_queue_mutex;
    std::condition_variable m_queue_cv;
    SourceDataQueue_t m_source_data_queue;
    int64_t m_buffer_capacity{-1};
    bool m_aborting{false};


  protected:
    // callbacks, note that these callbacks do not receive ping signal

    //! Callback for goal received, return 0 if accepted, otherwise rejected
    std::function<int(const GoalUUID_t &, std::shared_ptr<const ActionGoal_t>)> m_on_goal_received_callback;

    //! Callback for goal enqueued
    //! This happens when the goal is accepted but goal handle is not created yet
    std::function<void(std::shared_ptr<SourceData_t>)> m_on_goal_enqueued_callback;

    //! Callback for goal rejection
    //! This happens when the goal is rejected by the port for any reason
    std::function<void(const GoalUUID_t &, std::shared_ptr<const ActionGoal_t>)> m_on_goal_rejected_callback;

    //! Callback for goal cancel request, return 0 if accepted, otherwise rejected
    std::function<int(std::shared_ptr<GoalHandle_t>)> m_on_goal_cancel_request_callback;

    //! Callback for goal accepted
    std::function<void(std::shared_ptr<GoalHandle_t>)> m_on_goal_accepted_callback;

  public:
    //! Set callback for goal received
    //! @param callback the callback function, return 0 if accepted, otherwise rejected
    void set_on_goal_received_callback(std::function<int(const GoalUUID_t &, std::shared_ptr<const ActionGoal_t>)> callback)
    {
        m_on_goal_received_callback = callback;
    }

    //! Set callback for goal enqueued
    void set_on_goal_enqueued_callback(std::function<void(std::shared_ptr<SourceData_t>)> callback)
    {
        m_on_goal_enqueued_callback = callback;
    }

    //! Set callback for goal rejection
    void set_on_goal_rejected_callback(std::function<void(const GoalUUID_t &, std::shared_ptr<const ActionGoal_t>)> callback)
    {
        m_on_goal_rejected_callback = callback;
    }

    //! Set callback for goal cancel request
    //! @param callback the callback function, return 0 if accepted, otherwise rejected
    void set_on_goal_cancel_request_callback(std::function<int(std::shared_ptr<GoalHandle_t>)> callback)
    {
        m_on_goal_cancel_request_callback = callback;
    }

    //! Set callback for goal accepted
    void set_on_goal_accepted_callback(std::function<void(std::shared_ptr<GoalHandle_t>)> callback)
    {
        m_on_goal_accepted_callback = callback;
    }

  private:
#ifdef RDX_ENABLE_PERF_PROFILE
    const char *_perf_node_name() const noexcept
    {
        if (m_parent_lifecycle_node) {
            return m_parent_lifecycle_node->get_name();
        }
        if (m_parent_node) {
            return m_parent_node->get_name();
        }
        return nullptr;
    }
#endif

    // cache ping response
    std::shared_ptr<ActionResult_t>
        m_ping_response;

    // status
    std::atomic<int> m_status = NodeStatusCode::BEFORE_INIT;
};


//! Concept to enforce a type to be convertible to AsyncActionInputPort
template <typename T>
concept AsyncActionInputPortConcept = requires(T a)
{
    {std::is_base_of_v<AsyncActionInputPort<typename T::MasterSpec_t>, T>};
};


} // namespace redoxi_works
