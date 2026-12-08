#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <atomic>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <tbb/concurrent_hash_map.h>
#include <tbb/concurrent_queue.h>
#include <boost/uuid/uuid_io.hpp>
#include <boost/thread/synchronized_value.hpp>

#include <redoxi_common_nodes/visibility_control.h>
#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <redoxi_common_nodes/async_action_port/input_port_concepts.hpp>
#include <redoxi_common_nodes/async_action_port/AsyncActionInputTypes.hpp>
#include <redoxi_common_cpp/redoxi_tbb_util.hpp>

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

    virtual ~AsyncActionInputPort() noexcept = default;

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

        // create the action server
        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "Creating action server [{}]", action_name);

        // override the default result timeout, otherwise there may be too many pending goals
        rcl_action_server_options_t server_options = rcl_action_server_get_default_options();
        std::chrono::nanoseconds timeout_ns = m_init_config->get_goal_result_expire_time();
        server_options.result_timeout.nanoseconds = timeout_ns.count();

        if (m_parent_node) {
            m_action_server = rclcpp_action::create_server<ActionType_t>(
                m_parent_node, action_name,
                std::bind(&AsyncActionInputPort::_on_goal_received, this, std::placeholders::_1, std::placeholders::_2),
                std::bind(&AsyncActionInputPort::_on_goal_cancel_request, this, std::placeholders::_1),
                std::bind(&AsyncActionInputPort::_on_goal_accepted, this, std::placeholders::_1),
                server_options);
        } else if (m_parent_lifecycle_node) {
            m_action_server = rclcpp_action::create_server<ActionType_t>(
                m_parent_lifecycle_node, action_name,
                std::bind(&AsyncActionInputPort::_on_goal_received, this, std::placeholders::_1, std::placeholders::_2),
                std::bind(&AsyncActionInputPort::_on_goal_cancel_request, this, std::placeholders::_1),
                std::bind(&AsyncActionInputPort::_on_goal_accepted, this, std::placeholders::_1),
                server_options);
        } else {
            RDX_RAISE_ERROR("[{}] No parent node or lifecycle node can be used (all nullptr)", __func__);
            return -1;
        }

        // initialize the queue
        int64_t buffer_capacity = m_init_config->get_buffer_capacity();
        if (buffer_capacity > 0) {
            m_source_data_queue.set_capacity(buffer_capacity);
        }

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

        // state transition: STOPPED -> STARTED
        _set_status(NodeStatusCode::STARTED);

        return 0;
    }

    //! Stop the port, state transition: STARTED -> STOPPED
    //! @note the port will reject all goals, but previously accepted goals will still be processed
    //! @return 0 if success, otherwise error
    int stop() override
    {
        // already stopped?
        if (m_status == NodeStatusCode::STOPPED) {
            return 0;
        }

        // assert status must be started
        if (m_status != NodeStatusCode::STARTED) {
            RDX_RAISE_ERROR("[{}] Port is not in the correct status, got {}", __func__, NodeStatusCodeToString(m_status));
        }

        // reset the queue
        _reset_queue();

        // state transition: STARTED -> STOPPED
        _set_status(NodeStatusCode::STOPPED);
        return 0;
    }

    //! Set the buffer size, negative value means unbounded
    //! @note you should only call this when stopped
    void set_buffer_capacity(int64_t size)
    {
        // assert status must be stopped
        if (m_status != NodeStatusCode::STOPPED) {
            RDX_RAISE_ERROR("[{}] Port is not in the correct status, got {}", __func__, NodeStatusCodeToString(m_status));
        }

        m_source_data_queue.set_capacity(size);
    }

    //! Get the buffer capacity
    int64_t get_buffer_capacity() const
    {
        return m_source_data_queue.capacity();
    }

    //! Get the number of buffered requests
    int64_t get_num_buffered_requests() const
    {
        return m_source_data_queue.size();
    }

    //! try pop a source data from the queue, return nullptr if no data
    std::shared_ptr<SourceData_t> try_pop_source_data()
    {
        std::shared_ptr<SourceData_t> data;
        bool success = m_source_data_queue.try_pop(data);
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

    //! pop a source data and wait until one is available
    std::shared_ptr<SourceData_t> pop_source_data()
    {
        std::shared_ptr<SourceData_t> data;
        m_source_data_queue.pop(data);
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

    //! Get the action server for custom usage
    auto get_action_server() const
    {
        return m_action_server;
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
        // wake up all waiting threads
        m_source_data_queue.abort();

        // pop all data at once until the queue is empty
        std::shared_ptr<SourceData_t> data;
        while (m_source_data_queue.try_pop(data)) {
        }
    }

    //! Set the status
    void _set_status(int status)
    {
        m_status = status;
    }

    //! Handle goal received
    virtual rclcpp_action::GoalResponse _on_goal_received(const rclcpp_action::GoalUUID &uuid,
                                                          std::shared_ptr<const ActionGoal_t> goal)
    {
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
            static_cast<int64_t>(m_source_data_queue.size()));
#endif

        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} Goal received, is_ping={}", log_prefix, is_ping);

        // if not started, reject everything
        if (m_status != NodeStatusCode::STARTED) {
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} REJECTED, Port is not started", log_prefix);
            return rclcpp_action::GoalResponse::REJECT;
        }

        // handle ping signal
        if (is_ping) {
            bool has_room = m_source_data_queue.size() < m_source_data_queue.capacity();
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

        // can we push it to the queue?
        bool enqueued = m_source_data_queue.try_push(source_data);
#ifdef RDX_ENABLE_PERF_PROFILE
        _rdx_perf_in_goal_rx.set_extra(static_cast<int64_t>(m_source_data_queue.size()));
#endif
        if (enqueued) {
            // enqueued successfully, set the goal data, and bookkeep the promise
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{} ACCEPTED, Goal enqueued, num goals in the queue={}", log_prefix, m_source_data_queue.size());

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

    // the action server
    typename rclcpp_action::Server<ActionType_t>::SharedPtr m_action_server;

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
    // queue for storing source data, ordered
    using SourceDataQueue_t = tbb::concurrent_bounded_queue<std::shared_ptr<SourceData_t>>;
    SourceDataQueue_t m_source_data_queue;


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
