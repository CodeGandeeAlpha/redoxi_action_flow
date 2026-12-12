#pragma once

#include <array>
#include <cstdint>
#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <redoxi_common_nodes/redoxi_common_nodes.hpp>
#include <redoxi_common_nodes/async_action_port/AsyncActionInputPort.hpp>
#include <redoxi_common_nodes/async_action_port/AsyncActionOutputPort.hpp>
// #include <redoxi_common_nodes/image_ports/AsyncImageInputPort.hpp>
// #include <redoxi_common_nodes/image_ports/AsyncImageOutputPort.hpp>
#include <tbb/concurrent_queue.h>

namespace redoxi_works::port_handlers
{
// using InputPortSpecType = redoxi_works::image_ports::types::ImageActionInputPortSpec;
// using OutputPortSpecType = redoxi_works::image_ports::types::ImageActionOutputPortSpec;

// struct ResourceTokenType {
// };

template <input_port_types::AsyncActionInputPortSpecConcept InputPortSpecType,
          output_port_types::AsyncActionOutputPortSpecConcept OutputPortSpecType,
          ResourceTokenConcept ResourceTokenType = DummyResourceToken>
class PullProcessSendHandler
{
  public:
    using InitConfig_t = PullProcessSendHandlerConfig;
    using ResourceToken_t = ResourceTokenType;
    using ResourceTokenQueue_t = tbb::concurrent_bounded_queue<ResourceToken_t>;

    using InputPortSpec_t = InputPortSpecType;
    using InputPort_t = AsyncActionInputPort<InputPortSpec_t>;
    using InputAction_t = typename InputPortSpec_t::ActionType_t;
    using InputActionResult_t = typename InputAction_t::Result;
    using InputSourceData_t = typename InputPort_t::SourceData_t;
    using InputGoalHandle_t = typename InputSourceData_t::GoalHandle_t;
    using InputActionDataTrait_t = typename InputPortSpec_t::ActionDataTrait_t;

    using OutputPortSpec_t = OutputPortSpecType;
    using OutputPort_t = AsyncActionOutputPort<OutputPortSpec_t>;
    using OutputSourceData_t = typename OutputPort_t::SourceData_t;
    using OutputRequest_t = typename OutputPort_t::DeliveryRequest_t;
    using OutputDeliveryPolicy_t = typename OutputPort_t::DeliveryPolicy_t;

    enum class ProcessResult {
        Success = 0,
        NoData = 1,
        NoResourceToken = 2,
        FailedToSend = 3,
        Error = -1,
    };

  public:
    PullProcessSendHandler() = default;
    virtual ~PullProcessSendHandler() = default;
    void init(
        InputPort_t *input_port,
        OutputPort_t *output_port,
        ResourceTokenQueue_t *resource_token_queue,
        std::shared_ptr<PullProcessSendHandlerConfig> config,
        std::optional<OutputDeliveryPolicy_t> output_enqueue_policy = std::nullopt)
    {
        m_resource_token_queue = resource_token_queue;
        m_input_port = input_port;
        m_output_port = output_port;
        m_output_enqueue_policy = output_enqueue_policy;
        m_config = config;
    }

    // get data from input port, process it, and send to output port
    // return 0 if success, -1 if failed
    virtual ProcessResult process_and_send()
    {
        if (!m_input_port) {
            return ProcessResult::NoData;
        }

        // RDX_INFO_DEV(nullptr, __func__, true, "{}", "Trying to get input data");
        // get data from input port
        std::shared_ptr<InputSourceData_t> input_data;
        if (m_config->block_input_reading) {
            input_data = m_input_port->pop_source_data();
        } else {
            input_data = m_input_port->try_pop_source_data();
        }
        if (!input_data) {
            // RDX_INFO_DEV(nullptr, __func__, true, "{}", "No input data");
            return ProcessResult::NoData;
        }

        // get goal handle
#ifdef RDX_ENABLE_PERF_PROFILE
        const auto *_rdx_goal_ptr = input_data->get_goal();
        const auto _rdx_msg_uuid = _rdx_goal_ptr ? ::redoxi_works::perf::to_uuid_array(InputActionDataTrait_t::get_uuid(*_rdx_goal_ptr))
                                                 : std::array<uint8_t, 16>{};
        const auto _rdx_task_id = _rdx_goal_ptr ? ::redoxi_works::perf::to_uuid_array(InputActionDataTrait_t::get_source_task_metadata(*_rdx_goal_ptr).source_task_id)
                                                : std::array<uint8_t, 16>{};
        const int64_t _rdx_frame_num = _rdx_goal_ptr ? ::redoxi_works::perf_detail::extract_goal_frame_num(*_rdx_goal_ptr) : -1;
        const auto _rdx_goal_uuid = ::redoxi_works::perf::to_uuid_array(to_boost_uuid(input_data->get_goal_uuid()));
        RDX_PERF_CTX_SCOPE(_rdx_msg_uuid, _rdx_task_id, _rdx_frame_num, _rdx_goal_uuid);
        std::shared_ptr<InputGoalHandle_t> goal_handle;
        {
            RDX_PERF_SCOPE("in_goal_handle_wait");
            goal_handle = input_data->get_goal_handle();
        }
#else
        auto goal_handle = input_data->get_goal_handle();
#endif
        if (!goal_handle) {
            RDX_INFO_DEV(nullptr, __func__, true, "{}", "Goal handle not found");
            // goal handle is not found, which means the goal is not accepted, should not happen
            return ProcessResult::Error;
        }
        auto source_signal_code = InputActionDataTrait_t::get_control_signal_code(*input_data->get_goal());
        auto msg_uuid = InputActionDataTrait_t::get_uuid(*input_data->get_goal());
        auto task_metadata = InputActionDataTrait_t::get_source_task_metadata(*input_data->get_goal());
#ifndef RDX_DISABLE_DEBUG
        auto msg_uuid_str = UUIDTrait::to_string(msg_uuid);
        auto task_uuid = task_metadata.source_task_id;
        RDX_INFO_DEV(nullptr, __func__, true, "[msg_uuid={}][task={}] Got goal handle, signal code={}",
                     msg_uuid_str, UUIDTrait::to_string(task_uuid), control_signal_code_to_string(source_signal_code));
#endif

        // get resource token
        ResourceToken_t resource_token;
        bool got_resource_token = true;
        if (m_resource_token_queue) {
            if (m_config->block_resource_acquisition) {
                m_resource_token_queue->pop(resource_token);
                got_resource_token = true;
            } else {
                got_resource_token = m_resource_token_queue->try_pop(resource_token);
            }
            if (!got_resource_token) {
                RDX_INFO_DEV(nullptr, __func__, true, "[msg_uuid={}] No resource token", msg_uuid_str);
                // notify the user that no resource token is available
                if (on_resource_token_not_available) {
                    on_resource_token_not_available(input_data);
                }
                return ProcessResult::NoResourceToken;
            }
            RDX_INFO_DEV(nullptr, __func__, true, "[msg_uuid={}] Got resource token", msg_uuid_str);
        }

#ifndef RDX_DISABLE_DEBUG
        auto release_token = [this, msg_uuid_str](ResourceToken_t &token) {
#else
        auto release_token = [this](ResourceToken_t &token) {
#endif
            bool do_release = true;
            if (on_release_resource_token) {
                do_release = on_release_resource_token(token) == 0;
            }
            if (do_release && m_resource_token_queue) {
                RDX_INFO_DEV(nullptr, __func__, true, "[msg_uuid={}] Releasing resource token", msg_uuid_str);
                m_resource_token_queue->push(token);
            } else {
                RDX_INFO_DEV(nullptr, __func__, true, "[msg_uuid={}] User handled resource token, not releasing it", msg_uuid_str);
            }
        };

        // work on the input data
        OutputRequest_t output_request;
        auto enqueue_policy = m_output_enqueue_policy;

        // pass along the source task metadata
        output_request.set_source_task_metadata(task_metadata);

        // get the delivery policy from the output request
        // if not set, use the default one
        // this is used for reliably sending special control signal, in other cases we will leave the user-defined policy unchanged
        if (source_signal_code != ControlSignalCode::Normal && source_signal_code != ControlSignalCode::Ping) {
            // special control signal must be delivered reliably
            RDX_INFO_DEV(nullptr, __func__, true, "[msg_uuid={}] Special control signal ({}), must be delivered reliably",
                         msg_uuid_str, control_signal_code_to_string(source_signal_code));

            // make sure enqueue policy is reliable
            if (!enqueue_policy.has_value()) {
                enqueue_policy = OutputDeliveryPolicy_t();
            }
            enqueue_policy->set_precondition(DeliveryPrecondition::NoPrecondition);
            enqueue_policy->set_drop_strategy(DropStrategy::NoDrop);

            // make sure request policy is reliable
            // FIXME: downstream policy timing settings is ignored here, should we care?
            output_request.make_reliable();
        }

        auto action_result = std::make_shared<InputActionResult_t>();
        if (on_process_input_data) {
            RDX_INFO_DEV(nullptr, __func__, true, "[msg_uuid={}] Processing input data", msg_uuid_str);
            int process_result = on_process_input_data(&output_request,
                                                       &enqueue_policy,
                                                       action_result.get(),
                                                       input_data,
                                                       resource_token);
            if (process_result != 0) {
                RDX_INFO_DEV(nullptr, __func__, true, "[msg_uuid={}] Processing input data failed, releasing resource token", msg_uuid_str);
                release_token(resource_token);
                try {
                    // Always transition the goal out of EXECUTING even when !rclcpp::ok() so
                    // ROS 2 Humble's ~ServerGoalHandle() does not throw RCLError and std::terminate().
                    RDX_PERF_SCOPE("in_goal_reply");
                    goal_handle->abort(action_result);
                } catch (const std::exception &e) {
                    if (rclcpp::ok()) {
#ifndef RDX_DISABLE_DEBUG
                        RDX_LOG_ERROR(nullptr, __func__, true, "[msg_uuid={}] Failed to mark goal as aborted: {}", msg_uuid_str, e.what());
#else
                        RDX_LOG_ERROR(nullptr, __func__, true, "[msg_uuid={}] Failed to mark goal as aborted: {}", UUIDTrait::to_string(msg_uuid), e.what());
#endif
                    }
                }
                return ProcessResult::Error;
            }
        }

        // notify the user that input data is processed
        if (on_input_data_processed) {
            on_input_data_processed(output_request, resource_token);
        }

        // send data to output port
        if (m_output_port) {
            RDX_INFO_DEV(nullptr, __func__, true, "[msg_uuid={}] Sending data to output port", msg_uuid_str);
            bool sent = false;
            if (enqueue_policy.has_value()) {
                sent = m_output_port->push_request(output_request, *enqueue_policy);
            } else {
                sent = m_output_port->try_push_request(output_request);
            }
            if (!sent) {
                if (on_output_request_failed) {
                    on_output_request_failed(output_request);
                }
                RDX_INFO_DEV(nullptr, __func__, true, "[msg_uuid={}] Failed to send data to output port, releasing resource token", msg_uuid_str);
                release_token(resource_token);
                try {
                    // Always transition the goal out of EXECUTING even when !rclcpp::ok() so
                    // ROS 2 Humble's ~ServerGoalHandle() does not throw RCLError and std::terminate().
                    RDX_PERF_SCOPE("in_goal_reply");
                    goal_handle->succeed(action_result);
                } catch (const std::exception &e) {
                    if (rclcpp::ok()) {
#ifndef RDX_DISABLE_DEBUG
                        RDX_LOG_ERROR(nullptr, __func__, true, "[msg_uuid={}] Failed to mark goal as success: {}", msg_uuid_str, e.what());
#else
                        RDX_LOG_ERROR(nullptr, __func__, true, "[msg_uuid={}] Failed to mark goal as success: {}", UUIDTrait::to_string(msg_uuid), e.what());
#endif
                        return ProcessResult::Error;
                    }
                }
                return ProcessResult::FailedToSend;
            } else {
                RDX_INFO_DEV(nullptr, __func__, true, "[msg_uuid={}] Sent data to output port", msg_uuid_str);
            }
        }

        // ok, return resource token
        RDX_INFO_DEV(nullptr, __func__, true, "[msg_uuid={}] Returning resource token", msg_uuid_str);
        release_token(resource_token);

        // done
        RDX_INFO_DEV(nullptr, __func__, true, "[msg_uuid={}] Done, marking goal as success", msg_uuid_str);
        try {
            // Always transition the goal out of EXECUTING even when !rclcpp::ok() so
            // ROS 2 Humble's ~ServerGoalHandle() does not throw RCLError and std::terminate().
            RDX_PERF_SCOPE("in_goal_reply");
            goal_handle->succeed(action_result);
        } catch (const std::exception &e) {
            if (rclcpp::ok()) {
#ifndef RDX_DISABLE_DEBUG
                RDX_LOG_ERROR(nullptr, __func__, true, "[msg_uuid={}] Failed to mark goal as success: {}", msg_uuid_str, e.what());
#else
                RDX_LOG_ERROR(nullptr, __func__, true, "[msg_uuid={}] Failed to mark goal as success: {}", UUIDTrait::to_string(msg_uuid), e.what());
#endif
                return ProcessResult::Error;
            }
        }
        return ProcessResult::Success;
    }

  public:
    //! Alias for callback when processing input data
    /**
     * @brief Callback type for processing input data.
     *
     * @param output_request Pointer to the output request, modify it to change the request content.
     * @param output_enqueue_policy Optional output enqueue policy, used to push request to output port.
     * It is a copy of what you put in init(), any modification will only affect this request.
     * @param action_result Pointer to the action result, modify it to change the result content.
     * @param source_data Shared pointer to the input source data.
     * @param resource_token Reference to the resource token.
     * @return int Status code indicating success or failure.
     */
    using OnProcessInputDataCallback_t = std::function<int(OutputRequest_t *output_request,
                                                           std::optional<OutputDeliveryPolicy_t> *output_enqueue_policy,
                                                           InputActionResult_t *action_result,
                                                           std::shared_ptr<const InputSourceData_t> source_data,
                                                           ResourceToken_t &resource_token)>;
    OnProcessInputDataCallback_t on_process_input_data;

    /** @brief Release request-owned state when the prepared output cannot be enqueued. */
    std::function<void(const OutputRequest_t &)> on_output_request_failed;

    //! Alias for callback when input data is processed
    using OnInputDataProcessedCallback_t = std::function<void(OutputRequest_t &request,
                                                              ResourceToken_t &resource_token)>;
    OnInputDataProcessedCallback_t on_input_data_processed;

    //! Alias for callback when no resource token is available
    using OnResourceTokenNotAvailableCallback_t = std::function<void(std::shared_ptr<const InputSourceData_t> source_data)>;
    OnResourceTokenNotAvailableCallback_t on_resource_token_not_available;

    //! Alias for callback before releasing resource token
    //! Return 0 if success, resource token will be released,
    //! return -1 if failed, resource token will not be released, you handle it yourself
    using OnReleaseResourceTokenCallback_t = std::function<int(ResourceToken_t &resource_token)>;
    OnReleaseResourceTokenCallback_t on_release_resource_token;


  private:
    ResourceTokenQueue_t *m_resource_token_queue = nullptr;
    InputPort_t *m_input_port = nullptr;
    OutputPort_t *m_output_port = nullptr;
    std::optional<OutputDeliveryPolicy_t> m_output_enqueue_policy;
    std::shared_ptr<PullProcessSendHandlerConfig> m_config = nullptr;
};


} // namespace redoxi_works::port_handlers
