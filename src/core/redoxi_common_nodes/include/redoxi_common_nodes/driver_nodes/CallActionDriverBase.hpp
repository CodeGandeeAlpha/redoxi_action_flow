#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <json_struct/json_struct.h>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <typeinfo>
#include <utility>
#include <variant>
#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <redoxi_common_cpp/image_proc/frame_payload_utils.hpp>
#include <redoxi_common_cpp/inproc/InProcFrameStore.hpp>
#include <redoxi_common_cpp/inproc/inproc_token_utils.hpp>
#if RDX_ENABLE_INTER_PROCESS
#include <redoxi_shared_memory/PosixShmManager.hpp>
#include <redoxi_common_cpp/posix_shm/PosixShmLeaseScope.hpp>
#include <redoxi_common_cpp/posix_shm/posix_shm_token_utils.hpp>
#endif
#include <redoxi_common_nodes/visibility_control.h>
#include <redoxi_common_nodes/base_nodes/OpenCloseNode.hpp>
#include <redoxi_common_nodes/driver_nodes/OrderedCompletionBuffer.hpp>
#include <redoxi_common_nodes/port_handlers/PullProcessSendHandler.hpp>
#include <redoxi_common_nodes/image_ports/AsyncImageInputPort.hpp>
#include <redoxi_common_nodes/detection_ports/DetectionRequestOutputPort.hpp>
#include <redoxi_common_nodes/detection_ports/DetectionResponseOutputPort.hpp>


namespace redoxi_works::common_nodes::drivers
{

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
struct CallActionDriverInitConfig;

template <AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
struct CallActionDriverRuntimeConfig;

/*
 * CallActionDriverBase is a base class for driver nodes that call an action server to process requests.
 * It provides a framework for setting up the input port, callee port, and output port,
 * as well as defining the callbacks for processing input requests and callee results.
 * It can also be used as a standalone node, using callback functions to execute the processing.
 */
template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
class CallActionDriverBase : public OpenCloseNode
{
  public:
    using InitConfig_t = CallActionDriverInitConfig<InputPortType, CalleeRequestPortType, OutputPortType>;
    using RuntimeConfig_t = CallActionDriverRuntimeConfig<CalleeRequestPortType, OutputPortType>;

    using BaseNode_t = OpenCloseNode;
    using BaseInitConfig_t = BaseNode_t::InitConfig_t;
    using BaseRuntimeConfig_t = BaseNode_t::RuntimeConfig_t;
    using BaseNode_t::BaseNode_t;

    /**
     * @brief Destructor ensuring step and ordered-emitter threads join before ports are destroyed.
     */
    virtual ~CallActionDriverBase() noexcept;

  public:
    //! types of the input port of this node, which accepts incoming requests
    struct InputTypes {
        using InputPortSpec_t = typename InputPortType::MasterSpec_t;
        using InputPort_t = InputPortType;
        using Action_t = typename InputPortSpec_t::ActionType_t;
        using ActionDataTrait_t = typename InputPortSpec_t::ActionDataTrait_t;
        using ActionGoal_t = typename Action_t::Goal;
        using ActionResult_t = typename Action_t::Result;
        using SourceData_t = typename InputPortSpec_t::ReceiveSourceData_t;
    };

    //! Types for the callee, that is, the node with action server that processes the request
    struct CalleeTypes {
        using RequestOutputPort_t = CalleeRequestPortType;
        using RequestOutputPortSpec_t = typename RequestOutputPort_t::MasterSpec_t;
        using RequestOutputSourceData_t = typename RequestOutputPort_t::SourceData_t;
        using RequestOutputRequest_t = typename RequestOutputPort_t::DeliveryRequest_t;
        using RequestOutputAction_t = typename RequestOutputPortSpec_t::ActionType_t;
        using RequestOutputActionDataTrait_t = typename RequestOutputPortSpec_t::ActionDataTrait_t;
        using RequestOutputActionGoal_t = typename RequestOutputAction_t::Goal;
        using RequestOutputActionResult_t = typename RequestOutputAction_t::Result;
        using RequestOutputDeliveryPolicy_t = typename RequestOutputPort_t::DeliveryPolicy_t;
        using Downstream_t = typename RequestOutputPort_t::Downstream_t;
    };

    //! types of the output port of this node, which sends out actions to downstream nodes
    struct OutputTypes {
        using OutputPort_t = OutputPortType;
        using OutputPortSpec_t = typename OutputPort_t::MasterSpec_t;
        using OutputSourceData_t = typename OutputPort_t::SourceData_t;
        using OutputRequest_t = typename OutputPort_t::DeliveryRequest_t;
        using OutputAction_t = typename OutputPortSpec_t::ActionType_t;
        using OutputActionDataTrait_t = typename OutputPortSpec_t::ActionDataTrait_t;
        using OutputActionGoal_t = typename OutputAction_t::Goal;
        using OutputActionResult_t = typename OutputAction_t::Result;
        using OutputDeliveryPolicy_t = typename OutputPort_t::DeliveryPolicy_t;
    };

    using InputRequestHandler_t =
        port_handlers::PullProcessSendHandler<typename InputTypes::InputPortSpec_t,
                                              typename CalleeTypes::RequestOutputPortSpec_t>;

    //! Type alias for the data-processing callback of the input port handler
    using OnProcessInputRequestCallback_t = std::function<int(typename CalleeTypes::RequestOutputRequest_t *,
                                                              std::optional<typename CalleeTypes::RequestOutputDeliveryPolicy_t> *,
                                                              typename InputTypes::ActionResult_t *,
                                                              std::shared_ptr<const typename InputTypes::SourceData_t>,
                                                              typename InputRequestHandler_t::ResourceToken_t &)>;

    //! user defined callback for processing input request, called after the internal processing is done
    OnProcessInputRequestCallback_t on_process_input_request;

    //! Type alias for creating output request after receiving result from the callee
    using OnProcessCalleeResultCallback_t = std::function<int(typename OutputTypes::OutputRequest_t *,
                                                              typename OutputTypes::OutputDeliveryPolicy_t *,
                                                              std::shared_ptr<const typename CalleeTypes::RequestOutputActionResult_t>,
                                                              const typename CalleeTypes::RequestOutputRequest_t &,
                                                              const typename CalleeTypes::Downstream_t &)>;

    //! user defined callback for processing callee result, called after the internal processing is done
    OnProcessCalleeResultCallback_t on_process_callee_result;

  protected:
    int _open() override;
    int _close() override;
    int _start() override;
    int _stop() override;
    void _step() override;
    void _on_before_stop_step_thread() override;
    int _update_init_config(std::shared_ptr<BaseInitConfig_t> init_config) override;
    int _update_runtime_config(std::shared_ptr<BaseRuntimeConfig_t> runtime_config) override;

    DEFAULT_CONFIG_LOADER_IMPL(InitConfig_t, RuntimeConfig_t);

    /**
     * @brief After the request is received from the input port, process it
     * @details This is the data-processing callback of the input port handler
     * @param[out] out_callee_request The request to be sent to the callee,
     *        with the meta info (e.g., signal code, task metadata, etc) copied from source data
     * @param[out] out_callee_enqueue_policy The delivery policy for the callee request,
     *        already set to handle special signal code correctly
     * @param[out] out_upstream_result The result to be sent back upstream
     * @param[in] source_data The source data received from upstream
     * @param[in] resource_token Resource token for accessing shared resources
     * @return 0 on success, non-zero on failure
     */
    virtual int _on_process_input_request(typename CalleeTypes::RequestOutputRequest_t *out_callee_request,
                                          std::optional<typename CalleeTypes::RequestOutputDeliveryPolicy_t> *out_callee_enqueue_policy,
                                          typename InputTypes::ActionResult_t *out_upstream_result,
                                          std::shared_ptr<const typename InputTypes::SourceData_t> source_data,
                                          typename InputRequestHandler_t::ResourceToken_t &resource_token);

    /**
     * @brief After receiving result from callee, create output request for sending to output port
     * @details You can also modify the output request enqueue policy here, or just leave it unchanged
     * @param[out] out_downstream_request The output request to be sent downstream, with the meta info copied from callee request
     * @param[out] out_downstream_enqueue_policy The delivery policy for the output request, already set to handle special signal code correctly
     * @param[in] callee_result The result received from the callee
     * @param[in] callee_request The original request sent to the callee
     * @param[in] downstream The downstream information
     * @return 0 on success, non-zero on failure
     */
    virtual int _on_process_callee_result(typename OutputTypes::OutputRequest_t *out_downstream_request,
                                          typename OutputTypes::OutputDeliveryPolicy_t *out_downstream_enqueue_policy,
                                          std::shared_ptr<const typename CalleeTypes::RequestOutputActionResult_t> callee_result,
                                          const typename CalleeTypes::RequestOutputRequest_t &callee_request,
                                          const typename CalleeTypes::Downstream_t &downstream);

    /** @brief Release request-owned state when dispatch or callee execution fails or is canceled. */
    virtual void _on_callee_request_failed(const typename CalleeTypes::RequestOutputRequest_t &) noexcept {}

    /** @brief Disable asynchronous failure callbacks before derived state is destroyed. */
    void _disable_callee_failure_callbacks() noexcept
    {
        std::lock_guard<std::mutex> lock(m_failure_callback_state->mutex);
        m_failure_callback_state->owner = nullptr;
    }

  protected:
    // for accepting incoming requests
    std::shared_ptr<typename InputTypes::InputPort_t> m_input_port;
    // for sending out actions
    std::shared_ptr<typename OutputTypes::OutputPort_t> m_output_port;
    // for sending requests to the callee
    std::shared_ptr<typename CalleeTypes::RequestOutputPort_t> m_callee_port;
    // for doing the work of pulling input and send it to callee
    std::shared_ptr<InputRequestHandler_t> m_input_request_handler;

  private:
    struct FailureCallbackState {
        std::mutex mutex;
        CallActionDriverBase *owner;
        explicit FailureCallbackState(CallActionDriverBase *value) : owner(value) {}
    };
    std::shared_ptr<FailureCallbackState> m_failure_callback_state =
        std::make_shared<FailureCallbackState>(this);

    using CalleeWrappedResult_t =
        typename rclcpp_action::ClientGoalHandle<typename CalleeTypes::RequestOutputAction_t>::WrappedResult;

    struct OrderedCalleeCompletion {
        CalleeWrappedResult_t wrapped_result;
        typename CalleeTypes::RequestOutputRequest_t callee_request;
        typename CalleeTypes::Downstream_t downstream;
#if RDX_ENABLE_INTRA_PROCESS
        std::vector<inproc::InProcFrameLease> frame_leases;
#endif
#if RDX_ENABLE_INTER_PROCESS
        std::vector<shared_memory::PosixShmFrameLease> shm_leases;
#endif
#ifdef RDX_ENABLE_PERF_PROFILE
        int64_t roundtrip_start_ns{0};
        int64_t sent_ack_ns{0};
        int64_t result_recv_ns{0};
        std::array<uint8_t, 16> msg_uuid{};
        std::array<uint8_t, 16> task_id{};
        int64_t frame_num{-1};
        std::array<uint8_t, 16> goal_uuid{};
#endif
    };

    using OrderedBuffer_t = OrderedCompletionBuffer<OrderedCalleeCompletion>;

    struct ConcurrentDispatchSlot {
        std::shared_ptr<OrderedBuffer_t> ordered_buffer;
        uint64_t seq{0};
        std::atomic<bool> resolved{false};
        typename CalleeTypes::RequestOutputRequest_t callee_request;
        typename CalleeTypes::Downstream_t downstream;
#if RDX_ENABLE_INTRA_PROCESS
        std::vector<inproc::InProcFrameLease> frame_leases;
#endif
#if RDX_ENABLE_INTER_PROCESS
        std::vector<shared_memory::PosixShmFrameLease> shm_leases;
#endif
#ifdef RDX_ENABLE_PERF_PROFILE
        int64_t roundtrip_start_ns{0};
        std::atomic<int64_t> sent_ack_ns{0};
        std::array<uint8_t, 16> msg_uuid{};
        std::array<uint8_t, 16> task_id{};
        int64_t frame_num{-1};
#endif

        ~ConcurrentDispatchSlot()
        {
            if (ordered_buffer && !resolved.exchange(true, std::memory_order_acq_rel)) {
                ordered_buffer->fail(seq);
            }
        }
    };

    //! Clone a callee request for the completion slot without copying bulk pixels when output detaches.
    static typename CalleeTypes::RequestOutputRequest_t
        _clone_callee_request_for_slot(const typename CalleeTypes::RequestOutputRequest_t &src,
                                       bool need_frame_payload)
    {
        if (!need_frame_payload) {
            if constexpr (requires(const typename CalleeTypes::RequestOutputSourceData_t &s,
                                   typename CalleeTypes::RequestOutputSourceData_t &d) {
                              std::holds_alternative<redoxi_public_msgs::msg::Frame>(s.get_primary_frame().data);
                              d.get_primary_frame().from_frame_msg(
                                  std::declval<const redoxi_public_msgs::msg::Frame &>());
                              d.set_uuid(s.get_uuid());
                          }) {
                typename CalleeTypes::RequestOutputRequest_t dst;
                dst.copy_meta_info_from(src);
                if (const auto *policy = src.get_delivery_policy()) {
                    dst.set_delivery_policy(*policy);
                }
                if constexpr (requires { dst.auxiliary_data = src.auxiliary_data; }) {
                    dst.auxiliary_data = src.auxiliary_data;
                }

                const auto &src_data = src.get_source_data();
                auto &dst_data = dst.get_source_data();
                dst_data.set_uuid(src_data.get_uuid());
                if constexpr (requires { dst_data.auxiliary_data = src_data.auxiliary_data; }) {
                    dst_data.auxiliary_data = src_data.auxiliary_data;
                }

                auto copy_detached_fwm = [](const auto &src_fwm, auto &dst_fwm) {
                    using FrameMsg_t = redoxi_public_msgs::msg::Frame;
                    FrameMsg_t detached;
                    if (std::holds_alternative<FrameMsg_t>(src_fwm.data)) {
                        image_utils::copy_frame_without_payload(std::get<FrameMsg_t>(src_fwm.data), detached);
                    } else {
                        detached.metadata = src_fwm.get_metadata();
                        image_utils::detach_frame_payload(detached);
                    }
                    dst_fwm.from_frame_msg(detached);
                };

                copy_detached_fwm(src_data.get_primary_frame(), dst_data.get_primary_frame());
                if constexpr (requires {
                                  src_data.get_secondary_frames();
                                  dst_data.get_secondary_frames();
                              }) {
                    const auto &src_secs = src_data.get_secondary_frames();
                    auto &dst_secs = dst_data.get_secondary_frames();
                    dst_secs.resize(src_secs.size());
                    for (std::size_t i = 0; i < src_secs.size(); ++i) {
                        copy_detached_fwm(src_secs[i], dst_secs[i]);
                    }
                }
                return dst;
            }
        }

        typename CalleeTypes::RequestOutputRequest_t dst = src;
        dst.send_goal_options = {};
        return dst;
    }

    //! Start the single-threaded ordered completion emitter when max_concurrent_calls > 1.
    void _start_ordered_emitter_thread();

    //! Abort and join the ordered completion emitter thread if running.
    void _stop_ordered_emitter_thread() noexcept;

    //! Emitter thread body draining completed callee results in strict dispatch_seq order.
    void _ordered_emitter_loop(std::shared_ptr<OrderedBuffer_t> ordered_buffer);

    //! Wait until all sequences prior to target_seq have emitted downstream (and optionally active == 0).
    bool _wait_for_barrier_emitted(uint64_t target_seq, bool require_zero_active);

    //! Wait for an available concurrency slot when max_concurrent_calls > 1.
    bool _acquire_concurrency_permit();

    //! Process a succeeded callee result and push the outgoing request to m_output_port.
    void _emit_callee_result_to_output(
        std::shared_ptr<const typename CalleeTypes::RequestOutputActionResult_t> callee_result,
        const typename CalleeTypes::RequestOutputRequest_t &delivery_request,
        const typename CalleeTypes::Downstream_t &downstream);

    //! after the request is sent to the callee
    //! if you want to get result from goal handle, do it here
    //! you can async_get_result() and then choose to wait synchronously or asynchronously
    void _internal_request_sent_to_callee(typename CalleeTypes::RequestOutputPort_t::TargetData_t &target_data,
                                          typename CalleeTypes::RequestOutputPort_t::SendResult_t &send_result,
                                          const typename CalleeTypes::RequestOutputPort_t::DeliveryRequest_t &delivery_request,
                                          const typename CalleeTypes::RequestOutputPort_t::Downstream_t &downstream);

    //! after the request is received from the input port
    //! this is the data-processing callback of the input port handler, so policy will be set correctly to handle special signal code
    //! unless you override it in the callback
    int _internal_process_input_request(typename CalleeTypes::RequestOutputRequest_t *out_callee_request,
                                        std::optional<typename CalleeTypes::RequestOutputDeliveryPolicy_t> *out_callee_enqueue_policy,
                                        typename InputTypes::ActionResult_t *out_upstream_result,
                                        std::shared_ptr<const typename InputTypes::SourceData_t> source_data,
                                        typename InputRequestHandler_t::ResourceToken_t &resource_token)
    {
        RDX_PERF_NODE_SCOPE(this->get_name());
#ifdef RDX_ENABLE_PERF_PROFILE
        const int64_t _rdx_req_start_ns = ::redoxi_works::perf::PerfProfiler::now_ns();
#endif
        // pass along task metadata and signal code
        auto task_metadata = InputTypes::ActionDataTrait_t::get_source_task_metadata(*source_data->get_goal());
        auto signal_code = InputTypes::ActionDataTrait_t::get_control_signal_code(*source_data->get_goal());
        out_callee_request->set_source_task_metadata(task_metadata);
        out_callee_request->set_control_signal_code(signal_code);

        const bool use_concurrent = (m_max_concurrent_calls > 1);
        const bool is_barrier_signal =
            (signal_code == ControlSignalCode::Flush || signal_code == ControlSignalCode::Terminate);
        if (use_concurrent) {
            if (is_barrier_signal) {
                if (!_wait_for_barrier_emitted(m_next_dispatch_seq, true)) {
                    return -1;
                }
            } else if (m_barrier_pending_seq > 0) {
                if (!_wait_for_barrier_emitted(m_barrier_pending_seq, false)) {
                    return -1;
                }
                m_barrier_pending_seq = 0;
            }
        }

        // call class member function
        int ret_member;
        try {
            ret_member = _on_process_input_request(out_callee_request,
                                                    out_callee_enqueue_policy,
                                                    out_upstream_result,
                                                    source_data,
                                                    resource_token);
        } catch (...) {
            _on_callee_request_failed(*out_callee_request);
            throw;
        }
        if (ret_member != 0) {
            _on_callee_request_failed(*out_callee_request);
            RDX_INFO_DEV(this, __func__, false, "Error in internal processing of input request, ret={}", ret_member);
            return ret_member;
        }

        // then call user-defined callback
        int ret_user = 0;
        if (on_process_input_request) {
            try {
                ret_user = on_process_input_request(out_callee_request,
                                                out_callee_enqueue_policy,
                                                out_upstream_result,
                                                source_data,
                                                resource_token);
            } catch (...) {
                _on_callee_request_failed(*out_callee_request);
                throw;
            }
        }
        if (ret_user != 0) {
            _on_callee_request_failed(*out_callee_request);
            RDX_INFO_DEV(this, __func__, false, "Error in user-defined processing of input request, ret={}", ret_user);
            return ret_user;
        }

        if (use_concurrent) {
            const auto effective_signal = out_callee_request->get_control_signal_code();
            const bool effective_barrier =
                (effective_signal == ControlSignalCode::Flush || effective_signal == ControlSignalCode::Terminate);
            if (effective_barrier && !is_barrier_signal) {
                if (!_wait_for_barrier_emitted(m_next_dispatch_seq, true)) {
                    _on_callee_request_failed(*out_callee_request);
                    return -1;
                }
            }

            std::shared_ptr<OrderedBuffer_t> ordered_buffer;
            {
                std::lock_guard<std::mutex> lock(m_concurrency_mutex);
                ordered_buffer = m_ordered_buffer;
            }
            if (!ordered_buffer || !m_callee_port || m_callee_port->get_downstreams().empty()) {
                _on_callee_request_failed(*out_callee_request);
                return -1;
            }

            if (!_acquire_concurrency_permit()) {
                _on_callee_request_failed(*out_callee_request);
                return -1;
            }

            const uint64_t seq = m_next_dispatch_seq++;
            if (effective_barrier) {
                m_barrier_pending_seq = seq + 1;
            }

            auto slot = std::make_shared<ConcurrentDispatchSlot>();
            slot->ordered_buffer = std::move(ordered_buffer);
            slot->seq = seq;
            const bool need_frame_payload = !m_output_port || m_output_port->needs_outgoing_frame_payload();
            slot->callee_request = _clone_callee_request_for_slot(*out_callee_request, need_frame_payload);
            slot->downstream = m_callee_port->get_downstreams().front();
#if RDX_ENABLE_INTRA_PROCESS
            // Pin any "inproc" tokens retained on the cloned callee request (including auxiliary_data
            // original_frame_bundle in cropped Keep mode; empty when Detach stripped the clone).
            inproc::pin_request_inproc_tokens(slot->callee_request, slot->frame_leases);
#endif
#if RDX_ENABLE_INTER_PROCESS
            // Pin any "posix_shm" tokens retained on the cloned callee request (including auxiliary_data
            // original_frame_bundle in cropped Keep mode; empty when Detach stripped the clone).
            (void)posix_shm::pin_request_shm_tokens(slot->callee_request, slot->shm_leases);
#endif
#ifdef RDX_ENABLE_PERF_PROFILE
            slot->roundtrip_start_ns = _rdx_req_start_ns;
            slot->msg_uuid = ::redoxi_works::perf::to_uuid_array(out_callee_request->get_source_data().get_uuid());
            slot->task_id = ::redoxi_works::perf::to_uuid_array(out_callee_request->get_source_task_metadata().source_task_id);
            const int64_t src_frame_num =
                ::redoxi_works::perf_detail::extract_source_data_frame_num(out_callee_request->get_source_data());
            slot->frame_num = (src_frame_num >= 0)
                                  ? src_frame_num
                                  : ::redoxi_works::perf_detail::extract_goal_frame_num(*source_data->get_goal());
#endif

            {
                std::lock_guard<std::mutex> lock(m_pending_slots_mutex);
                if (m_pending_slots.size() > 64) {
                    for (auto it = m_pending_slots.begin(); it != m_pending_slots.end();) {
                        if (it->second.expired()) {
                            it = m_pending_slots.erase(it);
                        } else {
                            ++it;
                        }
                    }
                }
                m_pending_slots[out_callee_request->get_source_data().get_uuid()] = slot;
            }

            auto prev_result_cb = std::move(out_callee_request->send_goal_options.result_callback);
            auto failure_state = m_failure_callback_state;
            out_callee_request->send_goal_options.result_callback =
                [failure_state, slot, prev_result_cb = std::move(prev_result_cb)](const CalleeWrappedResult_t &wrapped_result) mutable {
                    if (!slot->resolved.exchange(true, std::memory_order_acq_rel)) {
                        if (wrapped_result.code == rclcpp_action::ResultCode::SUCCEEDED && wrapped_result.result) {
                            OrderedCalleeCompletion completion;
                            completion.wrapped_result = wrapped_result;
                            completion.callee_request = std::move(slot->callee_request);
                            completion.downstream = slot->downstream;
#if RDX_ENABLE_INTRA_PROCESS
                            completion.frame_leases = std::move(slot->frame_leases);
#endif
#if RDX_ENABLE_INTER_PROCESS
                            completion.shm_leases = std::move(slot->shm_leases);
#endif
#ifdef RDX_ENABLE_PERF_PROFILE
                            completion.roundtrip_start_ns = slot->roundtrip_start_ns;
                            completion.sent_ack_ns = slot->sent_ack_ns.load(std::memory_order_acquire);
                            completion.result_recv_ns = ::redoxi_works::perf::PerfProfiler::now_ns();
                            completion.msg_uuid = slot->msg_uuid;
                            completion.task_id = slot->task_id;
                            completion.frame_num = slot->frame_num;
                            completion.goal_uuid = ::redoxi_works::perf::to_uuid_array(to_boost_uuid(wrapped_result.goal_id));
#endif
                            slot->ordered_buffer->complete(slot->seq, std::move(completion));
                        } else {
                            {
                                std::lock_guard<std::mutex> lock(failure_state->mutex);
                                if (failure_state->owner) {
                                    failure_state->owner->_on_callee_request_failed(slot->callee_request);
                                }
                            }
#if RDX_ENABLE_INTER_PROCESS
                            slot->shm_leases.clear();
#endif
                            slot->ordered_buffer->fail(slot->seq);
                        }
                    }
                    if (prev_result_cb) {
                        prev_result_cb(wrapped_result);
                    }
                };
            return 0;
        }

#ifdef RDX_ENABLE_PERF_PROFILE
        {
            std::lock_guard<std::mutex> _lk(m_perf_callee_start_mutex);
            m_perf_callee_start_ns[out_callee_request->get_source_data().get_uuid()] = _rdx_req_start_ns;
        }
#endif

        return 0;
    }

    //! after the result is received from the callee, create output request for sending to output port
    //! you can also modify the output request enqueue policy here, or just leave it unchanged
    int _internal_process_callee_result(typename OutputTypes::OutputRequest_t *out_downstream_request,
                                        typename OutputTypes::OutputDeliveryPolicy_t *out_downstream_enqueue_policy,
                                        std::shared_ptr<const typename CalleeTypes::RequestOutputActionResult_t> callee_result,
                                        const typename CalleeTypes::RequestOutputRequest_t &callee_request,
                                        const typename CalleeTypes::Downstream_t &downstream)
    {
        RDX_PERF_NODE_SCOPE(this->get_name());
        // pass along meta data from callee request
        out_downstream_request->copy_meta_info_from(callee_request);

        // call class member function
        auto ret_member = _on_process_callee_result(out_downstream_request,
                                                    out_downstream_enqueue_policy,
                                                    callee_result,
                                                    callee_request,
                                                    downstream);
        if (ret_member != 0) {
            RDX_INFO_DEV(this, __func__, false, "Error in internal processing of callee result, ret={}", ret_member);
            return ret_member;
        }

        // then call user-defined callback
        int ret_user = 0;
        if (on_process_callee_result) {
            ret_user = on_process_callee_result(out_downstream_request,
                                                out_downstream_enqueue_policy,
                                                callee_result,
                                                callee_request,
                                                downstream);
        }
        if (ret_user != 0) {
            RDX_INFO_DEV(this, __func__, false, "Error in user-defined processing of callee result, ret={}", ret_user);
            return ret_user;
        }

        return 0;
    }

    int64_t m_max_concurrent_calls{1};
    std::mutex m_concurrency_mutex;
    std::condition_variable m_concurrency_cv;
    int64_t m_active_callee_calls{0};
    uint64_t m_completed_emit_count{0};
    std::atomic<bool> m_concurrent_aborting{false};
    uint64_t m_next_dispatch_seq{0};
    uint64_t m_barrier_pending_seq{0};
    std::shared_ptr<OrderedBuffer_t> m_ordered_buffer;
    std::mutex m_emitter_lifecycle_mutex;
    std::shared_ptr<std::thread> m_ordered_emitter_thread;
    std::mutex m_pending_slots_mutex;
    std::map<boost::uuids::uuid, std::weak_ptr<ConcurrentDispatchSlot>> m_pending_slots;

#ifdef RDX_ENABLE_PERF_PROFILE
    std::mutex m_perf_callee_start_mutex;
    std::map<boost::uuids::uuid, int64_t> m_perf_callee_start_ns;
#endif
};

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
struct CallActionDriverInitConfig : public OpenCloseNode::InitConfig_t {
    using DriverInputPortConfig_t = typename InputPortType::InitConfig_t;
    using DriverOutputPortConfig_t = typename OutputPortType::InitConfig_t;
    using CalleeRequestPortConfig_t = typename CalleeRequestPortType::InitConfig_t;

    //! config for the driver's input port
    std::shared_ptr<DriverInputPortConfig_t> input_port_config = std::make_shared<DriverInputPortConfig_t>();
    //! config for the driver's output port
    std::shared_ptr<DriverOutputPortConfig_t> output_port_config = std::make_shared<DriverOutputPortConfig_t>();
    //! config for the callee's request port
    std::shared_ptr<CalleeRequestPortConfig_t> callee_request_port_config = std::make_shared<CalleeRequestPortConfig_t>();

    JS_OBJECT_WITH_SUPER(JS_SUPER(OpenCloseNode::InitConfig_t),
                         JS_MEMBER(input_port_config),
                         JS_MEMBER(output_port_config),
                         JS_MEMBER(callee_request_port_config));
};

template <AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
struct CallActionDriverRuntimeConfig : public OpenCloseNode::RuntimeConfig_t {
    using CalleeRequestEnqueuePolicy_t = typename CalleeRequestPortType::DeliveryPolicy_t;
    using DriverOutputEnqueuePolicy_t = typename OutputPortType::DeliveryPolicy_t;

    //! policy when enqueueing to the callee's request port
    CalleeRequestEnqueuePolicy_t callee_request_enqueue_policy;

    //! policy when enqueueing to the driver's output port
    DriverOutputEnqueuePolicy_t driver_output_enqueue_policy;

    //! if true, the driver will block the incoming requests until the previous request is processed
    bool enable_blocking_mode = false;

    /**
     * @brief Maximum number of concurrent in-flight callee action calls.
     * @details Default is 1 (strict synchronous FIFO bypass with zero reordering overhead).
     *          Values > 1 enable bounded concurrent dispatch with ordered downstream emission.
     *          Must be >= 1.
     */
    int64_t max_concurrent_calls = 1;

    JS_OBJECT_WITH_SUPER(JS_SUPER(OpenCloseNode::RuntimeConfig_t),
                         JS_MEMBER(callee_request_enqueue_policy),
                         JS_MEMBER(driver_output_enqueue_policy),
                         JS_MEMBER(enable_blocking_mode),
                         JS_MEMBER(max_concurrent_calls));
};

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    ~CallActionDriverBase() noexcept
{
    _disable_callee_failure_callbacks();
    _stop_step_thread();
    try {
        m_async_task_group.wait();
    } catch (...) {
    }
    _stop_ordered_emitter_thread();
    if (m_input_port) {
        m_input_port->abort_pop();
    }
    if (m_callee_port) {
        m_callee_port->abort_waiting();
        try {
            m_callee_port->wait_for_all_requests();
        } catch (...) {
        }
    }
    if (m_output_port) {
        m_output_port->abort_waiting();
        try {
            m_output_port->wait_for_all_requests();
        } catch (...) {
        }
    }
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
void CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _on_before_stop_step_thread()
{
    if (m_input_port) {
        m_input_port->abort_pop();
    }
    std::shared_ptr<OrderedBuffer_t> ordered_buffer;
    {
        std::lock_guard<std::mutex> lock(m_concurrency_mutex);
        m_concurrent_aborting.store(true, std::memory_order_release);
        ordered_buffer = m_ordered_buffer;
    }
    m_concurrency_cv.notify_all();
    if (ordered_buffer) {
        ordered_buffer->abort();
    }
    if (m_callee_port) {
        m_callee_port->abort_waiting();
    }
    if (m_output_port) {
        m_output_port->abort_waiting();
    }
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
void CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _start_ordered_emitter_thread()
{
    std::lock_guard<std::mutex> lifecycle_lock(m_emitter_lifecycle_mutex);
    if (m_ordered_emitter_thread && m_ordered_emitter_thread->joinable()) {
        std::shared_ptr<OrderedBuffer_t> prev_buffer;
        {
            std::lock_guard<std::mutex> lock(m_concurrency_mutex);
            m_concurrent_aborting.store(true, std::memory_order_release);
            prev_buffer = m_ordered_buffer;
        }
        m_concurrency_cv.notify_all();
        if (prev_buffer) {
            prev_buffer->abort();
        }
        if (m_ordered_emitter_thread->get_id() != std::this_thread::get_id()) {
            m_ordered_emitter_thread->join();
            m_ordered_emitter_thread.reset();
        }
    }

    auto ordered_buffer = std::make_shared<OrderedBuffer_t>();
    {
        std::lock_guard<std::mutex> lock(m_concurrency_mutex);
        m_concurrent_aborting.store(false, std::memory_order_release);
        m_active_callee_calls = 0;
        m_completed_emit_count = 0;
        m_next_dispatch_seq = 0;
        m_barrier_pending_seq = 0;
        m_ordered_buffer = ordered_buffer;
    }
    {
        std::lock_guard<std::mutex> lock(m_pending_slots_mutex);
        m_pending_slots.clear();
    }

    m_ordered_emitter_thread = std::make_shared<std::thread>(
        &CallActionDriverBase::_ordered_emitter_loop, this, ordered_buffer);
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
void CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _stop_ordered_emitter_thread() noexcept
{
    std::lock_guard<std::mutex> lifecycle_lock(m_emitter_lifecycle_mutex);
    const bool has_running_emitter =
        (m_ordered_emitter_thread != nullptr && m_ordered_emitter_thread->joinable());
    std::shared_ptr<OrderedBuffer_t> ordered_buffer;
    {
        std::lock_guard<std::mutex> lock(m_concurrency_mutex);
        m_concurrent_aborting.store(true, std::memory_order_release);
        ordered_buffer = m_ordered_buffer;
    }
    m_concurrency_cv.notify_all();
    if (ordered_buffer) {
        ordered_buffer->abort();
    }
    if (has_running_emitter && m_output_port) {
        m_output_port->abort_waiting();
    }
    if (has_running_emitter) {
        if (m_ordered_emitter_thread->get_id() != std::this_thread::get_id()) {
            m_ordered_emitter_thread->join();
            m_ordered_emitter_thread.reset();
        }
    }
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
bool CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _wait_for_barrier_emitted(uint64_t target_seq, bool require_zero_active)
{
    constexpr auto kWarnThreshold = std::chrono::milliseconds(500);
    constexpr auto kWarnInterval = std::chrono::milliseconds(1000);
    bool waiting = false;
    bool warned = false;
    std::chrono::steady_clock::time_point wait_start{};
    std::chrono::steady_clock::time_point last_warn{};
    while (true) {
        bool emit_warn = false;
        int64_t elapsed_ms = 0;
        int64_t active_snapshot = 0;
        uint64_t completed_snapshot = 0;
        {
            std::unique_lock<std::mutex> lock(m_concurrency_mutex);
            const bool done = m_concurrency_cv.wait_for(
                lock,
                std::chrono::milliseconds(50),
                [this, target_seq, require_zero_active]() {
                    if (m_concurrent_aborting.load(std::memory_order_acquire) || !rclcpp::ok()) {
                        return true;
                    }
                    const bool seq_done = (m_completed_emit_count >= target_seq);
                    const bool active_done = !require_zero_active || (m_active_callee_calls == 0);
                    return seq_done && active_done;
                });
            if (m_concurrent_aborting.load(std::memory_order_acquire) || !rclcpp::ok()) {
                return false;
            }
            if (done) {
                if (warned) {
                    elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                     std::chrono::steady_clock::now() - wait_start)
                                     .count();
                }
                lock.unlock();
                if (warned) {
                    RDX_LOG_WARN(this, __func__, false,
                                 "Ordered barrier wait resolved after {}ms (target_seq={})",
                                 elapsed_ms, target_seq);
                }
                return true;
            }
            const auto now = std::chrono::steady_clock::now();
            if (!waiting) {
                waiting = true;
                wait_start = now - std::chrono::milliseconds(50);
            }
            const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - wait_start);
            if (elapsed >= kWarnThreshold && (!warned || (now - last_warn) >= kWarnInterval)) {
                emit_warn = true;
                warned = true;
                last_warn = now;
                elapsed_ms = elapsed.count();
                active_snapshot = m_active_callee_calls;
                completed_snapshot = m_completed_emit_count;
            }
        }
        if (emit_warn) {
            RDX_LOG_WARN(this, __func__, false,
                         "Ordered barrier wait stalled {}ms (target_seq={}, completed_emit_count={}, active_callee_calls={}/{})",
                         elapsed_ms, target_seq, completed_snapshot, active_snapshot, m_max_concurrent_calls);
        }
        if (m_callee_port) {
            m_callee_port->check_in_flight_watchdogs(false);
        }
    }
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
bool CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _acquire_concurrency_permit()
{
    constexpr auto kWarnThreshold = std::chrono::milliseconds(500);
    constexpr auto kWarnInterval = std::chrono::milliseconds(1000);
    bool waiting = false;
    bool warned = false;
    std::chrono::steady_clock::time_point wait_start{};
    std::chrono::steady_clock::time_point last_warn{};
    while (true) {
        bool emit_warn = false;
        int64_t elapsed_ms = 0;
        int64_t active_snapshot = 0;
        uint64_t completed_snapshot = 0;
        {
            std::unique_lock<std::mutex> lock(m_concurrency_mutex);
            const bool ready = m_concurrency_cv.wait_for(
                lock,
                std::chrono::milliseconds(50),
                [this]() {
                    return m_concurrent_aborting.load(std::memory_order_acquire) || !rclcpp::ok() ||
                           m_active_callee_calls < m_max_concurrent_calls;
                });
            if (m_concurrent_aborting.load(std::memory_order_acquire) || !rclcpp::ok()) {
                return false;
            }
            if (ready) {
                ++m_active_callee_calls;
                if (warned) {
                    elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                     std::chrono::steady_clock::now() - wait_start)
                                     .count();
                }
                lock.unlock();
                if (warned) {
                    RDX_LOG_WARN(this, __func__, false,
                                 "Callee concurrency permit wait resolved after {}ms (max_concurrent_calls={})",
                                 elapsed_ms, m_max_concurrent_calls);
                }
                return true;
            }
            const auto now = std::chrono::steady_clock::now();
            if (!waiting) {
                waiting = true;
                wait_start = now - std::chrono::milliseconds(50);
            }
            const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - wait_start);
            if (elapsed >= kWarnThreshold && (!warned || (now - last_warn) >= kWarnInterval)) {
                emit_warn = true;
                warned = true;
                last_warn = now;
                elapsed_ms = elapsed.count();
                active_snapshot = m_active_callee_calls;
                completed_snapshot = m_completed_emit_count;
            }
        }
        if (emit_warn) {
            RDX_LOG_WARN(this, __func__, false,
                         "Callee concurrency permit wait stalled {}ms (active_callee_calls={}/{}, completed_emit_count={})",
                         elapsed_ms, active_snapshot, m_max_concurrent_calls, completed_snapshot);
        }
        if (m_callee_port) {
            m_callee_port->check_in_flight_watchdogs(false);
        }
    }
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
void CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _emit_callee_result_to_output(
        std::shared_ptr<const typename CalleeTypes::RequestOutputActionResult_t> callee_result,
        const typename CalleeTypes::RequestOutputRequest_t &delivery_request,
        const typename CalleeTypes::Downstream_t &downstream)
{
    auto runtime_config = std::dynamic_pointer_cast<RuntimeConfig_t>(get_runtime_config());
    auto policy = runtime_config->driver_output_enqueue_policy;
    auto signal_code = delivery_request.get_control_signal_code();

    // abnormal signal must be delivered reliably
    typename OutputTypes::OutputRequest_t response_request;
    if (signal_code != ControlSignalCode::Normal && signal_code != ControlSignalCode::Ping) {
        policy.set_precondition(DeliveryPrecondition::NoPrecondition);
        policy.set_drop_strategy(DropStrategy::NoDrop);
        response_request.make_reliable();
    }

    if (m_output_port) {
#if RDX_ENABLE_INTRA_PROCESS && RDX_ENABLE_INTER_PROCESS
        // Activate the exact lease scope matching m_output_port's live downstream transport:
        // - InProcLeaseScope when any co-located in-process Keep downstream exists (pure composed
        //   or hybrid fan-out: never touches /dev/shm when composed).
        // - PosixShmLeaseScope when no in-process Keep downstream exists and an out-of-process
        //   POSIX SHM Keep downstream exists, so FrameMediator::to_frame_msg() forwards live
        //   "posix_shm" tokens zero-copy without creating redundant slabs or copies.
        const bool use_inproc_scope = m_output_port->has_inproc_keep_downstream();
        const bool use_shm_scope = !use_inproc_scope && m_output_port->has_posix_shm_keep_downstream();
        std::optional<inproc::InProcLeaseScope> emit_inproc_scope;
        std::optional<posix_shm::PosixShmLeaseScope> emit_shm_scope;
        if (use_inproc_scope) {
            emit_inproc_scope.emplace();
        } else if (use_shm_scope) {
            emit_shm_scope.emplace();
        }
#elif RDX_ENABLE_INTRA_PROCESS
        // Keep an InProcLeaseScope active across callee result conversion + output enqueue so
        // FrameMediator::to_frame_msg() in Keep mode preserves live "inproc" tokens zero-copy
        // until m_output_port->push_request() pins them on its DeliveryTask.
        inproc::InProcLeaseScope emit_lease_scope;
#elif RDX_ENABLE_INTER_PROCESS
        // Keep a PosixShmLeaseScope active across callee result conversion + output enqueue when
        // m_output_port targets POSIX SHM Keep downstreams so FrameMediator::to_frame_msg()
        // preserves live "posix_shm" tokens zero-copy until m_output_port->push_request() pins them.
        std::optional<posix_shm::PosixShmLeaseScope> emit_shm_scope;
        if (m_output_port->has_posix_shm_keep_downstream()) {
            emit_shm_scope.emplace();
        }
#endif
        auto ret = _internal_process_callee_result(&response_request, &policy, callee_result, delivery_request, downstream);
        if (ret == 0) {
            RDX_PERF_CTX_SCOPE("output");
            auto sent = m_output_port->push_request(response_request, policy);
            if (sent) {
                RDX_INFO_DEV(this, __func__, false, "{}", "Sent output request to output port");
            } else {
                RDX_INFO_DEV(this, __func__, false, "{}", "Failed to send output request to output port");
            }
        } else {
            RDX_INFO_DEV(this, __func__, false, "{}", "Failed to process callee result, skip sending");
        }
    }
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
void CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _ordered_emitter_loop(std::shared_ptr<OrderedBuffer_t> ordered_buffer)
{
    RDX_PERF_NODE_SCOPE(this->get_name());
    typename OrderedBuffer_t::Entry entry;
    while (ordered_buffer->pop_next_ready(entry)) {
        if (entry.succeeded && entry.item.has_value()) {
            auto &item = *entry.item;
#ifdef RDX_ENABLE_PERF_PROFILE
            const auto _rdx_ds_name = item.downstream.get_downstream_spec().get_name();
            RDX_PERF_CTX_SCOPE(_rdx_ds_name.c_str(), item.msg_uuid, item.task_id, item.frame_num, item.goal_uuid);
            if (item.result_recv_ns > 0) {
                int64_t wait_start_ns = item.sent_ack_ns > 0 ? item.sent_ack_ns : item.roundtrip_start_ns;
                if (wait_start_ns <= 0 || wait_start_ns > item.result_recv_ns) {
                    wait_start_ns = item.result_recv_ns;
                }
                ::redoxi_works::perf::PerfProfiler::record_event_with_meta(
                    "callee_get_result", _rdx_ds_name.c_str(), wait_start_ns,
                    item.result_recv_ns - wait_start_ns,
                    item.msg_uuid, item.task_id, item.frame_num, item.goal_uuid, 0);
            }
#endif
            if (item.wrapped_result.code == rclcpp_action::ResultCode::SUCCEEDED &&
                item.wrapped_result.result) {
                _emit_callee_result_to_output(item.wrapped_result.result, item.callee_request, item.downstream);
            }
#ifdef RDX_ENABLE_PERF_PROFILE
            if (item.roundtrip_start_ns > 0) {
                const int64_t _rdx_now_ns = ::redoxi_works::perf::PerfProfiler::now_ns();
                const int64_t _rdx_dur_ns = _rdx_now_ns >= item.roundtrip_start_ns ? (_rdx_now_ns - item.roundtrip_start_ns) : 0;
                ::redoxi_works::perf::PerfProfiler::record_event_with_meta(
                    "callee_roundtrip_total", _rdx_ds_name.c_str(), item.roundtrip_start_ns, _rdx_dur_ns,
                    item.msg_uuid, item.task_id, item.frame_num, item.goal_uuid, 0);
            }
#endif
        }

        {
            std::lock_guard<std::mutex> lock(m_concurrency_mutex);
            if (m_active_callee_calls > 0) {
                --m_active_callee_calls;
            }
            m_completed_emit_count = entry.seq + 1;
        }
        m_concurrency_cv.notify_all();
    }
}

// inline CallActionDriverBase::CallActionDriverBase(const std::string &name, const rclcpp::NodeOptions &options)
//     : OpenCloseNode(name, options)
// {
// }

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
int CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _open()
{
    RDX_INFO_DEV(this, __func__, false, "Opening driver node, class={}", typeid(*this).name());
    RDX_INFO_DEV(this, __func__, false, "Driver node opened, class={}", typeid(*this).name());
    return 0;
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
int CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _start()
{
    RDX_INFO_DEV(this, __func__, false, "Starting driver node, class={}", typeid(*this).name());
    // Ensure any previous emitter thread is stopped BEFORE starting ports so m_output_port
    // is never left aborted after _start().
    _stop_ordered_emitter_thread();
    {
        std::lock_guard<std::mutex> lock(m_concurrency_mutex);
        m_concurrent_aborting.store(false, std::memory_order_release);
    }
    if (m_output_port) {
        m_output_port->start();
    }
    if (m_callee_port) {
        m_callee_port->start();
    }
    if (m_max_concurrent_calls > 1) {
        _start_ordered_emitter_thread();
    } else {
        std::lock_guard<std::mutex> lock(m_concurrency_mutex);
        m_ordered_buffer.reset();
    }
    if (m_input_port) {
        m_input_port->start();
    }
    RDX_INFO_DEV(this, __func__, false, "Driver node started, class={}", typeid(*this).name());
    return 0;
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
int CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _stop()
{
    RDX_INFO_DEV(this, __func__, false, "Stopping driver node, class={}", typeid(*this).name());
    _stop_ordered_emitter_thread();
    if (m_input_port) {
        m_input_port->stop();
    }
    if (m_callee_port) {
        m_callee_port->stop();
    }
    if (m_output_port) {
        m_output_port->stop();
    }
    {
        std::lock_guard<std::mutex> lock(m_pending_slots_mutex);
        m_pending_slots.clear();
    }
#ifdef RDX_ENABLE_PERF_PROFILE
    {
        std::lock_guard<std::mutex> lock(m_perf_callee_start_mutex);
        m_perf_callee_start_ns.clear();
    }
#endif
    RDX_INFO_DEV(this, __func__, false, "Driver node stopped, class={}", typeid(*this).name());
    return 0;
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
int CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _close()
{
    RDX_INFO_DEV(this, __func__, false, "Closing driver node, class={}", typeid(*this).name());
    RDX_INFO_DEV(this, __func__, false, "Driver node closed, class={}", typeid(*this).name());
    return 0;
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
void CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _step()
{
    if (m_input_request_handler) {
        m_input_request_handler->process_and_send();
    }
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
int CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _update_init_config(std::shared_ptr<BaseInitConfig_t> init_config)
{
    //! Update initial configuration
    RDX_INFO_DEV(this, __func__, false, "{}", "Starting update of initial configuration");
    auto config = std::dynamic_pointer_cast<InitConfig_t>(init_config);
    if (!config) {
        RDX_RAISE_ERROR("Invalid init config, expected type: {}", typeid(InitConfig_t).name());
    }

    //! Create input port
    if (config->input_port_config && !config->input_port_config->get_action_name().empty()) {
        RDX_INFO_DEV(this, __func__, false, "Creating input port with action name: {}", config->input_port_config->get_action_name());
        m_input_port = std::make_shared<typename InputTypes::InputPort_t>(this);
        m_input_port->init(config->input_port_config);
    } else {
        RDX_INFO_DEV(this, __func__, false, "{}", "No input port config, skipping input port creation");
    }

    //! Create callee port
    if (config->callee_request_port_config) {
        RDX_INFO_DEV(this, __func__, false, "{}", "Creating callee request output port");
        m_callee_port = std::make_shared<typename CalleeTypes::RequestOutputPort_t>(this);
        m_callee_port->init(config->callee_request_port_config);
        m_callee_port->set_perf_port_role("callee");
    } else {
        RDX_INFO_DEV(this, __func__, false, "{}", "No callee request port config, skipping callee request port creation");
    }

    //! Create output port
    if (config->output_port_config) {
        RDX_INFO_DEV(this, __func__, false, "{}", "Creating output port");
        m_output_port = std::make_shared<typename OutputTypes::OutputPort_t>(this);
        m_output_port->init(config->output_port_config);
        m_output_port->set_perf_port_role("output");
    } else {
        RDX_INFO_DEV(this, __func__, false, "{}", "No output port config, skipping output port creation");
    }

    RDX_INFO_DEV(this, __func__, false, "{}", "Completed update of initial configuration");
    return 0;
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
int CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _update_runtime_config(std::shared_ptr<BaseRuntimeConfig_t> runtime_config)
{

    RDX_INFO_DEV(this, __func__, false, "{}", "Updating runtime configuration");
    //! Update runtime configuration
    auto config = std::dynamic_pointer_cast<RuntimeConfig_t>(runtime_config);
    if (!config) {
        RDX_RAISE_ERROR("Invalid runtime config, expected type: {}", typeid(RuntimeConfig_t).name());
    }
    if (config->max_concurrent_calls < 1) {
        RDX_RAISE_ERROR("Invalid max_concurrent_calls={}, must be >= 1", config->max_concurrent_calls);
    }
    m_max_concurrent_calls = config->max_concurrent_calls;

    if (m_max_concurrent_calls > 1 && m_callee_port) {
        for (const auto &ds : m_callee_port->get_downstreams()) {
            const int64_t ds_window = ds.get_downstream_spec().get_max_in_flight();
            if (ds_window < m_max_concurrent_calls) {
                RDX_LOG_WARN(this, __func__, false,
                             "Callee downstream '{}' max_in_flight={} is smaller than max_concurrent_calls={}; "
                             "effective concurrency will be capped by max_in_flight",
                             ds.get_downstream_spec().get_name(), ds_window, m_max_concurrent_calls);
            }
        }
    }

    if (m_callee_port) {
        m_callee_port->set_callback_on_deliver_to_downstream_finish(
            std::bind(&CallActionDriverBase::_internal_request_sent_to_callee, this,
                      std::placeholders::_1, std::placeholders::_2,
                      std::placeholders::_3, std::placeholders::_4));
    }

    // create port handler
    if (m_input_port && m_callee_port) {
        using PortHandler_t = InputRequestHandler_t;
        auto handler_config = std::make_shared<typename PortHandler_t::InitConfig_t>();
        handler_config->block_input_reading = config->enable_blocking_mode;
        handler_config->block_resource_acquisition = config->enable_blocking_mode;
        m_input_request_handler = std::make_shared<PortHandler_t>();

        RDX_INFO_DEV(this, __func__, false, "{}", "Initializing port handler");
        m_input_request_handler->init(
            m_input_port.get(),
            m_callee_port.get(),
            nullptr,
            handler_config,
            config->callee_request_enqueue_policy);

        m_input_request_handler->on_process_input_data =
            std::bind(&CallActionDriverBase::_internal_process_input_request, this,
                      std::placeholders::_1, std::placeholders::_2,
                      std::placeholders::_3, std::placeholders::_4,
                      std::placeholders::_5);
        m_input_request_handler->on_output_request_failed =
            [this](const typename CalleeTypes::RequestOutputRequest_t &request) {
                _on_callee_request_failed(request);
            };
    }

    RDX_INFO_DEV(this, __func__, false, "{}", "Completed update of runtime configuration");
    return 0;
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
int CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _on_process_callee_result(typename OutputTypes::OutputRequest_t *out_downstream_request,
                              typename OutputTypes::OutputDeliveryPolicy_t *out_downstream_enqueue_policy,
                              std::shared_ptr<const typename CalleeTypes::RequestOutputActionResult_t> callee_result,
                              const typename CalleeTypes::RequestOutputRequest_t &callee_request,
                              const typename CalleeTypes::Downstream_t &downstream)
{
    (void)out_downstream_request;
    (void)out_downstream_enqueue_policy;
    (void)callee_result;
    (void)callee_request;
    (void)downstream;
    return 0;
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
void CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _internal_request_sent_to_callee(
        typename CalleeTypes::RequestOutputPort_t::TargetData_t &target_data,
        typename CalleeTypes::RequestOutputPort_t::SendResult_t &send_result,
        const typename CalleeTypes::RequestOutputPort_t::DeliveryRequest_t &delivery_request,
        const typename CalleeTypes::RequestOutputPort_t::Downstream_t &downstream)
{
    (void)target_data;
#ifndef RDX_DISABLE_DEBUG
    auto msg_uuid = target_data.get_source_data_uuid();
    auto msg_uuid_str = boost::uuids::to_string(msg_uuid);
#endif

    if (m_max_concurrent_calls > 1) {
        std::shared_ptr<ConcurrentDispatchSlot> slot;
        {
            std::lock_guard<std::mutex> lock(m_pending_slots_mutex);
            auto it = m_pending_slots.find(delivery_request.get_source_data().get_uuid());
            if (it != m_pending_slots.end()) {
                slot = it->second.lock();
                m_pending_slots.erase(it);
            }
        }

        if (!send_result.accepted()) {
            _on_callee_request_failed(delivery_request);
            RDX_INFO_DEV(this, __func__, false,
                         "[msg_uuid={}] Failed to send concurrent callee request, tombstoning sequence",
                         msg_uuid_str);
            if (slot && !slot->resolved.exchange(true, std::memory_order_acq_rel)) {
#if RDX_ENABLE_INTER_PROCESS
                slot->shm_leases.clear();
#endif
                if (slot->ordered_buffer) {
                    slot->ordered_buffer->fail(slot->seq);
                }
            }
        } else if (slot) {
#ifdef RDX_ENABLE_PERF_PROFILE
            slot->sent_ack_ns.store(::redoxi_works::perf::PerfProfiler::now_ns(), std::memory_order_release);
#endif
        }
        return;
    }

#ifdef RDX_ENABLE_PERF_PROFILE
    RDX_PERF_NODE_SCOPE(this->get_name());
    const auto _rdx_ds_name = downstream.get_downstream_spec().get_name();
    const auto _rdx_msg_uuid = ::redoxi_works::perf::to_uuid_array(target_data.get_source_data_uuid());
    const auto _rdx_task_id = ::redoxi_works::perf::to_uuid_array(target_data.get_source_task_metadata().source_task_id);
    const int64_t _rdx_frame_num = ::redoxi_works::perf_detail::extract_goal_frame_num(target_data.get_goal());
    const auto _rdx_goal_uuid = send_result.accepted()
                                    ? ::redoxi_works::perf::to_uuid_array(to_boost_uuid(send_result.get_goal_id()))
                                    : std::array<uint8_t, 16>{};
    RDX_PERF_CTX_SCOPE(_rdx_ds_name.c_str(), _rdx_msg_uuid, _rdx_task_id, _rdx_frame_num, _rdx_goal_uuid);
    int64_t _rdx_roundtrip_start_ns = 0;
    {
        std::lock_guard<std::mutex> _lk(m_perf_callee_start_mutex);
        auto _it = m_perf_callee_start_ns.find(target_data.get_source_data_uuid());
        if (_it != m_perf_callee_start_ns.end()) {
            _rdx_roundtrip_start_ns = _it->second;
            m_perf_callee_start_ns.erase(_it);
        }
    }
#endif

    if (send_result.accepted()) {
        auto result = [&]() {
            RDX_PERF_SCOPE("callee_get_result");
            auto result_fut = send_result.result_future;
#if RDX_ENABLE_INTER_PROCESS
            if (!result_fut.valid() && send_result.goal_handle && downstream.get_action_client()) {
                result_fut = downstream.get_action_client()->async_get_result(send_result.goal_handle);
            }
#endif
            if (!result_fut.valid()) {
                CalleeWrappedResult_t aborted{};
                aborted.code = rclcpp_action::ResultCode::ABORTED;
                return aborted;
            }
            constexpr auto kWarnThreshold = std::chrono::milliseconds(500);
            constexpr auto kWarnInterval = std::chrono::milliseconds(1000);
            bool waiting = false;
            bool warned = false;
            std::chrono::steady_clock::time_point wait_start{};
            std::chrono::steady_clock::time_point last_warn{};
            while (true) {
                if (m_concurrent_aborting.load(std::memory_order_acquire) || !rclcpp::ok()) {
                    CalleeWrappedResult_t aborted{};
                    aborted.code = rclcpp_action::ResultCode::ABORTED;
                    return aborted;
                }
                if (result_fut.wait_for(std::chrono::milliseconds(50)) == std::future_status::ready) {
                    auto wrapped = result_fut.get();
                    if (warned) {
                        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                                    std::chrono::steady_clock::now() - wait_start)
                                                    .count();
                        RDX_LOG_WARN(
                            this, __func__, false,
                            "Callee get_result wait on downstream '{}' (action='{}') resolved after {}ms (result_code={})",
                            downstream.get_downstream_spec().get_name(),
                            downstream.get_downstream_spec().get_action_name(),
                            elapsed_ms,
                            static_cast<int>(wrapped.code));
                    }
                    return wrapped;
                }
                const auto now = std::chrono::steady_clock::now();
                if (!waiting) {
                    waiting = true;
                    wait_start = now - std::chrono::milliseconds(50);
                }
                const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - wait_start);
                if (elapsed >= kWarnThreshold && (!warned || (now - last_warn) >= kWarnInterval)) {
                    warned = true;
                    last_warn = now;
                    RDX_LOG_WARN(
                        this, __func__, false,
                        "Callee get_result wait stalled {}ms on downstream '{}' (action='{}')",
                        elapsed.count(),
                        downstream.get_downstream_spec().get_name(),
                        downstream.get_downstream_spec().get_action_name());
                }
                if (m_callee_port) {
                    m_callee_port->check_in_flight_watchdogs(false);
                }
            }
        }();

        if (result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result) {
            RDX_INFO_DEV(this, __func__, false, "[msg_uuid={}] Got request result, sending to output port", msg_uuid_str);
            _emit_callee_result_to_output(result.result, delivery_request, downstream);
        } else {
            RDX_INFO_DEV(this, __func__, false, "[msg_uuid={}] Failed to retrieve request result", msg_uuid_str);
            _on_callee_request_failed(delivery_request);
        }
    } else {
        RDX_INFO_DEV(this, __func__, false, "[msg_uuid={}] Failed to get accepted goal for request", msg_uuid_str);
        _on_callee_request_failed(delivery_request);
    }

#ifdef RDX_ENABLE_PERF_PROFILE
    if (_rdx_roundtrip_start_ns > 0) {
        const int64_t _rdx_now_ns = ::redoxi_works::perf::PerfProfiler::now_ns();
        const int64_t _rdx_dur_ns = _rdx_now_ns >= _rdx_roundtrip_start_ns ? (_rdx_now_ns - _rdx_roundtrip_start_ns) : 0;
        ::redoxi_works::perf::PerfProfiler::record_event_with_meta(
            "callee_roundtrip_total", _rdx_ds_name.c_str(), _rdx_roundtrip_start_ns, _rdx_dur_ns,
            _rdx_msg_uuid, _rdx_task_id, _rdx_frame_num, _rdx_goal_uuid, 0);
    }
#endif
}

template <AsyncActionInputPortConcept InputPortType,
          AsyncActionOutputPortConcept CalleeRequestPortType,
          AsyncActionOutputPortConcept OutputPortType>
int CallActionDriverBase<InputPortType, CalleeRequestPortType, OutputPortType>::
    _on_process_input_request(typename CalleeTypes::RequestOutputRequest_t *out_callee_request,
                              std::optional<typename CalleeTypes::RequestOutputDeliveryPolicy_t> *out_callee_enqueue_policy,
                              typename InputTypes::ActionResult_t *out_upstream_result,
                              std::shared_ptr<const typename InputTypes::SourceData_t> source_data,
                              typename InputRequestHandler_t::ResourceToken_t &resource_token)
{
    (void)out_callee_request;
    (void)out_callee_enqueue_policy;
    (void)out_upstream_result;
    (void)source_data;
    (void)resource_token;
    return 0;
}

} // namespace redoxi_works::common_nodes::drivers
