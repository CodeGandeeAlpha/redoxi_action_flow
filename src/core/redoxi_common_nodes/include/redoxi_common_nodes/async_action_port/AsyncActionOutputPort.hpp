#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <concepts>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <rclcpp_action/rclcpp_action.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <boost/uuid/uuid_generators.hpp>

#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <redoxi_common_cpp/async_processor/SingleBufferExecNode.hpp>
#include <redoxi_common_cpp/image_proc/frame_payload_utils.hpp>
#include <redoxi_common_cpp/ros_utils/SyncActionSender.hpp>

#include <redoxi_common_nodes/redoxi_common_nodes.hpp>
#include <redoxi_common_nodes/async_action_port/AsyncActionOutputTypes.hpp>
// #include <redoxi_common_nodes/image_ports/ImageOutputPortSpec.hpp>

namespace redoxi_works
{

// using TSpec = image_ports::types::ImageOutputPortSpec;

//! Sends action requests to downstream nodes, asynchronously
//! Thread safe, can be used in multi thread executor
template <output_port_types::AsyncActionOutputPortSpecConcept TSpec>
class AsyncActionOutputPort : public IStartStopProtocol
{
  private:
    inline static constexpr auto PRINT_THREAD_ID = false;

  public:
    AsyncActionOutputPort(rclcpp::Node *parent_node)
        : m_parent_node(parent_node), m_node_logger(m_parent_node->get_logger())
    {
    }

    AsyncActionOutputPort(rclcpp_lifecycle::LifecycleNode *parent_node)
        : m_parent_lifecycle_node(parent_node), m_node_logger(m_parent_lifecycle_node->get_logger())
    {
    }

    virtual ~AsyncActionOutputPort() noexcept
    {
        // must finish all tasks
        if (m_delivery_graph != nullptr) {
            m_delivery_graph->wait_for_all();
        }
        m_task_group.wait();
    }

    using MasterSpec_t = TSpec; // master specification of this port
    using TimeUnit_t = typename TSpec::TimeUnit_t;
    using InitConfig_t = typename TSpec::InitConfig_t;
    using SourceData_t = typename TSpec::DeliverySourceData_t;
    using TargetData_t = typename TSpec::DeliveryTargetData_t;
    using DeliveryRequest_t = typename TSpec::DeliveryRequest_t;
    using DeliveryTask_t = typename TSpec::DeliveryTask_t;
    using Downstream_t = typename TSpec::Downstream_t;
    using DownstreamSpec_t = typename TSpec::DownstreamSpec_t;
    using ActionType_t = typename TSpec::ActionType_t;
    using ActionDataTrait_t = typename TSpec::ActionDataTrait_t;
    using DeliveryPolicy_t = typename DeliveryRequest_t::DeliveryPolicy_t;
    using RetryPolicy_t = typename DeliveryPolicy_t::RetryPolicyType_t;

    using SourceDataPublisher_t = typename TSpec::SourceDataPublisher_t;
    using TargetDataPublisher_t = typename TSpec::TargetDataPublisher_t;
    using SourceVisualizationPublisher_t = typename TSpec::SourceVisualizationPublisher_t;
    using TargetVisualizationPublisher_t = typename TSpec::TargetVisualizationPublisher_t;
    using SourceProbePublisher_t = typename TSpec::SourceProbePublisher_t;
    using TargetProbePublisher_t = typename TSpec::TargetProbePublisher_t;

    // synchronous action sender
    using SyncActionSender_t = SyncActionSender<ActionType_t, TimeUnit_t>;

    // returned by sync action sender
    using SendResult_t = typename SyncActionSender_t::SendResult_t;
    using SendTimeoutCallback_t = typename SyncActionSender_t::WaitTimeoutCallback_t;
    using ActionAfterTimeout = typename SyncActionSender_t::ActionAfterTimeout;

    //! Result of a delivery task
    struct DeliveryResult_t {
        //! Constructor from int
        explicit DeliveryResult_t(int result)
            : result_code(static_cast<DeliveryResultCode>(result))
        {
        }

        //! Constructor from DeliveryResultCode
        explicit DeliveryResult_t(DeliveryResultCode code)
            : result_code(code)
        {
        }

        //! Default constructor
        DeliveryResult_t() = default;

        DeliveryResultCode result_code{DeliveryResultCode::NotTried};
    };

  protected:
    using DeliveryTaskNode_t = async_processor::SingleBufferExecNode<DeliveryTask_t>;

  public:
    //! Try to push a request to the port
    //! @return true if success, otherwise false
    virtual bool try_push_request(const DeliveryRequest_t &request)
    {
        RDX_PERF_NODE_SCOPE(_perf_node_name());
        // must started first
        // RDX_ASSERT_CHECK_TRUE(m_status == NodeStatusCode::STARTED, "[{}] must started first", __func__);
        if (m_status != NodeStatusCode::STARTED) {
            RDX_LOG_WARN(m_node_logger, __func__, true, "[{}] pushing to stopped port, please start first", __func__);
            return false;
        }

        if (_is_shutting_down()) {
            RDX_LOG_WARN(m_node_logger, __func__, true, "[{}] node is shutting down, cannot push request", __func__);
            return false;
        }

        // first time check if all downstreams are ready (action servers started)
        if (!m_checked_downstreams_online) {
            RDX_INFO_DEV(m_node_logger, __func__, false, "Waiting for all {} downstreams to be online...", m_downstreams.size());
            for (auto &ds : m_downstreams) {
                RDX_INFO_DEV(m_node_logger, __func__, false, "Connecting to downstream '{}'...", ds.get_downstream_spec().get_action_name());
                auto client = ds.get_action_client();

                // not even has a client?
                if (client == nullptr) {
                    RDX_RAISE_ERROR("[{}] no client for downstream '{}', did you init the downstream?", __func__, ds.get_downstream_spec().get_action_name());
                }

                // wait for action server to be online
                if (!client->wait_for_action_server()) {
                    RDX_RAISE_ERROR("[{}] failed to connect to downstream '{}'", __func__, ds.get_downstream_spec().get_action_name());
                }
            }
            m_checked_downstreams_online = true;
        }

        DeliveryTask_t task;
        _create_frame_delivery_task(request, task);
        return m_delivery_task_node->put_data(task);
    }

    //! Try to push a request to the port with a specific delivery policy
    //! @return true if success, otherwise false
    virtual bool push_request(const DeliveryRequest_t &request,
                              const DeliveryPolicy_t &enqueue_policy)
    {
#ifndef RDX_DISABLE_DEBUG
        auto msg_uuid = request.get_source_data().get_uuid();
        auto msg_uuid_str = UUIDTrait::to_string(msg_uuid);
#endif
#ifdef RDX_ENABLE_PERF_PROFILE
        RDX_PERF_NODE_SCOPE(_perf_node_name());
        const auto &_rdx_cur_ctx = ::redoxi_works::perf::PerfProfiler::current_context();
        const char *_rdx_peer = _perf_resolve_peer(_rdx_cur_ctx.peer);
        const int64_t _rdx_src_fn = ::redoxi_works::perf_detail::extract_source_data_frame_num(request.get_source_data());
        const int64_t _rdx_frame_num = _rdx_src_fn >= 0 ? _rdx_src_fn : _rdx_cur_ctx.frame_num;
        ::redoxi_works::perf::PerfContextScope _rdx_push_ctx_scope(
            _rdx_peer,
            ::redoxi_works::perf::to_uuid_array(request.get_source_data().get_uuid()),
            ::redoxi_works::perf::to_uuid_array(request.get_source_task_metadata().source_task_id),
            _rdx_frame_num,
            _rdx_cur_ctx.goal_uuid);
        RDX_PERF_SCOPE_NAMED(_rdx_perf_push, "out_push_request", static_cast<int64_t>(0));
        int64_t _rdx_enqueue_attempts = 0;
#endif

        auto max_attempts = enqueue_policy.get_retry_policy().get_number_of_retry(true).value() + 1;
        auto interval_between_attempts = enqueue_policy.get_retry_policy().get_wait_time_between_retry(true).value();
        auto drop_frame_strategy = enqueue_policy.get_drop_strategy();

        RDX_INFO_DEV(m_node_logger, __func__, false,
                     "[msg_uuid={}] try to push request in {} attempts, retry interval={}ms",
                     msg_uuid_str, drop_frame_strategy == DropStrategy::NoDrop ? "inf" : std::to_string(max_attempts),
                     std::chrono::duration<double, std::milli>(interval_between_attempts).count());

        bool success = false;
        if (drop_frame_strategy == DropStrategy::NoDrop) {
            // Keep trying until success if no drop strategy
            int attempt = 0;
            while (!try_push_request(request) && !_is_shutting_down()) {
                attempt++;
                RDX_INFO_DEV(m_node_logger, __func__, false,
                             "[msg_uuid={}] enqueue attempt {}/inf failed, retrying...",
                             msg_uuid_str, attempt);
                std::this_thread::sleep_for(interval_between_attempts);
            }
#ifdef RDX_ENABLE_PERF_PROFILE
            _rdx_enqueue_attempts = static_cast<int64_t>(attempt + 1);
#endif
            if (!_is_shutting_down()) {
                RDX_INFO_DEV(m_node_logger, __func__, false,
                             "[msg_uuid={}] succeeded after {} enqueue attempts",
                             msg_uuid_str, attempt + 1);
                success = true;
            } else {
                RDX_INFO_DEV(m_node_logger, __func__, false,
                             "[msg_uuid={}] failed to push request, node is shutting down",
                             msg_uuid_str);
                success = false;
            }
        } else if (drop_frame_strategy == DropStrategy::DropAsNeeded) {
            // Try up to max attempts if dropping is allowed
            for (int attempt = 0; attempt < max_attempts && !_is_shutting_down(); ++attempt) {
#ifdef RDX_ENABLE_PERF_PROFILE
                _rdx_enqueue_attempts = static_cast<int64_t>(attempt + 1);
#endif
                RDX_INFO_DEV(m_node_logger, __func__, false,
                             "[msg_uuid={}] enqueue attempt {}/{}",
                             msg_uuid_str, attempt + 1, max_attempts);
                if (try_push_request(request)) {
                    success = true;
                    RDX_INFO_DEV(m_node_logger, __func__, false,
                                 "[msg_uuid={}] succeeded after {} enqueueattempts",
                                 msg_uuid_str, attempt + 1);
                    break;
                }
                // wait for next attempt
                std::this_thread::sleep_for(interval_between_attempts);
            }
        } else if (drop_frame_strategy == DropStrategy::DontCare) {
            // just try once, regardless of success or failure
            RDX_INFO_DEV(m_node_logger, __func__, false,
                         "[msg_uuid={}] drop strategy is DontCare, just try once",
                         msg_uuid_str);
#ifdef RDX_ENABLE_PERF_PROFILE
            _rdx_enqueue_attempts = 1;
#endif
            success = try_push_request(request);
        } else {
            RDX_RAISE_ERROR("[{}] invalid drop strategy, got {}", __func__, int(drop_frame_strategy));
        }

#ifdef RDX_ENABLE_PERF_PROFILE
        RDX_PERF_SCOPE_SET_EXTRA(_rdx_perf_push, _rdx_enqueue_attempts);
#endif
        return success;
    }

    // wait for all requests to be processed
    void wait_for_all_requests()
    {
        if (m_delivery_graph != nullptr) {
            m_delivery_graph->wait_for_all();
        }
        m_task_group.wait();
    }

    // get all downstreams
    const std::vector<Downstream_t> &get_downstreams() const
    {
        return m_downstreams;
    }

  public:
    /**
     * @brief Initialize the port
     * @note state transition: BEFORE_INIT -> STOPPED
     * @return 0 if success, otherwise return error code
     */
    virtual int init(std::shared_ptr<InitConfig_t> init_config)
    {
        // state must be BEFORE_INIT
        RDX_ASSERT_CHECK_TRUE(m_status == NodeStatusCode::BEFORE_INIT, "[{}] state must be BEFORE_INIT", __func__);

        // assign init config
        m_init_config = init_config;

        // do internal initialization
        {
            auto ret = _create_task_delivery_graph();
            if (ret != 0) {
                RDX_RAISE_ERROR("[{}] failed to create task delivery graph", __func__);
            }
        }

        // connect to downstreams
        {
            auto ret = _connect_to_downstreams();
            if (ret != 0) {
                RDX_RAISE_ERROR("[{}] failed to connect to downstreams", __func__);
            }
        }

        // cache downstream frame payload policies
        _refresh_downstream_payload_policies();

        // create data publishers
        {
            auto ret = 0;
            if (m_parent_node) {
                ret = _create_data_publishers(*init_config, m_parent_node);
            } else {
                ret = _create_data_publishers(*init_config, m_parent_lifecycle_node);
            }
            if (ret != 0) {
                RDX_RAISE_ERROR("[{}] failed to create data publishers", __func__);
            }
        }

        // if any downstream says to publish to debug topic, enable it
        {
            bool enable_debug_publish = false;
            for (auto &ds : m_downstreams) {
                enable_debug_publish |= ds.get_downstream_spec().get_use_debug_publish();
            }
            m_publish_to_debug_topic = enable_debug_publish;
        }

        // state transition: BEFORE_INIT -> STOPPED
        _set_status_code(NodeStatusCode::STOPPED);

        return 0;
    }

    /**
     * @brief Start the port, begin sending action data to downstream nodes
     * @note you cannot modify the downstream specs after starting
     * @note state transition: STOPPED -> STARTED
     * @return 0 if success, otherwise return error code
     */
    virtual int start() override
    {
        // already started? skip
        if (m_status == NodeStatusCode::STARTED) {
            return 0;
        }

        // custom start logic
        {
            auto ret = _start();
            if (ret != 0) {
                RDX_RAISE_ERROR("[{}] failed to start the port", __func__);
            }
        }

        // state transition: STOPPED -> STARTED
        _set_status_code(NodeStatusCode::STARTED);

        return 0;
    }

    /**
     * @brief Stop the port from action, you can then modify the downstream specs
     * @note state transition: STARTED -> STOPPED
     * @return 0 if success, otherwise return error code
     */
    int stop() override
    {
        // already stopped? skip
        if (m_status == NodeStatusCode::STOPPED) {
            return 0;
        }
        // wait for all downstreams to finish
        if (m_delivery_graph != nullptr) {
            m_delivery_graph->wait_for_all();
        }

        // have any task running?
        m_task_group.wait();

        // custom stop logic
        {
            auto ret = _stop();
            if (ret != 0) {
                RDX_RAISE_ERROR("[{}] failed to stop the port", __func__);
            }
        }

        // reset the flag
        m_checked_downstreams_online = false;

        // state transition: STARTED -> STOPPED
        _set_status_code(NodeStatusCode::STOPPED);

        return 0;
    }

    // publish to debug topics?
    void set_publish_to_debug_topic(bool enable)
    {
        m_publish_to_debug_topic = enable;
    }

    bool get_publish_to_debug_topic() const
    {
        return m_publish_to_debug_topic;
    }

    /**
     * @brief Query whether upstream producers must retain outgoing frame pixel payloads.
     * @details Returns true if any downstream uses FramePayloadPolicy::Keep, if no downstreams
     *          are configured (conservative fallback), or if any source/target data,
     *          visualization, or debug publisher is configured on this port. Returns false when
     *          all downstreams specify FramePayloadPolicy::Detach and no pixel-consuming
     *          publisher is active.
     * @return True if outgoing pixel payloads are required, false when producers may skip pixel copies.
     */
    bool needs_outgoing_frame_payload() const
    {
        if (m_downstreams.empty() || m_has_keep_downstream) {
            return true;
        }
        return _has_pixel_consuming_publisher();
    }

    // get the init config
    std::shared_ptr<const InitConfig_t> get_init_config() const
    {
        return m_init_config;
    }

    // get the init config
    std::shared_ptr<InitConfig_t> get_init_config()
    {
        return m_init_config;
    }

    //! Get the status code of the port
    //! @return The status code
    int get_status() const
    {
        return m_status;
    }

  protected:
    //! for subclass to implement, executed during start(), before state transition
    //! @return 0 if success, otherwise return error code, which will cause start() to fail
    virtual int _start()
    {
        return 0;
    }

    //! for subclass to implement, executed during stop(), after state transition
    //! @return 0 if success, otherwise return error code, which will cause stop() to fail
    virtual int _stop()
    {
        return 0;
    }

  protected:
    //! Create the task delivery graph
    //! @return 0 if success, otherwise return error code
    virtual int _create_task_delivery_graph()
    {
        constexpr auto PRINT_THREAD_ID = false;

        // create graph and node
        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Creating graph ...");
        m_delivery_graph = std::make_shared<tbb::flow::graph>();
        auto &g = *m_delivery_graph;

        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Creating frame delivery node ...");
        m_delivery_task_node = std::make_shared<
            async_processor::SingleBufferExecNode<DeliveryTask_t>>(g);
        auto &node = *m_delivery_task_node;
        {
            auto is_built = node.is_built();
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "Frame delivery node is built: {}", is_built ? "true" : "false");
        }

        // set node params
        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Setting node params ...");
        auto buffer_size = m_init_config->get_num_buffer_requests();
        node.set_input_data_buffer_size(buffer_size);
        node.set_preserve_order(m_init_config->get_preserve_request_order());

        // sync mode, all functions are executed in the graph
        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Setting node to sync mode ...");
        node.set_use_async_callback(false);
        using DeliveryTaskNode_t = async_processor::SingleBufferExecNode<DeliveryTask_t>;
        using WorkInput_t = typename DeliveryTaskNode_t::InputWithTokens_t;
        using WorkOutput_t = typename DeliveryTaskNode_t::OutputWithTokens_t;

        // setup work function, nothing to do because during work function
        // frames are out of order
        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Setting work function ...");
        node.set_work_function(
            [this](const WorkInput_t &input, WorkOutput_t &output) -> int {
                RDX_PERF_NODE_SCOPE(this->_perf_node_name());
                // copy input to output
                auto &out_payload = std::get<0>(output);
                const auto &in_payload = std::get<0>(input);
                auto ret = this->_do_task_delivery_preprocess(in_payload, out_payload);
                if (ret != 0) {
                    RDX_INFO_DEV(m_node_logger, __func__, PRINT_THREAD_ID, "Failed to preprocess data, error code: {}", ret);
                }

                return ret;
            });

        // output callback
        // send frame to downstreams
        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Setting output callback ...");
        node.set_output_callback(
            [this](const WorkOutput_t &output) -> int {
                RDX_PERF_NODE_SCOPE(this->_perf_node_name());
                auto &out_payload = std::get<0>(output);
                auto result = this->_do_task_delivery_main(out_payload);
                if (result.result_code != DeliveryResultCode::Success) {
                    RDX_INFO_DEV(m_node_logger, __func__, PRINT_THREAD_ID, "Failed to deliver data, error code: {}", (int)result.result_code);
                }
                return static_cast<int>(result.result_code);
            });

        // build the node
        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Building frame delivery node ...");
        node.build();

        return 0;
    }

    //! Connect to downstream nodes
    //! @return 0 if success, otherwise return error code
    virtual int _connect_to_downstreams()
    {

        // find and connect to downstreams
        m_downstreams.clear();
        for (auto &it : m_init_config->get_downstream_specs()) {
            Downstream_t ds;
            RDX_INFO_DEV(m_node_logger, __func__, PRINT_THREAD_ID, "Connecting to downstream with action name: {}", it.get_action_name());
            int ret = 0;
            if (m_parent_node) {
                ret = ds.init_by_spec(it, m_parent_node);
            } else {
                ret = ds.init_by_spec(it, m_parent_lifecycle_node);
            }
            if (ret != 0) {
                RDX_RAISE_ERROR("[{}] failed to initialize downstream", __func__);
            }
            m_downstreams.push_back(ds);
            RDX_INFO_DEV(m_node_logger, __func__, PRINT_THREAD_ID, "Connected to downstream: {}", it.get_action_name());
        }

        if (m_downstreams.empty()) {
            RDX_LOG_WARN(m_node_logger, __func__, PRINT_THREAD_ID,
                         "{}", "No downstreams found");
        }

        return 0;
    }

    //! Create data publishers
    //! @return 0 if success, otherwise return error code
    template <RosNodeConcept NodeType>
    int _create_data_publishers(const InitConfig_t &init_config, NodeType *parent_node)
    {
        if (!parent_node) {
            return -1;
        }

        // initialize source data publisher
        auto qos_source_data = DefaultParams::get_data_publisher_qos();
        auto data_topic_for_source_data = init_config.get_data_topic_for_source_data();
        if (data_topic_for_source_data.has_value()) {
            m_data_pub_source_data = std::make_shared<SourceDataPublisher_t>();
            auto inner_pub = parent_node->template create_publisher<typename SourceDataPublisher_t::MessageType_t>(data_topic_for_source_data.value(), qos_source_data);
            m_data_pub_source_data->init(inner_pub);
        }

        // initialize source visualization publisher
        auto qos_source_visualization = DefaultParams::get_debug_publisher_qos();
        auto visualization_topic_for_source_data = init_config.get_visualization_topic_for_source_data();
        if (visualization_topic_for_source_data.has_value()) {
            m_vis_pub_source_data = std::make_shared<SourceVisualizationPublisher_t>();
            auto inner_pub = parent_node->template create_publisher<typename SourceVisualizationPublisher_t::MessageType_t>(visualization_topic_for_source_data.value(), qos_source_visualization);
            m_vis_pub_source_data->init(inner_pub);
        }

        // initialize source probe publisher
        auto qos_source_probe = DefaultParams::get_probe_publisher_qos();
        auto probe_topic_for_source_data = init_config.get_probe_topic_for_source_data();
        if (probe_topic_for_source_data.has_value()) {
            m_probe_pub_source_data = std::make_shared<SourceProbePublisher_t>();
            auto inner_pub = parent_node->template create_publisher<typename SourceProbePublisher_t::MessageType_t>(probe_topic_for_source_data.value(), qos_source_probe);
            m_probe_pub_source_data->init(inner_pub);
        }

        // initialize target data publisher
        auto qos_target_data = DefaultParams::get_data_publisher_qos();
        auto data_topic_for_target_data = init_config.get_data_topic_for_target_data();
        if (data_topic_for_target_data.has_value()) {
            m_data_pub_target_data = std::make_shared<TargetDataPublisher_t>();
            auto inner_pub = parent_node->template create_publisher<typename TargetDataPublisher_t::MessageType_t>(data_topic_for_target_data.value(), qos_target_data);
            m_data_pub_target_data->init(inner_pub);
        }

        // initialize target visualization publisher
        auto qos_target_visualization = DefaultParams::get_debug_publisher_qos();
        auto visualization_topic_for_target_data = init_config.get_visualization_topic_for_target_data();
        if (visualization_topic_for_target_data.has_value()) {
            m_vis_pub_target_data = std::make_shared<TargetVisualizationPublisher_t>();
            auto inner_pub = parent_node->template create_publisher<typename TargetVisualizationPublisher_t::MessageType_t>(visualization_topic_for_target_data.value(), qos_target_visualization);
            m_vis_pub_target_data->init(inner_pub);
        }

        // initialize target probe publisher
        auto qos_target_probe = DefaultParams::get_probe_publisher_qos();
        auto probe_topic_for_target_data = init_config.get_probe_topic_for_target_data();
        if (probe_topic_for_target_data.has_value()) {
            m_probe_pub_target_data = std::make_shared<TargetProbePublisher_t>();
            auto inner_pub = parent_node->template create_publisher<typename TargetProbePublisher_t::MessageType_t>(probe_topic_for_target_data.value(), qos_target_probe);
            m_probe_pub_target_data->init(inner_pub);
        }

        return 0;
    }

    //! Set the status code of the port
    void _set_status_code(int status_code)
    {
        m_status = status_code;
    }

    virtual void _create_frame_delivery_task(const DeliveryRequest_t &request, DeliveryTask_t &task_output)
    {
        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID,
                      "[msg_uuid={}] creating frame delivery task",
                      boost::uuids::to_string(request.get_source_data().get_uuid()));
        task_output.set_request(request);
    }


    /**
     * @brief Publish debug message when failed to send to downstream
     * @param source_data The source data to publish, if nullptr, no source data will be published
     * @param target_data The target data to publish, if nullptr, no target data will be published
     * @param ds The downstream node to publish to
     * @param ith_attempt Current attempt number
     * @param max_attempts Maximum number of attempts allowed
     * @return 0 on success, otherwise return error code
     */
    virtual int _debug_publish_failed_to_send_to_downstream(const SourceData_t *source_data,
                                                            const TargetData_t *target_data,
                                                            const Downstream_t &ds,
                                                            int64_t ith_attempt,
                                                            int64_t max_attempts)
    {
#ifndef RDX_DISABLE_DEBUG
        if (source_data != nullptr) {
            auto msg_uuid = source_data->get_uuid();
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID,
                          "[msg_uuid={}] Publishing failed to send to downstream debug message ...", boost::uuids::to_string(msg_uuid));
        }

        if (target_data != nullptr) {
            auto msg_uuid = target_data->get_source_data_uuid();
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID,
                          "[msg_uuid={}] Publishing failed to send to downstream debug message ...", boost::uuids::to_string(msg_uuid));
        }

        if (!get_publish_to_debug_topic()) {
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Publishing to debug topic is disabled");
            return 0;
        }

        if (source_data != nullptr) {
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "[msg_uuid={}] Source publisher existence: {}",
                          boost::uuids::to_string(source_data->get_uuid()), source_data != nullptr);
            auto pub = ds.get_debug_pub_source_data_failed();
            if (pub != nullptr) {
                RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "[msg_uuid={}] Publishing to source publisher ...",
                              boost::uuids::to_string(source_data->get_uuid()));
                typename SourceData_t::PubVisualizationMsgType_t source_pub_msg;
                if (source_data->to_publish_visualization(source_pub_msg) == 0) {
                    auto s = fmt::format("[FAILED] attempt {}/{}", ith_attempt, max_attempts);
                    pub->publish(source_pub_msg, s);
                }
            }
        }
        if (target_data != nullptr) {
            RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "[msg_uuid={}] Target publisher existence: {}",
                          boost::uuids::to_string(target_data->get_source_data_uuid()), target_data != nullptr);
            auto pub = ds.get_debug_pub_target_data_failed();
            if (pub != nullptr) {
                RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "[msg_uuid={}] Publishing to target publisher ...",
                              boost::uuids::to_string(target_data->get_source_data_uuid()));
                typename TargetData_t::PubVisualizationMsgType_t target_pub_msg;
                if (target_data->to_publish_visualization(target_pub_msg) == 0) {
                    auto s = fmt::format("[FAILED] attempt {}/{}", ith_attempt, max_attempts);
                    pub->publish(target_pub_msg, s);
                }
            }
        }

        RDX_LOG_DEBUG(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Leaving publish failed to send to downstream debug message ...");
#else
        (void)source_data;
        (void)target_data;
        (void)ds;
        (void)ith_attempt;
        (void)max_attempts;
#endif
        return 0;
    }

    /**
     * @brief Publish debug message when sending to downstream
     * @param source_data The source data to publish, if nullptr, no source data will be published
     * @param target_data The target data to publish, if nullptr, no target data will be published
     * @param ds The downstream node to publish to
     * @param ith_attempt Current attempt number
     * @param max_attempts Maximum number of attempts allowed
     * @return 0 on success, otherwise return error code
     */
    virtual int _debug_publish_sending_to_downstream(const SourceData_t *source_data,
                                                     const TargetData_t *target_data,
                                                     const Downstream_t &ds,
                                                     int64_t ith_attempt,
                                                     int64_t max_attempts)
    {
#ifndef RDX_DISABLE_DEBUG
        if (!get_publish_to_debug_topic()) {
            return 0;
        }

        if (source_data != nullptr) {
            auto pub = ds.get_debug_pub_source_data_sending();
            if (pub != nullptr) {
                typename SourceData_t::PubVisualizationMsgType_t source_pub_msg;
                if (source_data->to_publish_visualization(source_pub_msg) == 0) {
                    auto s = fmt::format("[SENDING] attempt {}/{}", ith_attempt, max_attempts);
                    pub->publish(source_pub_msg, s);
                }
            }
        }

        if (target_data != nullptr) {
            auto pub = ds.get_debug_pub_target_data_sending();
            if (pub != nullptr) {
                typename TargetData_t::PubVisualizationMsgType_t target_pub_msg;
                if (target_data->to_publish_visualization(target_pub_msg) == 0) {
                    auto s = fmt::format("[SENDING] attempt {}/{}", ith_attempt, max_attempts);
                    pub->publish(target_pub_msg, s);
                }
            }
        }
#else
        (void)source_data;
        (void)target_data;
        (void)ds;
        (void)ith_attempt;
        (void)max_attempts;
#endif
        return 0;
    }

    /**
     * @brief Publish debug message when successfully sent to downstream
     * @param source_data The source data to publish, if nullptr, no source data will be published
     * @param target_data The target data to publish, if nullptr, no target data will be published
     * @param ds The downstream node to publish to
     * @param ith_attempt Current attempt number
     * @param max_attempts Maximum number of attempts allowed
     * @return 0 on success, otherwise return error code
     */
    virtual int _debug_publish_sent_to_downstream(const SourceData_t *source_data,
                                                  const TargetData_t *target_data,
                                                  const Downstream_t &ds,
                                                  int64_t ith_attempt,
                                                  int64_t max_attempts)
    {
#ifndef RDX_DISABLE_DEBUG
        if (!get_publish_to_debug_topic()) {
            return 0;
        }

        if (source_data != nullptr) {
            auto pub = ds.get_debug_pub_source_data_succeeded();
            if (pub != nullptr) {
                typename SourceData_t::PubVisualizationMsgType_t source_pub_msg;
                if (source_data->to_publish_visualization(source_pub_msg) == 0) {
                    auto s = fmt::format("[SENT] attempt {}/{}", ith_attempt, max_attempts);
                    pub->publish(source_pub_msg, s);
                }
            }
        }
        if (target_data != nullptr) {
            auto pub = ds.get_debug_pub_target_data_succeeded();
            if (pub != nullptr) {
                typename TargetData_t::PubVisualizationMsgType_t target_pub_msg;
                if (target_data->to_publish_visualization(target_pub_msg) == 0) {
                    auto s = fmt::format("[SENT] attempt {}/{}", ith_attempt, max_attempts);
                    pub->publish(target_pub_msg, s);
                }
            }
        }
#else
        (void)source_data;
        (void)target_data;
        (void)ds;
        (void)ith_attempt;
        (void)max_attempts;
#endif
        return 0;
    }

    /**
     * @brief Publish data message when successfully sent to downstream
     * @param source_data The source data to publish, if nullptr, no source data will be published
     * @param target_data The target data to publish, if nullptr, no target data will be published
     * @return 0 on success, otherwise return error code
     */
    virtual int _publish_data_message(const SourceData_t *source_data,
                                      const TargetData_t *target_data)
    {
        if (source_data != nullptr) {
            auto pub = m_data_pub_source_data;
            if (pub != nullptr) {
                typename SourceData_t::PubDataMsgType_t source_pub_msg;
                if (source_data->to_publish_data(source_pub_msg) == 0) {
                    pub->publish(source_pub_msg);
                }
            }
        }
        if (target_data != nullptr) {
            auto pub = m_data_pub_target_data;
            if (pub != nullptr) {
                typename TargetData_t::PubDataMsgType_t target_pub_msg;
                if (target_data->to_publish_data(target_pub_msg) == 0) {
                    pub->publish(target_pub_msg);
                }
            }
        }
        return 0;
    }

    /**
     * @brief Publish visualization message to visualization topics
     * @param source_data The source data to publish, if nullptr, no source data will be published
     * @param target_data The target data to publish, if nullptr, no target data will be published
     * @return 0 on success, otherwise return error code
     */
    virtual int _publish_visualization_message(const SourceData_t *source_data,
                                               const TargetData_t *target_data)
    {
#ifndef RDX_DISABLE_DEBUG
        if (source_data != nullptr) {
            auto pub = m_vis_pub_source_data;
            if (pub != nullptr) {
                typename SourceData_t::PubVisualizationMsgType_t source_pub_msg;
                if (source_data->to_publish_visualization(source_pub_msg) == 0) {
                    pub->publish(source_pub_msg);
                }
            }
        }
        if (target_data != nullptr) {
            auto pub = m_vis_pub_target_data;
            if (pub != nullptr) {
                typename TargetData_t::PubVisualizationMsgType_t target_pub_msg;
                if (target_data->to_publish_visualization(target_pub_msg) == 0) {
                    pub->publish(target_pub_msg);
                }
            }
        }
#else
        (void)source_data;
        (void)target_data;
#endif
        return 0;
    }

    virtual int _publish_probe_message(const SourceData_t *source_data,
                                       const TargetData_t *target_data)
    {
#ifndef RDX_DISABLE_DEBUG
        if (source_data != nullptr) {
            auto pub = m_probe_pub_source_data;
            if (pub != nullptr) {
                typename SourceData_t::PubProbeMsgType_t source_pub_msg;
                source_data->to_publish_probe(source_pub_msg, "output port sending");
                pub->publish(source_pub_msg);
            }
        }
        if (target_data != nullptr) {
            auto pub = m_probe_pub_target_data;
            if (pub != nullptr) {
                typename TargetData_t::PubProbeMsgType_t target_pub_msg;
                target_data->to_publish_probe(target_pub_msg, "output port sending");
                pub->publish(target_pub_msg);
            }
        }
#else
        (void)source_data;
        (void)target_data;
#endif
        return 0;
    }

    virtual int _create_target_data(TargetData_t &target_data, const DeliveryRequest_t &request)
    {
        RDX_PERF_SCOPE("out_to_target_data");
        request.to_target_data(target_data);
        return 0;
    }

    /**
     * @brief Recompute cached downstream frame payload policy flags from m_downstreams.
     */
    void _refresh_downstream_payload_policies()
    {
        bool has_keep = false;
        bool has_detach = false;
        for (const auto &ds : m_downstreams) {
            if (ds.get_downstream_spec().get_frame_payload_policy() == FramePayloadPolicy::Detach) {
                has_detach = true;
            } else {
                has_keep = true;
            }
        }
        m_has_keep_downstream = has_keep;
        m_has_detach_downstream = has_detach;
    }

    /**
     * @brief Check whether any pixel-consuming data, visualization, or debug publisher is active.
     * @return True if any source/target data, visualization, or downstream debug publisher is enabled.
     */
    bool _has_pixel_consuming_publisher() const
    {
        if (m_data_pub_source_data != nullptr ||
            m_data_pub_target_data != nullptr ||
            m_vis_pub_source_data != nullptr ||
            m_vis_pub_target_data != nullptr) {
            return true;
        }
        return m_publish_to_debug_topic.load();
    }

    /**
     * @brief Create target data from a delivery request honoring the given FramePayloadPolicy.
     * @details Calls `_create_target_data(target_data, request)` for Keep. For Detach, dispatches
     *          to `request.to_target_data(target_data, payload_policy)` when available, otherwise
     *          falls back to `_create_target_data(target_data, request)` followed by
     *          `image_utils::detach_goal_frame_payload(target_data.get_goal())`.
     * @param target_data Output target data populated from request.
     * @param request Delivery request to convert.
     * @param payload_policy Requested frame payload policy.
     * @return 0 on success, non-zero on failure.
     */
    int _create_target_data_with_policy(TargetData_t &target_data,
                                        const DeliveryRequest_t &request,
                                        FramePayloadPolicy payload_policy)
    {
        if (payload_policy == FramePayloadPolicy::Keep) {
            return _create_target_data(target_data, request);
        }

        if constexpr (requires(const DeliveryRequest_t &req,
                               TargetData_t &td,
                               FramePayloadPolicy policy) {
                          {
                              req.to_target_data(td, policy)
                          } -> std::convertible_to<int>;
                      }) {
            RDX_PERF_SCOPE("out_to_target_data");
            return request.to_target_data(target_data, payload_policy);
        } else {
            const int ret = _create_target_data(target_data, request);
            if (ret == 0) {
                image_utils::detach_goal_frame_payload(target_data.get_goal());
            }
            return ret;
        }
    }

    //! preprocess the delivery task, and transform it to the target data
    virtual int _do_task_delivery_preprocess(
        const DeliveryTask_t &task_input,
        DeliveryTask_t &task_output)
    {
#ifdef RDX_ENABLE_PERF_PROFILE
        RDX_PERF_NODE_SCOPE(_perf_node_name());
        const auto &_rdx_req = task_input.get_request();
        const char *_rdx_peer = _perf_resolve_peer(nullptr);
        RDX_PERF_CTX_SCOPE(
            _rdx_peer,
            ::redoxi_works::perf::to_uuid_array(_rdx_req.get_source_data().get_uuid()),
            ::redoxi_works::perf::to_uuid_array(_rdx_req.get_source_task_metadata().source_task_id),
            ::redoxi_works::perf_detail::extract_source_data_frame_num(_rdx_req.get_source_data()));
        RDX_PERF_SCOPE("out_tbb_work");
#endif
        // nothing to do, just copy data
        task_output = task_input;

        // transform the request if needed
        if (m_cb_on_request_enqueued) {
            m_cb_on_request_enqueued(task_output.get_request());
        }

        return 0;
    }

    //! main delivery logic
    //! @note request's precondition is checked before delivery happens, downstream precondition is ignored
    virtual DeliveryResult_t _do_task_delivery_main(const DeliveryTask_t &task)
    {
#ifdef RDX_ENABLE_PERF_PROFILE
        RDX_PERF_NODE_SCOPE(_perf_node_name());
        const auto &_rdx_req = task.get_request();
        const char *_rdx_peer = _perf_resolve_peer(nullptr);
        RDX_PERF_CTX_SCOPE(
            _rdx_peer,
            ::redoxi_works::perf::to_uuid_array(_rdx_req.get_source_data().get_uuid()),
            ::redoxi_works::perf::to_uuid_array(_rdx_req.get_source_task_metadata().source_task_id),
            ::redoxi_works::perf_detail::extract_source_data_frame_num(_rdx_req.get_source_data()));
        RDX_PERF_SCOPE_NAMED(_rdx_deliver_main_scope, "out_deliver_main");
#endif
        RDX_LOG_DEBUG(m_node_logger, __func__, "[msg_uuid={}] received delivery task",
                      boost::uuids::to_string(task.get_request().get_source_data().get_uuid()));

        // default precondition is any downstream ready
        auto request_precondition = m_init_config->get_fallback_delivery_precondition();

        // get the request's delivery policy, if any
        auto request_delivery_policy = task.get_request().get_delivery_policy();
        if (request_delivery_policy) {
            // use the request's delivery policy if it is set
            request_precondition = request_delivery_policy->get_precondition();
        }

        // check if precondition is satisfied
        bool precondition_satisfied = false;
        if (request_precondition == DeliveryPrecondition::DontCare || request_precondition == DeliveryPrecondition::NoPrecondition) {
            RDX_INFO_DEV(m_node_logger, __func__, PRINT_THREAD_ID, "{}",
                         "Precondition is set to dont care or no precondition, proceed with delivery");
            // if precondition is dont care or no precondition, it is regarded as satisfied
            precondition_satisfied = true;
        } else if (request_precondition == DeliveryPrecondition::AnyDownstreamReady || request_precondition == DeliveryPrecondition::AllDownstreamsReady) {
            // test for precondition: any downstream ready or all downstreams ready

            // FIXME: for no_drop strategy, we should continue to test precondition until it is satisfied
            // currently you have to disable the precondition for no_drop strategy is work correctly

            // count the number of downstreams that are ready, apply precondition
            size_t num_downstream_ready = 0;
            for (auto &ds : m_downstreams) {
                bool ds_ready = false;
                RDX_INFO_DEV(m_node_logger, __func__, PRINT_THREAD_ID,
                             "Testing precondition for downstream {}", ds.get_downstream_spec().get_name());

                // when testing precondition, we use the downstream's delivery policy
                auto &ds_policy = ds.get_downstream_spec().get_delivery_policy();

                // check if downstream is ready
                auto &retry_policy = ds_policy.get_retry_policy();
                auto fallback_wait_time = retry_policy.get_fallback_wait_time_retry_response();
                auto ping_wait_time = retry_policy.get_wait_time_retry_response().value_or(fallback_wait_time);
                ds_ready = _ping(ds, ping_wait_time);

                RDX_INFO_DEV(m_node_logger, __func__,
                             "Downstream readiness is: {}", ds_ready ? "READY" : "NOT READY");

                // count the number of downstreams that are ready
                num_downstream_ready += ds_ready ? 1 : 0;

                // if any downstream is ready, break
                if (request_precondition == DeliveryPrecondition::AnyDownstreamReady) {
                    if (num_downstream_ready > 0) {
                        precondition_satisfied = true;
                        break;
                    }
                } else if (request_precondition == DeliveryPrecondition::AllDownstreamsReady) {
                    if (num_downstream_ready == m_downstreams.size()) {
                        precondition_satisfied = true;
                        break;
                    }
                }
            }
        }

        if (!precondition_satisfied) {
            RDX_INFO_DEV(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Precondition is not satisfied");
            return DeliveryResult_t{DeliveryResultCode::NotTried};
        }

        RDX_INFO_DEV(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Precondition is satisfied, start delivery ...");

        // create target delivery data
        const bool pure_detach = m_has_detach_downstream && !needs_outgoing_frame_payload();
        TargetData_t target_data;
        _create_target_data_with_policy(
            target_data,
            task.get_request(),
            pure_detach ? FramePayloadPolicy::Detach : FramePayloadPolicy::Keep);
#ifdef RDX_ENABLE_PERF_PROFILE
        const int64_t _rdx_target_fn = ::redoxi_works::perf_detail::extract_goal_frame_num(target_data.get_goal());
        if (_rdx_target_fn >= 0) {
            RDX_PERF_SCOPE_SET_FRAME(_rdx_deliver_main_scope, _rdx_target_fn);
        }
#endif

        // do whatever preprocessing you need
        if (m_cb_on_deliver_task_begin) {
            auto ret = m_cb_on_deliver_task_begin(target_data, task);
            if (ret != 0) {
                RDX_LOG_WARN(m_node_logger, __func__, "{}", "on_deliver_before callback failed");
            }
        }

        // publish data message
        {
            auto ret = _publish_data_message(&task.get_request().get_source_data(), &target_data);
            if (ret != 0) {
                RDX_LOG_WARN(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Failed to publish data message");
            }
        }

        // publish visualization message
        {
            auto ret = _publish_visualization_message(&task.get_request().get_source_data(), &target_data);
            if (ret != 0) {
                RDX_LOG_WARN(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Failed to publish visualization message");
            }
        }

        // publish probe message
        {
            auto ret = _publish_probe_message(&task.get_request().get_source_data(), &target_data);
            if (ret != 0) {
                RDX_LOG_WARN(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Failed to publish probe message");
            }
        }

        //! Deliver data
        DeliveryResult_t result;
        {
            bool delivered_to_any_downstream = false;
            static constexpr bool kHasPolicyAwareConversion =
                requires(const DeliveryRequest_t &req, TargetData_t &td, FramePayloadPolicy policy) {
                    {
                        req.to_target_data(td, policy)
                    } -> std::convertible_to<int>;
                };
            std::optional<TargetData_t> detached_target_data;

            // deliver to all downstreams, if any delivery succeeds, the result is regarded as success
            for (auto &ds : m_downstreams) {
                TargetData_t *ds_target_ptr = &target_data;
                if (!pure_detach &&
                    ds.get_downstream_spec().get_frame_payload_policy() == FramePayloadPolicy::Detach) {
                    if (!detached_target_data.has_value()) {
                        if constexpr (kHasPolicyAwareConversion) {
                            if (!m_cb_on_deliver_task_begin) {
                                detached_target_data.emplace();
                                _create_target_data_with_policy(
                                    *detached_target_data, task.get_request(), FramePayloadPolicy::Detach);
                            } else {
                                detached_target_data.emplace(target_data);
                                image_utils::detach_goal_frame_payload(detached_target_data->get_goal());
                            }
                        } else {
                            detached_target_data.emplace(target_data);
                            image_utils::detach_goal_frame_payload(detached_target_data->get_goal());
                        }
                    }
                    ds_target_ptr = &detached_target_data.value();
                }

                SendResult_t result_for_ds;
                auto ret = _deliver_data_with_retry(&result_for_ds, *ds_target_ptr,
                                                    ds, task.get_request(), request_delivery_policy);

                // notify the callback
                if (m_cb_on_deliver_to_downstream_finish) {
                    m_cb_on_deliver_to_downstream_finish(*ds_target_ptr, result_for_ds, task.get_request(), ds);
                }
                if (ret != 0) {
                    RDX_INFO_DEV(m_node_logger, __func__,
                                 "Failed to deliver data to downstream {}",
                                 ds.get_downstream_spec().get_name());
                } else {
                    delivered_to_any_downstream = true;
                }
            }

            if (!delivered_to_any_downstream) {
                RDX_INFO_DEV(m_node_logger, __func__, "{}", "Failed to deliver data to any downstream");
                result = DeliveryResult_t{DeliveryResultCode::TriedButFailed};
            } else {
                RDX_INFO_DEV(m_node_logger, __func__, "{}", "Successfully delivered data to some downstreams");
                result = DeliveryResult_t{DeliveryResultCode::Success};
            }
        }

        // do whatever postprocessing you need
        if (m_cb_on_deliver_task_finish) {
            auto ret = m_cb_on_deliver_task_finish(target_data, task, result);
            if (ret != 0) {
                RDX_LOG_WARN(m_node_logger, __func__, "{}", "on_deliver_after callback failed");
            }
        }

        return result;
    }

    //! delivery data to downstream, with retry logic
    //! allow target_data to change during the process, based on different retries
    virtual int
        _deliver_data_with_retry(SendResult_t *output_result,
                                 TargetData_t &target_data,
                                 const Downstream_t &ds,
                                 const DeliveryRequest_t &request,
                                 const DeliveryPolicy_t *prefer_delivery_policy = nullptr)
    {
        //! Set up retry strategy
        int attempts = 0;
        RDX_LOG_DEBUG(m_node_logger, __func__, "[msg_uuid={}] Delivering data to downstream {}",
                      boost::uuids::to_string(target_data.get_source_data_uuid()),
                      ds.get_downstream_spec().get_name());

        //! use the preferred delivery policy if provided, otherwise use the downstream's delivery policy
        const DeliveryPolicy_t *delivery_policy = nullptr;
        if (prefer_delivery_policy != nullptr) {
            delivery_policy = prefer_delivery_policy;
        } else {
            delivery_policy = &ds.get_downstream_spec().get_delivery_policy();
        }
        const auto &retry_policy = delivery_policy->get_retry_policy();

        // get the retry parameters
        bool no_drop = delivery_policy->get_drop_strategy() == DropStrategy::NoDrop;
        auto max_attempts = retry_policy.get_number_of_retry(true).value() + 1; // +1 for the first attempt
        auto timeout_each_attempt = retry_policy.get_wait_time_retry_response(true).value();
        auto interval_between_attempts = retry_policy.get_wait_time_between_retry(true).value();
#ifndef RDX_DISABLE_DEBUG
        auto msg_uuid = target_data.get_source_data_uuid();
#endif

        // deliver until max attempts reached, or until success when no drop is required
        RDX_INFO_DEV(m_node_logger, __func__,
                     "Delivering data to downstream {}, max attempts: {}, timeout each attempt: {}, interval between attempts: {}",
                     ds.get_downstream_spec().get_name(), max_attempts,
                     timeout_each_attempt.count(), interval_between_attempts.count());

        // in case of timeout, we will wait again until we get a definite response
        SendTimeoutCallback_t timeout_callback =
#ifndef RDX_DISABLE_DEBUG
            [this, msg_uuid, &ds](const typename SyncActionSender_t::Goal_t &goal,
#else
            [this](const typename SyncActionSender_t::Goal_t &goal,
#endif
                                  typename SyncActionSender_t::ActionClient_t &client,
                                  TimeUnit_t time_waited,
                                  typename SyncActionSender_t::GoalHandleFuture_t &goal_handle_future) {
                (void)goal;
                (void)client;
                (void)time_waited;
                (void)goal_handle_future;
                if (!_is_shutting_down()) {
                    RDX_INFO_DEV(m_node_logger, __func__,
                                 "[msg_uuid={}] Timeout after waiting for {} {} for downstream {}, do it again",
                                 boost::uuids::to_string(msg_uuid), time_waited.count(),
                                 _get_time_unit_name<TimeUnit_t>(), ds.get_downstream_spec().get_name());
                    return ActionAfterTimeout::WaitAgain;
                } else {
                    RDX_INFO_DEV(m_node_logger, __func__,
                                 "[msg_uuid={}] Timeout after waiting for {} {} for downstream {}, ros2 is shutting down, do nothing",
                                 boost::uuids::to_string(msg_uuid), time_waited.count(),
                                 _get_time_unit_name<TimeUnit_t>(), ds.get_downstream_spec().get_name());
                    return ActionAfterTimeout::NoAction;
                }
            };

        // FIXME: for no_drop and shared memory delivery, it will have problem,
        // where the frame is still being sent when timeout is triggered.
        // There is no easy solution, because even if the frame is sent, the shared memory can still timeout before the message reaches downstream
        // currently a workaround is to set shared memory timeout to inf, and handle it in the last node.
        // TODO: find a better solution, consider using builtin shared memory (in fastDDS or cycloneDDS)
        while (attempts < max_attempts || no_drop) {
            if (_is_shutting_down()) {
                // system is shutting down, get out
                return -1;
            }

            {
                RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] _is_shutting_down()={}", boost::uuids::to_string(msg_uuid), _is_shutting_down());
                RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] rclcpp::ok()={}", boost::uuids::to_string(msg_uuid), rclcpp::ok());
                RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] parent node state={}", boost::uuids::to_string(msg_uuid), m_parent_lifecycle_node->get_current_state().id());
            }

            // for no_drop, we need to keep trying until the frame is delivered (return in the loop)
            //! Publish the frame to the debug topic
            RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] Publishing frame to debug topic", boost::uuids::to_string(msg_uuid));
            _debug_publish_sending_to_downstream(nullptr, &target_data, ds, attempts + 1, max_attempts);

            //! Send the frame to the downstream
            RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] Sending frame to downstream {} (attempt {}/{}, no_drop={})",
                         boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name(),
                         attempts + 1, max_attempts, no_drop ? "true" : "false");

            SendResult_t result;
            if (timeout_each_attempt < DefaultTimeUnit_t::zero()) {
                // wait indefinitely, until we get a definite response
                result = _send_data_to_downstream(target_data, ds,
                                                  SyncActionSender_t::InfiniteWaitTime,
                                                  request.send_goal_options,
                                                  timeout_callback);
            } else {
                // wait for a certain amount of time, do it again and again until we get a definite response
                result = _send_data_to_downstream(target_data, ds,
                                                  timeout_each_attempt, request.send_goal_options,
                                                  timeout_callback);
            }

            if (output_result != nullptr) {
                *output_result = result;
            }

            if (!result.goal_handle_future.valid()) {
                RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] Not sending frame to downstream {}, goal handle future is invalid",
                             boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name());
            } else {
                bool wait_indefinitely = timeout_each_attempt < DefaultTimeUnit_t::zero();

                if (result.response_code.has_value()) {
                    // it has a response code, check it
                    switch (*result.response_code) {
                        case ActionDownstreamResponse::ACCEPTED:
                            RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] Frame accepted by downstream {}",
                                         boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name());

                            //! Publish the frame sent message
                            _debug_publish_sent_to_downstream(nullptr, &target_data, ds, attempts + 1, max_attempts);

                            return 0; // Success
                        case ActionDownstreamResponse::REJECTED:
                            RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] Frame rejected by downstream {}",
                                         boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name());
                            break;
                        case ActionDownstreamResponse::TIMEOUT:
                            // RDX_INFO_DEV(m_parent_node, __func__, PRINT_THREAD_ID, "[msg_uuid={}] Timeout while sending frame to downstream {}",
                            //              boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name());
                            // should not resend if timeout, we should wait again until we get a definite response
                            // otherwise, downstream may receive overlapping messages
                            // we have retried waiting if timeout until we get a definite response, so it is impossible to get here
                            RDX_RAISE_ERROR("{}: Unexpected outcome: timeout while sending frame to downstream {}",
                                            __func__, ds.get_downstream_spec().get_name());
                    }
                } else {
                    // TODO: this branch is not necessary anymore, it should never reach here
                    // may or maynot have a response code, check the goal handle future
                    if (wait_indefinitely) {
                        //! Wait indefinitely for the goal handle future
                        RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] Waiting indefinitely for the goal handle future from downstream {}",
                                     boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name());
                        auto goal_handle = result.goal_handle_future.get();
                        if (goal_handle) {
                            result.response_code = ActionDownstreamResponse::ACCEPTED;
                            result.goal_handle = goal_handle;
                            if (output_result != nullptr) {
                                *output_result = result;
                            }
                            return 0; // Success
                        }
                    } else {
                        //! Regard as failure without additional waiting
                        RDX_RAISE_ERROR("{}: Unexpected outcome: timeout while waiting for goal handle from downstream {}",
                                        __func__, ds.get_downstream_spec().get_name());
                    }
                }
            }

            attempts++;
            if (attempts < max_attempts) {
                RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] Retrying frame delivery to downstream {} (attempt {}/{})",
                             boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name(), attempts + 1, max_attempts);
            }

            // sleep for the interval between attempts
            std::this_thread::sleep_for(interval_between_attempts);
        }

        _debug_publish_failed_to_send_to_downstream(nullptr, &target_data, ds, attempts, max_attempts);

        RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] Failed to deliver frame to downstream {} after {} attempts",
                     boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name(), max_attempts);
        return -1;
    }

    //! send a single piece of data to downstream
    virtual SendResult_t _send_data_to_downstream(const TargetData_t &target_data,
                                                  const Downstream_t &ds,
                                                  TimeUnit_t timeout,
                                                  std::optional<typename DeliveryRequest_t::SendGoalOptions_t> send_goal_options = std::nullopt,
                                                  std::optional<SendTimeoutCallback_t> timeout_callback = std::nullopt)
    {
        //! Get the action client for the downstream
        auto client = ds.get_action_client();
        if (client == nullptr) {
            RDX_RAISE_ERROR("{}: {} Action client is nullptr", __func__, ds.get_downstream_spec().get_name());
        }

        //! Create a goal object and populate it with frame message data
        auto &goal = target_data.get_goal();
        RDX_LOG_DEBUG(m_node_logger, __func__, "[msg_uuid={}] Sending goal to downstream {}",
                      boost::uuids::to_string(target_data.get_source_data_uuid()),
                      ds.get_downstream_spec().get_name());

#ifdef RDX_ENABLE_PERF_PROFILE
        RDX_PERF_NODE_SCOPE(_perf_node_name());
        const auto &_rdx_ds_name = ds.get_downstream_spec().get_name();
        RDX_PERF_CTX_SCOPE(
            _rdx_ds_name.c_str(),
            ::redoxi_works::perf::to_uuid_array(target_data.get_source_data_uuid()),
            ::redoxi_works::perf::to_uuid_array(target_data.get_source_task_metadata().source_task_id),
            ::redoxi_works::perf_detail::extract_goal_frame_num(goal));
#endif

        //! Use SyncActionSender to send the goal and wait for the response
        SyncActionSender_t sender;
        // auto logging_callbacks = sender.template get_logging_callbacks<ActionDataTrait_t>(goal);
        // auto result = sender.template send<ActionDataTrait_t>(goal, *client, timeout, logging_callbacks);
        auto result = sender.template send<ActionDataTrait_t>(goal, *client, timeout, send_goal_options, timeout_callback);

        return result;
    }

    //! Ping the downstream node
    //! @return true if success, otherwise false
    virtual bool _ping(const Downstream_t &ds, TimeUnit_t timeout)
    {
        //! Create a target data object for pinging
        TargetData_t target_data;
        target_data.set_source_data_uuid(boost::uuids::random_generator()());
        ActionDataTrait_t::mark_with_control_signal(target_data.get_goal(), ControlSignalCode::Ping);

        //! Send the ping message to the downstream
        auto result = _send_data_to_downstream(target_data, ds, timeout);

        //! Check the response
        if (timeout == DefaultTimeUnit_t(0)) {
            //! If timeout is 0, return false as we cannot get a response in no time
            return false;
        } else if (timeout > DefaultTimeUnit_t(0)) {
            //! If timeout is positive, check the response code
            //! Anything other than ACCEPTED is considered not ready
            return result.response_code.has_value() &&
                   result.response_code.value() == ActionDownstreamResponse::ACCEPTED;
        } else {
            //! If timeout is negative, wait indefinitely for the goal handle future
            result.goal_handle_future.wait();
            auto goal_handle = result.goal_handle_future.get();
            return goal_handle != nullptr;
        }
    }

  protected:
    // the status of the port, can be one of the following:
    // BEFORE_INIT, STARTED, STOPPED
    std::atomic<int> m_status = NodeStatusCode::BEFORE_INIT;

    // publish to debug topics?
    std::atomic<bool> m_publish_to_debug_topic{false};

    // init config
    std::shared_ptr<InitConfig_t> m_init_config;

    // downstreams
    std::vector<Downstream_t> m_downstreams;

    // cached downstream frame payload policy summary
    bool m_has_keep_downstream{false};
    bool m_has_detach_downstream{false};

    // the parent node
    rclcpp::Node *m_parent_node = nullptr;
    rclcpp_lifecycle::LifecycleNode *m_parent_lifecycle_node = nullptr;

    // data publishers
    std::shared_ptr<SourceDataPublisher_t> m_data_pub_source_data;
    std::shared_ptr<TargetDataPublisher_t> m_data_pub_target_data;

    // visualization publishers
    std::shared_ptr<SourceVisualizationPublisher_t> m_vis_pub_source_data;
    std::shared_ptr<TargetVisualizationPublisher_t> m_vis_pub_target_data;

    // probe publishers
    std::shared_ptr<SourceProbePublisher_t> m_probe_pub_source_data;
    std::shared_ptr<TargetProbePublisher_t> m_probe_pub_target_data;

  protected:
    // callback functions

    // callback function when a request is enqueued, to transform the request
    std::function<void(DeliveryRequest_t &request)> m_cb_on_request_enqueued;

    //! Transform target data, (output_target_data, input_task)-> error_code
    std::function<int(TargetData_t &output,
                      const DeliveryTask_t &input)>
        m_cb_on_deliver_task_begin;

    //! Clean target data, (output_target_data, input_task)-> error_code
    std::function<int(TargetData_t &output,
                      const DeliveryTask_t &input,
                      const DeliveryResult_t &result)>
        m_cb_on_deliver_task_finish;

    //! callback function when data is sent to a downstream, failure or success
    std::function<void(TargetData_t &output,
                       SendResult_t &result,
                       const DeliveryRequest_t &request,
                       const Downstream_t &ds)>
        m_cb_on_deliver_to_downstream_finish;

  public:
    //! set the callback function when a request is enqueued
    void set_callback_on_request_enqueued(std::function<void(DeliveryRequest_t &request)> cb)
    {
        m_cb_on_request_enqueued = cb;
    }

    //! set the callback function to transform the target data before delivery to any downstream
    void set_callback_on_deliver_task_begin(std::function<int(TargetData_t &target_data, const DeliveryTask_t &task)> cb)
    {
        m_cb_on_deliver_task_begin = cb;
    }

    //! set the callback function to clean the target data after (failed or succeeded) delivery task is finished
    void set_callback_on_deliver_task_finish(std::function<int(TargetData_t &target_data, const DeliveryTask_t &task, const DeliveryResult_t &result)> cb)
    {
        m_cb_on_deliver_task_finish = cb;
    }

    //! set the callback function to clean the target data after (failed or succeeded) delivery to a single downstream is finished
    void set_callback_on_deliver_to_downstream_finish(
        std::function<void(TargetData_t &output,
                           SendResult_t &result,
                           const DeliveryRequest_t &request,
                           const Downstream_t &ds)>
            cb)
    {
        m_cb_on_deliver_to_downstream_finish = cb;
    }

    /**
     * @brief Set the profiler role label for this port (e.g. "callee" or "output").
     * @param role Port role label used as peer tag when profiling.
     */
    void set_perf_port_role(const std::string &role)
    {
#ifdef RDX_ENABLE_PERF_PROFILE
        m_perf_port_role = role;
#else
        (void)role;
#endif
    }

    /**
     * @brief Get the profiler role label for this port.
     * @return Port role label, or "-" if unset.
     */
    const std::string &get_perf_port_role() const
    {
#ifdef RDX_ENABLE_PERF_PROFILE
        return m_perf_port_role;
#else
        static const std::string empty_role = "-";
        return empty_role;
#endif
    }

  private:
    //! used tbb to process the delivery tasks
    std::shared_ptr<DeliveryTaskNode_t> m_delivery_task_node;
    std::shared_ptr<tbb::flow::graph> m_delivery_graph;
    tbb::task_group m_task_group; // all async tasks
    rclcpp::Logger m_node_logger;

    // check if all downstreams are ready (action servers started)
    std::atomic<bool> m_checked_downstreams_online{false};

#ifdef RDX_ENABLE_PERF_PROFILE
    std::string m_perf_port_role{"-"};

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

    const char *_perf_resolve_peer(const char *ctx_peer) const noexcept
    {
        if (!m_perf_port_role.empty() && m_perf_port_role != "-") {
            return m_perf_port_role.c_str();
        }
        if (ctx_peer && ctx_peer[0] != '\0' && std::string_view(ctx_peer) != "-") {
            return ctx_peer;
        }
        if (m_downstreams.size() == 1) {
            return m_downstreams[0].get_downstream_spec().get_name().c_str();
        }
        return "-";
    }
#endif

    auto _get_node_logger() const
    {
        if (m_parent_lifecycle_node) {
            return m_parent_lifecycle_node->get_logger();
        } else {
            return m_parent_node->get_logger();
        }
    }

    //! check if the node or ros2 system is shutting down
    bool _is_shutting_down() const
    {
        bool is_shutting_down = !rclcpp::ok();
        if (m_parent_lifecycle_node) {
            is_shutting_down |= m_parent_lifecycle_node->get_current_state().id() == lifecycle_msgs::msg::State::TRANSITION_STATE_SHUTTINGDOWN;
        }
        return is_shutting_down;
    }
};

//! Concept to enforce a type to be convertible to AsyncActionOutputPort
template <typename T>
concept AsyncActionOutputPortConcept = requires(T a)
{
    {std::is_base_of_v<AsyncActionOutputPort<typename T::MasterSpec_t>, T>};
};


} // namespace redoxi_works