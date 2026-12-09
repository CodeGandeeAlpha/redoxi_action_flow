#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <concepts>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <future>
#include <limits>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <string_view>
#include <thread>
#include <vector>
#include <rclcpp_action/rclcpp_action.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <boost/uuid/uuid_generators.hpp>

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
#include <redoxi_common_cpp/ros_utils/SyncActionSender.hpp>

#include <redoxi_common_nodes/redoxi_common_nodes.hpp>
#include <redoxi_common_nodes/async_action_port/AsyncActionOutputTypes.hpp>
#include <redoxi_common_nodes/async_action_port/InProcActionRegistry.hpp>
#include <redoxi_common_nodes/async_action_port/PortServerGoalHandle.hpp>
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
        // Wake any blocked window/backoff/enqueue waits before stopping and joining the delivery worker
        abort_waiting();
        _stop_delivery_worker();
        try {
            _release_all_in_flight_entries();
        } catch (...) {
        }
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
    using ActionClient_t = rclcpp_action::Client<ActionType_t>;
    using GoalHandle_t = typename ActionClient_t::GoalHandle;
    using WrappedResult_t = typename GoalHandle_t::WrappedResult;
    using ResultFuture_t = std::shared_future<WrappedResult_t>;
    using ResultPromise_t = std::promise<WrappedResult_t>;
    using ResultCallback_t = decltype(std::declval<typename DeliveryRequest_t::SendGoalOptions_t>().result_callback);

  private:
    struct InFlightEntry {
        uint64_t entry_id{0};
        std::atomic<bool> completed{false};
        std::chrono::steady_clock::time_point sent_at{std::chrono::steady_clock::now()};
        typename GoalHandle_t::SharedPtr goal_handle;
        rclcpp_action::GoalUUID goal_id{};
        bool is_inproc{false};
#if RDX_ENABLE_INTRA_PROCESS
        std::weak_ptr<inproc::InProcGoalState<ActionType_t>> inproc_goal_state;
        std::weak_ptr<inproc::InProcActionEndpoint<ActionType_t>> inproc_endpoint;
        std::vector<inproc::InProcFrameLease> frame_leases;
#endif
#if RDX_ENABLE_INTER_PROCESS
        std::vector<shared_memory::PosixShmFrameLease> shm_leases;
#endif
        std::shared_ptr<ResultPromise_t> result_promise;
        ResultCallback_t user_result_callback;
    };

    struct QueuedDeliveryItem {
        DeliveryTask_t task;
#if RDX_ENABLE_INTRA_PROCESS
        std::vector<inproc::InProcFrameLease> pinned_leases;
#endif
#if RDX_ENABLE_INTER_PROCESS
        std::vector<shared_memory::PosixShmFrameLease> pinned_shm_leases;
#endif
    };

#if RDX_ENABLE_INTER_PROCESS
    enum class ExternalKeepTransport : uint8_t {
        None = 0,
        PosixShm = 1,
        InlineDds = 2,
    };
#endif

#if RDX_ENABLE_INTRA_PROCESS
    struct DownstreamBindingState {
        std::string resolved_action_name;
        uint64_t cached_epoch{0};
        std::weak_ptr<inproc::InProcActionEndpoint<ActionType_t>> cached_endpoint;
    };
#endif

    struct DownstreamWindowState {
        int64_t max_in_flight{4};
        TimeUnit_t watchdog_timeout{std::chrono::duration_cast<TimeUnit_t>(std::chrono::seconds(10))};
        int64_t in_flight{0};
        std::vector<std::shared_ptr<InFlightEntry>> active_entries;
    };

    struct WindowControlBlock {
        std::mutex mutex;
        std::condition_variable cv;
        std::vector<std::shared_ptr<DownstreamWindowState>> windows;
        std::atomic<bool> stopping{false};
    };

  public:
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

        if (_is_aborting_or_shutting_down()) {
            RDX_LOG_WARN(m_node_logger, __func__, true, "[{}] node is shutting down or port stopping, cannot push request", __func__);
            return false;
        }

        // first time check if all downstreams are ready (action servers / in-proc endpoints registered)
        if (!m_checked_downstreams_online) {
            _ensure_downstream_bindings_initialized();
            RDX_INFO_DEV(m_node_logger, __func__, false, "Waiting for all {} downstreams to be online...", m_downstreams.size());
            for (size_t i = 0; i < m_downstreams.size(); ++i) {
                auto &ds = m_downstreams[i];
                RDX_INFO_DEV(m_node_logger, __func__, false, "Connecting to downstream '{}'...", ds.get_downstream_spec().get_action_name());
#if RDX_ENABLE_INTRA_PROCESS && !RDX_ENABLE_INTER_PROCESS
                const std::string resolved_name = _get_downstream_resolved_action_name(i);
                auto should_abort = [this]() { return this->_is_aborting_or_shutting_down(); };
                while (!inproc::InProcActionRegistry::instance().template wait_for_endpoint<ActionType_t>(
                    resolved_name, std::chrono::milliseconds(50), should_abort)) {
                    if (_is_aborting_or_shutting_down()) {
                        RDX_LOG_WARN(m_node_logger, __func__, false,
                                     "Aborted waiting for in-process downstream '{}' (resolved '{}') to come online",
                                     ds.get_downstream_spec().get_action_name(), resolved_name);
                        return false;
                    }
                }
#elif !RDX_ENABLE_INTRA_PROCESS && RDX_ENABLE_INTER_PROCESS
                auto client = ds.get_action_client();

                // not even has a client?
                if (client == nullptr) {
                    RDX_RAISE_ERROR("[{}] no client for downstream '{}', did you init the downstream?", __func__, ds.get_downstream_spec().get_action_name());
                }

                // wait for action server to be online in interruptible slices
                while (!client->wait_for_action_server(std::chrono::milliseconds(50))) {
                    if (_is_aborting_or_shutting_down()) {
                        RDX_LOG_WARN(m_node_logger, __func__, false,
                                     "Aborted waiting for downstream '{}' to come online",
                                     ds.get_downstream_spec().get_action_name());
                        return false;
                    }
                }
#else
                // Hybrid mode: accept either a co-located in-process endpoint or an external DDS server.
                const std::string resolved_name = _get_downstream_resolved_action_name(i);
                auto client = ds.get_action_client();
                auto should_abort = [this]() { return this->_is_aborting_or_shutting_down(); };
                while (true) {
                    if (_resolve_inproc_endpoint(i) != nullptr) {
                        break;
                    }
                    if (client != nullptr && client->action_server_is_ready()) {
                        (void)_resolve_inproc_endpoint(i);
                        break;
                    }
                    if (_is_aborting_or_shutting_down()) {
                        RDX_LOG_WARN(m_node_logger, __func__, false,
                                     "Aborted waiting for downstream '{}' to come online",
                                     ds.get_downstream_spec().get_action_name());
                        return false;
                    }
                    if (inproc::InProcActionRegistry::instance().template wait_for_endpoint<ActionType_t>(
                            resolved_name, std::chrono::milliseconds(10), should_abort)) {
                        break;
                    }
                    if (_is_aborting_or_shutting_down()) {
                        RDX_LOG_WARN(m_node_logger, __func__, false,
                                     "Aborted waiting for downstream '{}' to come online",
                                     ds.get_downstream_spec().get_action_name());
                        return false;
                    }
                    if (client != nullptr && client->wait_for_action_server(std::chrono::milliseconds(10))) {
                        break;
                    }
                }
#endif
            }
            m_checked_downstreams_online = true;
        }

        QueuedDeliveryItem item;
        _create_frame_delivery_task(request, item.task);
#if RDX_ENABLE_INTRA_PROCESS
        // Pin any "inproc" tokens referenced by the request BEFORE try_push_request() returns
        // (and therefore before upstream PullProcessSendHandler calls succeed() on the source goal).
        inproc::pin_request_inproc_tokens(request, item.pinned_leases);
#endif
#if RDX_ENABLE_INTER_PROCESS
        // Pin any "posix_shm" tokens referenced by the request BEFORE try_push_request() returns
        // (and therefore before upstream PullProcessSendHandler calls succeed() on the source goal).
        (void)posix_shm::pin_request_shm_tokens(request, item.pinned_shm_leases);
#endif
        {
            std::lock_guard<std::mutex> lock(m_queue_mutex);
            if (!m_worker_running || m_worker_stop_requested || _is_aborting_or_shutting_down() ||
                m_delivery_queue.size() >= m_delivery_queue_capacity) {
                return false;
            }
            m_delivery_queue.push_back(std::move(item));
        }
        m_queue_not_empty_cv.notify_one();
        return true;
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
            // Event-driven wait until enqueue succeeds or port aborts/stops
            int64_t attempt = 0;
            while (!_is_aborting_or_shutting_down() && m_status == NodeStatusCode::STARTED) {
                if (try_push_request(request)) {
                    success = true;
                    break;
                }
                if (_is_aborting_or_shutting_down() || m_status != NodeStatusCode::STARTED) {
                    break;
                }
                attempt++;
                RDX_INFO_DEV(m_node_logger, __func__, false,
                             "[msg_uuid={}] enqueue attempt {}/inf failed, waiting for slot...",
                             msg_uuid_str, attempt);
                std::unique_lock<std::mutex> lock(m_queue_mutex);
                m_queue_not_full_cv.wait_for(lock, std::chrono::milliseconds(50), [this]() {
                    return m_delivery_queue.size() < m_delivery_queue_capacity ||
                           m_worker_stop_requested ||
                           !m_worker_running ||
                           _is_aborting_or_shutting_down() ||
                           m_status != NodeStatusCode::STARTED;
                });
                if (m_worker_stop_requested || !m_worker_running) {
                    break;
                }
            }
#ifdef RDX_ENABLE_PERF_PROFILE
            _rdx_enqueue_attempts = attempt + 1;
#endif
            (void)attempt;
            if (success) {
                RDX_INFO_DEV(m_node_logger, __func__, false,
                             "[msg_uuid={}] succeeded after {} enqueue attempts",
                             msg_uuid_str, attempt + 1);
            } else {
                RDX_INFO_DEV(m_node_logger, __func__, false,
                             "[msg_uuid={}] failed to push request, port stopping or node shutting down",
                             msg_uuid_str);
            }
        } else if (drop_frame_strategy == DropStrategy::DropAsNeeded) {
            // Try up to max attempts if dropping is allowed
            for (int64_t attempt = 0; attempt < max_attempts && !_is_aborting_or_shutting_down() && m_status == NodeStatusCode::STARTED; ++attempt) {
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
                if (attempt + 1 < max_attempts && interval_between_attempts > TimeUnit_t::zero() &&
                    !_is_aborting_or_shutting_down() && m_status == NodeStatusCode::STARTED) {
                    std::unique_lock<std::mutex> lock(m_queue_mutex);
                    m_queue_not_full_cv.wait_for(lock, interval_between_attempts, [this]() {
                        return m_delivery_queue.size() < m_delivery_queue_capacity ||
                               m_worker_stop_requested ||
                               !m_worker_running ||
                               _is_aborting_or_shutting_down() ||
                               m_status != NodeStatusCode::STARTED;
                    });
                    if (m_worker_stop_requested || !m_worker_running) {
                        break;
                    }
                }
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

    /**
     * @brief Block until all queued and in-progress delivery tasks on this port have completed.
     * @details If abort_waiting() was invoked, queued tasks are discarded immediately and this
     *          method returns as soon as any currently executing delivery finishes unwinding.
     */
    void wait_for_all_requests()
    {
        std::unique_lock<std::mutex> lock(m_queue_mutex);
        if (m_worker_running && std::this_thread::get_id() == m_delivery_worker_id) {
            return;
        }
        m_queue_drained_cv.wait(lock, [this]() {
            return (m_delivery_queue.empty() && !m_task_in_progress) ||
                   (!m_worker_running && !m_task_in_progress);
        });
    }

    /**
     * @brief Abort all blocked sliding-window, backoff, and enqueue waits on this output port.
     * @details Marks the port as stopping, clears pending queued tasks, and wakes every condition
     *          variable so blocked NoDrop sends, push_request(), and wait_for_all_requests() calls
     *          return promptly during node deactivation, shutdown, or destruction. Safe to call
     *          multiple times from any thread. Subsequent start() clears the stopping flag so
     *          stop->start reuse works cleanly.
     */
    void abort_waiting()
    {
        {
            std::lock_guard<std::mutex> lock(m_window_state->mutex);
            m_window_state->stopping.store(true, std::memory_order_release);
        }
        m_window_state->cv.notify_all();
        std::deque<QueuedDeliveryItem> drained_queue;
        {
            std::lock_guard<std::mutex> lock(m_queue_mutex);
            drained_queue.swap(m_delivery_queue);
        }
        m_queue_not_empty_cv.notify_all();
        m_queue_not_full_cv.notify_all();
        m_queue_drained_cv.notify_all();
        drained_queue.clear();
    }

    /**
     * @brief Get the current in-flight goal count for a downstream channel.
     * @param downstream_index Zero-based index into get_downstreams().
     * @return Number of currently active in-flight goals, or 0 if index is out of range.
     */
    int64_t get_in_flight_count(size_t downstream_index) const
    {
        std::lock_guard<std::mutex> lock(m_window_state->mutex);
        if (downstream_index >= m_window_state->windows.size() || !m_window_state->windows[downstream_index]) {
            return 0;
        }
        return m_window_state->windows[downstream_index]->in_flight;
    }

    /**
     * @brief Sweep all configured downstreams and reclaim expired in-flight entries via the watchdog.
     * @param require_saturated If true, only sweep downstreams whose window is currently saturated
     *                          (in_flight >= max_in_flight). If false, sweep any downstream with
     *                          expired entries and a positive watchdog timeout.
     * @return Number of expired in-flight entries reclaimed.
     */
    size_t check_in_flight_watchdogs(bool require_saturated = false)
    {
        std::vector<size_t> all_indices;
        all_indices.reserve(m_downstreams.size());
        for (size_t i = 0; i < m_downstreams.size(); ++i) {
            all_indices.push_back(i);
        }
        return _reclaim_expired_entries_for_indices(all_indices, require_saturated);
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
        if (init_config == nullptr) {
            RDX_RAISE_ERROR("[{}] init_config must not be nullptr", __func__);
        }

        // Validate downstream sliding-window parameters before creating resources
        for (const auto &spec : init_config->get_downstream_specs()) {
            if (spec.get_max_in_flight() <= 0) {
                RDX_RAISE_ERROR("[{}] Invalid max_in_flight={} for downstream '{}' (must be > 0)",
                                __func__, spec.get_max_in_flight(), spec.get_name());
            }
        }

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

        // initialize per-downstream sliding-window tracking state
        _init_downstream_windows();

        // initialize per-downstream in-process registry binding cache
        _init_downstream_bindings();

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

        // clear stopping flag so stop->start reuse remains operational
        {
            std::lock_guard<std::mutex> lock(m_window_state->mutex);
            m_window_state->stopping.store(false, std::memory_order_release);
        }

        // custom start logic
        {
            auto ret = _start();
            if (ret != 0) {
                RDX_RAISE_ERROR("[{}] failed to start the port", __func__);
            }
        }

        // spawn per-port dedicated delivery worker thread
        _start_delivery_worker();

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

        // drain remaining tasks (or exit immediately if abort_waiting() was called) and join worker
        _stop_delivery_worker();

        // release any still-in-flight entries so cyclic goal_handle -> result_callback -> entry
        // references and pinned SHM/in-proc leases drop deterministically before stop() returns
        _release_all_in_flight_entries();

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

    /**
     * @brief Query whether any non-Detach downstream currently resolves to a live co-located in-process peer.
     * @return True when RDX_ENABLE_INTRA_PROCESS is enabled and at least one Keep downstream resolves in-process.
     */
    bool has_inproc_keep_downstream()
    {
#if RDX_ENABLE_INTRA_PROCESS
        _ensure_downstream_bindings_initialized();
        for (size_t i = 0; i < m_downstreams.size(); ++i) {
            if (m_downstreams[i].get_downstream_spec().get_frame_payload_policy() == FramePayloadPolicy::Detach) {
                continue;
            }
            if (_resolve_inproc_endpoint(i) != nullptr) {
                return true;
            }
        }
#endif
        return false;
    }

    /**
     * @brief Query whether any non-Detach out-of-process downstream resolves to POSIX shared-memory transport.
     * @return True when RDX_ENABLE_INTER_PROCESS is enabled and at least one non-in-process Keep downstream
     *         selects POSIX shared memory (SharedMemory, or Auto with runtime POSIX SHM enabled).
     */
    bool has_posix_shm_keep_downstream()
    {
#if RDX_ENABLE_INTER_PROCESS
#    if RDX_ENABLE_INTRA_PROCESS
        _ensure_downstream_bindings_initialized();
#    endif
        for (size_t i = 0; i < m_downstreams.size(); ++i) {
            if (m_downstreams[i].get_downstream_spec().get_frame_payload_policy() == FramePayloadPolicy::Detach) {
                continue;
            }
#    if RDX_ENABLE_INTRA_PROCESS
            if (_resolve_inproc_endpoint(i) != nullptr) {
                continue;
            }
#    endif
            if (_should_use_posix_shm_for_external(m_downstreams[i])) {
                return true;
            }
        }
#endif
        return false;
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
    //! Configure the per-port bounded FIFO delivery queue (worker thread is spawned in start())
    //! @return 0 if success, otherwise return error code
    virtual int _create_task_delivery_graph()
    {
        const int64_t raw_buffer_size = static_cast<int64_t>(m_init_config->get_num_buffer_requests());
        std::lock_guard<std::mutex> lock(m_queue_mutex);
        m_delivery_queue_capacity = raw_buffer_size > 0 ? static_cast<size_t>(raw_buffer_size) : 1;
        m_delivery_queue.clear();
        m_worker_running = false;
        m_worker_stop_requested = false;
        m_task_in_progress = false;
        m_delivery_worker_id = std::thread::id{};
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
#if RDX_ENABLE_INTRA_PROCESS
                    inproc::materialize_goal_inproc_frames(target_pub_msg);
#endif
#if RDX_ENABLE_INTER_PROCESS
                    posix_shm::materialize_goal_to_raw(target_pub_msg);
#endif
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

        // default precondition is configured fallback delivery precondition
        auto request_precondition = m_init_config->get_fallback_delivery_precondition();

        // get the request's delivery policy, if any
        auto request_delivery_policy = task.get_request().get_delivery_policy();
        if (request_delivery_policy &&
            request_delivery_policy->get_precondition() != DeliveryPrecondition::DontCare) {
            request_precondition = request_delivery_policy->get_precondition();
        }

        // resolve effective drop policy across downstreams
        bool any_no_drop = false;
        bool all_no_drop = !m_downstreams.empty();
        for (const auto &ds : m_downstreams) {
            const bool ds_no_drop =
                (_resolve_effective_drop_strategy(ds, request_delivery_policy) == DropStrategy::NoDrop);
            any_no_drop |= ds_no_drop;
            all_no_drop &= ds_no_drop;
        }
        if (request_delivery_policy && request_delivery_policy->get_drop_strategy() == DropStrategy::NoDrop) {
            any_no_drop = true;
            if (!m_downstreams.empty()) {
                all_no_drop = true;
            }
        }

        // evaluate preconditions and local droppable window availability without sending Ping RPCs
        bool precondition_satisfied = false;
        if (request_precondition == DeliveryPrecondition::AnyDownstreamReady ||
            request_precondition == DeliveryPrecondition::AllDownstreamsReady) {
            RDX_INFO_DEV(m_node_logger, __func__, PRINT_THREAD_ID,
                         "Evaluating local sliding-window precondition (no Ping), wait={}",
                         any_no_drop ? "true" : "false");
            precondition_satisfied = _wait_or_check_precondition(request_precondition, any_no_drop);
        } else if (request_precondition == DeliveryPrecondition::DontCare ||
                   request_precondition == DeliveryPrecondition::NoPrecondition) {
            if (!m_downstreams.empty() && !any_no_drop) {
                // Every downstream is droppable: drop locally BEFORE target-data construction if all windows are full
                precondition_satisfied =
                    _wait_or_check_precondition(DeliveryPrecondition::AnyDownstreamReady, false);
            } else if (m_downstreams.size() == 1 && all_no_drop) {
                // Single NoDrop downstream: wait locally before building target data so abort avoids wasted copies
                precondition_satisfied =
                    _wait_or_check_precondition(DeliveryPrecondition::AllDownstreamsReady, true);
            } else {
                RDX_INFO_DEV(m_node_logger, __func__, PRINT_THREAD_ID, "{}",
                             "Precondition is set to dont care or no precondition, proceed with delivery");
                precondition_satisfied = !_is_aborting_or_shutting_down();
            }
        }

        if (!precondition_satisfied) {
            RDX_INFO_DEV(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Precondition is not satisfied or dropped locally");
            return DeliveryResult_t{DeliveryResultCode::NotTried};
        }

        RDX_INFO_DEV(m_node_logger, __func__, PRINT_THREAD_ID, "{}", "Precondition is satisfied, start delivery ...");

        // create target delivery data
        const bool pure_detach = m_has_detach_downstream && !needs_outgoing_frame_payload();
        TargetData_t target_data;
#if RDX_ENABLE_INTRA_PROCESS
        _ensure_downstream_bindings_initialized();
        using EndpointPtr_t = std::shared_ptr<inproc::InProcActionEndpoint<ActionType_t>>;
        std::vector<EndpointPtr_t> resolved_endpoints(m_downstreams.size());
        bool has_inproc_keep = false;
        size_t inproc_keep_count = 0;
#endif
#if RDX_ENABLE_INTER_PROCESS
        std::vector<ExternalKeepTransport> ds_ext_transport(
            m_downstreams.size(), ExternalKeepTransport::None);
        bool has_shm_keep = false;
#    if RDX_ENABLE_INTRA_PROCESS
        bool has_inline_dds_keep = false;
#    endif
#endif
        for (size_t i = 0; i < m_downstreams.size(); ++i) {
#if RDX_ENABLE_INTRA_PROCESS
            resolved_endpoints[i] = _resolve_inproc_endpoint(i);
#endif
            const bool is_keep =
                (m_downstreams[i].get_downstream_spec().get_frame_payload_policy() != FramePayloadPolicy::Detach);
            if (!is_keep) {
                continue;
            }
#if RDX_ENABLE_INTRA_PROCESS
            if (resolved_endpoints[i] != nullptr) {
                has_inproc_keep = true;
                ++inproc_keep_count;
                continue;
            }
#endif
#if RDX_ENABLE_INTER_PROCESS
            if (_should_use_posix_shm_for_external(m_downstreams[i])) {
                ds_ext_transport[i] = ExternalKeepTransport::PosixShm;
                has_shm_keep = true;
            } else {
                ds_ext_transport[i] = ExternalKeepTransport::InlineDds;
#    if RDX_ENABLE_INTRA_PROCESS
                has_inline_dds_keep = true;
#    endif
            }
#endif
        }

#if RDX_ENABLE_INTRA_PROCESS
        std::vector<inproc::InProcFrameLease> task_inproc_leases;
#endif
#if RDX_ENABLE_INTER_PROCESS
        std::vector<shared_memory::PosixShmFrameLease> task_shm_leases;
#endif
#if RDX_ENABLE_INTRA_PROCESS
        if (!pure_detach && has_inproc_keep) {
            inproc::InProcLeaseScope lease_scope;
            _create_target_data_with_policy(
                target_data, task.get_request(), FramePayloadPolicy::Keep);
            task_inproc_leases = lease_scope.take_leases();
            // Also pin any pre-existing "inproc" tokens copied directly without FrameMediator::to_frame_msg()
            // (e.g., DocumentOutputSpec and GetTrackTargetsOutputSpec struct copies).
            inproc::pin_goal_inproc_tokens(target_data.get_goal(), task_inproc_leases);
#    if RDX_ENABLE_INTER_PROCESS
            if (posix_shm::goal_has_posix_shm_tokens(target_data.get_goal())) {
                (void)_pin_missing_goal_shm_tokens(target_data.get_goal(), task_shm_leases);
            }
#    endif
        } else
#endif
#if RDX_ENABLE_INTER_PROCESS
        if (!pure_detach && has_shm_keep) {
            _hint_posix_shm_node_name();
            posix_shm::PosixShmLeaseScope shm_scope;
            _create_target_data_with_policy(
                target_data, task.get_request(), FramePayloadPolicy::Keep);
            task_shm_leases = shm_scope.take_leases();
            // Pin any pre-existing "posix_shm" tokens copied directly via struct-copy specs
            // (e.g., DocumentOutputSpec and GetTrackTargetsOutputSpec) without re-acquiring
            // slots already owned by shm_scope.
            (void)_pin_missing_goal_shm_tokens(target_data.get_goal(), task_shm_leases);
#    if RDX_ENABLE_INTRA_PROCESS
            inproc::pin_goal_inproc_tokens(target_data.get_goal(), task_inproc_leases);
#    endif
        } else
#endif
        {
            _create_target_data_with_policy(
                target_data,
                task.get_request(),
                pure_detach ? FramePayloadPolicy::Detach : FramePayloadPolicy::Keep);
            if (!pure_detach) {
#if RDX_ENABLE_INTRA_PROCESS
                inproc::pin_goal_inproc_tokens(target_data.get_goal(), task_inproc_leases);
#endif
#if RDX_ENABLE_INTER_PROCESS
                if (posix_shm::goal_has_posix_shm_tokens(target_data.get_goal())) {
                    (void)_pin_missing_goal_shm_tokens(target_data.get_goal(), task_shm_leases);
                }
#endif
            }
        }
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
#if RDX_ENABLE_INTRA_PROCESS
            if (!pure_detach) {
                inproc::pin_goal_inproc_tokens(target_data.get_goal(), task_inproc_leases);
            }
#endif
#if RDX_ENABLE_INTER_PROCESS
            if (!pure_detach && posix_shm::goal_has_posix_shm_tokens(target_data.get_goal())) {
                (void)_pin_missing_goal_shm_tokens(target_data.get_goal(), task_shm_leases);
            }
#endif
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
#if RDX_ENABLE_INTRA_PROCESS
            std::shared_ptr<const typename ActionType_t::Goal> shared_inproc_keep_goal;
            std::shared_ptr<const typename ActionType_t::Goal> shared_inproc_detach_goal;
            static const std::vector<inproc::InProcFrameLease> kEmptyLeases;
            const bool can_move_keep_goal =
                !pure_detach &&
                has_inproc_keep &&
#    if RDX_ENABLE_INTER_PROCESS
                !has_shm_keep &&
                !has_inline_dds_keep &&
#    endif
                !m_has_detach_downstream &&
                inproc_keep_count == 1 &&
                !m_cb_on_deliver_to_downstream_finish &&
                !m_cb_on_deliver_task_finish &&
                !get_publish_to_debug_topic();
#endif
#if RDX_ENABLE_INTER_PROCESS
            std::optional<TargetData_t> shm_target_data;
            std::vector<shared_memory::PosixShmFrameLease> shm_target_leases;
            bool shm_materialization_attempted = false;
            bool shm_materialization_failed = false;
            std::optional<TargetData_t> inline_dds_target_data;
            bool inline_materialized_in_place = false;
            static const std::vector<shared_memory::PosixShmFrameLease> kEmptyShmLeases;
#endif

            // deliver to all downstreams, if any delivery succeeds, the result is regarded as success
            for (size_t ds_idx = 0; ds_idx < m_downstreams.size(); ++ds_idx) {
                auto &ds = m_downstreams[ds_idx];
                const bool ds_is_detach =
                    (ds.get_downstream_spec().get_frame_payload_policy() == FramePayloadPolicy::Detach);

                TargetData_t *ds_target_ptr = &target_data;
                if (!pure_detach && ds_is_detach) {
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

#if RDX_ENABLE_INTRA_PROCESS
                std::shared_ptr<const typename ActionType_t::Goal> ds_inproc_goal;
                const std::vector<inproc::InProcFrameLease> *ds_inproc_leases = &kEmptyLeases;
#endif
#if RDX_ENABLE_INTER_PROCESS
                const std::vector<shared_memory::PosixShmFrameLease> *ds_shm_leases = &kEmptyShmLeases;
                bool ds_allow_shm_materialization = true;

                auto select_inline_dds_target = [&]() {
                    const bool target_has_tokens =
#    if RDX_ENABLE_INTRA_PROCESS
                        inproc::goal_has_inproc_tokens(target_data.get_goal()) ||
#    endif
                        posix_shm::goal_has_posix_shm_tokens(target_data.get_goal());
                    if (!target_has_tokens) {
                        ds_target_ptr = &target_data;
                    } else if (
#    if RDX_ENABLE_INTRA_PROCESS
                        has_inproc_keep ||
#    endif
                        has_shm_keep) {
                        if (!inline_dds_target_data.has_value()) {
                            inline_dds_target_data.emplace(target_data);
#    if RDX_ENABLE_INTRA_PROCESS
                            inproc::materialize_goal_inproc_frames(inline_dds_target_data->get_goal());
#    endif
                            posix_shm::materialize_goal_to_raw(inline_dds_target_data->get_goal());
                        }
                        ds_target_ptr = &inline_dds_target_data.value();
                    } else {
                        if (!inline_materialized_in_place) {
#    if RDX_ENABLE_INTRA_PROCESS
                            inproc::materialize_goal_inproc_frames(target_data.get_goal());
#    endif
                            posix_shm::materialize_goal_to_raw(target_data.get_goal());
                            inline_materialized_in_place = true;
                        }
                        ds_target_ptr = &target_data;
                    }
                    ds_shm_leases = &kEmptyShmLeases;
                    ds_allow_shm_materialization = false;
                };
#endif

                if (pure_detach || ds_is_detach) {
#if RDX_ENABLE_INTRA_PROCESS
                    if (resolved_endpoints[ds_idx] != nullptr) {
                        if (!shared_inproc_detach_goal) {
                            shared_inproc_detach_goal =
                                std::make_shared<typename ActionType_t::Goal>(ds_target_ptr->get_goal());
                        }
                        ds_inproc_goal = shared_inproc_detach_goal;
                    }
#endif
#if RDX_ENABLE_INTER_PROCESS
                    ds_shm_leases = &kEmptyShmLeases;
                    ds_allow_shm_materialization = false;
#endif
                }
#if RDX_ENABLE_INTRA_PROCESS
                else if (resolved_endpoints[ds_idx] != nullptr) {
                    if (!shared_inproc_keep_goal) {
                        if (can_move_keep_goal) {
                            shared_inproc_keep_goal =
                                std::make_shared<typename ActionType_t::Goal>(std::move(target_data.get_goal()));
                        } else {
                            shared_inproc_keep_goal =
                                std::make_shared<typename ActionType_t::Goal>(target_data.get_goal());
                        }
                    }
                    ds_inproc_goal = shared_inproc_keep_goal;
                    ds_inproc_leases = &task_inproc_leases;
#    if RDX_ENABLE_INTER_PROCESS
                    ds_shm_leases = &task_shm_leases;
                    ds_allow_shm_materialization = true;
#    endif
                }
#endif
#if RDX_ENABLE_INTER_PROCESS
                else if (ds_ext_transport[ds_idx] == ExternalKeepTransport::PosixShm) {
#    if RDX_ENABLE_INTRA_PROCESS
                    ds_inproc_leases = nullptr;
#    endif
                    const bool target_needs_shm_conversion =
#    if RDX_ENABLE_INTRA_PROCESS
                        inproc::goal_has_inproc_tokens(target_data.get_goal()) ||
#    endif
                        _goal_has_inline_raw_image(target_data.get_goal());
                    if (!target_needs_shm_conversion) {
                        ds_target_ptr = &target_data;
                        ds_shm_leases = &task_shm_leases;
                    } else {
                        if (!shm_materialization_attempted) {
                            shm_materialization_attempted = true;
                            _hint_posix_shm_node_name();
                            shm_target_data.emplace(target_data);
                            const int mat_ret = posix_shm::materialize_goal_to_posix_shm(
                                shm_target_data->get_goal(), shm_target_leases);
                            if (mat_ret != 0) {
                                shm_materialization_failed = true;
                                shm_target_data.reset();
                                shm_target_leases.clear();
                                RDX_LOG_WARN(
                                    m_node_logger, __func__, false,
                                    "POSIX SHM materialization failed (ret={}); falling back to inline RosSerialized DDS payload",
                                    mat_ret);
                            }
                        }
                        if (!shm_materialization_failed && shm_target_data.has_value()) {
                            ds_target_ptr = &shm_target_data.value();
                            ds_shm_leases = &shm_target_leases;
                        } else {
                            select_inline_dds_target();
                        }
                    }
                } else if (ds_ext_transport[ds_idx] == ExternalKeepTransport::InlineDds) {
#    if RDX_ENABLE_INTRA_PROCESS
                    ds_inproc_leases = nullptr;
#    endif
                    select_inline_dds_target();
                }
#endif
#if RDX_ENABLE_INTRA_PROCESS && !RDX_ENABLE_INTER_PROCESS
                else {
                    ds_inproc_leases = nullptr;
                }
#endif

                SendResult_t result_for_ds;
                auto ret = _deliver_data_with_retry_impl(
                    &result_for_ds, *ds_target_ptr, ds, task.get_request(), request_delivery_policy,
                    ds_idx
#if RDX_ENABLE_INTRA_PROCESS
                    ,
                    ds_inproc_goal, ds_inproc_leases
#endif
#if RDX_ENABLE_INTER_PROCESS
                    ,
                    ds_shm_leases, ds_allow_shm_materialization
#endif
                );

                // notify the callback (task_inproc_leases remain pinned across this callback)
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

    //! delivery data to downstream, with sliding-window pacing and exponential backoff on overflow REJECT
    //! allow target_data to change during the process, based on different retries
    virtual int
        _deliver_data_with_retry(SendResult_t *output_result,
                                 TargetData_t &target_data,
                                 const Downstream_t &ds,
                                 const DeliveryRequest_t &request,
                                 const DeliveryPolicy_t *prefer_delivery_policy = nullptr)
    {
        return _deliver_data_with_retry_impl(
            output_result, target_data, ds, request, prefer_delivery_policy,
            _find_downstream_index(ds)
#if RDX_ENABLE_INTRA_PROCESS
            ,
            nullptr, nullptr
#endif
#if RDX_ENABLE_INTER_PROCESS
            ,
            nullptr, true
#endif
        );
    }

    //! Internal delivery loop supporting both direct intra-process dispatch and ROS 2 DDS / POSIX SHM delivery
    int _deliver_data_with_retry_impl(
        SendResult_t *output_result,
        TargetData_t &target_data,
        const Downstream_t &ds,
        const DeliveryRequest_t &request,
        const DeliveryPolicy_t *prefer_delivery_policy,
        std::optional<size_t> ds_idx
#if RDX_ENABLE_INTRA_PROCESS
        ,
        const std::shared_ptr<const typename ActionType_t::Goal> &prebuilt_inproc_goal,
        const std::vector<inproc::InProcFrameLease> *prebound_inproc_leases
#endif
#if RDX_ENABLE_INTER_PROCESS
        ,
        const std::vector<shared_memory::PosixShmFrameLease> *prebound_shm_leases,
        bool allow_shm_materialization
#endif
    )
    {
        //! Set up retry strategy
        int64_t attempts = 0;
        int64_t consecutive_rejects = 0;
#ifndef RDX_DISABLE_DEBUG
#    if RDX_ENABLE_INTRA_PROCESS
        auto msg_uuid = prebuilt_inproc_goal
                            ? ActionDataTrait_t::get_uuid(*prebuilt_inproc_goal)
                            : target_data.get_source_data_uuid();
#    else
        auto msg_uuid = target_data.get_source_data_uuid();
#    endif
        RDX_LOG_DEBUG(m_node_logger, __func__, "[msg_uuid={}] Delivering data to downstream {}",
                      boost::uuids::to_string(msg_uuid),
                      ds.get_downstream_spec().get_name());
#endif

        //! use the preferred delivery policy if provided, otherwise use the downstream's delivery policy
        const DeliveryPolicy_t &ds_policy = ds.get_downstream_spec().get_delivery_policy();
        const DeliveryPolicy_t *delivery_policy =
            (prefer_delivery_policy != nullptr) ? prefer_delivery_policy : &ds_policy;
        const auto &retry_policy = delivery_policy->get_retry_policy();

        // get the effective drop strategy and retry parameters
        const DropStrategy effective_drop = _resolve_effective_drop_strategy(ds, prefer_delivery_policy);
        const bool no_drop = (effective_drop == DropStrategy::NoDrop);
        const auto max_attempts = retry_policy.get_number_of_retry(true).value() + 1; // +1 for the first attempt
        const auto timeout_each_attempt = retry_policy.get_wait_time_retry_response(true).value();
        const auto interval_between_attempts = retry_policy.get_wait_time_between_retry(true).value();

        // deliver until max attempts reached, or until success when no drop is required
        RDX_INFO_DEV(m_node_logger, __func__,
                     "Delivering data to downstream {}, max attempts: {}, timeout each attempt: {}, interval between attempts: {}",
                     ds.get_downstream_spec().get_name(), max_attempts,
                     timeout_each_attempt.count(), interval_between_attempts.count());

        // In case of timeout, break out on abort/shutdown, co-located in-proc peer arrival,
        // or dead/restarting DDS server so the outer retry loop can re-resolve cleanly.
        SendTimeoutCallback_t timeout_callback =
            [this
#ifndef RDX_DISABLE_DEBUG
             ,
             msg_uuid,
             &ds
#endif
#if RDX_ENABLE_INTRA_PROCESS
             ,
             ds_idx
#endif
        ](const typename SyncActionSender_t::Goal_t &goal,
          typename SyncActionSender_t::ActionClient_t &client,
          TimeUnit_t time_waited,
          typename SyncActionSender_t::GoalHandleFuture_t &goal_handle_future) {
                (void)goal;
                (void)time_waited;
                (void)goal_handle_future;
                if (_is_aborting_or_shutting_down()) {
                    RDX_INFO_DEV(m_node_logger, __func__,
                                 "[msg_uuid={}] Timeout after waiting for {} {} for downstream {}, port stopping or ros2 shutting down, do nothing",
                                 boost::uuids::to_string(msg_uuid), time_waited.count(),
                                 _get_time_unit_name<TimeUnit_t>(), ds.get_downstream_spec().get_name());
                    return ActionAfterTimeout::NoAction;
                }
#if RDX_ENABLE_INTRA_PROCESS
                if (ds_idx.has_value() && _resolve_inproc_endpoint(*ds_idx) != nullptr) {
                    RDX_INFO_DEV(m_node_logger, __func__,
                                 "[msg_uuid={}] Timeout waiting for DDS response from downstream {}, co-located in-proc endpoint is now available, breaking out to rebind",
                                 boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name());
                    return ActionAfterTimeout::TreatAsRejected;
                }
#endif
                if (!client.action_server_is_ready()) {
                    RDX_INFO_DEV(m_node_logger, __func__,
                                 "[msg_uuid={}] Timeout waiting for DDS response from downstream {}, DDS action server is not ready, treating as rejected to retry",
                                 boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name());
                    return ActionAfterTimeout::TreatAsRejected;
                }
                RDX_INFO_DEV(m_node_logger, __func__,
                             "[msg_uuid={}] Timeout after waiting for {} {} for downstream {}, do it again",
                             boost::uuids::to_string(msg_uuid), time_waited.count(),
                             _get_time_unit_name<TimeUnit_t>(), ds.get_downstream_spec().get_name());
                return ActionAfterTimeout::WaitAgain;
            };

        while (attempts < max_attempts || no_drop) {
            if (_is_aborting_or_shutting_down()) {
                return -1;
            }

#ifndef RDX_DISABLE_DEBUG
            {
                RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] _is_shutting_down()={}", boost::uuids::to_string(msg_uuid), _is_shutting_down());
                RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] rclcpp::ok()={}", boost::uuids::to_string(msg_uuid), rclcpp::ok());
                if (m_parent_lifecycle_node != nullptr) {
                    RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] parent node state={}",
                                 boost::uuids::to_string(msg_uuid), m_parent_lifecycle_node->get_current_state().id());
                }
            }
#endif

            // Acquire a per-downstream sliding-window slot before sending
            std::shared_ptr<DownstreamWindowState> window;
            std::shared_ptr<InFlightEntry> entry;
            ResultFuture_t entry_result_future;
            typename DeliveryRequest_t::SendGoalOptions_t wrapped_options = request.send_goal_options;
            if (ds_idx.has_value() && *ds_idx < m_window_state->windows.size()) {
                window = m_window_state->windows[*ds_idx];
                entry = _acquire_window_slot(
                    *ds_idx, no_drop, request.send_goal_options.result_callback, entry_result_future);
                if (!entry) {
                    // Aborted/shutting down or locally dropped under DropAsNeeded/DontCare
                    return -1;
                }
                auto window_cb = m_window_state;
                wrapped_options.result_callback =
                    [window_cb, window, entry](const WrappedResult_t &wrapped_result) {
                        AsyncActionOutputPort::_complete_in_flight_entry(
                            window_cb, window, entry, &wrapped_result, true);
                    };
            }

            //! Publish the frame to the debug topic
            RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] Publishing frame to debug topic", boost::uuids::to_string(msg_uuid));
            _debug_publish_sending_to_downstream(nullptr, &target_data, ds, attempts + 1, max_attempts);

            //! Send the frame to the downstream with finite interruptible response timeout
            RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] Sending frame to downstream {} (attempt {}/{}, no_drop={})",
                         boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name(),
                         attempts + 1, max_attempts, no_drop ? "true" : "false");

            TimeUnit_t send_timeout = timeout_each_attempt;
            if (send_timeout <= TimeUnit_t::zero()) {
                send_timeout = std::chrono::duration_cast<TimeUnit_t>(std::chrono::milliseconds(100));
                if (send_timeout <= TimeUnit_t::zero()) {
                    send_timeout = TimeUnit_t(1);
                }
            }

            SendResult_t result;
#if RDX_ENABLE_INTRA_PROCESS
            std::shared_ptr<inproc::InProcActionEndpoint<ActionType_t>> inproc_ep;
            std::weak_ptr<inproc::InProcGoalState<ActionType_t>> inproc_goal_state_weak;
            if (ds_idx.has_value()) {
                inproc_ep = _resolve_inproc_endpoint(*ds_idx);
            }
#endif

            try {
#if RDX_ENABLE_INTRA_PROCESS
#    if RDX_ENABLE_INTER_PROCESS
                bool hybrid_wait_timed_out = false;
                if (inproc_ep == nullptr && ds_idx.has_value()) {
                    auto client = ds.get_action_client();
                    if (client != nullptr && !client->action_server_is_ready()) {
                        const std::string resolved_name = _get_downstream_resolved_action_name(*ds_idx);
                        const auto deadline = std::chrono::steady_clock::now() + send_timeout;
                        auto &registry = inproc::InProcActionRegistry::instance();
                        constexpr auto kHybridWaitSlice = std::chrono::milliseconds(10);
                        auto should_abort = [this]() { return this->_is_aborting_or_shutting_down(); };
                        while (!_is_aborting_or_shutting_down()) {
                            inproc_ep = _resolve_inproc_endpoint(*ds_idx);
                            if (inproc_ep != nullptr) {
                                break;
                            }
                            if (client->action_server_is_ready()) {
                                // Re-check in-proc registry AFTER DDS reports ready because
                                // AsyncActionInputPort::init() registers in-proc BEFORE creating its DDS server.
                                inproc_ep = _resolve_inproc_endpoint(*ds_idx);
                                break;
                            }
                            const auto now = std::chrono::steady_clock::now();
                            if (now >= deadline) {
                                break;
                            }
                            const auto remaining_ms =
                                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
                            const auto slice =
                                (remaining_ms <= std::chrono::milliseconds::zero())
                                    ? std::chrono::milliseconds(1)
                                    : (remaining_ms < kHybridWaitSlice ? remaining_ms : kHybridWaitSlice);
                            (void)registry.template wait_for_endpoint<ActionType_t>(
                                resolved_name, slice, should_abort);
                        }
                        if (inproc_ep == nullptr) {
                            inproc_ep = _resolve_inproc_endpoint(*ds_idx);
                        }
                        if (inproc_ep == nullptr && !client->action_server_is_ready()) {
                            hybrid_wait_timed_out = true;
                        }
                    } else if (client != nullptr) {
                        // Re-check once after seeing DDS ready to prefer a co-located in-proc peer.
                        inproc_ep = _resolve_inproc_endpoint(*ds_idx);
                    }
                }
#    endif // RDX_ENABLE_INTER_PROCESS

                if (inproc_ep != nullptr) {
                    std::shared_ptr<const typename ActionType_t::Goal> goal_ptr = prebuilt_inproc_goal;
                    if (!goal_ptr) {
                        goal_ptr = std::make_shared<typename ActionType_t::Goal>(target_data.get_goal());
                    }

                    std::vector<inproc::InProcFrameLease> fallback_leases;
                    const std::vector<inproc::InProcFrameLease> *leases_ptr = prebound_inproc_leases;
                    if (leases_ptr == nullptr) {
                        if (ds.get_downstream_spec().get_frame_payload_policy() != FramePayloadPolicy::Detach) {
                            inproc::pin_goal_inproc_tokens(*goal_ptr, fallback_leases);
                        }
                        leases_ptr = &fallback_leases;
                    }

#    if RDX_ENABLE_INTER_PROCESS
                    std::vector<shared_memory::PosixShmFrameLease> inproc_shm_leases;
                    if (ds.get_downstream_spec().get_frame_payload_policy() != FramePayloadPolicy::Detach &&
                        posix_shm::goal_has_posix_shm_tokens(*goal_ptr)) {
                        if (prebound_shm_leases != nullptr) {
                            inproc_shm_leases = *prebound_shm_leases;
                        }
                        (void)_pin_missing_goal_shm_tokens(*goal_ptr, inproc_shm_leases);
                    }
#    endif

                    if (entry && !entry->completed.load(std::memory_order_acquire)) {
                        const bool has_any_leases =
                            !leases_ptr->empty()
#    if RDX_ENABLE_INTER_PROCESS
                            || !inproc_shm_leases.empty()
#    endif
                            ;
                        if (has_any_leases) {
                            std::lock_guard<std::mutex> lock(m_window_state->mutex);
                            if (!entry->completed.load(std::memory_order_acquire)) {
                                entry->is_inproc = true;
                                entry->frame_leases = *leases_ptr;
#    if RDX_ENABLE_INTER_PROCESS
                                entry->shm_leases = std::move(inproc_shm_leases);
#    endif
                            }
                        }
                    }

                    result = _send_inproc_to_downstream(
                        inproc_ep, goal_ptr, ds, wrapped_options, *leases_ptr, &inproc_goal_state_weak);
                }
#    if RDX_ENABLE_INTER_PROCESS
                else if (hybrid_wait_timed_out) {
                    // Neither a co-located in-proc endpoint nor a DDS server became ready within send_timeout.
                    result.response_code = ActionDownstreamResponse::TIMEOUT;
                }
#    endif
                else
#endif // RDX_ENABLE_INTRA_PROCESS
                {
#if RDX_ENABLE_INTER_PROCESS
                    const bool ds_is_detach =
                        (ds.get_downstream_spec().get_frame_payload_policy() == FramePayloadPolicy::Detach);
                    const bool want_posix_shm =
                        !ds_is_detach && allow_shm_materialization && _should_use_posix_shm_for_external(ds);

                    std::optional<TargetData_t> rebound_target;
                    std::vector<shared_memory::PosixShmFrameLease> attempt_shm_leases;
                    const TargetData_t *send_target_ptr = &target_data;

#    if RDX_ENABLE_INTRA_PROCESS
                    // If can_move_keep_goal moved target_data.get_goal() into prebuilt_inproc_goal and the
                    // in-process peer then disappeared before retry, restore the goal from prebuilt_inproc_goal.
                    if (prebuilt_inproc_goal) {
                        rebound_target.emplace(*prebuilt_inproc_goal);
                        send_target_ptr = &rebound_target.value();
                    }
                    const bool has_inproc_tokens = inproc::goal_has_inproc_tokens(send_target_ptr->get_goal());
#    else
                    constexpr bool has_inproc_tokens = false;
#    endif
                    const bool has_shm_tokens = posix_shm::goal_has_posix_shm_tokens(send_target_ptr->get_goal());

                    if (has_inproc_tokens) {
                        if (!rebound_target.has_value()) {
                            rebound_target.emplace(*send_target_ptr);
                        }
                        if (want_posix_shm) {
                            _hint_posix_shm_node_name();
                            const int mat_ret = posix_shm::materialize_goal_to_posix_shm(
                                rebound_target->get_goal(), attempt_shm_leases);
                            if (mat_ret != 0) {
                                RDX_LOG_WARN(
                                    m_node_logger, __func__, false,
                                    "POSIX SHM materialization failed on DDS rebind (ret={}); falling back to inline RosSerialized",
                                    mat_ret);
                                attempt_shm_leases.clear();
#    if RDX_ENABLE_INTRA_PROCESS
                                if (prebuilt_inproc_goal) {
                                    rebound_target.emplace(*prebuilt_inproc_goal);
                                } else {
                                    rebound_target.emplace(target_data);
                                }
                                inproc::materialize_goal_inproc_frames(rebound_target->get_goal());
#    else
                                rebound_target.emplace(target_data);
#    endif
                                posix_shm::materialize_goal_to_raw(rebound_target->get_goal());
                            }
                        } else {
#    if RDX_ENABLE_INTRA_PROCESS
                            inproc::materialize_goal_inproc_frames(rebound_target->get_goal());
#    endif
                            posix_shm::materialize_goal_to_raw(rebound_target->get_goal());
                        }
                        send_target_ptr = &rebound_target.value();
                    } else if (!_should_use_posix_shm_for_external(ds) && has_shm_tokens) {
                        if (!rebound_target.has_value()) {
                            rebound_target.emplace(*send_target_ptr);
                        }
                        posix_shm::materialize_goal_to_raw(rebound_target->get_goal());
                        send_target_ptr = &rebound_target.value();
                    } else if (want_posix_shm && !has_shm_tokens &&
                               _goal_has_inline_raw_image(send_target_ptr->get_goal())) {
                        if (!rebound_target.has_value()) {
                            rebound_target.emplace(*send_target_ptr);
                        }
                        _hint_posix_shm_node_name();
                        const int mat_ret = posix_shm::materialize_goal_to_posix_shm(
                            rebound_target->get_goal(), attempt_shm_leases);
                        if (mat_ret == 0) {
                            send_target_ptr = &rebound_target.value();
                        } else {
                            RDX_LOG_WARN(
                                m_node_logger, __func__, false,
                                "POSIX SHM materialization failed before DDS send (ret={}); falling back to inline RosSerialized",
                                mat_ret);
                            attempt_shm_leases.clear();
                            rebound_target.reset();
#    if RDX_ENABLE_INTRA_PROCESS
                            if (prebuilt_inproc_goal) {
                                rebound_target.emplace(*prebuilt_inproc_goal);
                                send_target_ptr = &rebound_target.value();
                            } else {
                                send_target_ptr = &target_data;
                            }
#    else
                            send_target_ptr = &target_data;
#    endif
                        }
                    }

                    // Pin POSIX SHM leases onto InFlightEntry BEFORE calling _send_data_to_downstream()
                    // so the slot stays live until REJECTED/error, terminal result_callback, or watchdog reclaim.
                    if (!ds_is_detach && posix_shm::goal_has_posix_shm_tokens(send_target_ptr->get_goal())) {
                        if (send_target_ptr == &target_data && prebound_shm_leases != nullptr) {
                            attempt_shm_leases = *prebound_shm_leases;
                        }
                        (void)_pin_missing_goal_shm_tokens(send_target_ptr->get_goal(), attempt_shm_leases);
                        if (entry && !attempt_shm_leases.empty() && !entry->completed.load(std::memory_order_acquire)) {
                            std::lock_guard<std::mutex> lock(m_window_state->mutex);
                            if (!entry->completed.load(std::memory_order_acquire)) {
                                entry->shm_leases = attempt_shm_leases;
                            }
                        }
                    }

                    result = _send_data_to_downstream(
                        *send_target_ptr, ds, send_timeout, wrapped_options, timeout_callback);
#else
                    result = _send_data_to_downstream(
                        target_data, ds, send_timeout, wrapped_options, timeout_callback);
#endif
                }
            } catch (...) {
                if (entry) {
                    _complete_in_flight_entry(m_window_state, window, entry, nullptr, false);
                }
                throw;
            }

            if (result.accepted()) {
                result.result_future = entry_result_future;
                if (entry && !entry->completed.load(std::memory_order_acquire)) {
                    std::lock_guard<std::mutex> lock(m_window_state->mutex);
                    if (!entry->completed.load(std::memory_order_acquire)) {
                        entry->goal_handle = result.goal_handle;
                        entry->goal_id = result.get_goal_id();
                        entry->is_inproc = result.is_inproc;
#if RDX_ENABLE_INTRA_PROCESS
                        if (result.is_inproc) {
                            entry->inproc_goal_state = inproc_goal_state_weak;
                            entry->inproc_endpoint = inproc_ep;
                        }
#endif
                    }
                }
                if (output_result != nullptr) {
                    *output_result = result;
                }
                RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] Frame accepted by downstream {}",
                             boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name());
                _debug_publish_sent_to_downstream(nullptr, &target_data, ds, attempts + 1, max_attempts);
                return 0; // Success
            }

            // Release the reserved window slot idempotently on REJECTED, send failure, or abort
            if (entry) {
                _complete_in_flight_entry(m_window_state, window, entry, nullptr, false);
            }
            if (output_result != nullptr) {
                *output_result = result;
            }

            if (_is_aborting_or_shutting_down()) {
                return -1;
            }

            if (result.is_inproc) {
                if (result.response_code.has_value() &&
                    *result.response_code == ActionDownstreamResponse::REJECTED) {
                    RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] InProc frame rejected by downstream {}",
                                 boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name());
                } else {
                    RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] InProc downstream {} unavailable",
                                 boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name());
                }
#if RDX_ENABLE_INTRA_PROCESS
                if ((!inproc_ep || !inproc_ep->is_alive()) && ds_idx.has_value()) {
                    _reclaim_expired_entries_for_indices(std::vector<size_t>{*ds_idx}, false);
                }
#endif
            } else if (!result.goal_handle_future.valid()) {
                RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] Not sending frame to downstream {}, goal handle future is invalid",
                             boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name());
                if (ds_idx.has_value()) {
                    _reclaim_expired_entries_for_indices(std::vector<size_t>{*ds_idx}, false);
                }
            } else if (result.response_code.has_value()) {
                if (*result.response_code == ActionDownstreamResponse::REJECTED) {
                    RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] Frame rejected by downstream {}",
                                 boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name());
                } else if (*result.response_code == ActionDownstreamResponse::TIMEOUT) {
                    // Timeout after goal submission without abort: do not resend duplicate goal
                    RDX_LOG_WARN(m_node_logger, __func__, false,
                                 "Timeout waiting for goal response from downstream '{}'; aborting retry to avoid duplicate goal",
                                 ds.get_downstream_spec().get_name());
                    return -1;
                }
            } else {
                RDX_LOG_WARN(m_node_logger, __func__, false,
                             "Indefinite goal response from downstream '{}'; aborting retry",
                             ds.get_downstream_spec().get_name());
                return -1;
            }

            attempts++;
            consecutive_rejects++;
            if (!no_drop && attempts >= max_attempts) {
                break;
            }

            if (attempts < max_attempts) {
                RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] Retrying frame delivery to downstream {} (attempt {}/{})",
                             boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name(), attempts + 1, max_attempts);
            }

            // Bounded exponential backoff with jitter, interruptible on abort_waiting() / shutdown
            const auto backoff_delay = _compute_backoff_delay(interval_between_attempts, consecutive_rejects);
            {
                std::unique_lock<std::mutex> lock(m_window_state->mutex);
                m_window_state->cv.wait_for(lock, backoff_delay, [this]() {
                    return _is_aborting_or_shutting_down();
                });
            }
        }

        _debug_publish_failed_to_send_to_downstream(nullptr, &target_data, ds, attempts, max_attempts);

        RDX_INFO_DEV(m_node_logger, __func__, "[msg_uuid={}] Failed to deliver frame to downstream {} after {} attempts",
                     boost::uuids::to_string(msg_uuid), ds.get_downstream_spec().get_name(), max_attempts);
        return -1;
    }

#if RDX_ENABLE_INTRA_PROCESS
    /**
     * @brief Send an immutable shared goal directly to a co-located intra-process endpoint.
     * @details Emits matched out_send_goal_call and out_send_goal_ack PerfProfiler spans using
     *          the exact generated GoalUUID and zero serialized raw_image bytes for inproc tokens.
     * @param endpoint Resolved live InProcActionEndpoint for the target downstream.
     * @param goal Shared immutable action goal payload.
     * @param ds Target downstream descriptor.
     * @param send_goal_options Wrapped completion/feedback callbacks.
     * @param frame_leases Frame leases pinned by the goal state if accepted.
     * @param out_goal_state Optional weak_ptr receiving the accepted InProcGoalState.
     * @return Transport-agnostic SendResult_t with is_inproc=true and response_code set.
     */
    SendResult_t _send_inproc_to_downstream(
        const std::shared_ptr<inproc::InProcActionEndpoint<ActionType_t>> &endpoint,
        std::shared_ptr<const typename ActionType_t::Goal> goal,
        const Downstream_t &ds,
        const std::optional<typename DeliveryRequest_t::SendGoalOptions_t> &send_goal_options,
        const std::vector<inproc::InProcFrameLease> &frame_leases,
        std::weak_ptr<inproc::InProcGoalState<ActionType_t>> *out_goal_state)
    {
        SendResult_t result;
        result.is_inproc = true;
        if (!endpoint || !goal) {
            result.response_code = ActionDownstreamResponse::REJECTED;
            return result;
        }

        const rclcpp_action::GoalUUID goal_id = to_ros_goal_uuid(UUIDTrait::generate());

        typename inproc::InProcGoalState<ActionType_t>::CompletionCallback_t completion_cb;
        typename inproc::InProcGoalState<ActionType_t>::FeedbackCallback_t feedback_cb;
        if (send_goal_options.has_value()) {
            completion_cb = send_goal_options->result_callback;
            if (send_goal_options->feedback_callback) {
                auto user_fb = send_goal_options->feedback_callback;
                feedback_cb = [user_fb = std::move(user_fb)](
                                  std::shared_ptr<const typename ActionType_t::Feedback> fb) {
                    user_fb(nullptr, std::move(fb));
                };
            }
        }

#    ifdef RDX_ENABLE_PERF_PROFILE
        RDX_PERF_NODE_SCOPE(_perf_node_name());
        const auto &_rdx_ds_name = ds.get_downstream_spec().get_name();
        const auto _rdx_msg_uuid = ::redoxi_works::perf::to_uuid_array(ActionDataTrait_t::get_uuid(*goal));
        const auto _rdx_task_id = ::redoxi_works::perf::to_uuid_array(
            ActionDataTrait_t::get_source_task_metadata(*goal).source_task_id);
        const int64_t _rdx_frame_num = ::redoxi_works::perf_detail::extract_goal_frame_num(*goal);
        const int64_t _rdx_approx_bytes = ::redoxi_works::perf_detail::extract_goal_approx_bytes(*goal);
        const int64_t _rdx_call_ts_ns = ::redoxi_works::perf::PerfProfiler::now_ns();
        ::redoxi_works::perf::PerfProfiler::record_event_with_meta(
            "out_send_goal_call", _rdx_ds_name.c_str(), _rdx_call_ts_ns, 0,
            _rdx_msg_uuid, _rdx_task_id, _rdx_frame_num, {}, _rdx_approx_bytes);
#    else
        (void)ds;
#    endif

        const ActionDownstreamResponse resp = endpoint->try_send_goal(
            goal_id,
            std::move(goal),
            std::move(completion_cb),
            frame_leases,
            std::move(feedback_cb),
            out_goal_state);

#    ifdef RDX_ENABLE_PERF_PROFILE
        {
            const int64_t _rdx_ack_ts_ns = ::redoxi_works::perf::PerfProfiler::now_ns();
            const int64_t _rdx_ack_dur_ns =
                _rdx_ack_ts_ns >= _rdx_call_ts_ns ? (_rdx_ack_ts_ns - _rdx_call_ts_ns) : 0;
            const auto _rdx_goal_uuid = (resp == ActionDownstreamResponse::ACCEPTED)
                                            ? ::redoxi_works::perf::to_uuid_array(to_boost_uuid(goal_id))
                                            : std::array<uint8_t, 16>{};
            ::redoxi_works::perf::PerfProfiler::record_event_with_meta(
                "out_send_goal_ack", _rdx_ds_name.c_str(), _rdx_ack_ts_ns, _rdx_ack_dur_ns,
                _rdx_msg_uuid, _rdx_task_id, _rdx_frame_num, _rdx_goal_uuid, 0);
        }
#    endif

        result.response_code = resp;
        if (resp == ActionDownstreamResponse::ACCEPTED) {
            result.goal_id = goal_id;
        }
        return result;
    }
#endif // RDX_ENABLE_INTRA_PROCESS

    //! send a single piece of data to downstream over ROS 2 DDS (or return REJECTED when INTER=0)
    virtual SendResult_t _send_data_to_downstream(const TargetData_t &target_data,
                                                  const Downstream_t &ds,
                                                  TimeUnit_t timeout,
                                                  std::optional<typename DeliveryRequest_t::SendGoalOptions_t> send_goal_options = std::nullopt,
                                                  std::optional<SendTimeoutCallback_t> timeout_callback = std::nullopt)
    {
#if RDX_ENABLE_INTER_PROCESS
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

#    ifdef RDX_ENABLE_PERF_PROFILE
        RDX_PERF_NODE_SCOPE(_perf_node_name());
        const auto &_rdx_ds_name = ds.get_downstream_spec().get_name();
        RDX_PERF_CTX_SCOPE(
            _rdx_ds_name.c_str(),
            ::redoxi_works::perf::to_uuid_array(target_data.get_source_data_uuid()),
            ::redoxi_works::perf::to_uuid_array(target_data.get_source_task_metadata().source_task_id),
            ::redoxi_works::perf_detail::extract_goal_frame_num(goal));
#    endif

        //! Use SyncActionSender to send the goal and wait for the response
        SyncActionSender_t sender;
        // auto logging_callbacks = sender.template get_logging_callbacks<ActionDataTrait_t>(goal);
        // auto result = sender.template send<ActionDataTrait_t>(goal, *client, timeout, logging_callbacks);
        auto result = sender.template send<ActionDataTrait_t>(goal, *client, timeout, send_goal_options, timeout_callback);

        return result;
#else
        (void)target_data;
        (void)ds;
        (void)timeout;
        (void)send_goal_options;
        (void)timeout_callback;
        SendResult_t result;
        result.is_inproc = true;
        result.response_code = ActionDownstreamResponse::REJECTED;
        return result;
#endif
    }

    //! Ping the downstream node
    //! @return true if success, otherwise false
    virtual bool _ping(const Downstream_t &ds, TimeUnit_t timeout)
    {
        //! Create a target data object for pinging
        TargetData_t target_data;
        target_data.set_source_data_uuid(boost::uuids::random_generator()());
        ActionDataTrait_t::mark_with_control_signal(target_data.get_goal(), ControlSignalCode::Ping);

#if RDX_ENABLE_INTRA_PROCESS
        _ensure_downstream_bindings_initialized();
        if (const auto ds_idx = _find_downstream_index(ds); ds_idx.has_value()) {
            if (auto ep = _resolve_inproc_endpoint(*ds_idx)) {
                if (timeout == TimeUnit_t::zero()) {
                    return false;
                }
                static const std::vector<inproc::InProcFrameLease> kEmptyLeases;
                auto goal_ptr = std::make_shared<typename ActionType_t::Goal>(std::move(target_data.get_goal()));
                auto inproc_res = _send_inproc_to_downstream(
                    ep, std::move(goal_ptr), ds, std::nullopt, kEmptyLeases, nullptr);
                return inproc_res.accepted();
            }
        }
#endif

#if RDX_ENABLE_INTER_PROCESS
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
#else
        return false;
#endif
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
    //! Initialize per-downstream sliding-window tracking state aligned 1:1 with m_downstreams
    void _init_downstream_windows()
    {
        std::lock_guard<std::mutex> lock(m_window_state->mutex);
        m_window_state->windows.clear();
        m_window_state->windows.reserve(m_downstreams.size());
        for (const auto &ds : m_downstreams) {
            const auto &spec = ds.get_downstream_spec();
            const int64_t limit = spec.get_max_in_flight();
            if (limit <= 0) {
                RDX_RAISE_ERROR("[{}] Invalid max_in_flight={} for downstream '{}' (must be > 0)",
                                __func__, limit, spec.get_name());
            }
            auto win = std::make_shared<DownstreamWindowState>();
            win->max_in_flight = limit;
            win->watchdog_timeout = spec.get_in_flight_watchdog_timeout();
            win->in_flight = 0;
            m_window_state->windows.push_back(std::move(win));
        }
        m_window_state->stopping.store(false, std::memory_order_release);
    }

    //! Initialize per-downstream in-process registry binding states aligned 1:1 with m_downstreams
    void _init_downstream_bindings()
    {
#if RDX_ENABLE_INTRA_PROCESS
        std::lock_guard<std::mutex> lock(m_binding_mutex);
        m_downstream_bindings.clear();
        m_downstream_bindings.reserve(m_downstreams.size());
        for (const auto &ds : m_downstreams) {
            DownstreamBindingState state;
            const auto &raw_name = ds.get_downstream_spec().get_action_name();
            if (m_parent_node) {
                state.resolved_action_name = inproc::resolve_action_name(m_parent_node, raw_name);
            } else if (m_parent_lifecycle_node) {
                state.resolved_action_name = inproc::resolve_action_name(m_parent_lifecycle_node, raw_name);
            } else {
                state.resolved_action_name = raw_name;
            }
            state.cached_epoch = 0;
            m_downstream_bindings.push_back(std::move(state));
        }
#endif
    }

    //! Ensure binding cache size matches m_downstreams (guards subclasses overriding _connect_to_downstreams)
    void _ensure_downstream_bindings_initialized()
    {
#if RDX_ENABLE_INTRA_PROCESS
        bool need_init = false;
        {
            std::lock_guard<std::mutex> lock(m_binding_mutex);
            need_init = (m_downstream_bindings.size() != m_downstreams.size());
        }
        if (need_init) {
            _init_downstream_bindings();
        }
#endif
    }

#if RDX_ENABLE_INTRA_PROCESS
    //! Retrieve the canonical ROS-resolved action name for downstream index ds_idx
    std::string _get_downstream_resolved_action_name(size_t ds_idx) const
    {
        std::lock_guard<std::mutex> lock(m_binding_mutex);
        if (ds_idx < m_downstream_bindings.size()) {
            return m_downstream_bindings[ds_idx].resolved_action_name;
        }
        if (ds_idx < m_downstreams.size()) {
            return m_downstreams[ds_idx].get_downstream_spec().get_action_name();
        }
        return {};
    }

    //! Resolve a co-located in-process endpoint using lock-free epoch fast path and lazy registry re-query
    std::shared_ptr<inproc::InProcActionEndpoint<ActionType_t>> _resolve_inproc_endpoint(size_t ds_idx)
    {
        auto &registry = inproc::InProcActionRegistry::instance();
        const uint64_t current_epoch = registry.epoch();
        std::string resolved_name;

        {
            std::lock_guard<std::mutex> lock(m_binding_mutex);
            if (ds_idx >= m_downstream_bindings.size()) {
                return nullptr;
            }
            auto &binding = m_downstream_bindings[ds_idx];
            if (binding.cached_epoch == current_epoch) {
                auto ep = binding.cached_endpoint.lock();
                if (ep && ep->is_alive()) {
                    return ep;
                }
                return nullptr;
            }
            resolved_name = binding.resolved_action_name;
        }

        uint64_t looked_up_epoch = 0;
        auto ep = registry.template lookup<ActionType_t>(resolved_name, &looked_up_epoch);
        if (ep && !ep->is_alive()) {
            ep.reset();
        }

        {
            std::lock_guard<std::mutex> lock(m_binding_mutex);
            if (ds_idx < m_downstream_bindings.size()) {
                auto &binding = m_downstream_bindings[ds_idx];
                binding.cached_epoch = looked_up_epoch;
                binding.cached_endpoint = ep;
            }
        }
        return ep;
    }
#endif

    //! Resolve the index of a downstream inside m_downstreams
    std::optional<size_t> _find_downstream_index(const Downstream_t &ds) const noexcept
    {
        if (!m_downstreams.empty()) {
            const Downstream_t *base = m_downstreams.data();
            const Downstream_t *ptr = &ds;
            if (ptr >= base && ptr < base + m_downstreams.size()) {
                return static_cast<size_t>(ptr - base);
            }
        }
        const auto &target_name = ds.get_downstream_spec().get_name();
        const auto &target_action = ds.get_downstream_spec().get_action_name();
        for (size_t i = 0; i < m_downstreams.size(); ++i) {
            if (m_downstreams[i].get_downstream_spec().get_name() == target_name &&
                m_downstreams[i].get_downstream_spec().get_action_name() == target_action) {
                return i;
            }
        }
        return std::nullopt;
    }

    //! Resolve the effective drop strategy for a downstream given an optional request-level policy
    static DropStrategy _resolve_effective_drop_strategy(
        const Downstream_t &ds,
        const DeliveryPolicy_t *prefer_delivery_policy)
    {
        if (prefer_delivery_policy != nullptr &&
            prefer_delivery_policy->get_drop_strategy() != DropStrategy::DontCare) {
            return prefer_delivery_policy->get_drop_strategy();
        }
        return ds.get_downstream_spec().get_delivery_policy().get_drop_strategy();
    }

    //! Check local precondition readiness while holding m_window_state->mutex
    bool _is_precondition_met_locked(DeliveryPrecondition precondition) const
    {
        if (m_window_state->windows.empty()) {
            return false;
        }
        if (precondition == DeliveryPrecondition::AnyDownstreamReady) {
            for (const auto &window : m_window_state->windows) {
                if (window && window->in_flight < window->max_in_flight) {
                    return true;
                }
            }
            return false;
        }
        if (precondition == DeliveryPrecondition::AllDownstreamsReady) {
            for (const auto &window : m_window_state->windows) {
                if (!window || window->in_flight >= window->max_in_flight) {
                    return false;
                }
            }
            return true;
        }
        return true;
    }

    //! Compute next watchdog wake slice (<= 50 ms) across saturated downstreams while holding m_window_state->mutex
    std::chrono::milliseconds _compute_watchdog_wait_slice_locked(
        const std::vector<size_t> &indices) const
    {
        constexpr auto kMaxSlice = std::chrono::milliseconds(50);
        auto best_slice = kMaxSlice;
        const auto now = std::chrono::steady_clock::now();

        for (size_t ds_idx : indices) {
            if (ds_idx >= m_window_state->windows.size()) {
                continue;
            }
            const auto &window = m_window_state->windows[ds_idx];
            if (!window || window->watchdog_timeout <= TimeUnit_t::zero() ||
                window->in_flight < window->max_in_flight) {
                continue;
            }
            for (const auto &entry : window->active_entries) {
                if (!entry || entry->completed.load(std::memory_order_acquire)) {
                    continue;
                }
                const auto elapsed = now - entry->sent_at;
                if (elapsed >= window->watchdog_timeout) {
                    return std::chrono::milliseconds::zero();
                }
                const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
                    window->watchdog_timeout - elapsed);
                const auto clamped = remaining > std::chrono::milliseconds::zero()
                                         ? remaining
                                         : std::chrono::milliseconds(1);
                if (clamped < best_slice) {
                    best_slice = clamped;
                }
            }
        }
        return best_slice;
    }

    //! Atomically claim an in-flight entry, decrement in_flight, fulfill result_promise, and wake waiters
    static bool _claim_and_release_in_flight_entry(
        const std::shared_ptr<WindowControlBlock> &window_cb,
        const std::shared_ptr<DownstreamWindowState> &window,
        const std::shared_ptr<InFlightEntry> &entry,
        WrappedResult_t *wrapped_result,
        ResultCallback_t *out_user_callback,
        typename GoalHandle_t::SharedPtr *out_goal_handle = nullptr
#if RDX_ENABLE_INTRA_PROCESS
        ,
        bool *out_is_inproc = nullptr,
        std::weak_ptr<inproc::InProcGoalState<ActionType_t>> *out_inproc_goal_state = nullptr,
        std::weak_ptr<inproc::InProcActionEndpoint<ActionType_t>> *out_inproc_endpoint = nullptr,
        std::vector<inproc::InProcFrameLease> *out_frame_leases = nullptr
#endif
#if RDX_ENABLE_INTER_PROCESS
        ,
        std::vector<shared_memory::PosixShmFrameLease> *out_shm_leases = nullptr
#endif
    )
    {
        if (!window_cb || !window || !entry) {
            return false;
        }
        if (entry->completed.exchange(true, std::memory_order_acq_rel)) {
            return false;
        }

        typename GoalHandle_t::SharedPtr captured_goal_handle;
        rclcpp_action::GoalUUID captured_goal_id{};
        ResultCallback_t local_user_callback;
        std::shared_ptr<ResultPromise_t> local_result_promise;
#if RDX_ENABLE_INTRA_PROCESS
        bool captured_is_inproc = false;
        std::weak_ptr<inproc::InProcGoalState<ActionType_t>> captured_inproc_goal_state;
        std::weak_ptr<inproc::InProcActionEndpoint<ActionType_t>> captured_inproc_endpoint;
        std::vector<inproc::InProcFrameLease> local_frame_leases;
#endif
#if RDX_ENABLE_INTER_PROCESS
        std::vector<shared_memory::PosixShmFrameLease> local_shm_leases;
#endif
        {
            std::lock_guard<std::mutex> lock(window_cb->mutex);
            if (window->in_flight > 0) {
                --window->in_flight;
            }
            auto &entries = window->active_entries;
            entries.erase(
                std::remove_if(entries.begin(), entries.end(),
                               [entry_id = entry->entry_id](const std::shared_ptr<InFlightEntry> &item) {
                                   return !item || item->entry_id == entry_id;
                               }),
                entries.end());
            captured_goal_handle = std::move(entry->goal_handle);
            captured_goal_id = entry->goal_id;
            local_user_callback = std::move(entry->user_result_callback);
            local_result_promise = std::move(entry->result_promise);
#if RDX_ENABLE_INTRA_PROCESS
            captured_is_inproc = entry->is_inproc;
            captured_inproc_goal_state = std::move(entry->inproc_goal_state);
            captured_inproc_endpoint = std::move(entry->inproc_endpoint);
            local_frame_leases = std::move(entry->frame_leases);
#endif
#if RDX_ENABLE_INTER_PROCESS
            local_shm_leases = std::move(entry->shm_leases);
#endif
        }

        if (wrapped_result != nullptr) {
            if (wrapped_result->goal_id == rclcpp_action::GoalUUID{}) {
                if (captured_goal_id != rclcpp_action::GoalUUID{}) {
                    wrapped_result->goal_id = captured_goal_id;
                } else if (captured_goal_handle != nullptr) {
                    wrapped_result->goal_id = captured_goal_handle->get_goal_id();
                }
            }
            if (local_result_promise != nullptr) {
                try {
                    local_result_promise->set_value(*wrapped_result);
                } catch (const std::future_error &) {
                }
            }
        }

        if (out_user_callback != nullptr) {
            *out_user_callback = std::move(local_user_callback);
        }
        if (out_goal_handle != nullptr) {
            *out_goal_handle = std::move(captured_goal_handle);
        }
#if RDX_ENABLE_INTRA_PROCESS
        if (out_is_inproc != nullptr) {
            *out_is_inproc = captured_is_inproc;
        }
        if (out_inproc_goal_state != nullptr) {
            *out_inproc_goal_state = std::move(captured_inproc_goal_state);
        }
        if (out_inproc_endpoint != nullptr) {
            *out_inproc_endpoint = std::move(captured_inproc_endpoint);
        }
        if (out_frame_leases != nullptr) {
            *out_frame_leases = std::move(local_frame_leases);
        }
#endif
#if RDX_ENABLE_INTER_PROCESS
        if (out_shm_leases != nullptr) {
            *out_shm_leases = std::move(local_shm_leases);
        }
#endif

        window_cb->cv.notify_all();
        return true;
    }

    //! Release all remaining in-flight entries across all downstream windows outside m_window_state->mutex
    void _release_all_in_flight_entries()
    {
        if (!m_window_state) {
            return;
        }
        std::vector<std::pair<std::shared_ptr<DownstreamWindowState>, std::shared_ptr<InFlightEntry>>> remaining;
        {
            std::lock_guard<std::mutex> lock(m_window_state->mutex);
            for (const auto &window : m_window_state->windows) {
                if (!window) {
                    continue;
                }
                for (const auto &entry : window->active_entries) {
                    if (entry) {
                        remaining.emplace_back(window, entry);
                    }
                }
            }
        }
        for (auto &[window, entry] : remaining) {
            typename GoalHandle_t::SharedPtr goal_handle;
#if RDX_ENABLE_INTRA_PROCESS
            std::vector<inproc::InProcFrameLease> frame_leases;
#endif
#if RDX_ENABLE_INTER_PROCESS
            std::vector<shared_memory::PosixShmFrameLease> shm_leases;
#endif
            (void)_claim_and_release_in_flight_entry(
                m_window_state, window, entry, nullptr, nullptr, &goal_handle
#if RDX_ENABLE_INTRA_PROCESS
                ,
                nullptr, nullptr, nullptr, &frame_leases
#endif
#if RDX_ENABLE_INTER_PROCESS
                ,
                &shm_leases
#endif
            );
            // goal_handle, frame_leases, shm_leases, and moved-out user_result_callback drop here outside mutex.
        }
    }

    //! Complete an in-flight entry and optionally invoke the chained user result_callback outside locks
    static bool _complete_in_flight_entry(
        const std::shared_ptr<WindowControlBlock> &window_cb,
        const std::shared_ptr<DownstreamWindowState> &window,
        const std::shared_ptr<InFlightEntry> &entry,
        const WrappedResult_t *wrapped_result,
        bool invoke_user_callback)
    {
        WrappedResult_t result_copy;
        WrappedResult_t *result_ptr = nullptr;
        if (wrapped_result != nullptr) {
            result_copy = *wrapped_result;
            result_ptr = &result_copy;
        }

        ResultCallback_t user_cb;
#if RDX_ENABLE_INTRA_PROCESS
        std::vector<inproc::InProcFrameLease> leases_to_release;
#endif
#if RDX_ENABLE_INTER_PROCESS
        std::vector<shared_memory::PosixShmFrameLease> shm_leases_to_release;
#endif
        const bool claimed = _claim_and_release_in_flight_entry(
            window_cb, window, entry, result_ptr,
            invoke_user_callback ? &user_cb : nullptr,
            nullptr
#if RDX_ENABLE_INTRA_PROCESS
            ,
            nullptr, nullptr, nullptr, &leases_to_release
#endif
#if RDX_ENABLE_INTER_PROCESS
            ,
            &shm_leases_to_release
#endif
        );
        if (!claimed) {
            return false;
        }
        if (invoke_user_callback && user_cb && result_ptr != nullptr) {
            user_cb(*result_ptr);
        }
        // leases_to_release and shm_leases_to_release drop here after user_cb finishes.
        return true;
    }

    //! Reclaim expired in-flight entries on specified downstreams using server liveness checks and best-effort cancel
    size_t _reclaim_expired_entries_for_indices(const std::vector<size_t> &indices,
                                                bool require_saturated)
    {
        struct Candidate {
            size_t ds_idx{0};
            std::shared_ptr<DownstreamWindowState> window;
            std::shared_ptr<InFlightEntry> entry;
            int64_t elapsed_ms{0};
            int64_t timeout_ms{0};
        };

        std::vector<Candidate> candidates;
        const auto now = std::chrono::steady_clock::now();
        {
            std::lock_guard<std::mutex> lock(m_window_state->mutex);
            for (size_t ds_idx : indices) {
                if (ds_idx >= m_window_state->windows.size()) {
                    continue;
                }
                const auto &window = m_window_state->windows[ds_idx];
                if (!window || window->watchdog_timeout <= TimeUnit_t::zero()) {
                    continue;
                }
                if (require_saturated && window->in_flight < window->max_in_flight) {
                    continue;
                }
                for (const auto &entry : window->active_entries) {
                    if (!entry || entry->completed.load(std::memory_order_acquire)) {
                        continue;
                    }
                    const auto elapsed = now - entry->sent_at;
                    if (elapsed >= window->watchdog_timeout) {
                        Candidate c;
                        c.ds_idx = ds_idx;
                        c.window = window;
                        c.entry = entry;
                        c.elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count();
                        c.timeout_ms = std::chrono::duration_cast<std::chrono::milliseconds>(window->watchdog_timeout).count();
                        candidates.push_back(std::move(c));
                    }
                }
            }
        }

        size_t reclaimed = 0;
        for (auto &c : candidates) {
            if (c.entry->completed.load(std::memory_order_acquire)) {
                continue;
            }

#if RDX_ENABLE_INTER_PROCESS
            typename ActionClient_t::SharedPtr client;
#endif
            std::string ds_name;
            std::string action_name;
            if (c.ds_idx < m_downstreams.size()) {
#if RDX_ENABLE_INTER_PROCESS
                client = m_downstreams[c.ds_idx].get_action_client();
#endif
                ds_name = m_downstreams[c.ds_idx].get_downstream_spec().get_name();
                action_name = m_downstreams[c.ds_idx].get_downstream_spec().get_action_name();
            }

            WrappedResult_t aborted_result;
            aborted_result.code = rclcpp_action::ResultCode::ABORTED;

            ResultCallback_t user_cb;
            typename GoalHandle_t::SharedPtr goal_handle;
#if RDX_ENABLE_INTRA_PROCESS
            bool entry_is_inproc = false;
            std::weak_ptr<inproc::InProcGoalState<ActionType_t>> inproc_goal_state;
            std::weak_ptr<inproc::InProcActionEndpoint<ActionType_t>> inproc_endpoint;
            std::vector<inproc::InProcFrameLease> leases_to_release;
#endif
#if RDX_ENABLE_INTER_PROCESS
            std::vector<shared_memory::PosixShmFrameLease> shm_leases_to_release;
#endif
            const bool claimed = _claim_and_release_in_flight_entry(
                m_window_state, c.window, c.entry, &aborted_result, &user_cb, &goal_handle
#if RDX_ENABLE_INTRA_PROCESS
                ,
                &entry_is_inproc, &inproc_goal_state, &inproc_endpoint, &leases_to_release
#endif
#if RDX_ENABLE_INTER_PROCESS
                ,
                &shm_leases_to_release
#endif
            );
            if (!claimed) {
                continue;
            }

            bool server_ready = false;
            bool cancel_requested = false;
#if RDX_ENABLE_INTRA_PROCESS
            if (entry_is_inproc) {
                auto ep = inproc_endpoint.lock();
                server_ready = (ep != nullptr) && ep->is_alive();
                if (server_ready) {
                    if (auto state = inproc_goal_state.lock()) {
                        state->request_cancel();
                        cancel_requested = true;
                    }
                }
            }
#    if RDX_ENABLE_INTER_PROCESS
            else
#    endif
#endif
#if RDX_ENABLE_INTER_PROCESS
            {
                server_ready = (client != nullptr) && client->action_server_is_ready();
                if (server_ready && client != nullptr && goal_handle != nullptr) {
                    try {
                        (void)client->async_cancel_goal(goal_handle);
                        cancel_requested = true;
                    } catch (const std::exception &) {
                        // Best-effort cancellation; server or client may have already cleared the goal.
                    }
                }
            }
#endif

            RDX_LOG_WARN(
                m_node_logger, __func__, false,
                "Watchdog reclaimed stale in-flight goal on downstream '{}' (action='{}', "
                "elapsed={}ms, timeout={}ms, server_ready={}, cancel_requested={})",
                ds_name, action_name, c.elapsed_ms, c.timeout_ms,
                server_ready ? "true" : "false",
                cancel_requested ? "true" : "false");

            if (user_cb) {
                user_cb(aborted_result);
            }
            ++reclaimed;
        }
        return reclaimed;
    }

    //! Evaluate or wait on a local sliding-window precondition across all downstreams (zero Ping RPCs)
    bool _wait_or_check_precondition(DeliveryPrecondition precondition, bool should_wait)
    {
        if (m_downstreams.empty()) {
            return false;
        }

        std::vector<size_t> all_indices;
        all_indices.reserve(m_downstreams.size());
        for (size_t i = 0; i < m_downstreams.size(); ++i) {
            all_indices.push_back(i);
        }

        while (true) {
            if (_is_aborting_or_shutting_down()) {
                return false;
            }

            bool need_watchdog_check = false;
            {
                std::unique_lock<std::mutex> lock(m_window_state->mutex);
                if (_is_precondition_met_locked(precondition)) {
                    return true;
                }

                if (!should_wait) {
                    if (_compute_watchdog_wait_slice_locked(all_indices) == std::chrono::milliseconds::zero()) {
                        need_watchdog_check = true;
                    } else {
                        return false;
                    }
                } else {
                    const auto wait_slice = _compute_watchdog_wait_slice_locked(all_indices);
                    if (wait_slice == std::chrono::milliseconds::zero()) {
                        need_watchdog_check = true;
                    } else {
                        m_window_state->cv.wait_for(lock, wait_slice, [&]() {
                            return _is_precondition_met_locked(precondition) ||
                                   _is_aborting_or_shutting_down();
                        });
                        if (_is_precondition_met_locked(precondition)) {
                            return true;
                        }
                        if (_is_aborting_or_shutting_down()) {
                            return false;
                        }
                        need_watchdog_check = true;
                    }
                }
            }

            if (need_watchdog_check) {
                const size_t reclaimed = _reclaim_expired_entries_for_indices(all_indices, false);
                if (!should_wait && reclaimed == 0) {
                    return false;
                }
            }
        }
    }

    //! Acquire a sliding-window slot for ds_idx (waits if no_drop, drops locally if !no_drop)
    std::shared_ptr<InFlightEntry> _acquire_window_slot(
        size_t ds_idx,
        bool no_drop,
        const ResultCallback_t &user_result_callback,
        ResultFuture_t &out_result_future)
    {
        if (ds_idx >= m_window_state->windows.size() || !m_window_state->windows[ds_idx]) {
            return nullptr;
        }
        const auto &window = m_window_state->windows[ds_idx];
        const std::vector<size_t> single_idx{ds_idx};

        bool swept_non_saturated = false;
        while (true) {
            if (_is_aborting_or_shutting_down()) {
                return nullptr;
            }

            bool need_watchdog_check = false;
            bool check_saturated_only = true;
            {
                std::unique_lock<std::mutex> lock(m_window_state->mutex);
                if (window->in_flight < window->max_in_flight) {
                    // O(1) staleness check on the oldest active entry so partial watchdog
                    // reclamation cannot leave remaining dead-peer entries leaked when not saturated
                    if (!swept_non_saturated &&
                        window->watchdog_timeout > TimeUnit_t::zero() &&
                        !window->active_entries.empty()) {
                        const auto now = std::chrono::steady_clock::now();
                        for (const auto &existing : window->active_entries) {
                            if (existing && !existing->completed.load(std::memory_order_acquire)) {
                                if ((now - existing->sent_at) >= window->watchdog_timeout) {
                                    need_watchdog_check = true;
                                    check_saturated_only = false;
                                }
                                break;
                            }
                        }
                    }

                    if (!need_watchdog_check) {
                        auto entry = std::make_shared<InFlightEntry>();
                        entry->entry_id = m_next_in_flight_entry_id.fetch_add(1, std::memory_order_relaxed);
                        entry->sent_at = std::chrono::steady_clock::now();
                        entry->result_promise = std::make_shared<ResultPromise_t>();
                        entry->user_result_callback = user_result_callback;
                        out_result_future = entry->result_promise->get_future().share();
                        ++window->in_flight;
                        window->active_entries.push_back(entry);
                        return entry;
                    }
                } else if (!no_drop) {
                    if (window->watchdog_timeout > TimeUnit_t::zero() &&
                        _compute_watchdog_wait_slice_locked(single_idx) == std::chrono::milliseconds::zero()) {
                        need_watchdog_check = true;
                    } else {
                        return nullptr;
                    }
                } else {
                    const auto wait_slice = _compute_watchdog_wait_slice_locked(single_idx);
                    if (wait_slice == std::chrono::milliseconds::zero()) {
                        need_watchdog_check = true;
                    } else {
                        m_window_state->cv.wait_for(lock, wait_slice, [&]() {
                            return window->in_flight < window->max_in_flight ||
                                   _is_aborting_or_shutting_down();
                        });
                        if (window->in_flight >= window->max_in_flight && !_is_aborting_or_shutting_down()) {
                            need_watchdog_check = (window->watchdog_timeout > TimeUnit_t::zero());
                        }
                    }
                }
            }

            if (need_watchdog_check) {
                if (!check_saturated_only) {
                    swept_non_saturated = true;
                }
                const size_t reclaimed = _reclaim_expired_entries_for_indices(single_idx, check_saturated_only);
                if (check_saturated_only && !no_drop && reclaimed == 0) {
                    return nullptr;
                }
            }
        }
    }

    //! Compute bounded exponential backoff delay with 0.75x-1.25x jitter for overflow REJECT retries
    static std::chrono::microseconds _compute_backoff_delay(TimeUnit_t base_interval,
                                                            int64_t consecutive_rejects)
    {
        int64_t base_us = std::chrono::duration_cast<std::chrono::microseconds>(base_interval).count();
        if (base_us <= 0) {
            base_us = 1000; // 1 ms minimum floor
        }
        const int64_t scaled_base_cap_us =
            (base_us > (std::numeric_limits<int64_t>::max() / 16))
                ? std::numeric_limits<int64_t>::max()
                : (base_us * 16);
        const int64_t cap_us = std::max<int64_t>(scaled_base_cap_us, 100'000); // >= 100 ms

        const int64_t exp_step = std::max<int64_t>(0, consecutive_rejects - 1);
        int64_t raw_us = base_us;
        for (int64_t s = 0; s < std::min<int64_t>(exp_step, 20); ++s) {
            if (raw_us >= cap_us / 2) {
                raw_us = cap_us;
                break;
            }
            raw_us *= 2;
        }
        raw_us = std::min<int64_t>(raw_us, cap_us);

        thread_local std::mt19937_64 rng([]() {
            std::random_device rd;
            uint64_t seed = (static_cast<uint64_t>(rd()) << 32) ^ static_cast<uint64_t>(rd());
            seed ^= static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
            seed ^= static_cast<uint64_t>(std::hash<std::thread::id>{}(std::this_thread::get_id()));
            return seed;
        }());
        std::uniform_real_distribution<double> jitter_dist(0.75, 1.25);
        const double jittered = static_cast<double>(raw_us) * jitter_dist(rng);
        const int64_t delay_us = std::max<int64_t>(1, static_cast<int64_t>(jittered));
        return std::chrono::microseconds(delay_us);
    }

    //! Spawn the per-port dedicated delivery worker thread
    void _start_delivery_worker()
    {
        _stop_delivery_worker();
        std::lock_guard<std::mutex> lock(m_queue_mutex);
        m_delivery_queue.clear();
        m_worker_stop_requested = false;
        m_worker_running = true;
        m_task_in_progress = false;
        m_delivery_worker_thread = std::thread([this]() { this->_delivery_worker_loop(); });
        m_delivery_worker_id = m_delivery_worker_thread.get_id();
    }

    //! Request delivery worker exit, wait for graceful drain (or immediate unwind if aborted), and join
    void _stop_delivery_worker()
    {
        std::thread thread_to_join;
        {
            std::lock_guard<std::mutex> lock(m_queue_mutex);
            m_worker_stop_requested = true;
            if (m_delivery_worker_thread.joinable()) {
                thread_to_join = std::move(m_delivery_worker_thread);
            }
        }
        m_queue_not_empty_cv.notify_all();
        m_queue_not_full_cv.notify_all();
        if (thread_to_join.joinable()) {
            if (std::this_thread::get_id() == thread_to_join.get_id()) {
                thread_to_join.detach();
            } else {
                thread_to_join.join();
            }
        }
        {
            std::lock_guard<std::mutex> lock(m_queue_mutex);
            m_worker_running = false;
            m_delivery_worker_id = std::thread::id{};
        }
        m_queue_drained_cv.notify_all();
    }

    //! Dedicated per-port delivery loop guaranteeing forward progress independent of shared thread pools
    void _delivery_worker_loop()
    {
        while (true) {
            QueuedDeliveryItem item;
            {
                std::unique_lock<std::mutex> lock(m_queue_mutex);
                m_queue_not_empty_cv.wait_for(lock, std::chrono::milliseconds(50), [this]() {
                    return !m_delivery_queue.empty() ||
                           m_worker_stop_requested ||
                           _is_aborting_or_shutting_down();
                });

                if (_is_aborting_or_shutting_down()) {
                    std::deque<QueuedDeliveryItem> drained;
                    if (!m_delivery_queue.empty()) {
                        drained.swap(m_delivery_queue);
                        m_queue_not_full_cv.notify_all();
                    }
                    if (m_worker_stop_requested) {
                        m_worker_running = false;
                        m_delivery_worker_id = std::thread::id{};
                        m_queue_drained_cv.notify_all();
                        m_queue_not_full_cv.notify_all();
                        lock.unlock();
                        drained.clear();
                        return;
                    }
                    m_queue_drained_cv.notify_all();
                    if (!drained.empty()) {
                        lock.unlock();
                        drained.clear();
                        lock.lock();
                    }
                    m_queue_not_empty_cv.wait_for(lock, std::chrono::milliseconds(50), [this]() {
                        return m_worker_stop_requested || !_is_aborting_or_shutting_down();
                    });
                    if (m_worker_stop_requested) {
                        m_worker_running = false;
                        m_delivery_worker_id = std::thread::id{};
                        m_queue_drained_cv.notify_all();
                        m_queue_not_full_cv.notify_all();
                        return;
                    }
                    continue;
                }

                if (m_delivery_queue.empty()) {
                    if (m_worker_stop_requested) {
                        m_worker_running = false;
                        m_delivery_worker_id = std::thread::id{};
                        m_queue_drained_cv.notify_all();
                        m_queue_not_full_cv.notify_all();
                        return;
                    }
                    continue;
                }

                item = std::move(m_delivery_queue.front());
                m_delivery_queue.pop_front();
                m_task_in_progress = true;
            }

            // Event-driven wakeup for producers waiting in push_request()
            m_queue_not_full_cv.notify_one();

            // item.pinned_leases remain alive across both preprocess and main delivery
            try {
                RDX_PERF_NODE_SCOPE(this->_perf_node_name());
                DeliveryTask_t preprocessed_task;
                const int prep_ret = this->_do_task_delivery_preprocess(item.task, preprocessed_task);
                if (prep_ret != 0) {
                    RDX_INFO_DEV(m_node_logger, __func__, PRINT_THREAD_ID,
                                 "Failed to preprocess data, error code: {}", prep_ret);
                }
                if (!_is_aborting_or_shutting_down()) {
                    const auto result = this->_do_task_delivery_main(preprocessed_task);
                    if (result.result_code != DeliveryResultCode::Success) {
                        RDX_INFO_DEV(m_node_logger, __func__, PRINT_THREAD_ID,
                                     "Failed to deliver data, error code: {}", static_cast<int>(result.result_code));
                    }
                }
            } catch (const std::exception &ex) {
                RDX_LOG_ERROR(m_node_logger, __func__, false,
                              "Unhandled exception in output port delivery worker: {}", ex.what());
            }

            std::deque<QueuedDeliveryItem> drained_after;
            {
                std::lock_guard<std::mutex> lock(m_queue_mutex);
                m_task_in_progress = false;
                if (_is_aborting_or_shutting_down() && !m_delivery_queue.empty()) {
                    drained_after.swap(m_delivery_queue);
                    m_queue_not_full_cv.notify_all();
                }
                if (m_delivery_queue.empty()) {
                    m_queue_drained_cv.notify_all();
                }
            }
            drained_after.clear();
        }
    }

    //! Check whether port waits have been aborted or the ROS 2 node/system is shutting down
    bool _is_aborting_or_shutting_down() const
    {
        return m_window_state->stopping.load(std::memory_order_acquire) || _is_shutting_down();
    }

#if RDX_ENABLE_INTER_PROCESS
    //! Determine whether an out-of-process Keep downstream should transmit frames via POSIX SHM
    static bool _should_use_posix_shm_for_external(const Downstream_t &ds) noexcept
    {
        const auto policy = ds.get_downstream_spec().get_inter_process_payload_policy();
        if (policy == InterProcessPayloadPolicy::RosSerialized) {
            return false;
        }
        if (policy == InterProcessPayloadPolicy::SharedMemory) {
            return true;
        }
        return shared_memory::PosixShmManager::instance().is_runtime_posix_shm_enabled();
    }

    //! Lazily pass the parent ROS node name once to PosixShmManager for descriptive slab names
    void _hint_posix_shm_node_name() const
    {
        bool expected = false;
        if (!m_posix_shm_name_hinted.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
            return;
        }
        if (m_parent_lifecycle_node != nullptr) {
            shared_memory::PosixShmManager::instance().set_node_name(m_parent_lifecycle_node->get_name());
        } else if (m_parent_node != nullptr) {
            shared_memory::PosixShmManager::instance().set_node_name(m_parent_node->get_name());
        }
    }

    //! Check whether leases already contains a handle covering token's (region_key, object_id)
    static bool _has_pinned_shm_lease(
        const std::vector<shared_memory::PosixShmFrameLease> &leases,
        const redoxi_public_msgs::msg::SharedMemoryToken &token) noexcept
    {
        for (const auto &lease : leases) {
            if (lease &&
                lease->object_id() == token.object_id &&
                lease->region_key() == token.region_key) {
                return true;
            }
        }
        return false;
    }

    //! Pin a single Frame's "posix_shm" token only if not already pinned in out_leases
    static bool _pin_missing_frame_shm_token(
        const redoxi_public_msgs::msg::Frame &frame,
        std::vector<shared_memory::PosixShmFrameLease> &out_leases)
    {
        if (!posix_shm::is_posix_shm_token(frame.shm_token)) {
            return true;
        }
        if (_has_pinned_shm_lease(out_leases, frame.shm_token)) {
            return true;
        }
        return posix_shm::pin_frame_shm_token(frame, out_leases);
    }

    //! Pin all "posix_shm" tokens in a MultiDeviceFrame not already present in out_leases
    static bool _pin_missing_frame_bundle_shm_tokens(
        const redoxi_public_msgs::msg::MultiDeviceFrame &frame_bundle,
        std::vector<shared_memory::PosixShmFrameLease> &out_leases)
    {
        bool ok = _pin_missing_frame_shm_token(frame_bundle.primary_frame, out_leases);
        for (const auto &secondary : frame_bundle.secondary_frames) {
            if (!_pin_missing_frame_shm_token(secondary, out_leases)) {
                ok = false;
            }
        }
        return ok;
    }

    //! Pin any "posix_shm" tokens in goal not already covered by out_leases (avoids self-consumer mmap)
    template <typename GoalT>
    static bool _pin_missing_goal_shm_tokens(
        const GoalT &goal,
        std::vector<shared_memory::PosixShmFrameLease> &out_leases)
    {
        bool ok = true;
        if constexpr (posix_shm::detail::HasConstFrameBundleMember<GoalT>) {
            if (!_pin_missing_frame_bundle_shm_tokens(goal.frame_bundle, out_leases)) {
                ok = false;
            }
        }
        if constexpr (posix_shm::detail::HasConstDocumentFrameBundleMember<GoalT>) {
            if (!_pin_missing_frame_bundle_shm_tokens(goal.document.frame_bundle, out_leases)) {
                ok = false;
            }
        }
        if constexpr (posix_shm::detail::HasConstFrameMember<GoalT>) {
            if (!_pin_missing_frame_shm_token(goal.frame, out_leases)) {
                ok = false;
            }
        }
        (void)goal;
        (void)out_leases;
        return ok;
    }

    //! Check whether a MultiDeviceFrame carries any inline raw_image bytes
    static bool _frame_bundle_has_inline_raw_image(
        const redoxi_public_msgs::msg::MultiDeviceFrame &frame_bundle) noexcept
    {
        if (!frame_bundle.primary_frame.raw_image.data.empty()) {
            return true;
        }
        for (const auto &secondary : frame_bundle.secondary_frames) {
            if (!secondary.raw_image.data.empty()) {
                return true;
            }
        }
        return false;
    }

    //! Check at compile time whether an action goal carries any inline raw_image bytes
    template <typename GoalT>
    static bool _goal_has_inline_raw_image(const GoalT &goal) noexcept
    {
        if constexpr (posix_shm::detail::HasConstFrameBundleMember<GoalT>) {
            if (_frame_bundle_has_inline_raw_image(goal.frame_bundle)) {
                return true;
            }
        }
        if constexpr (posix_shm::detail::HasConstDocumentFrameBundleMember<GoalT>) {
            if (_frame_bundle_has_inline_raw_image(goal.document.frame_bundle)) {
                return true;
            }
        }
        if constexpr (posix_shm::detail::HasConstFrameMember<GoalT>) {
            if (!goal.frame.raw_image.data.empty()) {
                return true;
            }
        }
        (void)goal;
        return false;
    }

    mutable std::atomic<bool> m_posix_shm_name_hinted{false};
#endif

    rclcpp::Logger m_node_logger;

    // per-downstream sliding-window synchronization state (kept outside copyable Downstream_t)
    std::shared_ptr<WindowControlBlock> m_window_state{std::make_shared<WindowControlBlock>()};
    std::atomic<uint64_t> m_next_in_flight_entry_id{1};

#if RDX_ENABLE_INTRA_PROCESS
    // per-downstream epoch-cached in-process registry bindings
    mutable std::mutex m_binding_mutex;
    std::vector<DownstreamBindingState> m_downstream_bindings;
#endif

    // per-port dedicated delivery worker and bounded FIFO queue
    std::mutex m_queue_mutex;
    std::condition_variable m_queue_not_empty_cv;
    std::condition_variable m_queue_not_full_cv;
    std::condition_variable m_queue_drained_cv;
    std::deque<QueuedDeliveryItem> m_delivery_queue;
    size_t m_delivery_queue_capacity{1};
    bool m_worker_running{false};
    bool m_worker_stop_requested{false};
    bool m_task_in_progress{false};
    std::thread::id m_delivery_worker_id{};
    std::thread m_delivery_worker_thread;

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