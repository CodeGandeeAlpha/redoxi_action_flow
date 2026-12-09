#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <redoxi_common_nodes/visibility_control.h>
#include <redoxi_shared_memory/SharedMemoryClient.hpp>
#include <redoxi_shared_memory/SharedMemoryFactory.hpp>
#include <redoxi_common_cpp/image_proc/FrameMediator.hpp>
#if RDX_ENABLE_INTRA_PROCESS
#include <redoxi_common_cpp/inproc/InProcFramePool.hpp>
#endif
#include <redoxi_common_cpp/redoxi_ros_util.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <json_struct/json_struct.h>
#include <tbb/task_group.h>

#include <redoxi_video_reader/base/VideoReaderBaseTypes.hpp>
#include <redoxi_video_reader/base/VideoReaderBase.hpp>
#include <redoxi_video_reader/backends/VideoCodecTypes.hpp>
#include <algorithm>
#include <fstream>
#include <mutex>
#define PRINT_THREAD_ID_IN_LOG (true)

#ifdef RDX_ENABLE_PERF_PROFILE
namespace redoxi_works::common_nodes::perf_detail
{
REDOXI_COMMON_NODES_PUBLIC void mark_step_active() noexcept;
REDOXI_COMMON_NODES_PUBLIC void mark_step_active_at(int64_t start_ns) noexcept;
} // namespace redoxi_works::common_nodes::perf_detail
#endif

namespace redoxi_works::video_readers
{

struct RedoxiVideoReaderImpl {
    //! ros time token
    std::shared_ptr<RosTimeToken> m_ros_time_token;
    tbb::task_group m_tasks;

    //! lazy ROI crop metadata state (protected by m_crop_mutex)
    std::mutex m_crop_mutex;
    bool m_has_crop_cfg{false};
    nlohmann::json m_crop_cfg_raw_json;
    cv::Size m_crop_cached_src_size{0, 0};
    cv::Size m_crop_cached_out_size{0, 0};
    std::string m_crop_cfg_scaled_json_str;

    void clear_crop_state()
    {
        std::lock_guard<std::mutex> lock(m_crop_mutex);
        m_has_crop_cfg = false;
        m_crop_cfg_raw_json = nlohmann::json();
        m_crop_cached_src_size = cv::Size(0, 0);
        m_crop_cached_out_size = cv::Size(0, 0);
        m_crop_cfg_scaled_json_str.clear();
    }
};

// RedoxiVideoReaderBase::RedoxiVideoReaderBase(const std::string &name, const rclcpp::NodeOptions &options)
//     : BaseNode_t(name, options)
// {
// }

RedoxiVideoReaderBase::~RedoxiVideoReaderBase() noexcept
{
    // Stop step thread while derived ports and impl are still alive.
    _stop_step_thread();
    try {
        m_async_task_group.wait();
    } catch (...) {
    }

    // wait for all requests to be processed
    if (m_primary_output_port) {
        m_primary_output_port->wait_for_all_requests();
    }

    // stop ros time token
    if (m_impl && m_impl->m_ros_time_token) {
        m_impl->m_ros_time_token->stop();
    }
}

void RedoxiVideoReaderBase::_on_before_stop_step_thread()
{
    if (m_primary_output_port) {
        m_primary_output_port->abort_waiting();
    }
}

int RedoxiVideoReaderBase::_open()
{
    //! Reset frame number and resize counter
    _reset_frame_number();
    m_tbb_resize_count.store(0, std::memory_order_relaxed);
    _set_source_frame_size(cv::Size(0, 0));

    if (m_impl) {
        m_impl->clear_crop_state();
    }

    auto init_config = std::dynamic_pointer_cast<InitConfig_t>(m_init_config);
    if (init_config && !init_config->crop_cfg_path.empty()) {
        std::ifstream crop_cfg_file(init_config->crop_cfg_path);
        if (!crop_cfg_file.is_open()) {
            RDX_LOG_ERROR(this, __func__, "Failed to open crop_cfg_path: {}", init_config->crop_cfg_path);
            return -1;
        }
        try {
            std::string crop_cfg_json_str((std::istreambuf_iterator<char>(crop_cfg_file)),
                                          std::istreambuf_iterator<char>());
            auto parsed = nlohmann::json::parse(crop_cfg_json_str);
            if (!parsed.is_object() ||
                !parsed.contains("top_left") || !parsed["top_left"].is_array() || parsed["top_left"].size() < 2 ||
                !parsed.contains("bottom_right") || !parsed["bottom_right"].is_array() || parsed["bottom_right"].size() < 2) {
                RDX_LOG_ERROR(this, __func__,
                              "Invalid crop_cfg_path JSON schema (expected top_left and bottom_right arrays): {}",
                              init_config->crop_cfg_path);
                return -1;
            }
            if (m_impl) {
                std::lock_guard<std::mutex> lock(m_impl->m_crop_mutex);
                m_impl->m_crop_cfg_raw_json = std::move(parsed);
                m_impl->m_has_crop_cfg = true;
            }
            RDX_INFO_DEV(this, __func__, "Loaded crop_cfg_path for lazy scaling: {}", init_config->crop_cfg_path);
        } catch (const std::exception &e) {
            RDX_LOG_ERROR(this, __func__, "Failed to parse crop_cfg_path '{}': {}",
                          init_config->crop_cfg_path, e.what());
            return -1;
        }
    }

    return 0;
}

int RedoxiVideoReaderBase::_start()
{
    auto config = std::dynamic_pointer_cast<RuntimeConfig_t>(m_runtime_config);

    //! Start primary output port
    if (m_primary_output_port) {
        auto ret = m_primary_output_port->start();
        if (ret != 0) {
            RDX_RAISE_ERROR("[{}] Failed to start primary output port, ret={}", __func__, ret);
            return ret;
        }
    }

    //! start ros time token
    if (m_impl && m_impl->m_ros_time_token) {
        auto interval = config->frame_interval;
        m_impl->m_ros_time_token->start(interval);
    }

    // state transition is handled by base class
    // step thread will be started by base class

    return 0;
}

int RedoxiVideoReaderBase::_stop()
{
    //! Stop primary output port
    if (m_primary_output_port) {
        m_primary_output_port->stop();
    }

    //! stop ros time token
    if (m_impl && m_impl->m_ros_time_token) {
        m_impl->m_ros_time_token->stop();
    }

    // state transition is handled by base class
    // step thread will be stopped by base class

    return 0;
}

int RedoxiVideoReaderBase::_close()
{
    if (m_impl) {
        m_impl->clear_crop_state();
    }
    _set_source_frame_size(cv::Size(0, 0));
    return 0;
}


void RedoxiVideoReaderBase::set_publish_to_debug_topic(bool enable)
{
    m_publish_to_debug_topic = enable;
    if (m_publish_to_debug_topic) {
        if (m_primary_output_port) {
            m_primary_output_port->set_publish_to_debug_topic(enable);
        }
    }
}

bool RedoxiVideoReaderBase::get_publish_to_debug_topic() const
{
    return m_publish_to_debug_topic;
}

int64_t RedoxiVideoReaderBase::get_last_read_frame_number() const
{
    return m_last_read_frame_number;
}

uint64_t RedoxiVideoReaderBase::get_tbb_resize_count() const noexcept
{
    return m_tbb_resize_count.load(std::memory_order_relaxed);
}

void RedoxiVideoReaderBase::_set_source_frame_size(const cv::Size &source_size) noexcept
{
    m_source_frame_width.store(source_size.width, std::memory_order_relaxed);
    m_source_frame_height.store(source_size.height, std::memory_order_relaxed);
}

cv::Size RedoxiVideoReaderBase::_get_source_frame_size() const noexcept
{
    return cv::Size(m_source_frame_width.load(std::memory_order_relaxed),
                    m_source_frame_height.load(std::memory_order_relaxed));
}

std::string RedoxiVideoReaderBase::compute_scaled_crop_json(const nlohmann::json &raw_crop_json,
                                                            const cv::Size &source_size,
                                                            const cv::Size &requested_output_size)
{
    if (source_size.width <= 0 || source_size.height <= 0) {
        return {};
    }
    if (!raw_crop_json.is_object() ||
        !raw_crop_json.contains("top_left") || !raw_crop_json["top_left"].is_array() ||
        raw_crop_json["top_left"].size() < 2 ||
        !raw_crop_json.contains("bottom_right") || !raw_crop_json["bottom_right"].is_array() ||
        raw_crop_json["bottom_right"].size() < 2) {
        return {};
    }

    const cv::Size effective_out = resolve_target_image_size(source_size, requested_output_size);
    if (effective_out.width <= 0 || effective_out.height <= 0) {
        return {};
    }

    double scale_x = 1.0;
    double scale_y = 1.0;
    if (requested_output_size.width > 0 && requested_output_size.height > 0) {
        scale_x = static_cast<double>(requested_output_size.width) / source_size.width;
        scale_y = static_cast<double>(requested_output_size.height) / source_size.height;
    } else if (requested_output_size.width > 0) {
        scale_x = static_cast<double>(requested_output_size.width) / source_size.width;
        scale_y = scale_x;
    } else if (requested_output_size.height > 0) {
        scale_y = static_cast<double>(requested_output_size.height) / source_size.height;
        scale_x = scale_y;
    }

    nlohmann::json crop_json_data = raw_crop_json;
    const int tl_x = std::max(0, static_cast<int>(crop_json_data["top_left"][0].get<int>() * scale_x));
    const int tl_y = std::max(0, static_cast<int>(crop_json_data["top_left"][1].get<int>() * scale_y));
    const int br_x = std::min(effective_out.width,
                              static_cast<int>(crop_json_data["bottom_right"][0].get<int>() * scale_x));
    const int br_y = std::min(effective_out.height,
                              static_cast<int>(crop_json_data["bottom_right"][1].get<int>() * scale_y));

    crop_json_data["top_left"][0] = tl_x;
    crop_json_data["top_left"][1] = tl_y;
    crop_json_data["bottom_right"][0] = br_x;
    crop_json_data["bottom_right"][1] = br_y;
    crop_json_data["w"] = br_x - tl_x;
    crop_json_data["h"] = br_y - tl_y;
    return crop_json_data.dump();
}

void RedoxiVideoReaderBase::_maybe_attach_crop_metadata(DeliveryRequest_t &request)
{
    if (!m_impl) {
        return;
    }

    auto &meta = request.get_source_data().get_primary_frame().get_metadata();
    // Respect metadata already populated by a subclass (e.g., VideoReaderFromUrl) without double-attaching.
    if (!meta.any_data.string_data.empty()) {
        return;
    }

    auto runtime_config = std::dynamic_pointer_cast<RuntimeConfig_t>(m_runtime_config);
    const cv::Size requested_out = runtime_config ? runtime_config->output_image_size : cv::Size(-1, -1);

    cv::Size src_size = _get_source_frame_size();
    if (src_size.width <= 0 || src_size.height <= 0) {
        src_size = cv::Size(static_cast<int>(meta.width), static_cast<int>(meta.height));
    }

    std::lock_guard<std::mutex> lock(m_impl->m_crop_mutex);
    if (!m_impl->m_has_crop_cfg) {
        return;
    }

    if (src_size.width > 0 && src_size.height > 0) {
        if (m_impl->m_crop_cfg_scaled_json_str.empty() ||
            m_impl->m_crop_cached_src_size != src_size ||
            m_impl->m_crop_cached_out_size != requested_out) {
            m_impl->m_crop_cfg_scaled_json_str = compute_scaled_crop_json(
                m_impl->m_crop_cfg_raw_json, src_size, requested_out);
            m_impl->m_crop_cached_src_size = src_size;
            m_impl->m_crop_cached_out_size = requested_out;
            RDX_INFO_DEV(this, __func__,
                         "Computed scaled ROI crop config for src={}x{}, requested_out={}x{}: {}",
                         src_size.width, src_size.height,
                         requested_out.width, requested_out.height,
                         m_impl->m_crop_cfg_scaled_json_str);
        }
    }

    if (!m_impl->m_crop_cfg_scaled_json_str.empty()) {
        meta.any_data.string_data = m_impl->m_crop_cfg_scaled_json_str;
    }
}

int RedoxiVideoReaderBase::_on_before_request_enqueue(DeliveryRequest_t &request, DeliveryPolicy_t &enqueue_policy)
{
    (void)enqueue_policy;
    _maybe_attach_crop_metadata(request);
    return 0;
}

int RedoxiVideoReaderBase::_update_init_config(std::shared_ptr<RootInitConfig_t> config)
{
    auto init_config = std::dynamic_pointer_cast<InitConfig_t>(config);

    // parse the config into a string and print it
#ifndef RDX_DISABLE_DEBUG
    RDX_INFO_DEV(this, __func__, PRINT_THREAD_ID_IN_LOG, "{}", "parse init config into a string");
    auto config_str = JS::serializeStruct(*init_config);
    RDX_INFO_DEV(this, __func__, PRINT_THREAD_ID_IN_LOG, "init config: {}", config_str);
#endif

    // create impl
    m_impl = _create_impl();

    //! Initialize output ports
    auto primary_output_port = _create_primary_output_port(*init_config);
    if (!primary_output_port) {
        RDX_RAISE_ERROR("[{}] Failed to create primary output port", __func__);
    }
    m_primary_output_port = primary_output_port;

#ifndef RDX_DISABLE_DEBUG
    //! Initialize debug publishers
    if (init_config->create_debug_pub) {
        RDX_INFO_DEV(this, __func__, PRINT_THREAD_ID_IN_LOG,
                     "initialize debug publishers, enqueue topic={}, drop topic={}",
                     init_config->debug_pub_task_enqueue_name,
                     init_config->debug_pub_task_drop_name);
        auto debug_qos = DefaultParams::get_debug_publisher_qos();
        m_pub_task_enqueue.init(this, init_config->debug_pub_task_enqueue_name, debug_qos);
        m_pub_task_drop.init(this, init_config->debug_pub_task_drop_name, debug_qos);
    }
#endif

    return 0;
}

int RedoxiVideoReaderBase::_on_delivery_task_begin(TargetData_t &target_data,
                                                   const DeliveryRequest_t &request)
{
    // do nothing
    (void)target_data;
    (void)request;
    return 0;
}

int RedoxiVideoReaderBase::_on_delivery_task_finish(TargetData_t &target_data,
                                                    const DeliveryRequest_t &request,
                                                    const DeliveryResult_t &result)
{
    (void)target_data;
    (void)request;
    (void)result;
    return 0;
}

int RedoxiVideoReaderBase::_update_runtime_config(std::shared_ptr<RootRuntimeConfig_t> config)
{
    auto runtime_config = std::dynamic_pointer_cast<RuntimeConfig_t>(config);

    //! parse the config into a string and print it
#ifndef RDX_DISABLE_DEBUG
    auto config_str = JS::serializeStruct(*runtime_config);
    RDX_INFO_DEV(this, __func__, PRINT_THREAD_ID_IN_LOG, "runtime config: {}", config_str);
#endif

    //! set callback on request enqueued to resize image if needed
    auto output_image_size = runtime_config->output_image_size;
    m_primary_output_port->set_callback_on_request_enqueued([this, output_image_size](DeliveryRequest_t &request) {
        // resize image if needed; skip cleanly when frame is already at target size (e.g., HW-scaled)
        const auto original_width = static_cast<int>(request.get_source_data().get_primary_frame().get_metadata().width);
        const auto original_height = static_cast<int>(request.get_source_data().get_primary_frame().get_metadata().height);
        if (original_width <= 0 || original_height <= 0) {
            return;
        }
        if (output_image_size.width <= 0 && output_image_size.height <= 0) {
            return;
        }

        const cv::Size target_size = resolve_target_image_size(cv::Size(original_width, original_height), output_image_size);
        if (target_size.width <= 0 || target_size.height <= 0 || target_size == cv::Size(original_width, original_height)) {
            return;
        }

        RDX_PERF_SCOPE("video_resize_in_tbb");
        auto fm = request.get_source_data().get_primary_frame().to_frame_mediator();
        auto image = fm.to_cv_image_shared();

        // empty image? skip processing
        if (image.empty()) {
            return;
        }

        cv::Mat resized_image;
#if RDX_ENABLE_INTRA_PROCESS
        resized_image = inproc::InProcFramePool::instance().acquire_mat(target_size, image.type());
#endif
        cv::resize(image, resized_image, target_size);
        m_tbb_resize_count.fetch_add(1, std::memory_order_relaxed);

        SourceData_t::FrameData_t frame_data;
        frame_data.from_raw_data({.image = resized_image, .metadata = fm.get_metadata()});
        image_utils::FrameMediator::make_metadata_compatible(&frame_data.get_metadata(), resized_image);
        request.get_source_data().set_primary_frame(frame_data);
    });

    //! set publish to debug topic
    set_publish_to_debug_topic(runtime_config->publish_to_debug_topic);

    return 0;
}

std::shared_ptr<RedoxiVideoReaderImpl> RedoxiVideoReaderBase::_create_impl()
{
    // do not use init config or runtime config here, because it may not be initialized yet
    auto impl = std::make_shared<RedoxiVideoReaderImpl>();
    impl->m_ros_time_token = std::make_shared<RosTimeToken>(this);
    return impl;
}

RedoxiVideoReaderBase::DeliveryRequest_t
    RedoxiVideoReaderBase::_create_delivery_request(const SourceData_t &source_data,
                                                    std::optional<ControlSignalCode> control_signal_code)
{
    auto runtime_config = std::dynamic_pointer_cast<RuntimeConfig_t>(m_runtime_config);

    //! Create delivery request
    DeliveryRequest_t req;
    req.set_source_data(source_data);
    if (runtime_config->frame_request_policy.has_value()) {
        req.set_delivery_policy(*runtime_config->frame_request_policy);
    }
    if (control_signal_code.has_value()) {
        req.set_control_signal_code(control_signal_code.value());
    }
    return req;
}

std::shared_ptr<RedoxiVideoReaderBase::OutputPort_t>
    RedoxiVideoReaderBase::_create_primary_output_port(const InitConfig_t &init_config)
{
    RDX_INFO_DEV(this, __func__, PRINT_THREAD_ID_IN_LOG, "{}", "create primary output port");
    auto port = std::make_shared<OutputPort_t>(this);
    auto &port_config = init_config.primary_output_spec;
    // RDX_ASSERT_CHECK_TRUE(!port_config.get_downstream_specs().empty(),
    //                       "[{}] port_config must have at least one downstream", __func__);

    {
        auto num_downstreams = port_config->get_downstream_specs().size();
        RDX_INFO_DEV(this, __func__, PRINT_THREAD_ID_IN_LOG, "number of downstreams={}", num_downstreams);
        if (num_downstreams == 0) {
            RDX_WARN_PRODUCTION(this, __func__, "{}", "no downstream, the frame will not be sent to anywhere");
        }
    }
    port->init(port_config);

    // register callbacks
    port->set_callback_on_deliver_task_begin([this](TargetData_t &target_data, const DeliveryTask_t &task) {
        return _on_delivery_task_begin(target_data, task.get_request());
    });
    port->set_callback_on_deliver_task_finish([this](TargetData_t &target_data, const DeliveryTask_t &task, const DeliveryResult_t &result) {
        return _on_delivery_task_finish(target_data, task.get_request(), result);
    });
    port->set_callback_on_deliver_to_downstream_finish(
        [this](TargetData_t &target_data,
               SendResult_t &result,
               const DeliveryRequest_t &request,
               const Downstream_t &ds) {
            return _on_deliver_to_downstream_finish(target_data, result, request, ds);
        });

    return port;
}

void RedoxiVideoReaderBase::_step()
{
    if (get_current_state().id() != NodeStatusCode::STARTED) {
        return;
    }

    if (m_impl->m_ros_time_token->try_pop_token()) {
        auto runtime_config = std::dynamic_pointer_cast<RuntimeConfig_t>(m_runtime_config);

        // time to get a new frame
        SourceData_t source_data;
#ifdef RDX_ENABLE_PERF_PROFILE
        const int64_t _rdx_read_start_ns = ::redoxi_works::perf::PerfProfiler::now_ns();
#endif
        auto ret_read_frame = _read_frame(source_data, m_last_read_frame_number);
#ifdef RDX_ENABLE_PERF_PROFILE
        const int64_t _rdx_read_end_ns = ::redoxi_works::perf::PerfProfiler::now_ns();
#endif
        switch (ret_read_frame) {
            case ReadFrameResult::OK: // good, pass it to downstream
                break;
            case ReadFrameResult::END_OF_VIDEO: // end of video, send this frame and then stop
                RDX_INFO_DEV(this, __func__, PRINT_THREAD_ID_IN_LOG, "{}", "End of video, send this frame and then stop");
                // the source data will still be sent with its original content, but it will be marked as a flush signal
                break;
            case ReadFrameResult::NO_FRAME_DATA: // no data, try again
                return;
            case ReadFrameResult::ERROR: // unknown error, raise an error
                RDX_INFO_DEV(this, __func__, PRINT_THREAD_ID_IN_LOG, "{}", "Failed to read frame for unknown reason, skipping");
                return;
        }

#ifdef RDX_ENABLE_PERF_PROFILE
        ::redoxi_works::common_nodes::perf_detail::mark_step_active_at(_rdx_read_start_ns);
#endif

        std::optional<ControlSignalCode> control_signal_code = std::nullopt;
        if (ret_read_frame == ReadFrameResult::END_OF_VIDEO) {
            // end of video, flush the pipeline
            control_signal_code = ControlSignalCode::Flush;
        }

        // create delivery request
        auto delivery_request = _create_delivery_request(source_data, control_signal_code);

#ifdef RDX_ENABLE_PERF_PROFILE
        RDX_PERF_CTX_SCOPE(
            ::redoxi_works::perf::to_uuid_array(source_data.get_uuid()),
            ::redoxi_works::perf::to_uuid_array(delivery_request.get_source_task_metadata().source_task_id),
            source_data.get_primary_frame().get_metadata().frame_num);
        RDX_PERF_EVENT_EXPLICIT("video_read_frame",
                                _rdx_read_start_ns,
                                _rdx_read_end_ns >= _rdx_read_start_ns ? (_rdx_read_end_ns - _rdx_read_start_ns) : 0);
#endif

#ifndef RDX_DISABLE_DEBUG
        // this is used for logging
        auto msg_uuid = source_data.get_uuid();
#endif

        // get qos, controls how to retry and drop frames
        auto qos = runtime_config->frame_enqueue_policy;
        const auto req_signal_code = delivery_request.get_control_signal_code();
        if (req_signal_code == ControlSignalCode::Flush || req_signal_code == ControlSignalCode::Terminate) {
            // end of video, flush or terminate signal must be sent reliably
            RDX_INFO_DEV(this, __func__, "{}", "end of video, flush or terminate signal must be sent reliably");
            qos.set_precondition(DeliveryPrecondition::NoPrecondition);
            qos.set_drop_strategy(DropStrategy::NoDrop);
            delivery_request.make_reliable();
        }

        // call callback before enqueue
        bool user_reject = false;
        {
            auto ret = _on_before_request_enqueue(delivery_request, qos);
            if (ret != 0) {
                RDX_INFO_DEV(this, __func__, "[msg_uuid={}] User rejected the request, error code={}",
                             boost::uuids::to_string(msg_uuid), ret);
                user_reject = true;
            }
        }
        if (!user_reject) {
            // Ensure generic crop_cfg_path metadata is attached even if a subclass overrode
            // _on_before_request_enqueue() without chaining to RedoxiVideoReaderBase.
            _maybe_attach_crop_metadata(delivery_request);
        }

        // push request to output port
        bool success = false;
        if (!user_reject) {
#ifndef RDX_DISABLE_DEBUG
            auto fm = source_data.get_primary_frame().to_frame_mediator();
            auto frame_number = fm.get_frame_number();
            auto source_frame_index = fm.get_source_frame_index();
            auto source_frame_timestamp = fm.get_source_timestamp_flat();
            auto task_metadata = delivery_request.get_source_task_metadata();
            auto task_uuid = task_metadata.source_task_id;
            RDX_INFO_DEV(this, __func__, "[msg_uuid={}][task={}] sending frame_number={}, source_frame_index={}, source_frame_timestamp={}, signal code={}, precondition={}, drop strategy={}",
                         boost::uuids::to_string(msg_uuid), UUIDTrait::to_string(task_uuid), frame_number, source_frame_index,
                         fmt::format("{:06f} sec", source_frame_timestamp.count() / 1e6),
                         control_signal_code_to_string(delivery_request.get_control_signal_code()),
                         precondition_to_string(qos.get_precondition()),
                         drop_strategy_to_string(qos.get_drop_strategy()));
#endif
            RDX_PERF_SCOPE("video_push_request");
            success = m_primary_output_port->push_request(delivery_request, qos);
        }

#ifndef RDX_DISABLE_DEBUG
        if (success) {
            RDX_INFO_DEV(this, __func__, PRINT_THREAD_ID_IN_LOG,
                         "[msg_uuid={}] success to push request",
                         boost::uuids::to_string(msg_uuid));
        } else {
            RDX_INFO_DEV(this, __func__, PRINT_THREAD_ID_IN_LOG,
                         "[msg_uuid={}] failed to push request",
                         boost::uuids::to_string(msg_uuid));
        }
#else
        (void)success;
#endif

        // Only drain synchronously on terminal control signals, end-of-video, or explicit debug sync mode.
        const auto effective_signal_code = delivery_request.get_control_signal_code();
        const bool should_drain =
            effective_signal_code == ControlSignalCode::Flush ||
            effective_signal_code == ControlSignalCode::Terminate ||
            ret_read_frame == ReadFrameResult::END_OF_VIDEO ||
            runtime_config->sync_after_each_frame;
        if (should_drain) {
            RDX_PERF_SCOPE("video_wait_for_all_requests");
            m_primary_output_port->wait_for_all_requests();
        }

        if (ret_read_frame == ReadFrameResult::END_OF_VIDEO) {
            // end of video, stop it
            RDX_INFO_DEV(this, __func__, PRINT_THREAD_ID_IN_LOG, "{}", "End of video, stopping");
            _async_stop();
        }
    }
}

} // namespace redoxi_works::video_readers
