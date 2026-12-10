#include <redoxi_video_viewer/FrameViewerNode.hpp>

#include <algorithm>
#include <cstdio>
#include <exception>
#include <string>
#include <thread>

#include <opencv2/imgproc.hpp>
#include <rclcpp/exceptions.hpp>
#include <redoxi_common_cpp/image_proc/FrameMediator.hpp>

namespace redoxi_works::video_viewer
{

namespace
{
constexpr const char *kLoggerName = "redoxi_video_viewer.frame_viewer_node";

cv::Mat ensure_bgr_for_display(const cv::Mat &src, const std::string &encoding, bool need_writable_copy)
{
    if (src.empty()) {
        return cv::Mat{};
    }

    cv::Mat out;
    if (encoding == "rgb8" && src.channels() == 3) {
        cv::cvtColor(src, out, cv::COLOR_RGB2BGR);
        return out;
    }
    if (encoding == "rgba8" && src.channels() == 4) {
        cv::cvtColor(src, out, cv::COLOR_RGBA2BGR);
        return out;
    }
    if (encoding == "bgra8" && src.channels() == 4) {
        cv::cvtColor(src, out, cv::COLOR_BGRA2BGR);
        return out;
    }
    if ((encoding == "mono8" || src.channels() == 1) && src.type() == CV_8UC1) {
        cv::cvtColor(src, out, cv::COLOR_GRAY2BGR);
        return out;
    }

    if (need_writable_copy) {
        // Clone so HUD overlays never mutate PROT_READ POSIX SHM or shared in-proc buffers.
        return src.clone();
    }
    return src;
}
} // namespace

FrameViewerInitConfig::FrameViewerInitConfig()
{
    input_port_config->set_action_name("in/action");
    input_port_config->set_buffer_capacity(2);
}

FrameViewerRuntimeConfig::FrameViewerRuntimeConfig()
{
    step_interval = TimeUnit_t{0};
}

FrameViewerNode::~FrameViewerNode() noexcept
{
    _unregister_pre_shutdown_callback();

    m_stop_requested.store(true, std::memory_order_release);
    m_sink_manager.cancel_gui_pause();
    if (m_input_port) {
        m_input_port->abort_pop();
    }

    try {
        m_async_task_group.wait();
    } catch (...) {
    }
    _stop_step_thread();
    try {
        m_async_task_group.wait();
    } catch (...) {
    }

    m_sink_manager.close();
}

void FrameViewerNode::_register_pre_shutdown_callback()
{
    if (m_pre_shutdown_handle.has_value()) {
        return;
    }

    auto base_iface = this->get_node_base_interface();
    if (!base_iface) {
        return;
    }
    auto context = base_iface->get_context();
    if (!context) {
        return;
    }

    auto state = std::make_shared<PreShutdownState>();
    state->node = this;
    m_pre_shutdown_state = state;
    m_pre_shutdown_invoked.store(false, std::memory_order_release);

    m_pre_shutdown_handle = context->add_pre_shutdown_callback([state]() {
        std::lock_guard<std::mutex> lock(state->mutex);
        if (state->destroyed || state->node == nullptr) {
            return;
        }
        state->node->_on_context_pre_shutdown();
    });
}

void FrameViewerNode::_unregister_pre_shutdown_callback() noexcept
{
    try {
        if (m_pre_shutdown_handle.has_value()) {
            auto base_iface = this->get_node_base_interface();
            if (base_iface) {
                auto context = base_iface->get_context();
                if (context) {
                    (void)context->remove_pre_shutdown_callback(*m_pre_shutdown_handle);
                }
            }
            m_pre_shutdown_handle.reset();
        }
    } catch (...) {
    }

    if (m_pre_shutdown_state) {
        std::lock_guard<std::mutex> lock(m_pre_shutdown_state->mutex);
        m_pre_shutdown_state->destroyed = true;
        m_pre_shutdown_state->node = nullptr;
    }
}

void FrameViewerNode::_on_context_pre_shutdown() noexcept
{
    if (m_pre_shutdown_invoked.exchange(true, std::memory_order_acq_rel)) {
        return;
    }

    m_stop_requested.store(true, std::memory_order_release);
    m_sink_manager.cancel_gui_pause();

    // Stop the input port first while rcl_context is still valid: immediately rejects new
    // incoming DDS goals, wakes blocked pop_source_data() calls, and drains all buffered
    // ServerGoalHandles so their destructors abort cleanly without RCLError.
    bool had_input_port = false;
    if (m_input_port) {
        had_input_port = true;
        try {
            (void)m_input_port->stop();
        } catch (...) {
        }
    }

    // Join the step thread while m_sink_manager and rcl_context are still valid so any
    // already-popped in-flight goal completes cleanly before action server publishers close.
    try {
        _stop_step_thread();
    } catch (...) {
    }

    m_sink_manager.on_flush();
    m_sink_manager.close();

    // Allow any concurrent executor _on_ros_goal_accepted callback to unwind and drop
    // its local ServerGoalHandle before rcl_context becomes invalid.
    if (had_input_port) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

int FrameViewerNode::_update_init_config(std::shared_ptr<BaseInitConfig_t> config)
{
    auto init_config = std::dynamic_pointer_cast<InitConfig_t>(config);
    if (!init_config) {
        RDX_RAISE_ERROR("[{}] Failed to cast init config to FrameViewerInitConfig", __func__);
    }

    m_viewer_init_config = init_config;

    m_input_port = std::make_shared<InputPort_t>(this);
    const int port_rc = m_input_port->init(init_config->input_port_config);
    if (port_rc != 0) {
        m_input_port.reset();
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "FrameViewerNode: failed to initialize AsyncImageInputPort (rc=%d)",
            port_rc);
        return port_rc;
    }

    _register_pre_shutdown_callback();
    return 0;
}

int FrameViewerNode::_update_runtime_config(std::shared_ptr<BaseRuntimeConfig_t> config)
{
    auto runtime_config = std::dynamic_pointer_cast<RuntimeConfig_t>(config);
    if (!runtime_config) {
        RDX_RAISE_ERROR("[{}] Failed to cast runtime config to FrameViewerRuntimeConfig", __func__);
    }
    return 0;
}

int FrameViewerNode::_start()
{
    m_stop_requested.store(false, std::memory_order_release);
    m_received_frame_count.store(0, std::memory_order_relaxed);
    m_rendered_frame_count.store(0, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(m_fps_mutex);
        m_fps_window_start = std::chrono::steady_clock::now();
        m_fps_window_frames = 0;
        m_measured_fps = 0.0;
    }

    auto init_config = m_viewer_init_config
                           ? m_viewer_init_config
                           : std::dynamic_pointer_cast<InitConfig_t>(get_init_config());
    if (!init_config) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "FrameViewerNode: missing FrameViewerInitConfig during _start()");
        return -1;
    }

    m_sink_manager.set_quit_callback([this]() {
        if (!m_stop_requested.exchange(true, std::memory_order_acq_rel)) {
            (void)_async_stop();
        }
    });

    const int sink_rc = m_sink_manager.open(
        init_config->viewer_sinks,
        static_cast<rclcpp_lifecycle::LifecycleNode *>(this));
    if (sink_rc != 0) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "FrameViewerNode: failed to open ViewerSinkManager (rc=%d)",
            sink_rc);
        return sink_rc;
    }

    if (m_input_port) {
        const int port_rc = m_input_port->start();
        if (port_rc != 0) {
            m_sink_manager.close();
            RCLCPP_ERROR(
                rclcpp::get_logger(kLoggerName),
                "FrameViewerNode: failed to start AsyncImageInputPort (rc=%d)",
                port_rc);
            return port_rc;
        }
    }

    return 0;
}

int FrameViewerNode::_stop()
{
    m_stop_requested.store(true, std::memory_order_release);
    m_sink_manager.cancel_gui_pause();

    if (m_input_port) {
        m_input_port->stop();
    }

    m_sink_manager.on_flush();
    m_sink_manager.close();
    return 0;
}

void FrameViewerNode::_on_before_stop_step_thread()
{
    m_sink_manager.cancel_gui_pause();
    if (m_input_port) {
        m_input_port->abort_pop();
    }
}

double FrameViewerNode::_update_and_get_fps()
{
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(m_fps_mutex);
    if (m_fps_window_frames == 0 && m_measured_fps == 0.0) {
        m_fps_window_start = now;
    }
    ++m_fps_window_frames;
    const double elapsed =
        std::chrono::duration<double>(now - m_fps_window_start).count();
    if (elapsed >= 0.5) {
        m_measured_fps = static_cast<double>(m_fps_window_frames) / elapsed;
        m_fps_window_start = now;
        m_fps_window_frames = 0;
    } else if (m_measured_fps == 0.0 && elapsed > 0.001 && m_fps_window_frames >= 2) {
        m_measured_fps = static_cast<double>(m_fps_window_frames) / elapsed;
    }
    return m_measured_fps;
}

void FrameViewerNode::_draw_hud_overlay(cv::Mat &image,
                                        int64_t frame_num,
                                        double fps,
                                        const std::string &mode_label) const
{
    if (image.empty() || image.cols < 64 || image.rows < 32) {
        return;
    }

    char hud_buf[160];
    if (!mode_label.empty()) {
        std::snprintf(
            hud_buf,
            sizeof(hud_buf),
            "[%s] Frame: %lld | FPS: %.1f",
            mode_label.c_str(),
            static_cast<long long>(frame_num),
            fps);
    } else {
        std::snprintf(
            hud_buf,
            sizeof(hud_buf),
            "Frame: %lld | FPS: %.1f",
            static_cast<long long>(frame_num),
            fps);
    }

    int baseline = 0;
    const double font_scale = 0.6;
    const int thickness = 1;
    const cv::Size text_size =
        cv::getTextSize(hud_buf, cv::FONT_HERSHEY_SIMPLEX, font_scale, thickness, &baseline);

    const int pad_x = 10;
    const int pad_y = 6;
    const int box_w = std::min(image.cols - 8, text_size.width + 2 * pad_x);
    const int box_h = std::min(image.rows - 8, text_size.height + baseline + 2 * pad_y);
    if (box_w > 0 && box_h > 0) {
        const cv::Rect bg_rect(4, 4, box_w, box_h);
        cv::Mat roi = image(bg_rect);
        cv::Mat overlay(roi.size(), roi.type(), cv::Scalar(16, 16, 20));
        cv::addWeighted(overlay, 0.65, roi, 0.35, 0.0, roi);
        cv::putText(
            image,
            hud_buf,
            cv::Point(4 + pad_x, 4 + pad_y + text_size.height),
            cv::FONT_HERSHEY_SIMPLEX,
            font_scale,
            cv::Scalar(240, 240, 240),
            thickness,
            cv::LINE_AA);
    }
}

void FrameViewerNode::_step()
{
    auto runtime_config = std::dynamic_pointer_cast<RuntimeConfig_t>(get_runtime_config());
    auto init_config = m_viewer_init_config
                           ? m_viewer_init_config
                           : std::dynamic_pointer_cast<InitConfig_t>(get_init_config());
    if (!runtime_config || !init_config || !m_input_port) {
        return;
    }

    std::shared_ptr<SourceData_t> frame_data;
    if (runtime_config->enable_blocking_mode) {
        frame_data = m_input_port->pop_source_data();
    } else {
        frame_data = m_input_port->try_pop_source_data();
    }

    if (!frame_data) {
        if (!m_step_running.load() || !rclcpp::ok() ||
            m_stop_requested.load(std::memory_order_acquire)) {
            m_sink_manager.close_gui_on_current_thread();
        }
        return;
    }

    auto goal_handle = frame_data->get_goal_handle();
    if (!goal_handle) {
        return;
    }

    if (m_stop_requested.load(std::memory_order_acquire)) {
        if (rclcpp::ok()) {
            auto result_msg = std::make_shared<InputPort_t::ActionResult_t>();
            try {
                goal_handle->abort(result_msg);
            } catch (const rclcpp::exceptions::RCLError &e) {
                RCLCPP_WARN(
                    rclcpp::get_logger(kLoggerName),
                    "FrameViewerNode: RCL error aborting goal during stop: %s",
                    e.what());
            } catch (const std::exception &e) {
                RCLCPP_WARN(
                    rclcpp::get_logger(kLoggerName),
                    "FrameViewerNode: failed to abort goal during stop: %s",
                    e.what());
            } catch (...) {
            }
        }
        goal_handle.reset();
        frame_data.reset();
        m_sink_manager.close_gui_on_current_thread();
        return;
    }

    const auto &goal = *goal_handle->get_goal();
    const auto control_signal_code = ActionDataTrait_t::get_control_signal_code(goal);
    const bool is_terminal_signal =
        control_signal_code == ControlSignalCode::Flush ||
        control_signal_code == ControlSignalCode::Terminate;

    const auto &primary_frame = goal.frame_bundle.primary_frame;
    const auto &metadata = primary_frame.metadata;
    image_utils::FrameMediator fm(&primary_frame);

    const bool is_empty_control_frame =
        is_terminal_signal && !fm.has_image_data() && metadata.frame_num < 0;

    if (!is_empty_control_frame) {
        m_received_frame_count.fetch_add(1, std::memory_order_relaxed);
        const double fps = _update_and_get_fps();

        if (m_sink_manager.any_sink_needs_frame()) {
            cv::Mat render_frame;
            if (fm.has_image_data()) {
                cv::Mat shared_view;
                if (fm.to_cv_image_shared(shared_view) == 0 && !shared_view.empty()) {
                    render_frame = ensure_bgr_for_display(
                        shared_view,
                        metadata.encoding,
                        init_config->draw_hud);
                }
            }

            if (render_frame.empty()) {
                const int canvas_w = metadata.width > 0
                                         ? static_cast<int>(metadata.width)
                                         : init_config->detached_canvas_width;
                const int canvas_h = metadata.height > 0
                                         ? static_cast<int>(metadata.height)
                                         : init_config->detached_canvas_height;
                render_frame = ViewerSinkManager::make_detached_canvas(canvas_w, canvas_h);
            }

            if (init_config->draw_hud) {
                _draw_hud_overlay(render_frame, metadata.frame_num, fps, init_config->mode_label);
            }

            ViewerFrameContext ctx;
            ctx.frame_num = metadata.frame_num;
            ctx.stamp = metadata.source_timestamp;
            ctx.frame_id = metadata.header.frame_id.empty() ? "camera" : metadata.header.frame_id;
            ctx.encoding = "bgr8";
            ctx.measured_fps = fps;
            ctx.mode_label = init_config->mode_label;

            (void)m_sink_manager.present(render_frame, ctx);
            m_rendered_frame_count.fetch_add(1, std::memory_order_relaxed);
        }
    }

    if (is_terminal_signal) {
        m_sink_manager.on_flush();
    }

    if (rclcpp::ok()) {
        auto result_msg = std::make_shared<InputPort_t::ActionResult_t>();
        try {
            goal_handle->succeed(result_msg);
        } catch (const rclcpp::exceptions::RCLError &e) {
            RCLCPP_WARN(
                rclcpp::get_logger(kLoggerName),
                "FrameViewerNode: RCL error succeeding goal: %s",
                e.what());
        } catch (const std::exception &e) {
            RCLCPP_WARN(
                rclcpp::get_logger(kLoggerName),
                "FrameViewerNode: failed to succeed goal: %s",
                e.what());
        } catch (...) {
        }
    }

    goal_handle.reset();
    frame_data.reset();

    if (!m_step_running.load() || !rclcpp::ok() ||
        m_stop_requested.load(std::memory_order_acquire)) {
        m_sink_manager.close_gui_on_current_thread();
    }
}

uint64_t FrameViewerNode::get_received_frame_count() const noexcept
{
    return m_received_frame_count.load(std::memory_order_relaxed);
}

uint64_t FrameViewerNode::get_rendered_frame_count() const noexcept
{
    return m_rendered_frame_count.load(std::memory_order_relaxed);
}

uint64_t FrameViewerNode::get_jpeg_encoded_count() const noexcept
{
    return m_sink_manager.get_jpeg_encoded_count();
}

uint64_t FrameViewerNode::get_video_frames_written_count() const noexcept
{
    return m_sink_manager.get_video_frames_written_count();
}

uint16_t FrameViewerNode::get_http_bound_port() const noexcept
{
    return m_sink_manager.get_http_bound_port();
}

bool FrameViewerNode::is_gui_active() const noexcept
{
    return m_sink_manager.is_gui_active();
}

const ViewerSinkManager &FrameViewerNode::get_sink_manager() const noexcept
{
    return m_sink_manager;
}

ViewerSinkManager &FrameViewerNode::get_sink_manager() noexcept
{
    return m_sink_manager;
}

} // namespace redoxi_works::video_viewer
