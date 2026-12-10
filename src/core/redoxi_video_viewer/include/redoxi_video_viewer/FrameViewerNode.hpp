#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

#include <rclcpp/context.hpp>
#include <redoxi_common_nodes/base_nodes/StartStopNode.hpp>
#include <redoxi_common_nodes/image_ports/AsyncImageInputPort.hpp>
#include <redoxi_video_viewer/ViewerSinkManager.hpp>
#include <redoxi_video_viewer/ViewerTypes.hpp>
#include <redoxi_video_viewer/visibility_control.h>

namespace redoxi_works::video_viewer
{

/**
 * @brief Initialization configuration for Layer 1 FrameViewerNode.
 */
struct REDOXI_VIDEO_VIEWER_PUBLIC FrameViewerInitConfig
    : public common_nodes::StartStopNode::InitConfig_t {
    using InputPort_t = image_ports::AsyncImageInputPort;

    FrameViewerInitConfig();
    ~FrameViewerInitConfig() override = default;

    //! Async ProcessFrame action input port configuration.
    std::shared_ptr<InputPort_t::InitConfig_t> input_port_config =
        std::make_shared<InputPort_t::InitConfig_t>();

    //! Output display/export sink configuration shared across NativeGui/RosTopic/MjpegHttp/VideoFile.
    ViewerSinkConfig viewer_sinks;

    //! Optional HUD mode badge (e.g., "PASSIVE" or "ACTIVE"); empty hides the badge.
    std::string mode_label = "";

    //! Overlay top-left frame number, measured FPS, and mode badge HUD onto rendered frames.
    bool draw_hud = true;

    //! Fallback canvas width when incoming frames carry metadata only (Detached) without dimensions.
    int detached_canvas_width = 1280;

    //! Fallback canvas height when incoming frames carry metadata only (Detached) without dimensions.
    int detached_canvas_height = 720;

    JS_OBJECT_WITH_SUPER(
        JS_SUPER(common_nodes::StartStopNode::InitConfig_t),
        JS_MEMBER(input_port_config),
        JS_MEMBER(viewer_sinks),
        JS_MEMBER(mode_label),
        JS_MEMBER(draw_hud),
        JS_MEMBER(detached_canvas_width),
        JS_MEMBER(detached_canvas_height));
};

/**
 * @brief Runtime configuration for Layer 1 FrameViewerNode.
 */
struct REDOXI_VIDEO_VIEWER_PUBLIC FrameViewerRuntimeConfig
    : public common_nodes::StartStopNode::RuntimeConfig_t {
    FrameViewerRuntimeConfig();
    ~FrameViewerRuntimeConfig() override = default;

    //! Block on input port pop_source_data() instead of polling with try_pop_source_data().
    bool enable_blocking_mode = true;

    JS_OBJECT_WITH_SUPER(
        JS_SUPER(common_nodes::StartStopNode::RuntimeConfig_t),
        JS_MEMBER(enable_blocking_mode));
};

/**
 * @brief Release-compiled Layer 1 composable node for viewing/exporting ProcessFrame streams.
 *
 * Accepts @c redoxi_public_msgs::action::ProcessFrame goals via @c AsyncImageInputPort,
 * resolves zero-copy @c "inproc" or @c "posix_shm" images via @c FrameMediator::to_cv_image_shared()
 * only when @ref ViewerSinkManager::any_sink_needs_frame() is true, optionally stamps a
 * lightweight HUD (frame_num, measured FPS, mode label), presents the frame to configured
 * sinks, and completes the action goal with @c succeed() after presentation so Active
 * upstreams backpressure naturally while Passive upstreams remain non-blocking.
 */
class REDOXI_VIDEO_VIEWER_PUBLIC FrameViewerNode : public common_nodes::StartStopNode
{
  public:
    using BaseNode_t = common_nodes::StartStopNode;
    using BaseInitConfig_t = BaseNode_t::InitConfig_t;
    using BaseRuntimeConfig_t = BaseNode_t::RuntimeConfig_t;

    using InputPort_t = image_ports::AsyncImageInputPort;
    using SourceData_t = InputPort_t::SourceData_t;
    using ActionDataTrait_t = InputPort_t::ActionDataTrait_t;

    using InitConfig_t = FrameViewerInitConfig;
    using RuntimeConfig_t = FrameViewerRuntimeConfig;

    using BaseNode_t::BaseNode_t;
    ~FrameViewerNode() noexcept override;

    /** @brief Return total non-sentinel frames received from the input port. */
    uint64_t get_received_frame_count() const noexcept;

    /** @brief Return total frames rendered and presented to active sinks. */
    uint64_t get_rendered_frame_count() const noexcept;

    /** @brief Return total shared JPEG encodes performed by the sink manager. */
    uint64_t get_jpeg_encoded_count() const noexcept;

    /** @brief Return total frames written by VideoFileSink (0 if disabled). */
    uint64_t get_video_frames_written_count() const noexcept;

    /** @brief Return the actual bound TCP port of MjpegHttpSink, or 0 if disabled/closed. */
    uint16_t get_http_bound_port() const noexcept;

    /** @brief Return true if NativeGuiSink is currently open and active. */
    bool is_gui_active() const noexcept;

    /** @brief Access the underlying ViewerSinkManager (const). */
    const ViewerSinkManager &get_sink_manager() const noexcept;

    /** @brief Access the underlying ViewerSinkManager. */
    ViewerSinkManager &get_sink_manager() noexcept;

  protected:
    int _start() override;
    int _stop() override;
    void _step() override;
    void _on_before_stop_step_thread() override;
    int _update_init_config(std::shared_ptr<BaseInitConfig_t> init_config) override;
    int _update_runtime_config(std::shared_ptr<BaseRuntimeConfig_t> runtime_config) override;

    DEFAULT_CONFIG_LOADER_IMPL(InitConfig_t, RuntimeConfig_t);

  private:
    struct PreShutdownState {
        std::mutex mutex;
        bool destroyed{false};
        FrameViewerNode *node{nullptr};
    };

    using PreShutdownCallbackHandle_t = decltype(
        std::declval<rclcpp::Context &>().add_pre_shutdown_callback(
            std::declval<std::function<void()>>()));

    void _register_pre_shutdown_callback();
    void _unregister_pre_shutdown_callback() noexcept;
    void _on_context_pre_shutdown() noexcept;
    double _update_and_get_fps();
    void _draw_hud_overlay(cv::Mat &image,
                           int64_t frame_num,
                           double fps,
                           const std::string &mode_label) const;

    std::shared_ptr<InputPort_t> m_input_port;
    std::shared_ptr<InitConfig_t> m_viewer_init_config;
    ViewerSinkManager m_sink_manager;

    std::shared_ptr<PreShutdownState> m_pre_shutdown_state;
    std::optional<PreShutdownCallbackHandle_t> m_pre_shutdown_handle;
    std::atomic<bool> m_pre_shutdown_invoked{false};

    mutable std::mutex m_fps_mutex;
    std::chrono::steady_clock::time_point m_fps_window_start{};
    uint64_t m_fps_window_frames = 0;
    double m_measured_fps = 0.0;

    std::atomic<uint64_t> m_received_frame_count{0};
    std::atomic<uint64_t> m_rendered_frame_count{0};
    std::atomic<bool> m_stop_requested{false};
};

} // namespace redoxi_works::video_viewer
