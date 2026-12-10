#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <redoxi_video_viewer/IViewerSink.hpp>
#include <redoxi_video_viewer/MjpegHttpSink.hpp>
#include <redoxi_video_viewer/NativeGuiSink.hpp>
#include <redoxi_video_viewer/RosTopicSink.hpp>
#include <redoxi_video_viewer/VideoFileSink.hpp>
#include <redoxi_video_viewer/ViewerTypes.hpp>
#include <redoxi_video_viewer/visibility_control.h>

namespace redoxi_works::video_viewer
{

/**
 * @brief Coordinates all enabled Layer 1 viewer sinks with shared resize and single shared JPEG encode.
 *
 * Shared by Layer 1 @ref FrameViewerNode and Layer 2 @c PsgDocumentViewerNode.
 * Callers check @ref any_sink_needs_frame() before resolving pixels or running overlays so
 * zero rendering, resizing, or JPEG encoding happens when no sink/client needs a frame.
 * When multiple JPEG-consuming sinks (e.g., @ref RosTopicSink and @ref MjpegHttpSink) both
 * require the current frame, @ref present() resizes and runs @c cv::imencode(".jpg", ...)
 * at most once and shares the encoded buffer across them.
 */
class REDOXI_VIDEO_VIEWER_PUBLIC ViewerSinkManager
{
  public:
    ViewerSinkManager() = default;
    ~ViewerSinkManager() noexcept;

    /**
     * @brief Compute target display dimensions honoring optional width/height overrides.
     * @param source_size Input image dimensions.
     * @param display_width Configured width (<= 0 preserves original or aspect ratio).
     * @param display_height Configured height (<= 0 preserves original or aspect ratio).
     * @return Target cv::Size (always >= 1x1 when source_size is non-empty).
     */
    static cv::Size compute_display_size(const cv::Size &source_size,
                                         int display_width,
                                         int display_height) noexcept;

    /**
     * @brief Create a clean dark BGR canvas for metadata-only (Detached) frames.
     * @param width Canvas width in pixels (clamped to >= 64).
     * @param height Canvas height in pixels (clamped to >= 64).
     * @param banner Text banner stamped near the top of the canvas.
     * @return Newly allocated CV_8UC3 BGR canvas image.
     */
    static cv::Mat make_detached_canvas(int width,
                                        int height,
                                        const std::string &banner = "METADATA ONLY (DETACHED)");

    /**
     * @brief Open all enabled sinks using a standard rclcpp::Node for RosTopicSink.
     * @param config Viewer sink configuration.
     * @param ros_node Non-owning ROS node pointer (required only if config.enable_ros_topic is true).
     * @return 0 on success, non-zero on error (with clean rollback of any opened sinks).
     */
    int open(const ViewerSinkConfig &config, rclcpp::Node *ros_node);

    /**
     * @brief Open all enabled sinks using an rclcpp_lifecycle::LifecycleNode for RosTopicSink.
     * @param config Viewer sink configuration.
     * @param lifecycle_node Non-owning lifecycle node pointer (required only if config.enable_ros_topic is true).
     * @return 0 on success, non-zero on error (with clean rollback of any opened sinks).
     */
    int open(const ViewerSinkConfig &config, rclcpp_lifecycle::LifecycleNode *lifecycle_node);

    /**
     * @brief Open all enabled non-ROS sinks without a ROS node handle.
     * @param config Viewer sink configuration (fails if config.enable_ros_topic is true).
     * @return 0 on success, non-zero on error.
     */
    int open(const ViewerSinkConfig &config);

    /**
     * @brief Close all managed sinks idempotently.
     */
    void close() noexcept;

    /**
     * @brief Return true if open() has succeeded and close() has not been called.
     */
    bool is_open() const noexcept;

    /**
     * @brief Return true if at least one managed sink currently needs a frame.
     */
    bool any_sink_needs_frame() const;

    /**
     * @brief Present one BGR frame to all managed sinks that currently need a frame.
     * @param bgr_frame Input image (converted to BGR8 if single-channel, resized once if configured).
     * @param context Frame metadata; shared_jpeg is populated automatically when needed.
     * @return 0 if all active sinks succeeded, or the first non-zero sink error code.
     */
    int present(const cv::Mat &bgr_frame, const ViewerFrameContext &context);

    /**
     * @brief Propagate Flush/Terminate finalization to all managed sinks.
     */
    void on_flush() noexcept;

    /**
     * @brief Interrupt any active NativeGuiSink Space-pause loop before joining the step thread.
     */
    void cancel_gui_pause() noexcept;

    /**
     * @brief Close the NativeGuiSink OpenCV window on the calling thread if created there.
     */
    void close_gui_on_current_thread() noexcept;

    /**
     * @brief Register a quit callback forwarded to NativeGuiSink when GUI is active.
     * @param callback Callback invoked when the user presses q/ESC or closes the window.
     */
    void set_quit_callback(NativeGuiSink::QuitCallback callback);

    /** @brief Return true if NativeGuiSink recorded a user quit request. */
    bool is_quit_requested() const noexcept;

    /** @brief Return true if NativeGuiSink is currently open and active (non-headless). */
    bool is_gui_active() const noexcept;

    /** @brief Return the bound TCP port of MjpegHttpSink, or 0 if HTTP sink is disabled/closed. */
    uint16_t get_http_bound_port() const noexcept;

    /** @brief Return total frames presented to at least one active sink since open(). */
    uint64_t get_frames_presented_count() const noexcept;

    /** @brief Return total shared JPEG encodes executed by this manager since open(). */
    uint64_t get_jpeg_encoded_count() const noexcept;

    /** @brief Return total frames written by VideoFileSink (0 if disabled). */
    uint64_t get_video_frames_written_count() const noexcept;

    /** @brief Return the active NativeGuiSink instance, or nullptr if disabled/headless. */
    std::shared_ptr<NativeGuiSink> get_gui_sink() const noexcept;

    /** @brief Return the active RosTopicSink instance, or nullptr if disabled. */
    std::shared_ptr<RosTopicSink> get_ros_topic_sink() const noexcept;

    /** @brief Return the active MjpegHttpSink instance, or nullptr if disabled. */
    std::shared_ptr<MjpegHttpSink> get_mjpeg_http_sink() const noexcept;

    /** @brief Return the active VideoFileSink instance, or nullptr if disabled. */
    std::shared_ptr<VideoFileSink> get_video_file_sink() const noexcept;

    /** @brief Return the active ViewerSinkConfig snapshot. */
    const ViewerSinkConfig &get_config() const noexcept;

  private:
    int _open_impl(const ViewerSinkConfig &config,
                   rclcpp::Node *ros_node,
                   rclcpp_lifecycle::LifecycleNode *lifecycle_node);

    mutable std::mutex m_mutex;
    ViewerSinkConfig m_config;
    std::shared_ptr<NativeGuiSink> m_gui_sink;
    std::shared_ptr<RosTopicSink> m_ros_topic_sink;
    std::shared_ptr<MjpegHttpSink> m_mjpeg_http_sink;
    std::shared_ptr<VideoFileSink> m_video_file_sink;
    std::vector<std::shared_ptr<IViewerSink>> m_sinks;
    NativeGuiSink::QuitCallback m_quit_callback;

    std::atomic<bool> m_open{false};
    std::atomic<uint64_t> m_frames_presented{0};
    std::atomic<uint64_t> m_jpeg_encoded_count{0};
};

} // namespace redoxi_works::video_viewer
