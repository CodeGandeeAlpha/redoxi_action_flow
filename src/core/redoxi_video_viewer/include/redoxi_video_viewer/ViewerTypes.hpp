#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <json_struct/json_struct.h>
#include <redoxi_video_viewer/visibility_control.h>

namespace redoxi_works::video_viewer
{

/**
 * @brief Shared configuration for all release-compiled Layer 1 viewer sinks.
 *
 * All sink toggles default to @c false so callers and tests opt in explicitly
 * to the exact output backends they need (native GUI window, ROS 2 image topics,
 * built-in POSIX HTTP/WebSocket server, and/or OpenCV video file writer).
 */
struct REDOXI_VIDEO_VIEWER_PUBLIC ViewerSinkConfig {
    //! Target display/export width in pixels; <= 0 keeps original width (or preserves aspect ratio if height > 0).
    int display_width = 960;

    //! Target display/export height in pixels; <= 0 keeps original height (or preserves aspect ratio if width > 0).
    int display_height = 540;

    //! Shared JPEG compression quality in [1, 100] for RosTopicSink and MjpegHttpSink.
    int jpeg_quality = 80;

    //! Maximum presentation FPS for throttled sinks (RosTopicSink, MjpegHttpSink); <= 0.0 disables throttling.
    double max_fps = 15.0;

    //! Enable NativeGuiSink (OpenCV cv::imshow window).
    bool enable_gui = false;

    //! OpenCV HighGUI window title used by NativeGuiSink.
    std::string window_name = "Redoxi Viewer";

    //! cv::waitKey delay in milliseconds (clamped to >= 1 when active).
    int wait_key_ms = 1;

    //! When true, NativeGuiSink::open() fails with an error if DISPLAY and WAYLAND_DISPLAY are both unset.
    bool fail_if_headless = false;

    //! When true (typically in Active mode), Space toggles pause and 'n' single-steps one frame.
    bool pause_on_space = false;

    //! Enable RosTopicSink (sensor_msgs/CompressedImage and optional sensor_msgs/Image).
    bool enable_ros_topic = false;

    //! Topic prefix used when compressed_topic or raw_topic is empty.
    std::string topic_prefix = "viewer";

    //! Explicit ROS 2 CompressedImage topic override; empty defaults to "<topic_prefix>/image_raw/compressed".
    std::string compressed_topic = "";

    //! Explicit ROS 2 raw Image topic override; empty defaults to "<topic_prefix>/image_raw".
    std::string raw_topic = "";

    //! Publish sensor_msgs/msg/CompressedImage (JPEG) when enable_ros_topic is true.
    bool publish_compressed = true;

    //! Publish raw sensor_msgs/msg/Image when enable_ros_topic is true.
    bool publish_raw = false;

    //! Use Reliable QoS (depth 10) instead of SensorData Best-Effort QoS (depth 1) on RosTopicSink.
    bool reliable_qos = false;

    //! Enable MjpegHttpSink (zero-dependency POSIX TCP HTTP/1.1 and RFC 6455 WebSocket server).
    bool enable_mjpeg_http = false;

    //! IPv4 bind address for MjpegHttpSink (e.g., "0.0.0.0" or "127.0.0.1").
    std::string http_bind_address = "0.0.0.0";

    //! TCP listen port for MjpegHttpSink; 0 selects an OS-assigned ephemeral port.
    int http_port = 8080;

    //! Maximum concurrent /ws WebSocket clients permitted by MjpegHttpSink.
    int http_max_clients = 8;

    //! Bounded send cache capacity and per-client in-flight credit window in frames (must be >= 1).
    int http_send_queue_size = 1;

    //! Per-frame total send deadline and liveness timeout base in milliseconds for WebSocket/HTTP clients.
    int http_send_timeout_ms = 1000;

    //! Maximum milliseconds GET /snapshot.jpg waits for a fresh frame when no cached JPEG exists.
    int http_snapshot_wait_ms = 500;

    //! Positive browser WebSocket reconnect interval in milliseconds.
    int http_reconnect_interval_ms = 1000;

    //! When true, MjpegHttpSink keeps the latest JPEG warm even when zero clients are connected.
    bool http_keep_latest_snapshot = false;

    //! Enable VideoFileSink (lazy cv::VideoWriter recording).
    bool enable_video_file = false;

    //! Output video file path for VideoFileSink.
    std::string video_output_path = "";

    //! Optional 4-character FourCC codec override; empty selects "MJPG" for .avi and "mp4v" for .mp4/.mov/.mkv.
    std::string video_fourcc = "";

    //! Target output framerate for VideoFileSink (values <= 0.0 fall back to 25.0).
    double video_fps = 25.0;

    /**
     * @brief Resolve the effective CompressedImage topic name.
     * @return Explicit compressed_topic if non-empty, otherwise "<topic_prefix>/image_raw/compressed".
     */
    std::string resolve_compressed_topic() const
    {
        if (!compressed_topic.empty()) {
            return compressed_topic;
        }
        std::string prefix = topic_prefix;
        while (!prefix.empty() && prefix.back() == '/') {
            prefix.pop_back();
        }
        if (prefix.empty()) {
            return "image_raw/compressed";
        }
        return prefix + "/image_raw/compressed";
    }

    /**
     * @brief Resolve the effective raw Image topic name.
     * @return Explicit raw_topic if non-empty, otherwise "<topic_prefix>/image_raw".
     */
    std::string resolve_raw_topic() const
    {
        if (!raw_topic.empty()) {
            return raw_topic;
        }
        std::string prefix = topic_prefix;
        while (!prefix.empty() && prefix.back() == '/') {
            prefix.pop_back();
        }
        if (prefix.empty()) {
            return "image_raw";
        }
        return prefix + "/image_raw";
    }

    JS_OBJECT(
        JS_MEMBER(display_width),
        JS_MEMBER(display_height),
        JS_MEMBER(jpeg_quality),
        JS_MEMBER(max_fps),
        JS_MEMBER(enable_gui),
        JS_MEMBER(window_name),
        JS_MEMBER(wait_key_ms),
        JS_MEMBER(fail_if_headless),
        JS_MEMBER(pause_on_space),
        JS_MEMBER(enable_ros_topic),
        JS_MEMBER(topic_prefix),
        JS_MEMBER(compressed_topic),
        JS_MEMBER(raw_topic),
        JS_MEMBER(publish_compressed),
        JS_MEMBER(publish_raw),
        JS_MEMBER(reliable_qos),
        JS_MEMBER(enable_mjpeg_http),
        JS_MEMBER(http_bind_address),
        JS_MEMBER(http_port),
        JS_MEMBER(http_max_clients),
        JS_MEMBER(http_send_queue_size),
        JS_MEMBER(http_send_timeout_ms),
        JS_MEMBER(http_snapshot_wait_ms),
        JS_MEMBER(http_reconnect_interval_ms),
        JS_MEMBER(http_keep_latest_snapshot),
        JS_MEMBER(enable_video_file),
        JS_MEMBER(video_output_path),
        JS_MEMBER(video_fourcc),
        JS_MEMBER(video_fps));
};

/**
 * @brief Per-frame metadata and optional shared encoded payload passed to viewer sinks.
 */
struct REDOXI_VIDEO_VIEWER_PUBLIC ViewerFrameContext {
    //! Logical frame sequence number (-1 when unknown or synthetic).
    int64_t frame_num = -1;

    //! ROS timestamp associated with the frame (zero if unset).
    builtin_interfaces::msg::Time stamp{};

    //! ROS frame_id populated on outgoing sensor_msgs headers.
    std::string frame_id = "camera";

    //! OpenCV/ROS pixel encoding of the presented cv::Mat (typically "bgr8").
    std::string encoding = "bgr8";

    //! Measured viewer ingest framerate (frames per second) for diagnostics and /health JSON.
    double measured_fps = 0.0;

    //! Optional viewer mode badge (e.g., "passive", "active").
    std::string mode_label;

    //! Shared JPEG payload encoded once by ViewerSinkManager when one or more JPEG sinks are active.
    std::shared_ptr<const std::vector<uint8_t>> shared_jpeg;

    //! True when the cv::Mat passed to IViewerSink::present() is already resized to display dimensions.
    bool is_resized = false;
};

} // namespace redoxi_works::video_viewer
