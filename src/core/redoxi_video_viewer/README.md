# redoxi_video_viewer

Release-compiled Layer 1 viewer sink library and composable `FrameViewerNode` for `redoxi_action_flow`. All viewer backends compile unconditionally even when `-DRDX_DISABLE_DEBUG` is enabled in production builds.

## Viewer Sinks

- `NativeGuiSink`: OpenCV HighGUI (`cv::imshow`) display sink with automatic `DISPLAY` / `WAYLAND_DISPLAY` detection, headless graceful skip (or explicit error when `fail_if_headless = true`), `q` / `ESC` / window-close quit handling, and Active-mode `Space` pause + `n` single-step controls.
- `RosTopicSink`: Publishes `sensor_msgs/msg/CompressedImage` (JPEG, enabled by default on `<topic_prefix>/image_raw/compressed`) and optional raw `sensor_msgs/msg/Image` (`publish_raw = true` on `<topic_prefix>/image_raw`), strictly gated by `get_subscription_count() > 0` and `max_fps` throttling.
- `MjpegHttpSink`: Zero-dependency POSIX TCP HTTP/1.1 server exposing `GET /` (viewer HTML), `GET /stream` (`multipart/x-mixed-replace; boundary=frame` with latest-frame drop), `GET /snapshot.jpg` (`image/jpeg` or `503`), and `GET /health` (JSON metrics). Uses `MSG_NOSIGNAL` and `SO_SNDTIMEO` for `SIGPIPE`-free disconnect handling, encodes JPEG only while clients or snapshot requests are active, and supports ephemeral port binding (`http_port = 0`).
- `VideoFileSink`: Lazy `cv::VideoWriter` recorder selecting `"MJPG"` for `.avi` and `"mp4v"` for `.mp4`/`.mov`/`.mkv` by default, writing every presented frame and finalizing cleanly on `Flush`/`Terminate` or node stop.
- `ViewerSinkManager`: Coordinates enabled sinks with `any_sink_needs_frame()` zero-cost bypass, single shared resize, and single shared `cv::imencode(".jpg", ...)` reused by both `RosTopicSink` and `MjpegHttpSink`.

## Composable Node

- Package: `redoxi_video_viewer`
- Composable plugin: `redoxi_works::node_pack::video_viewer::FrameViewerNode`
- Standalone executable: `node_pack_video_viewer_FrameViewerNode`
- Input action port: `ProcessFrame` (`in/action` by default)
