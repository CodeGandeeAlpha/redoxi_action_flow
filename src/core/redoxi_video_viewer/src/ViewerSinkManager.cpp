#include <redoxi_video_viewer/ViewerSinkManager.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/logging.hpp>

namespace redoxi_works::video_viewer
{

namespace
{
constexpr const char *kLoggerName = "redoxi_video_viewer.sink_manager";
} // namespace

ViewerSinkManager::~ViewerSinkManager() noexcept
{
    close();
}

cv::Size ViewerSinkManager::compute_display_size(const cv::Size &source_size,
                                                 int display_width,
                                                 int display_height) noexcept
{
    if (source_size.width <= 0 || source_size.height <= 0) {
        return cv::Size{0, 0};
    }
    if (display_width <= 0 && display_height <= 0) {
        return source_size;
    }
    if (display_width > 0 && display_height > 0) {
        return cv::Size{display_width, display_height};
    }
    if (display_width > 0) {
        const double scaled_h =
            static_cast<double>(source_size.height) * static_cast<double>(display_width) /
            static_cast<double>(source_size.width);
        return cv::Size{display_width, std::max(1, static_cast<int>(std::lround(scaled_h)))};
    }
    const double scaled_w =
        static_cast<double>(source_size.width) * static_cast<double>(display_height) /
        static_cast<double>(source_size.height);
    return cv::Size{std::max(1, static_cast<int>(std::lround(scaled_w))), display_height};
}

cv::Mat ViewerSinkManager::make_detached_canvas(int width,
                                                int height,
                                                const std::string &banner)
{
    const int w = std::max(64, width);
    const int h = std::max(64, height);
    cv::Mat canvas(h, w, CV_8UC3, cv::Scalar(24, 24, 28));
    cv::rectangle(
        canvas,
        cv::Point(2, 2),
        cv::Point(w - 3, h - 3),
        cv::Scalar(70, 70, 82),
        2);
    if (!banner.empty()) {
        cv::putText(
            canvas,
            banner,
            cv::Point(16, std::min(h - 12, 42)),
            cv::FONT_HERSHEY_SIMPLEX,
            0.75,
            cv::Scalar(0, 210, 255),
            2,
            cv::LINE_AA);
    }
    return canvas;
}

int ViewerSinkManager::open(const ViewerSinkConfig &config, rclcpp::Node *ros_node)
{
    return _open_impl(config, ros_node, nullptr);
}

int ViewerSinkManager::open(const ViewerSinkConfig &config,
                            rclcpp_lifecycle::LifecycleNode *lifecycle_node)
{
    return _open_impl(config, nullptr, lifecycle_node);
}

int ViewerSinkManager::open(const ViewerSinkConfig &config)
{
    return _open_impl(config, nullptr, nullptr);
}

int ViewerSinkManager::_open_impl(const ViewerSinkConfig &config,
                                  rclcpp::Node *ros_node,
                                  rclcpp_lifecycle::LifecycleNode *lifecycle_node)
{
    close();

    NativeGuiSink::QuitCallback quit_cb;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_config = config;
        quit_cb = m_quit_callback;
    }

    m_frames_presented.store(0, std::memory_order_relaxed);
    m_jpeg_encoded_count.store(0, std::memory_order_relaxed);

    std::shared_ptr<NativeGuiSink> gui_sink;
    std::shared_ptr<RosTopicSink> ros_sink;
    std::shared_ptr<MjpegHttpSink> http_sink;
    std::shared_ptr<VideoFileSink> video_sink;
    std::vector<std::shared_ptr<IViewerSink>> active_sinks;

    auto rollback = [&]() {
        for (auto &sink : active_sinks) {
            if (sink) {
                sink->close();
            }
        }
        active_sinks.clear();
    };

    if (config.enable_gui) {
        auto candidate = std::make_shared<NativeGuiSink>();
        if (quit_cb) {
            candidate->set_quit_callback(quit_cb);
        }
        const int rc = candidate->open(config);
        if (rc != 0) {
            rollback();
            return rc;
        }
        if (candidate->is_open()) {
            gui_sink = candidate;
            active_sinks.push_back(candidate);
        }
    }

    if (config.enable_ros_topic) {
        if (lifecycle_node != nullptr) {
            ros_sink = std::make_shared<RosTopicSink>(lifecycle_node);
        } else if (ros_node != nullptr) {
            ros_sink = std::make_shared<RosTopicSink>(ros_node);
        } else {
            RCLCPP_ERROR(
                rclcpp::get_logger(kLoggerName),
                "ViewerSinkManager: enable_ros_topic=true requires a non-null ROS node pointer");
            rollback();
            return -1;
        }
        const int rc = ros_sink->open(config);
        if (rc != 0) {
            rollback();
            return rc;
        }
        active_sinks.push_back(ros_sink);
    }

    if (config.enable_mjpeg_http) {
        http_sink = std::make_shared<MjpegHttpSink>();
        const int rc = http_sink->open(config);
        if (rc != 0) {
            rollback();
            return rc;
        }
        active_sinks.push_back(http_sink);
    }

    if (config.enable_video_file) {
        video_sink = std::make_shared<VideoFileSink>();
        const int rc = video_sink->open(config);
        if (rc != 0) {
            rollback();
            return rc;
        }
        active_sinks.push_back(video_sink);
    }

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_gui_sink = std::move(gui_sink);
        m_ros_topic_sink = std::move(ros_sink);
        m_mjpeg_http_sink = std::move(http_sink);
        m_video_file_sink = std::move(video_sink);
        m_sinks = std::move(active_sinks);
    }

    m_open.store(true, std::memory_order_release);
    return 0;
}

void ViewerSinkManager::close() noexcept
{
    m_open.store(false, std::memory_order_release);

    std::vector<std::shared_ptr<IViewerSink>> sinks_to_close;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        sinks_to_close = std::move(m_sinks);
        m_sinks.clear();
        m_gui_sink.reset();
        m_ros_topic_sink.reset();
        m_mjpeg_http_sink.reset();
        m_video_file_sink.reset();
    }

    for (auto &sink : sinks_to_close) {
        if (sink) {
            sink->close();
        }
    }
}

bool ViewerSinkManager::is_open() const noexcept
{
    return m_open.load(std::memory_order_acquire);
}

bool ViewerSinkManager::any_sink_needs_frame() const
{
    if (!m_open.load(std::memory_order_acquire)) {
        return false;
    }

    std::vector<std::shared_ptr<IViewerSink>> sinks;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        sinks = m_sinks;
    }

    for (const auto &sink : sinks) {
        if (sink && sink->is_open() && sink->needs_frame()) {
            return true;
        }
    }
    return false;
}

int ViewerSinkManager::present(const cv::Mat &bgr_frame, const ViewerFrameContext &context)
{
    if (!m_open.load(std::memory_order_acquire) || bgr_frame.empty()) {
        return 0;
    }

    std::vector<std::shared_ptr<IViewerSink>> sinks;
    ViewerSinkConfig cfg;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        sinks = m_sinks;
        cfg = m_config;
    }

    std::vector<std::shared_ptr<IViewerSink>> ready_sinks;
    ready_sinks.reserve(sinks.size());
    bool any_needs_jpeg = false;
    for (const auto &sink : sinks) {
        if (sink && sink->is_open() && sink->needs_frame()) {
            if (sink->needs_jpeg()) {
                any_needs_jpeg = true;
            }
            ready_sinks.push_back(sink);
        }
    }

    if (ready_sinks.empty()) {
        return 0;
    }

    cv::Mat normalized = bgr_frame;
    if (bgr_frame.channels() == 1) {
        cv::cvtColor(bgr_frame, normalized, cv::COLOR_GRAY2BGR);
    } else if (bgr_frame.channels() == 4) {
        cv::cvtColor(bgr_frame, normalized, cv::COLOR_BGRA2BGR);
    }

    cv::Mat display_frame = normalized;
    if (!context.is_resized) {
        const cv::Size target = compute_display_size(
            normalized.size(), cfg.display_width, cfg.display_height);
        if (target.width > 0 && target.height > 0 && target != normalized.size()) {
            cv::resize(normalized, display_frame, target, 0.0, 0.0, cv::INTER_AREA);
        }
    }

    ViewerFrameContext shared_ctx = context;
    shared_ctx.is_resized = true;
    shared_ctx.encoding = "bgr8";

    if (any_needs_jpeg && (!shared_ctx.shared_jpeg || shared_ctx.shared_jpeg->empty())) {
        auto encoded = std::make_shared<std::vector<uint8_t>>();
        const int quality = std::clamp(cfg.jpeg_quality, 1, 100);
        const std::vector<int> encode_params = {cv::IMWRITE_JPEG_QUALITY, quality};
        if (cv::imencode(".jpg", display_frame, *encoded, encode_params) && !encoded->empty()) {
            shared_ctx.shared_jpeg = std::move(encoded);
            m_jpeg_encoded_count.fetch_add(1, std::memory_order_relaxed);
        } else {
            RCLCPP_WARN(
                rclcpp::get_logger(kLoggerName),
                "ViewerSinkManager: shared cv::imencode(\".jpg\") failed");
        }
    }

    int first_error = 0;
    for (const auto &sink : ready_sinks) {
        const int rc = sink->present(display_frame, shared_ctx);
        if (rc != 0 && first_error == 0) {
            first_error = rc;
        }
    }

    m_frames_presented.fetch_add(1, std::memory_order_relaxed);
    return first_error;
}

void ViewerSinkManager::on_flush() noexcept
{
    std::vector<std::shared_ptr<IViewerSink>> sinks;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        sinks = m_sinks;
    }

    for (const auto &sink : sinks) {
        if (sink) {
            sink->on_flush();
        }
    }
}

void ViewerSinkManager::cancel_gui_pause() noexcept
{
    std::shared_ptr<NativeGuiSink> gui;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        gui = m_gui_sink;
    }
    if (gui) {
        gui->cancel_pause();
    }
}

void ViewerSinkManager::close_gui_on_current_thread() noexcept
{
    std::shared_ptr<NativeGuiSink> gui;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        gui = m_gui_sink;
    }
    if (gui) {
        gui->close_window_on_current_thread();
    }
}

void ViewerSinkManager::set_quit_callback(NativeGuiSink::QuitCallback callback)
{
    std::shared_ptr<NativeGuiSink> gui;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_quit_callback = callback;
        gui = m_gui_sink;
    }
    if (gui) {
        gui->set_quit_callback(std::move(callback));
    }
}

bool ViewerSinkManager::is_quit_requested() const noexcept
{
    std::shared_ptr<NativeGuiSink> gui;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        gui = m_gui_sink;
    }
    return gui ? gui->is_quit_requested() : false;
}

bool ViewerSinkManager::is_gui_active() const noexcept
{
    std::shared_ptr<NativeGuiSink> gui;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        gui = m_gui_sink;
    }
    return gui ? gui->is_open() : false;
}

uint16_t ViewerSinkManager::get_http_bound_port() const noexcept
{
    std::shared_ptr<MjpegHttpSink> http;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        http = m_mjpeg_http_sink;
    }
    return http ? http->get_bound_port() : 0;
}

uint64_t ViewerSinkManager::get_frames_presented_count() const noexcept
{
    return m_frames_presented.load(std::memory_order_relaxed);
}

uint64_t ViewerSinkManager::get_jpeg_encoded_count() const noexcept
{
    return m_jpeg_encoded_count.load(std::memory_order_relaxed);
}

uint64_t ViewerSinkManager::get_video_frames_written_count() const noexcept
{
    std::shared_ptr<VideoFileSink> video;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        video = m_video_file_sink;
    }
    return video ? video->get_frames_written_count() : 0;
}

std::shared_ptr<NativeGuiSink> ViewerSinkManager::get_gui_sink() const noexcept
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_gui_sink;
}

std::shared_ptr<RosTopicSink> ViewerSinkManager::get_ros_topic_sink() const noexcept
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_ros_topic_sink;
}

std::shared_ptr<MjpegHttpSink> ViewerSinkManager::get_mjpeg_http_sink() const noexcept
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_mjpeg_http_sink;
}

std::shared_ptr<VideoFileSink> ViewerSinkManager::get_video_file_sink() const noexcept
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_video_file_sink;
}

const ViewerSinkConfig &ViewerSinkManager::get_config() const noexcept
{
    return m_config;
}

} // namespace redoxi_works::video_viewer
