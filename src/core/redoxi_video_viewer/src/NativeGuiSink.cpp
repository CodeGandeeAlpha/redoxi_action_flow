#include <redoxi_video_viewer/NativeGuiSink.hpp>
#include <redoxi_video_viewer/ViewerSinkManager.hpp>

#include <algorithm>
#include <cstdlib>
#include <exception>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/logging.hpp>

namespace redoxi_works::video_viewer
{

namespace
{
constexpr const char *kLoggerName = "redoxi_video_viewer.native_gui";
} // namespace

NativeGuiSink::~NativeGuiSink() noexcept
{
    close();
}

bool NativeGuiSink::has_display_environment() noexcept
{
    const char *display = std::getenv("DISPLAY");
    if (display != nullptr && display[0] != '\0') {
        return true;
    }
    const char *wayland = std::getenv("WAYLAND_DISPLAY");
    return wayland != nullptr && wayland[0] != '\0';
}

int NativeGuiSink::open(const ViewerSinkConfig &config)
{
    close();

    m_quit_requested.store(false, std::memory_order_release);
    m_paused.store(false, std::memory_order_release);
    m_abort_wait.store(false, std::memory_order_release);
    m_frames_displayed.store(0, std::memory_order_relaxed);

    if (!has_display_environment()) {
        if (config.fail_if_headless) {
            RCLCPP_ERROR(
                rclcpp::get_logger(kLoggerName),
                "NativeGuiSink: DISPLAY and WAYLAND_DISPLAY are unset and fail_if_headless=true");
            return -1;
        }
        RCLCPP_WARN(
            rclcpp::get_logger(kLoggerName),
            "NativeGuiSink: DISPLAY and WAYLAND_DISPLAY are unset; disabling native GUI cleanly");
        return 0;
    }

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_config = config;
        if (m_config.window_name.empty()) {
            m_config.window_name = "Redoxi Viewer";
        }
        m_config.wait_key_ms = std::max(1, m_config.wait_key_ms);
        m_window_created.store(false, std::memory_order_release);
    }

    m_open.store(true, std::memory_order_release);
    return 0;
}

void NativeGuiSink::close() noexcept
{
    m_abort_wait.store(true, std::memory_order_release);
    m_open.store(false, std::memory_order_release);
    m_paused.store(false, std::memory_order_release);

    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_window_created.load(std::memory_order_acquire)) {
        _destroy_window_unlocked();
    }
}

bool NativeGuiSink::is_open() const noexcept
{
    return m_open.load(std::memory_order_acquire) && !m_quit_requested.load(std::memory_order_acquire);
}

bool NativeGuiSink::needs_frame() const
{
    return is_open();
}

void NativeGuiSink::set_quit_callback(QuitCallback callback)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_quit_callback = std::move(callback);
}

bool NativeGuiSink::is_quit_requested() const noexcept
{
    return m_quit_requested.load(std::memory_order_acquire);
}

bool NativeGuiSink::is_paused() const noexcept
{
    return m_paused.load(std::memory_order_acquire);
}

void NativeGuiSink::cancel_pause() noexcept
{
    m_abort_wait.store(true, std::memory_order_release);
}

void NativeGuiSink::close_window_on_current_thread() noexcept
{
    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_window_created.load(std::memory_order_acquire) &&
        m_gui_thread_id == std::this_thread::get_id()) {
        _destroy_window_unlocked();
    }
}

uint64_t NativeGuiSink::get_frames_displayed_count() const noexcept
{
    return m_frames_displayed.load(std::memory_order_relaxed);
}

void NativeGuiSink::_destroy_window_unlocked() noexcept
{
    if (!m_window_created.load(std::memory_order_acquire)) {
        return;
    }
    try {
        cv::destroyWindow(m_config.window_name);
        (void)cv::waitKey(1);
    } catch (...) {
    }
    m_window_created.store(false, std::memory_order_release);
}

int NativeGuiSink::present(const cv::Mat &bgr_frame, const ViewerFrameContext &context)
{
    if (!is_open() || bgr_frame.empty()) {
        return 0;
    }

    ViewerSinkConfig cfg;
    QuitCallback quit_cb;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        cfg = m_config;
        quit_cb = m_quit_callback;
    }

    cv::Mat display_img = bgr_frame;
    if (!context.is_resized) {
        const cv::Size target = ViewerSinkManager::compute_display_size(
            bgr_frame.size(), cfg.display_width, cfg.display_height);
        if (target.width > 0 && target.height > 0 && target != bgr_frame.size()) {
            cv::resize(bgr_frame, display_img, target, 0.0, 0.0, cv::INTER_AREA);
        }
    }

    const auto check_window_closed = [&](const std::string &win_name) -> bool {
        try {
            const double visible = cv::getWindowProperty(win_name, cv::WND_PROP_VISIBLE);
            return visible >= 0.0 && visible < 1.0;
        } catch (...) {
            return false;
        }
    };

    const auto trigger_quit = [&]() {
        m_quit_requested.store(true, std::memory_order_release);
        m_paused.store(false, std::memory_order_release);
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            _destroy_window_unlocked();
        }
        if (quit_cb) {
            try {
                quit_cb();
            } catch (...) {
            }
        }
    };

    try {
        if (!m_window_created.load(std::memory_order_acquire)) {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!m_window_created.load(std::memory_order_acquire)) {
                cv::namedWindow(cfg.window_name, cv::WINDOW_NORMAL);
                cv::resizeWindow(cfg.window_name, display_img.cols, display_img.rows);
                m_gui_thread_id = std::this_thread::get_id();
                m_window_created.store(true, std::memory_order_release);
            }
        }

        cv::imshow(cfg.window_name, display_img);
        m_frames_displayed.fetch_add(1, std::memory_order_relaxed);

        const int raw_key = cv::waitKey(cfg.wait_key_ms);
        const int key = (raw_key >= 0) ? (raw_key & 0xFF) : -1;

        if (key == 'q' || key == 'Q' || key == 27 || check_window_closed(cfg.window_name)) {
            trigger_quit();
            return 0;
        }

        if (cfg.pause_on_space) {
            if (key == ' ') {
                m_paused.store(!m_paused.load(std::memory_order_acquire), std::memory_order_release);
            }

            while (m_paused.load(std::memory_order_acquire) &&
                   !m_quit_requested.load(std::memory_order_acquire) &&
                   !m_abort_wait.load(std::memory_order_acquire) &&
                   m_open.load(std::memory_order_acquire)) {
                const int pause_raw = cv::waitKey(30);
                const int pause_key = (pause_raw >= 0) ? (pause_raw & 0xFF) : -1;

                if (pause_key == 'q' || pause_key == 'Q' || pause_key == 27 ||
                    check_window_closed(cfg.window_name)) {
                    trigger_quit();
                    break;
                }
                if (pause_key == ' ') {
                    m_paused.store(false, std::memory_order_release);
                    break;
                }
                if (pause_key == 'n' || pause_key == 'N') {
                    // Single-step one frame while remaining paused for the subsequent frame.
                    break;
                }
            }
        }
    } catch (const std::exception &e) {
        RCLCPP_WARN(
            rclcpp::get_logger(kLoggerName),
            "NativeGuiSink: OpenCV HighGUI error (%s); disabling GUI cleanly",
            e.what());
        m_open.store(false, std::memory_order_release);
        m_window_created.store(false, std::memory_order_release);
        return -1;
    }

    return 0;
}

} // namespace redoxi_works::video_viewer
