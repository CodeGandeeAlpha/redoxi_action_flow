#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

#include <redoxi_video_viewer/IViewerSink.hpp>
#include <redoxi_video_viewer/visibility_control.h>

namespace redoxi_works::video_viewer
{

/**
 * @brief Native OpenCV HighGUI (Qt5/X11/Wayland) display sink.
 *
 * Automatically checks @c DISPLAY and @c WAYLAND_DISPLAY at @ref open(). When running
 * headless with @c fail_if_headless == false, logs a warning and disables itself cleanly
 * without failing node startup; when @c fail_if_headless == true, @ref open() returns an error.
 * All OpenCV window creation, rendering, key polling, and destruction are guarded by
 * exception handlers and kept affine to the presenting thread.
 */
class REDOXI_VIDEO_VIEWER_PUBLIC NativeGuiSink : public IViewerSink
{
  public:
    /** @brief Callback invoked when the user presses q/ESC or closes the window. */
    using QuitCallback = std::function<void()>;

    NativeGuiSink() = default;
    ~NativeGuiSink() noexcept override;

    /**
     * @brief Check whether DISPLAY or WAYLAND_DISPLAY is set and non-empty in the environment.
     * @return True if a GUI display server environment variable is present.
     */
    static bool has_display_environment() noexcept;

    std::string name() const override
    {
        return "native_gui";
    }

    int open(const ViewerSinkConfig &config) override;
    void close() noexcept override;
    bool is_open() const noexcept override;
    bool needs_frame() const override;
    int present(const cv::Mat &bgr_frame, const ViewerFrameContext &context) override;

    /**
     * @brief Register an optional callback invoked when the user requests quit (q/ESC/window close).
     * @param callback Callback function; may be empty to clear.
     */
    void set_quit_callback(QuitCallback callback);

    /**
     * @brief Return true if the user requested quit via q, ESC, or closing the window.
     */
    bool is_quit_requested() const noexcept;

    /**
     * @brief Return true if currently paused via Space (Active pause_on_space mode).
     */
    bool is_paused() const noexcept;

    /**
     * @brief Interrupt any active Space-pause wait loop so the presenting thread can exit promptly.
     */
    void cancel_pause() noexcept;

    /**
     * @brief Destroy the OpenCV window on the calling thread if it was created on this thread.
     * @details Intended to be called from the viewer step thread right before thread exit so
     *          Qt5/X11 window teardown stays strictly single-threaded.
     */
    void close_window_on_current_thread() noexcept;

    /**
     * @brief Return the total number of frames successfully displayed via cv::imshow.
     */
    uint64_t get_frames_displayed_count() const noexcept;

  private:
    void _destroy_window_unlocked() noexcept;

    mutable std::mutex m_mutex;
    ViewerSinkConfig m_config;
    std::atomic<bool> m_open{false};
    std::atomic<bool> m_window_created{false};
    std::atomic<bool> m_quit_requested{false};
    std::atomic<bool> m_paused{false};
    std::atomic<bool> m_abort_wait{false};
    std::atomic<uint64_t> m_frames_displayed{0};
    std::thread::id m_gui_thread_id{};
    QuitCallback m_quit_callback;
};

} // namespace redoxi_works::video_viewer
