#include <redoxi_video_viewer/VideoFileSink.hpp>
#include <redoxi_video_viewer/ViewerSinkManager.hpp>

#include <algorithm>
#include <cctype>
#include <exception>
#include <filesystem>

#include <opencv2/imgproc.hpp>
#include <rclcpp/logging.hpp>

namespace redoxi_works::video_viewer
{

namespace
{
constexpr const char *kLoggerName = "redoxi_video_viewer.video_file";
} // namespace

VideoFileSink::~VideoFileSink() noexcept
{
    close();
}

std::string VideoFileSink::resolve_fourcc_string(const std::string &output_path,
                                                 const std::string &configured_fourcc)
{
    if (configured_fourcc.size() == 4) {
        return configured_fourcc;
    }

    std::string ext = std::filesystem::path(output_path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });

    if (ext == ".mp4" || ext == ".m4v" || ext == ".mov" || ext == ".mkv") {
        return "mp4v";
    }
    return "MJPG";
}

int VideoFileSink::open(const ViewerSinkConfig &config)
{
    close();

    if (config.video_output_path.empty()) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "VideoFileSink: video_output_path must be non-empty when enable_video_file=true");
        return -1;
    }

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_config = config;
        if (m_config.video_fps <= 0.0) {
            m_config.video_fps = 25.0;
        }
        m_frame_size = cv::Size{};
        m_writer_opened = false;
        m_flushed = false;
    }

    m_frames_written.store(0, std::memory_order_relaxed);
    m_open.store(true, std::memory_order_release);
    return 0;
}

void VideoFileSink::close() noexcept
{
    m_open.store(false, std::memory_order_release);
    std::lock_guard<std::mutex> lock(m_mutex);
    _release_writer_locked();
    m_flushed = false;
}

bool VideoFileSink::is_open() const noexcept
{
    return m_open.load(std::memory_order_acquire);
}

bool VideoFileSink::needs_frame() const
{
    if (!m_open.load(std::memory_order_acquire)) {
        return false;
    }
    std::lock_guard<std::mutex> lock(m_mutex);
    return !m_flushed;
}

int VideoFileSink::_ensure_writer_open_locked(const cv::Size &frame_size)
{
    if (m_writer_opened) {
        return 0;
    }
    if (frame_size.width <= 0 || frame_size.height <= 0) {
        return -1;
    }

    try {
        const std::filesystem::path out_path(m_config.video_output_path);
        if (out_path.has_parent_path()) {
            std::filesystem::create_directories(out_path.parent_path());
        }
    } catch (const std::exception &e) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "VideoFileSink: failed to create parent directories for '%s': %s",
            m_config.video_output_path.c_str(),
            e.what());
        return -1;
    }

    const std::string fc = resolve_fourcc_string(m_config.video_output_path, m_config.video_fourcc);
    const int fourcc = cv::VideoWriter::fourcc(fc[0], fc[1], fc[2], fc[3]);
    const double fps = (m_config.video_fps > 0.0) ? m_config.video_fps : 25.0;

    if (!m_writer.open(m_config.video_output_path, fourcc, fps, frame_size, true) ||
        !m_writer.isOpened()) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "VideoFileSink: failed to open VideoWriter('%s', fourcc='%s', fps=%.2f, size=%dx%d)",
            m_config.video_output_path.c_str(),
            fc.c_str(),
            fps,
            frame_size.width,
            frame_size.height);
        return -1;
    }

    m_frame_size = frame_size;
    m_writer_opened = true;
    RCLCPP_INFO(
        rclcpp::get_logger(kLoggerName),
        "VideoFileSink: recording to '%s' (fourcc='%s', fps=%.2f, size=%dx%d)",
        m_config.video_output_path.c_str(),
        fc.c_str(),
        fps,
        frame_size.width,
        frame_size.height);
    return 0;
}

void VideoFileSink::_release_writer_locked() noexcept
{
    if (m_writer_opened) {
        try {
            m_writer.release();
        } catch (...) {
        }
        m_writer_opened = false;
    }
}

int VideoFileSink::present(const cv::Mat &bgr_frame, const ViewerFrameContext &context)
{
    if (!m_open.load(std::memory_order_acquire) || bgr_frame.empty()) {
        return 0;
    }

    cv::Mat bgr3;
    if (bgr_frame.channels() == 1) {
        cv::cvtColor(bgr_frame, bgr3, cv::COLOR_GRAY2BGR);
    } else if (bgr_frame.channels() == 4) {
        cv::cvtColor(bgr_frame, bgr3, cv::COLOR_BGRA2BGR);
    } else {
        bgr3 = bgr_frame;
    }

    std::lock_guard<std::mutex> lock(m_mutex);
    if (!m_open.load(std::memory_order_acquire) || m_flushed) {
        return 0;
    }

    cv::Mat write_img = bgr3;
    if (!context.is_resized) {
        const cv::Size target = ViewerSinkManager::compute_display_size(
            bgr3.size(), m_config.display_width, m_config.display_height);
        if (target.width > 0 && target.height > 0 && target != bgr3.size()) {
            cv::resize(bgr3, write_img, target, 0.0, 0.0, cv::INTER_AREA);
        }
    }

    if (!m_writer_opened) {
        const int rc = _ensure_writer_open_locked(write_img.size());
        if (rc != 0) {
            return rc;
        }
    }

    if (write_img.size() != m_frame_size) {
        cv::Mat matched;
        cv::resize(write_img, matched, m_frame_size, 0.0, 0.0, cv::INTER_AREA);
        write_img = std::move(matched);
    }

    m_writer.write(write_img);
    m_frames_written.fetch_add(1, std::memory_order_relaxed);
    return 0;
}

void VideoFileSink::on_flush() noexcept
{
    std::lock_guard<std::mutex> lock(m_mutex);
    _release_writer_locked();
    m_flushed = true;
}

uint64_t VideoFileSink::get_frames_written_count() const noexcept
{
    return m_frames_written.load(std::memory_order_relaxed);
}

std::string VideoFileSink::get_output_path() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_config.video_output_path;
}

cv::Size VideoFileSink::get_opened_frame_size() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_frame_size;
}

} // namespace redoxi_works::video_viewer
