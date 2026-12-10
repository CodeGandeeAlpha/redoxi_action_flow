#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>
#include <redoxi_video_viewer/IViewerSink.hpp>
#include <redoxi_video_viewer/visibility_control.h>

namespace redoxi_works::video_viewer
{

/**
 * @brief Video file recording sink backed by OpenCV cv::VideoWriter.
 *
 * Opens the video container lazily on the first presented frame using the configured
 * FourCC (defaulting to @c "MJPG" for @c .avi and @c "mp4v" for @c .mp4/.mov/.mkv) and
 * writes every presented frame in order. Finalizes and releases the writer deterministically
 * on @ref on_flush() and @ref close().
 */
class REDOXI_VIDEO_VIEWER_PUBLIC VideoFileSink : public IViewerSink
{
  public:
    VideoFileSink() = default;
    ~VideoFileSink() noexcept override;

    /**
     * @brief Resolve the 4-character FourCC code from an explicit override or file extension.
     * @param output_path Target output video file path.
     * @param configured_fourcc Explicit 4-character FourCC override (empty for auto-selection).
     * @return Four-character FourCC string ("MJPG" for .avi/default, "mp4v" for .mp4/.m4v/.mov/.mkv).
     */
    static std::string resolve_fourcc_string(const std::string &output_path,
                                             const std::string &configured_fourcc);

    std::string name() const override
    {
        return "video_file";
    }

    int open(const ViewerSinkConfig &config) override;
    void close() noexcept override;
    bool is_open() const noexcept override;
    bool needs_frame() const override;
    int present(const cv::Mat &bgr_frame, const ViewerFrameContext &context) override;
    void on_flush() noexcept override;

    /** @brief Return total frames successfully written to the video file. */
    uint64_t get_frames_written_count() const noexcept;

    /** @brief Return the configured output file path. */
    std::string get_output_path() const;

    /** @brief Return the pixel dimensions of the opened VideoWriter (0x0 before first frame). */
    cv::Size get_opened_frame_size() const;

  private:
    int _ensure_writer_open_locked(const cv::Size &frame_size);
    void _release_writer_locked() noexcept;

    mutable std::mutex m_mutex;
    ViewerSinkConfig m_config;
    cv::VideoWriter m_writer;
    cv::Size m_frame_size{};
    bool m_writer_opened{false};
    bool m_flushed{false};

    std::atomic<bool> m_open{false};
    std::atomic<uint64_t> m_frames_written{0};
};

} // namespace redoxi_works::video_viewer
