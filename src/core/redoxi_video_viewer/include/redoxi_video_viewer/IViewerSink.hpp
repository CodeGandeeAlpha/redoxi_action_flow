#pragma once

#include <string>

#include <opencv2/core.hpp>
#include <redoxi_video_viewer/ViewerTypes.hpp>
#include <redoxi_video_viewer/visibility_control.h>

namespace redoxi_works::video_viewer
{

/**
 * @brief Abstract output backend interface for release-compiled viewer nodes.
 */
class REDOXI_VIDEO_VIEWER_PUBLIC IViewerSink
{
  public:
    virtual ~IViewerSink() noexcept = default;

    /**
     * @brief Return a short identifier for this sink backend.
     * @return Sink backend name (e.g., "native_gui", "ros_topic", "mjpeg_http", "video_file").
     */
    virtual std::string name() const = 0;

    /**
     * @brief Open and initialize the sink backend with the supplied configuration.
     * @param config Viewer sink configuration.
     * @return 0 on success, non-zero on failure.
     */
    virtual int open(const ViewerSinkConfig &config) = 0;

    /**
     * @brief Close the sink backend and release resources idempotently.
     */
    virtual void close() noexcept = 0;

    /**
     * @brief Check whether this sink is currently open and active.
     * @return True if open and active, false otherwise.
     */
    virtual bool is_open() const noexcept = 0;

    /**
     * @brief Query whether this sink currently requires a rendered frame.
     * @details Used for demand-gated rendering and encoding (zero work when unattached or throttled).
     * @return True if the caller should prepare and present a frame to this sink.
     */
    virtual bool needs_frame() const = 0;

    /**
     * @brief Query whether this sink consumes a shared JPEG buffer when presenting a frame.
     * @return True if ViewerSinkManager should prepare ViewerFrameContext::shared_jpeg for this sink.
     */
    virtual bool needs_jpeg() const noexcept
    {
        return false;
    }

    /**
     * @brief Present one rendered BGR (or monochrome) frame to this sink.
     * @param bgr_frame Image matrix to display, publish, stream, or record.
     * @param context Frame metadata and optional shared JPEG bytes.
     * @return 0 on success, non-zero on error.
     */
    virtual int present(const cv::Mat &bgr_frame, const ViewerFrameContext &context) = 0;

    /**
     * @brief Flush and finalize buffered outputs upon Flush or Terminate control signals.
     */
    virtual void on_flush() noexcept
    {
    }
};

} // namespace redoxi_works::video_viewer
