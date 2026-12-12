#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <redoxi_video_viewer/IViewerSink.hpp>
#include <redoxi_video_viewer/visibility_control.h>

namespace redoxi_works::video_viewer
{

/**
 * @brief Zero-dependency POSIX TCP HTTP/1.1 MJPEG streaming and snapshot sink.
 *
 * Serves:
 * - @c GET / (minimal HTML viewer page embedding @c <img src="/stream">)
 * - @c GET /stream (@c multipart/x-mixed-replace; boundary=frame with latest-frame drop)
 * - @c GET /snapshot.jpg (@c image/jpeg, or @c 503 Service Unavailable if no frame exists yet)
 * - @c GET /health (JSON status containing @c frames_presented, @c jpeg_encoded_count,
 *   @c active_clients, @c fps, and connection-specific progress with @c ?client=token)
 *
 * Uses @c SO_REUSEADDR, @c MSG_NOSIGNAL, and @c SO_SNDTIMEO so abrupt client disconnects
 * never raise @c SIGPIPE or block other clients or the viewer node. Supports ephemeral port
 * binding (@c http_port == 0) queryable via @ref get_bound_port().
 */
class REDOXI_VIDEO_VIEWER_PUBLIC MjpegHttpSink : public IViewerSink
{
  public:
    MjpegHttpSink() = default;
    ~MjpegHttpSink() noexcept override;

    std::string name() const override
    {
        return "mjpeg_http";
    }

    int open(const ViewerSinkConfig &config) override;
    void close() noexcept override;
    bool is_open() const noexcept override;
    bool needs_frame() const override;
    bool needs_jpeg() const noexcept override;
    int present(const cv::Mat &bgr_frame, const ViewerFrameContext &context) override;

    /**
     * @brief Return the actual bound TCP port (resolves OS-assigned port when http_port == 0).
     * @return Bound TCP port in host byte order, or 0 if not open.
     */
    uint16_t get_bound_port() const noexcept;

    /**
     * @brief Return the number of currently connected /stream clients.
     */
    size_t get_active_client_count() const noexcept;

    /**
     * @brief Return total frames presented to this sink since open().
     */
    uint64_t get_frames_presented_count() const noexcept;

    /**
     * @brief Return total JPEG frames encoded/accepted by this sink while watched.
     */
    uint64_t get_jpeg_encoded_count() const noexcept;

  private:
    void _accept_loop();
    void _handle_client(int client_fd);
    void _serve_index(int client_fd) const;
    void _serve_health(int client_fd, const std::string &client_token) const;
    void _serve_snapshot(int client_fd);
    void _serve_stream(int client_fd, const std::string &client_token);
    void _serve_simple_response(int client_fd,
                                int status_code,
                                const char *status_text,
                                const char *content_type,
                                const std::string &body) const;
    void _register_client_fd(int client_fd);
    void _unregister_client_fd(int client_fd);
    void _notify_accept_wakeup() noexcept;

    ViewerSinkConfig m_config;
    std::string m_session_id;
    std::atomic<bool> m_open{false};
    std::atomic<bool> m_running{false};
    std::atomic<uint16_t> m_bound_port{0};

    int m_listen_fd = -1;
    int m_wakeup_pipe[2] = {-1, -1};
    std::thread m_accept_thread;

    mutable std::mutex m_clients_mutex;
    std::condition_variable m_workers_cv;
    std::set<int> m_client_fds;
    /** @brief Progress is retained only while its stream connection is owned. */
    struct StreamProgress {
        std::string token;
        uint64_t last_frame = 0;
    };
    std::map<int, StreamProgress> m_stream_progress;
    size_t m_active_worker_threads = 0;

    mutable std::mutex m_frame_mutex;
    std::condition_variable m_frame_cv;
    std::shared_ptr<const std::vector<uint8_t>> m_latest_jpeg;
    uint64_t m_jpeg_seq = 0;
    std::chrono::steady_clock::time_point m_last_encode_time{};
    bool m_has_encoded{false};
    double m_last_fps = 0.0;

    std::atomic<size_t> m_active_stream_clients{0};
    std::atomic<size_t> m_pending_snapshots{0};
    std::atomic<uint64_t> m_frames_presented{0};
    std::atomic<uint64_t> m_jpeg_encoded_count{0};
};

} // namespace redoxi_works::video_viewer
