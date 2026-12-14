#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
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
 * @brief Zero-dependency POSIX TCP HTTP/1.1 and RFC 6455 WebSocket viewer sink.
 *
 * Serves:
 * - @c GET / (HTML viewer page consuming @c /ws with explicit credit ACKs and single-timer reconnect)
 * - @c GET /ws (RFC 6455 credit-paced binary WebSocket stream delivering @c [be64 seq | JPEG] frames
 *   and accepting @c {"ack": seq} text acknowledgments)
 * - @c GET /snapshot.jpg (@c image/jpeg, or @c 503 Service Unavailable if no frame exists yet)
 * - @c GET /health (JSON status containing @c frames_presented, @c jpeg_encoded_count,
 *   @c active_clients, @c send_queue_size, @c frames_dropped, @c session_id, and @c fps)
 *
 * Returns HTTP @c 404 for the removed legacy @c /stream endpoint. Maintains a bounded fire-and-forget
 * @c http_send_queue_size ring cache with drop-oldest eviction, enforces a per-client @c [0, N]
 * in-flight credit window, drives client sockets via non-blocking @c poll() with @c POLLRDHUP,
 * capped @c SO_SNDBUF, @c TCP_USER_TIMEOUT, total per-frame send deadlines, and Ping/Pong liveness
 * reaping so closed or stalled browsers halt traffic immediately without raising @c SIGPIPE.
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
     * @brief Return the number of currently connected /ws WebSocket clients.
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

    /**
     * @brief Return total undelivered cached frames evicted by bounded ring-cache overflow since open().
     */
    uint64_t get_frames_dropped_count() const noexcept;

  private:
    struct CachedFrame {
        uint64_t seq = 0;
        std::shared_ptr<const std::vector<uint8_t>> jpeg;
        bool delivered = false;
    };

    void _accept_loop();
    void _handle_client(int client_fd);
    void _serve_index(int client_fd, bool head_only) const;
    void _serve_health(int client_fd, bool head_only) const;
    void _serve_snapshot(int client_fd, bool head_only);
    void _serve_ws(int client_fd,
                   const std::map<std::string, std::string> &headers,
                   const std::string &http_version,
                   const std::vector<uint8_t> &extra_bytes);
    void _serve_simple_response(int client_fd,
                                int status_code,
                                const char *status_text,
                                const char *content_type,
                                const std::string &body,
                                bool head_only = false,
                                const std::string &extra_headers = "") const;
    void _register_client_fd(int client_fd);
    void _unregister_client_fd(int client_fd);
    void _register_ws_wakeup_fd(int wakeup_write_fd);
    void _unregister_ws_wakeup_fd(int wakeup_write_fd);
    void _notify_accept_wakeup() noexcept;
    void _notify_ws_clients() noexcept;
    bool _try_acquire_ws_slot() noexcept;
    void _release_ws_slot() noexcept;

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
    std::set<int> m_ws_wakeup_fds;
    size_t m_active_worker_threads = 0;

    mutable std::mutex m_frame_mutex;
    std::condition_variable m_frame_cv;
    std::deque<CachedFrame> m_frame_cache;
    uint64_t m_jpeg_seq = 0;
    std::chrono::steady_clock::time_point m_last_encode_time{};
    bool m_has_encoded{false};
    double m_last_fps = 0.0;

    std::atomic<size_t> m_active_ws_clients{0};
    std::atomic<size_t> m_pending_snapshots{0};
    std::atomic<uint64_t> m_frames_presented{0};
    std::atomic<uint64_t> m_jpeg_encoded_count{0};
    std::atomic<uint64_t> m_frames_dropped{0};
};

} // namespace redoxi_works::video_viewer
