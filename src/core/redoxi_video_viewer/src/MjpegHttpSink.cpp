#include <redoxi_video_viewer/MjpegHttpSink.hpp>
#include <redoxi_video_viewer/ViewerSinkManager.hpp>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/logging.hpp>

namespace redoxi_works::video_viewer
{

namespace
{
constexpr const char *kLoggerName = "redoxi_video_viewer.mjpeg_http";
constexpr size_t kMaxHttpRequestBytes = 8192;

bool send_all_nosignal(int fd, const void *data, size_t size) noexcept
{
    const auto *ptr = static_cast<const uint8_t *>(data);
    size_t sent = 0;
    while (sent < size) {
        const ssize_t n = ::send(fd, ptr + sent, size - sent, MSG_NOSIGNAL);
        if (n > 0) {
            sent += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        return false;
    }
    return true;
}

bool read_http_request(int fd, std::string &method, std::string &path, std::string &client_token)
{
    std::string raw;
    raw.reserve(512);
    char buf[512];
    while (raw.size() < kMaxHttpRequestBytes) {
        const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
        if (n > 0) {
            raw.append(buf, static_cast<size_t>(n));
            if (raw.find("\r\n\r\n") != std::string::npos ||
                raw.find("\n\n") != std::string::npos) {
                break;
            }
            continue;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        return false;
    }

    const size_t line_end = raw.find('\n');
    const std::string request_line =
        (line_end == std::string::npos) ? raw : raw.substr(0, line_end);
    std::istringstream iss(request_line);
    std::string target;
    if (!(iss >> method >> target)) {
        return false;
    }
    const size_t qpos = target.find('?');
    path = (qpos == std::string::npos) ? target : target.substr(0, qpos);
    if (qpos != std::string::npos) {
        std::istringstream query(target.substr(qpos + 1));
        std::string item;
        while (std::getline(query, item, '&')) {
            if (item.rfind("client=", 0) != 0) {
                continue;
            }
            const auto token = item.substr(7);
            if (!token.empty() && token.size() <= 128 &&
                std::all_of(token.begin(), token.end(), [](unsigned char c) {
                    return std::isalnum(c) || c == '-' || c == '_';
                })) {
                client_token = token;
            }
        }
    }
    return !path.empty();
}

void configure_client_socket(int client_fd, int send_timeout_ms) noexcept
{
    const int one = 1;
    (void)::setsockopt(client_fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

    const int clamped_ms = std::max(50, send_timeout_ms);
    timeval tv{};
    tv.tv_sec = clamped_ms / 1000;
    tv.tv_usec = (clamped_ms % 1000) * 1000;
    (void)::setsockopt(client_fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    timeval rtv{};
    rtv.tv_sec = 2;
    rtv.tv_usec = 0;
    (void)::setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, &rtv, sizeof(rtv));
}

struct AtomicCounterScope {
    std::atomic<size_t> &counter;
    explicit AtomicCounterScope(std::atomic<size_t> &c) noexcept
        : counter(c)
    {
        counter.fetch_add(1, std::memory_order_acq_rel);
    }
    ~AtomicCounterScope() noexcept
    {
        counter.fetch_sub(1, std::memory_order_acq_rel);
    }
    AtomicCounterScope(const AtomicCounterScope &) = delete;
    AtomicCounterScope &operator=(const AtomicCounterScope &) = delete;
};

} // namespace

MjpegHttpSink::~MjpegHttpSink() noexcept
{
    close();
}

int MjpegHttpSink::open(const ViewerSinkConfig &config)
{
    close();

    if (config.http_port < 0 || config.http_port > 65535) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "MjpegHttpSink: invalid http_port %d",
            config.http_port);
        return -1;
    }

    if (config.http_reconnect_interval_ms <= 0) {
        RCLCPP_ERROR(rclcpp::get_logger(kLoggerName),
                     "MjpegHttpSink: http_reconnect_interval_ms must be positive");
        return -1;
    }
    m_session_id = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    m_config = config;
    m_config.http_max_clients = std::max(1, m_config.http_max_clients);
    m_config.http_send_timeout_ms = std::max(50, m_config.http_send_timeout_ms);
    m_config.http_snapshot_wait_ms = std::max(0, m_config.http_snapshot_wait_ms);

    if (::pipe2(m_wakeup_pipe, O_NONBLOCK | O_CLOEXEC) != 0) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "MjpegHttpSink: pipe2 failed: %s",
            std::strerror(errno));
        return -1;
    }

    m_listen_fd = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (m_listen_fd < 0) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "MjpegHttpSink: socket() failed: %s",
            std::strerror(errno));
        close();
        return -1;
    }

    const int reuse = 1;
    (void)::setsockopt(m_listen_fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(m_config.http_port));
    if (m_config.http_bind_address.empty() || m_config.http_bind_address == "0.0.0.0") {
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
    } else if (::inet_pton(AF_INET, m_config.http_bind_address.c_str(), &addr.sin_addr) != 1) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "MjpegHttpSink: invalid IPv4 http_bind_address '%s'",
            m_config.http_bind_address.c_str());
        close();
        return -1;
    }

    if (::bind(m_listen_fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "MjpegHttpSink: bind(%s:%d) failed: %s",
            m_config.http_bind_address.c_str(),
            m_config.http_port,
            std::strerror(errno));
        close();
        return -1;
    }

    sockaddr_in bound_addr{};
    socklen_t bound_len = sizeof(bound_addr);
    if (::getsockname(m_listen_fd, reinterpret_cast<sockaddr *>(&bound_addr), &bound_len) != 0) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "MjpegHttpSink: getsockname() failed: %s",
            std::strerror(errno));
        close();
        return -1;
    }

    if (::listen(m_listen_fd, 16) != 0) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "MjpegHttpSink: listen() failed: %s",
            std::strerror(errno));
        close();
        return -1;
    }

    {
        std::lock_guard<std::mutex> lock(m_frame_mutex);
        m_latest_jpeg.reset();
        m_jpeg_seq = 0;
        m_has_encoded = false;
        m_last_fps = 0.0;
    }

    m_active_stream_clients.store(0, std::memory_order_release);
    m_pending_snapshots.store(0, std::memory_order_release);
    m_frames_presented.store(0, std::memory_order_relaxed);
    m_jpeg_encoded_count.store(0, std::memory_order_relaxed);
    m_bound_port.store(ntohs(bound_addr.sin_port), std::memory_order_release);

    m_running.store(true, std::memory_order_release);
    m_open.store(true, std::memory_order_release);

    m_accept_thread = std::thread(&MjpegHttpSink::_accept_loop, this);
    RCLCPP_INFO(
        rclcpp::get_logger(kLoggerName),
        "MjpegHttpSink: listening on http://%s:%u/",
        m_config.http_bind_address.empty() ? "0.0.0.0" : m_config.http_bind_address.c_str(),
        static_cast<unsigned int>(m_bound_port.load(std::memory_order_acquire)));
    return 0;
}

void MjpegHttpSink::close() noexcept
{
    m_running.store(false, std::memory_order_release);
    m_open.store(false, std::memory_order_release);

    _notify_accept_wakeup();
    m_frame_cv.notify_all();

    {
        std::lock_guard<std::mutex> lock(m_clients_mutex);
        for (int fd : m_client_fds) {
            (void)::shutdown(fd, SHUT_RDWR);
        }
    }

    if (m_accept_thread.joinable()) {
        m_accept_thread.join();
    }

    {
        std::unique_lock<std::mutex> lock(m_clients_mutex);
        m_workers_cv.wait(lock, [this]() { return m_active_worker_threads == 0; });
    }

    if (m_listen_fd >= 0) {
        (void)::close(m_listen_fd);
        m_listen_fd = -1;
    }
    if (m_wakeup_pipe[0] >= 0) {
        (void)::close(m_wakeup_pipe[0]);
        m_wakeup_pipe[0] = -1;
    }
    if (m_wakeup_pipe[1] >= 0) {
        (void)::close(m_wakeup_pipe[1]);
        m_wakeup_pipe[1] = -1;
    }

    m_bound_port.store(0, std::memory_order_release);
}

bool MjpegHttpSink::is_open() const noexcept
{
    return m_open.load(std::memory_order_acquire);
}

bool MjpegHttpSink::needs_frame() const
{
    if (!m_open.load(std::memory_order_acquire)) {
        return false;
    }

    // Pending /snapshot.jpg requests bypass max_fps throttle so the next frame satisfies them immediately.
    if (m_pending_snapshots.load(std::memory_order_acquire) > 0) {
        return true;
    }

    const bool watched =
        m_active_stream_clients.load(std::memory_order_acquire) > 0 ||
        m_config.http_keep_latest_snapshot;
    if (!watched) {
        return false;
    }

    if (m_config.max_fps > 0.0) {
        std::lock_guard<std::mutex> lock(m_frame_mutex);
        if (m_has_encoded) {
            const auto min_interval = std::chrono::duration<double>(1.0 / m_config.max_fps);
            if ((std::chrono::steady_clock::now() - m_last_encode_time) < min_interval) {
                return false;
            }
        }
    }

    return true;
}

bool MjpegHttpSink::needs_jpeg() const noexcept
{
    if (!m_open.load(std::memory_order_acquire)) {
        return false;
    }
    return m_active_stream_clients.load(std::memory_order_acquire) > 0 ||
           m_pending_snapshots.load(std::memory_order_acquire) > 0 ||
           m_config.http_keep_latest_snapshot;
}

int MjpegHttpSink::present(const cv::Mat &bgr_frame, const ViewerFrameContext &context)
{
    if (!m_open.load(std::memory_order_acquire) || bgr_frame.empty()) {
        return 0;
    }

    m_frames_presented.fetch_add(1, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(m_frame_mutex);
        m_last_fps = context.measured_fps;
    }

    const bool has_shared_jpeg = context.shared_jpeg && !context.shared_jpeg->empty();
    if (!has_shared_jpeg && !needs_frame()) {
        return 0;
    }

    std::shared_ptr<const std::vector<uint8_t>> jpeg_bytes = context.shared_jpeg;
    if (!jpeg_bytes || jpeg_bytes->empty()) {
        cv::Mat display_img = bgr_frame;
        if (!context.is_resized) {
            const cv::Size target = ViewerSinkManager::compute_display_size(
                bgr_frame.size(), m_config.display_width, m_config.display_height);
            if (target.width > 0 && target.height > 0 && target != bgr_frame.size()) {
                cv::resize(bgr_frame, display_img, target, 0.0, 0.0, cv::INTER_AREA);
            }
        }

        auto local_buf = std::make_shared<std::vector<uint8_t>>();
        const int quality = std::clamp(m_config.jpeg_quality, 1, 100);
        const std::vector<int> encode_params = {cv::IMWRITE_JPEG_QUALITY, quality};
        if (!cv::imencode(".jpg", display_img, *local_buf, encode_params) || local_buf->empty()) {
            RCLCPP_WARN(
                rclcpp::get_logger(kLoggerName),
                "MjpegHttpSink: cv::imencode(\".jpg\") failed");
            return -1;
        }
        jpeg_bytes = std::move(local_buf);
    }

    {
        std::lock_guard<std::mutex> lock(m_frame_mutex);
        m_latest_jpeg = std::move(jpeg_bytes);
        ++m_jpeg_seq;
        m_last_encode_time = std::chrono::steady_clock::now();
        m_has_encoded = true;
    }

    m_jpeg_encoded_count.fetch_add(1, std::memory_order_relaxed);
    m_frame_cv.notify_all();
    return 0;
}

uint16_t MjpegHttpSink::get_bound_port() const noexcept
{
    return m_bound_port.load(std::memory_order_acquire);
}

size_t MjpegHttpSink::get_active_client_count() const noexcept
{
    return m_active_stream_clients.load(std::memory_order_acquire);
}

uint64_t MjpegHttpSink::get_frames_presented_count() const noexcept
{
    return m_frames_presented.load(std::memory_order_relaxed);
}

uint64_t MjpegHttpSink::get_jpeg_encoded_count() const noexcept
{
    return m_jpeg_encoded_count.load(std::memory_order_relaxed);
}

void MjpegHttpSink::_notify_accept_wakeup() noexcept
{
    if (m_wakeup_pipe[1] >= 0) {
        const uint8_t byte = 1;
        const ssize_t ignored = ::write(m_wakeup_pipe[1], &byte, 1);
        (void)ignored;
    }
}

void MjpegHttpSink::_register_client_fd(int client_fd)
{
    std::lock_guard<std::mutex> lock(m_clients_mutex);
    m_client_fds.insert(client_fd);
    ++m_active_worker_threads;
}

void MjpegHttpSink::_unregister_client_fd(int client_fd)
{
    std::lock_guard<std::mutex> lock(m_clients_mutex);
    m_client_fds.erase(client_fd);
    m_stream_progress.erase(client_fd);
    if (m_active_worker_threads > 0) {
        --m_active_worker_threads;
    }
    if (m_active_worker_threads == 0) {
        m_workers_cv.notify_all();
    }
}

void MjpegHttpSink::_accept_loop()
{
    while (m_running.load(std::memory_order_acquire)) {
        pollfd fds[2];
        fds[0].fd = m_listen_fd;
        fds[0].events = POLLIN;
        fds[0].revents = 0;
        fds[1].fd = m_wakeup_pipe[0];
        fds[1].events = POLLIN;
        fds[1].revents = 0;

        const int ready = ::poll(fds, 2, -1);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }

        if ((fds[1].revents & POLLIN) != 0) {
            uint8_t drain[16];
            while (::read(m_wakeup_pipe[0], drain, sizeof(drain)) > 0) {
            }
            if (!m_running.load(std::memory_order_acquire)) {
                break;
            }
        }

        if ((fds[0].revents & POLLIN) != 0) {
            while (m_running.load(std::memory_order_acquire)) {
                const int client_fd = ::accept4(m_listen_fd, nullptr, nullptr, SOCK_CLOEXEC);
                if (client_fd < 0) {
                    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                        break;
                    }
                    break;
                }

                configure_client_socket(client_fd, m_config.http_send_timeout_ms);
                _register_client_fd(client_fd);

                try {
                    std::thread(&MjpegHttpSink::_handle_client, this, client_fd).detach();
                } catch (...) {
                    _unregister_client_fd(client_fd);
                    (void)::close(client_fd);
                }
            }
        }
    }
}

void MjpegHttpSink::_handle_client(int client_fd)
{
    std::string method;
    std::string path;
    std::string client_token;
    if (read_http_request(client_fd, method, path, client_token)) {
        if (method != "GET" && method != "HEAD") {
            _serve_simple_response(
                client_fd, 405, "Method Not Allowed", "text/plain", "Method Not Allowed\n");
        } else if (path == "/" || path == "/index.html") {
            _serve_index(client_fd);
        } else if (path == "/health") {
            _serve_health(client_fd, client_token);
        } else if (path == "/snapshot.jpg") {
            _serve_snapshot(client_fd);
        } else if (path == "/stream") {
            _serve_stream(client_fd, client_token);
        } else {
            _serve_simple_response(
                client_fd, 404, "Not Found", "text/plain", "Not Found\n");
        }
    }

    (void)::shutdown(client_fd, SHUT_RDWR);
    (void)::close(client_fd);
    _unregister_client_fd(client_fd);
}

void MjpegHttpSink::_serve_simple_response(int client_fd,
                                           int status_code,
                                           const char *status_text,
                                           const char *content_type,
                                           const std::string &body) const
{
    std::ostringstream oss;
    oss << "HTTP/1.1 " << status_code << ' ' << status_text << "\r\n"
        << "Content-Type: " << content_type << "\r\n"
        << "Content-Length: " << body.size() << "\r\n"
        << "Cache-Control: no-store\r\n"
        << "Connection: close\r\n\r\n"
        << body;
    const std::string response = oss.str();
    (void)send_all_nosignal(client_fd, response.data(), response.size());
}

void MjpegHttpSink::_serve_index(int client_fd) const
{
    const std::string html = R"HTML(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>Redoxi Live Viewer</title>
<style>body{margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center}
header{padding:10px;background:#1d1f24}a{color:#6cf;margin:0 8px}
img{max-width:100%;height:auto;margin:12px auto}img[hidden]{display:none}</style></head>
<body><header><strong>Redoxi Live Viewer</strong>
<a href="/snapshot.jpg">Snapshot</a><a href="/health">Health</a>
<span id="status" role="status">Connecting</span></header>
<img id="stream" hidden alt="Redoxi Live Stream">
<script>
'use strict';
const interval = )HTML" + std::to_string(m_config.http_reconnect_interval_ms) + R"HTML(;
const stream = document.getElementById('stream');
const status = document.getElementById('status');
let stopped = false, timer = null, controller = null, session = null, connecting = false;
let attemptedAt = 0;
const client = Date.now().toString(36) + Math.random().toString(36).slice(2);
let attempt = 0, token = '';
function disconnected() {
  stream.hidden = true;
  stream.removeAttribute('src');
  connecting = false;
  status.textContent = 'Disconnected — reconnecting';
}
function connect() {
  connecting = true;
  attemptedAt = Date.now();
  token = client + '-' + (++attempt);
  stream.hidden = true;
  status.textContent = 'Connecting';
  stream.src = '/stream?client=' + token + '&t=' + Date.now();
}
stream.onload = () => {
  connecting = false;
  stream.hidden = false;
  status.textContent = 'Live';
};
stream.onerror = disconnected;
async function probe() {
  if (stopped) return;
  controller = new AbortController();
  const requestedToken = token;
  const timeout = setTimeout(() => controller?.abort(), interval);
  try {
    const response = await fetch('/health?client=' + requestedToken + '&t=' + Date.now(), {
      cache: 'no-store', signal: controller.signal
    });
    if (!response.ok) throw new Error('Unavailable');
    const health = await response.json();
    if (stopped) return;
    if (session !== health.session_id) {
      session = health.session_id;
      disconnected();
      connect();
    } else if (!stream.hasAttribute('src')) {
      connect();
    } else if (requestedToken === token) {
      if (health.stream_active && health.stream_last_frame > 0) {
        connecting = false;
        stream.hidden = false;
        status.textContent = 'Live';
      } else if ((!connecting && !health.stream_active) || Date.now() - attemptedAt >= 2 * interval) {
        disconnected();
        connect();
      }
    }

  } catch (_) {
    if (!stopped) disconnected();
  } finally {
    clearTimeout(timeout);
    controller = null;
    if (!stopped) timer = setTimeout(probe, interval);
  }
}
window.addEventListener('pagehide', () => {
  stopped = true;
  clearTimeout(timer);
  controller?.abort();
  stream.removeAttribute('src');
});
probe();
</script></body></html>
)HTML";
    _serve_simple_response(client_fd, 200, "OK", "text/html; charset=utf-8", html);
}

void MjpegHttpSink::_serve_health(int client_fd, const std::string &client_token) const
{
    double fps = 0.0;
    {
        std::lock_guard<std::mutex> lock(m_frame_mutex);
        fps = m_last_fps;
    }

    char fps_buf[64];
    std::snprintf(fps_buf, sizeof(fps_buf), "%.2f", fps);

    bool stream_active = false;
    uint64_t stream_last_frame = 0;
    if (!client_token.empty()) {
        std::lock_guard<std::mutex> lock(m_clients_mutex);
        for (const auto &[fd, progress] : m_stream_progress) {
            (void)fd;
            if (progress.token == client_token) {
                stream_active = true;
                stream_last_frame = std::max(stream_last_frame, progress.last_frame);
            }
        }
    }

    std::ostringstream oss;
    oss << "{\"frames_presented\":" << m_frames_presented.load(std::memory_order_relaxed)
        << ",\"jpeg_encoded_count\":" << m_jpeg_encoded_count.load(std::memory_order_relaxed)
        << ",\"active_clients\":" << m_active_stream_clients.load(std::memory_order_acquire)
        << ",\"session_id\":\"" << m_session_id << "\""
        << ",\"stream_active\":" << (stream_active ? "true" : "false")
        << ",\"stream_last_frame\":" << stream_last_frame
        << ",\"fps\":" << fps_buf
        << "}\n";
    _serve_simple_response(client_fd, 200, "OK", "application/json", oss.str());
}

void MjpegHttpSink::_serve_snapshot(int client_fd)
{
    std::shared_ptr<const std::vector<uint8_t>> jpeg;
    {
        std::unique_lock<std::mutex> lock(m_frame_mutex);
        const bool have_warm_cache =
            m_latest_jpeg && !m_latest_jpeg->empty() &&
            (m_active_stream_clients.load(std::memory_order_acquire) > 0 ||
             m_config.http_keep_latest_snapshot);

        if (have_warm_cache) {
            jpeg = m_latest_jpeg;
        } else {
            AtomicCounterScope pending_guard(m_pending_snapshots);
            const uint64_t initial_seq = m_jpeg_seq;
            if (m_config.http_snapshot_wait_ms > 0) {
                m_frame_cv.wait_for(
                    lock,
                    std::chrono::milliseconds(m_config.http_snapshot_wait_ms),
                    [&]() {
                        return !m_running.load(std::memory_order_acquire) ||
                               (m_jpeg_seq > initial_seq && m_latest_jpeg && !m_latest_jpeg->empty());
                    });
            }
            jpeg = m_latest_jpeg;
        }
    }

    if (!jpeg || jpeg->empty()) {
        _serve_simple_response(
            client_fd,
            503,
            "Service Unavailable",
            "text/plain",
            "No frame available yet\n");
        return;
    }

    std::ostringstream hdr;
    hdr << "HTTP/1.1 200 OK\r\n"
        << "Content-Type: image/jpeg\r\n"
        << "Content-Length: " << jpeg->size() << "\r\n"
        << "Cache-Control: no-store\r\n"
        << "Connection: close\r\n\r\n";
    const std::string header_str = hdr.str();
    if (!send_all_nosignal(client_fd, header_str.data(), header_str.size())) {
        return;
    }
    (void)send_all_nosignal(client_fd, jpeg->data(), jpeg->size());
}

void MjpegHttpSink::_serve_stream(int client_fd, const std::string &client_token)
{
    if (m_active_stream_clients.load(std::memory_order_acquire) >=
        static_cast<size_t>(m_config.http_max_clients)) {
        _serve_simple_response(
            client_fd,
            503,
            "Service Unavailable",
            "text/plain",
            "Too many stream clients\n");
        return;
    }

    AtomicCounterScope client_guard(m_active_stream_clients);
    {
        std::lock_guard<std::mutex> lock(m_clients_mutex);
        m_stream_progress.emplace(client_fd, StreamProgress{client_token, 0});
    }

    static const std::string kStreamHeader =
        "HTTP/1.1 200 OK\r\n"
        "Cache-Control: no-store, no-cache, must-revalidate\r\n"
        "Pragma: no-cache\r\n"
        "Connection: close\r\n"
        "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";
    if (!send_all_nosignal(client_fd, kStreamHeader.data(), kStreamHeader.size())) {
        return;
    }

    uint64_t last_sent_seq = 0;
    while (m_running.load(std::memory_order_acquire)) {
        std::shared_ptr<const std::vector<uint8_t>> jpeg;
        {
            std::unique_lock<std::mutex> lock(m_frame_mutex);
            const bool got_frame = m_frame_cv.wait_for(
                lock,
                std::chrono::milliseconds(200),
                [&]() {
                    return !m_running.load(std::memory_order_acquire) ||
                           (m_jpeg_seq > last_sent_seq && m_latest_jpeg && !m_latest_jpeg->empty());
                });

            if (!m_running.load(std::memory_order_acquire)) {
                break;
            }

            if (got_frame && m_latest_jpeg && !m_latest_jpeg->empty()) {
                // Always jump to the newest encoded frame (latest-frame drop for slow clients).
                jpeg = m_latest_jpeg;
                last_sent_seq = m_jpeg_seq;
            }
        }

        if (!jpeg) {
            pollfd pfd{};
            pfd.fd = client_fd;
            pfd.events = POLLIN | POLLRDHUP;
            const int poll_rc = ::poll(&pfd, 1, 0);
            if (poll_rc < 0) {
                break;
            }
            if (poll_rc > 0) {
                if ((pfd.revents & (POLLERR | POLLHUP | POLLRDHUP | POLLNVAL)) != 0) {
                    break;
                }
                if ((pfd.revents & POLLIN) != 0) {
                    char peek_byte = 0;
                    const ssize_t n = ::recv(client_fd, &peek_byte, 1, MSG_PEEK | MSG_DONTWAIT);
                    if (n == 0) {
                        break;
                    }
                }
            }
            continue;
        }

        std::ostringstream part_hdr;
        part_hdr << "--frame\r\n"
                 << "Content-Type: image/jpeg\r\n"
                 << "Content-Length: " << jpeg->size() << "\r\n\r\n";
        const std::string part_hdr_str = part_hdr.str();

        if (!send_all_nosignal(client_fd, part_hdr_str.data(), part_hdr_str.size()) ||
            !send_all_nosignal(client_fd, jpeg->data(), jpeg->size()) ||
            !send_all_nosignal(client_fd, "\r\n", 2)) {
            break;
        }
        {
            std::lock_guard<std::mutex> lock(m_clients_mutex);
            m_stream_progress.at(client_fd).last_frame = last_sent_seq;
        }
    }
}

} // namespace redoxi_works::video_viewer
