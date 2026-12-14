#include <redoxi_video_viewer/MjpegHttpSink.hpp>
#include <redoxi_video_viewer/ViewerSinkManager.hpp>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <vector>

#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/logging.hpp>

namespace redoxi_works::video_viewer
{

namespace
{
constexpr const char *kLoggerName = "redoxi_video_viewer.mjpeg_http";
constexpr size_t kMaxHttpRequestBytes = 8192;
constexpr size_t kMaxWsClientPayloadBytes = 4096;
constexpr int kClientSndBufBytes = 262144;
constexpr const char *kWsHandshakeGuid = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";

constexpr uint8_t kWsOpcodeCont = 0x0;
constexpr uint8_t kWsOpcodeText = 0x1;
constexpr uint8_t kWsOpcodeBinary = 0x2;
constexpr uint8_t kWsOpcodeClose = 0x8;
constexpr uint8_t kWsOpcodePing = 0x9;
constexpr uint8_t kWsOpcodePong = 0xA;

std::atomic<uint64_t> g_session_counter{0};

struct HttpRequest {
    std::string method;
    std::string path;
    std::string version;
    std::map<std::string, std::string> headers;
    std::vector<uint8_t> extra_bytes;
};

inline uint32_t rotl32(uint32_t value, unsigned int bits) noexcept
{
    return (value << bits) | (value >> (32u - bits));
}

std::array<uint8_t, 20> sha1_digest(const std::string &input)
{
    uint32_t h0 = 0x67452301u;
    uint32_t h1 = 0xEFCDAB89u;
    uint32_t h2 = 0x98BADCFEu;
    uint32_t h3 = 0x10325476u;
    uint32_t h4 = 0xC3D2E1F0u;

    const uint64_t bit_len = static_cast<uint64_t>(input.size()) * 8ull;
    std::vector<uint8_t> msg(input.begin(), input.end());
    msg.push_back(0x80u);
    while ((msg.size() % 64u) != 56u) {
        msg.push_back(0x00u);
    }
    for (int shift = 56; shift >= 0; shift -= 8) {
        msg.push_back(static_cast<uint8_t>((bit_len >> static_cast<unsigned int>(shift)) & 0xFFu));
    }

    uint32_t w[80];
    for (size_t offset = 0; offset < msg.size(); offset += 64u) {
        for (size_t i = 0; i < 16u; ++i) {
            const size_t base = offset + i * 4u;
            w[i] = (static_cast<uint32_t>(msg[base]) << 24u) |
                   (static_cast<uint32_t>(msg[base + 1u]) << 16u) |
                   (static_cast<uint32_t>(msg[base + 2u]) << 8u) |
                   static_cast<uint32_t>(msg[base + 3u]);
        }
        for (size_t i = 16u; i < 80u; ++i) {
            w[i] = rotl32(w[i - 3u] ^ w[i - 8u] ^ w[i - 14u] ^ w[i - 16u], 1u);
        }

        uint32_t a = h0;
        uint32_t b = h1;
        uint32_t c = h2;
        uint32_t d = h3;
        uint32_t e = h4;

        for (size_t i = 0; i < 80u; ++i) {
            uint32_t f = 0;
            uint32_t k = 0;
            if (i < 20u) {
                f = (b & c) | ((~b) & d);
                k = 0x5A827999u;
            } else if (i < 40u) {
                f = b ^ c ^ d;
                k = 0x6ED9EBA1u;
            } else if (i < 60u) {
                f = (b & c) | (b & d) | (c & d);
                k = 0x8F1BBCDCu;
            } else {
                f = b ^ c ^ d;
                k = 0xCA62C1D6u;
            }
            const uint32_t temp = rotl32(a, 5u) + f + e + k + w[i];
            e = d;
            d = c;
            c = rotl32(b, 30u);
            b = a;
            a = temp;
        }

        h0 += a;
        h1 += b;
        h2 += c;
        h3 += d;
        h4 += e;
    }

    std::array<uint8_t, 20> out{};
    const uint32_t hs[5] = {h0, h1, h2, h3, h4};
    for (size_t i = 0; i < 5u; ++i) {
        out[i * 4u + 0u] = static_cast<uint8_t>((hs[i] >> 24u) & 0xFFu);
        out[i * 4u + 1u] = static_cast<uint8_t>((hs[i] >> 16u) & 0xFFu);
        out[i * 4u + 2u] = static_cast<uint8_t>((hs[i] >> 8u) & 0xFFu);
        out[i * 4u + 3u] = static_cast<uint8_t>(hs[i] & 0xFFu);
    }
    return out;
}

std::string base64_encode(const uint8_t *data, size_t size)
{
    static constexpr char kAlphabet[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    out.reserve(((size + 2u) / 3u) * 4u);

    size_t i = 0;
    while (i + 3u <= size) {
        const uint32_t triple = (static_cast<uint32_t>(data[i]) << 16u) |
                                (static_cast<uint32_t>(data[i + 1u]) << 8u) |
                                static_cast<uint32_t>(data[i + 2u]);
        out.push_back(kAlphabet[(triple >> 18u) & 0x3Fu]);
        out.push_back(kAlphabet[(triple >> 12u) & 0x3Fu]);
        out.push_back(kAlphabet[(triple >> 6u) & 0x3Fu]);
        out.push_back(kAlphabet[triple & 0x3Fu]);
        i += 3u;
    }

    const size_t rem = size - i;
    if (rem == 1u) {
        const uint32_t triple = static_cast<uint32_t>(data[i]) << 16u;
        out.push_back(kAlphabet[(triple >> 18u) & 0x3Fu]);
        out.push_back(kAlphabet[(triple >> 12u) & 0x3Fu]);
        out.push_back('=');
        out.push_back('=');
    } else if (rem == 2u) {
        const uint32_t triple = (static_cast<uint32_t>(data[i]) << 16u) |
                                (static_cast<uint32_t>(data[i + 1u]) << 8u);
        out.push_back(kAlphabet[(triple >> 18u) & 0x3Fu]);
        out.push_back(kAlphabet[(triple >> 12u) & 0x3Fu]);
        out.push_back(kAlphabet[(triple >> 6u) & 0x3Fu]);
        out.push_back('=');
    }

    return out;
}

bool is_valid_ws_key(const std::string &key) noexcept
{
    if (key.size() != 24u || key[22] != '=' || key[23] != '=') {
        return false;
    }
    for (size_t i = 0; i < 22u; ++i) {
        const unsigned char ch = static_cast<unsigned char>(key[i]);
        const bool ok = (ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') ||
                        (ch >= '0' && ch <= '9') || ch == '+' || ch == '/';
        if (!ok) {
            return false;
        }
    }
    return true;
}

std::string compute_ws_accept(const std::string &ws_key)
{
    const auto digest = sha1_digest(ws_key + kWsHandshakeGuid);
    return base64_encode(digest.data(), digest.size());
}

std::string trim_ascii(const std::string &s)
{
    size_t start = 0;
    while (start < s.size() && (s[start] == ' ' || s[start] == '\t' || s[start] == '\r')) {
        ++start;
    }
    size_t end = s.size();
    while (end > start && (s[end - 1u] == ' ' || s[end - 1u] == '\t' || s[end - 1u] == '\r')) {
        --end;
    }
    return s.substr(start, end - start);
}

std::string to_lower_ascii(std::string s)
{
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s;
}

bool header_contains_token(const std::string &header_value, const std::string &expected_lower)
{
    std::istringstream iss(header_value);
    std::string token;
    while (std::getline(iss, token, ',')) {
        if (to_lower_ascii(trim_ascii(token)) == expected_lower) {
            return true;
        }
    }
    return false;
}

void write_be64(uint8_t *dst, uint64_t value) noexcept
{
    dst[0] = static_cast<uint8_t>((value >> 56u) & 0xFFu);
    dst[1] = static_cast<uint8_t>((value >> 48u) & 0xFFu);
    dst[2] = static_cast<uint8_t>((value >> 40u) & 0xFFu);
    dst[3] = static_cast<uint8_t>((value >> 32u) & 0xFFu);
    dst[4] = static_cast<uint8_t>((value >> 24u) & 0xFFu);
    dst[5] = static_cast<uint8_t>((value >> 16u) & 0xFFu);
    dst[6] = static_cast<uint8_t>((value >> 8u) & 0xFFu);
    dst[7] = static_cast<uint8_t>(value & 0xFFu);
}

size_t encode_ws_header(uint8_t opcode, uint64_t payload_len, uint8_t *dst) noexcept
{
    dst[0] = static_cast<uint8_t>(0x80u | (opcode & 0x0Fu));
    if (payload_len <= 125u) {
        dst[1] = static_cast<uint8_t>(payload_len);
        return 2u;
    }
    if (payload_len <= 65535u) {
        dst[1] = 126u;
        dst[2] = static_cast<uint8_t>((payload_len >> 8u) & 0xFFu);
        dst[3] = static_cast<uint8_t>(payload_len & 0xFFu);
        return 4u;
    }
    dst[1] = 127u;
    write_be64(dst + 2, payload_len);
    return 10u;
}

bool send_iov_with_deadline(int fd,
                            int wakeup_fd,
                            const uint8_t *buf1,
                            size_t len1,
                            const uint8_t *buf2,
                            size_t len2,
                            std::chrono::steady_clock::time_point deadline,
                            const std::atomic<bool> &running) noexcept
{
    size_t off1 = 0;
    size_t off2 = 0;

    while (off1 < len1 || off2 < len2) {
        if (!running.load(std::memory_order_acquire)) {
            return false;
        }

        iovec iovs[2];
        int iov_count = 0;
        if (off1 < len1) {
            iovs[iov_count].iov_base = const_cast<uint8_t *>(buf1 + off1);
            iovs[iov_count].iov_len = len1 - off1;
            ++iov_count;
        }
        if (off2 < len2) {
            iovs[iov_count].iov_base = const_cast<uint8_t *>(buf2 + off2);
            iovs[iov_count].iov_len = len2 - off2;
            ++iov_count;
        }

        msghdr msg{};
        msg.msg_iov = iovs;
        msg.msg_iovlen = static_cast<size_t>(iov_count);

        const ssize_t n = ::sendmsg(fd, &msg, MSG_NOSIGNAL);
        if (n > 0) {
            const size_t written = static_cast<size_t>(n);
            const size_t rem1 = len1 - off1;
            if (written <= rem1) {
                off1 += written;
            } else {
                off1 = len1;
                off2 += (written - rem1);
            }
            continue;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline) {
                return false;
            }
            const auto rem_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                    deadline - now)
                                    .count();
            const int timeout_ms = std::max(1, static_cast<int>(std::min<int64_t>(rem_ms, 60000)));

            pollfd pfds[2];
            nfds_t nfds = 1;
            pfds[0].fd = fd;
            pfds[0].events = POLLOUT | POLLRDHUP;
            pfds[0].revents = 0;
            if (wakeup_fd >= 0) {
                pfds[1].fd = wakeup_fd;
                pfds[1].events = POLLIN;
                pfds[1].revents = 0;
                nfds = 2;
            }

            const int rc = ::poll(pfds, nfds, timeout_ms);
            if (rc < 0) {
                if (errno == EINTR) {
                    continue;
                }
                return false;
            }
            if (rc == 0) {
                if (std::chrono::steady_clock::now() >= deadline) {
                    return false;
                }
                continue;
            }
            if (nfds == 2 && (pfds[1].revents & POLLIN) != 0) {
                uint8_t drain[32];
                while (::read(wakeup_fd, drain, sizeof(drain)) > 0) {
                }
                if (!running.load(std::memory_order_acquire)) {
                    return false;
                }
            }
            if ((pfds[0].revents & (POLLERR | POLLHUP | POLLRDHUP | POLLNVAL)) != 0) {
                return false;
            }
            continue;
        }
        return false;
    }

    return true;
}

bool send_all_with_deadline(int fd,
                            int wakeup_fd,
                            const void *data,
                            size_t size,
                            std::chrono::steady_clock::time_point deadline,
                            const std::atomic<bool> &running) noexcept
{
    return send_iov_with_deadline(
        fd,
        wakeup_fd,
        static_cast<const uint8_t *>(data),
        size,
        nullptr,
        0,
        deadline,
        running);
}

bool send_ws_control_frame(int fd,
                           int wakeup_fd,
                           uint8_t opcode,
                           const uint8_t *payload,
                           size_t payload_len,
                           std::chrono::steady_clock::time_point deadline,
                           const std::atomic<bool> &running) noexcept
{
    if (payload_len > 125u) {
        return false;
    }
    uint8_t header[2];
    const size_t hdr_len = encode_ws_header(opcode, payload_len, header);
    return send_iov_with_deadline(fd, wakeup_fd, header, hdr_len, payload, payload_len, deadline, running);
}

void send_ws_close_code(int fd,
                        uint16_t status_code,
                        const std::atomic<bool> &running) noexcept
{
    uint8_t payload[2];
    payload[0] = static_cast<uint8_t>((status_code >> 8u) & 0xFFu);
    payload[1] = static_cast<uint8_t>(status_code & 0xFFu);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
    (void)send_ws_control_frame(fd, -1, kWsOpcodeClose, payload, sizeof(payload), deadline, running);
}

bool send_ws_binary_video_frame(int fd,
                                int wakeup_fd,
                                uint64_t seq,
                                const uint8_t *jpeg_data,
                                size_t jpeg_size,
                                std::chrono::steady_clock::time_point deadline,
                                const std::atomic<bool> &running) noexcept
{
    uint8_t prefix[18];
    const size_t hdr_len = encode_ws_header(kWsOpcodeBinary, 8ull + jpeg_size, prefix);
    write_be64(prefix + hdr_len, seq);
    return send_iov_with_deadline(
        fd, wakeup_fd, prefix, hdr_len + 8u, jpeg_data, jpeg_size, deadline, running);
}

bool read_http_request(int fd,
                       HttpRequest &req_out,
                       const std::atomic<bool> &running,
                       int timeout_ms = 2000)
{
    req_out = HttpRequest{};
    std::string raw;
    raw.reserve(512);
    char buf[512];

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    size_t header_end = std::string::npos;
    size_t delim_len = 0;

    while (raw.size() < kMaxHttpRequestBytes) {
        if (!running.load(std::memory_order_acquire)) {
            return false;
        }
        const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
        if (n > 0) {
            raw.append(buf, static_cast<size_t>(n));
            const size_t crlf = raw.find("\r\n\r\n");
            if (crlf != std::string::npos) {
                header_end = crlf;
                delim_len = 4u;
                break;
            }
            const size_t lf = raw.find("\n\n");
            if (lf != std::string::npos) {
                header_end = lf;
                delim_len = 2u;
                break;
            }
            continue;
        }
        if (n == 0) {
            return false;
        }
        if (errno == EINTR) {
            continue;
        }
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline) {
                return false;
            }
            const auto rem_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                    deadline - now)
                                    .count();
            const int wait_ms = std::max(1, static_cast<int>(std::min<int64_t>(rem_ms, 100)));
            pollfd pfd{};
            pfd.fd = fd;
            pfd.events = POLLIN | POLLRDHUP;
            const int rc = ::poll(&pfd, 1, wait_ms);
            if (rc < 0) {
                if (errno == EINTR) {
                    continue;
                }
                return false;
            }
            if (rc > 0 && (pfd.revents & (POLLERR | POLLHUP | POLLRDHUP | POLLNVAL)) != 0 &&
                (pfd.revents & POLLIN) == 0) {
                return false;
            }
            continue;
        }
        return false;
    }

    if (header_end == std::string::npos) {
        return false;
    }

    const size_t extra_offset = header_end + delim_len;
    if (extra_offset < raw.size()) {
        req_out.extra_bytes.assign(
            reinterpret_cast<const uint8_t *>(raw.data() + extra_offset),
            reinterpret_cast<const uint8_t *>(raw.data() + raw.size()));
    }

    const std::string header_block = raw.substr(0, header_end);
    std::istringstream stream(header_block);
    std::string request_line;
    if (!std::getline(stream, request_line)) {
        return false;
    }
    request_line = trim_ascii(request_line);

    std::istringstream rl_iss(request_line);
    std::string target;
    if (!(rl_iss >> req_out.method >> target >> req_out.version)) {
        return false;
    }
    const size_t qpos = target.find('?');
    req_out.path = (qpos == std::string::npos) ? target : target.substr(0, qpos);

    std::string line;
    while (std::getline(stream, line)) {
        const size_t colon = line.find(':');
        if (colon == std::string::npos) {
            continue;
        }
        const std::string key = to_lower_ascii(trim_ascii(line.substr(0, colon)));
        const std::string value = trim_ascii(line.substr(colon + 1u));
        if (key.empty()) {
            continue;
        }
        auto it = req_out.headers.find(key);
        if (it == req_out.headers.end()) {
            req_out.headers.emplace(key, value);
        } else {
            it->second += ", " + value;
        }
    }

    return !req_out.path.empty();
}

void configure_client_socket(int client_fd, int send_timeout_ms) noexcept
{
    const int one = 1;
    (void)::setsockopt(client_fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

    const int sndbuf = kClientSndBufBytes;
    (void)::setsockopt(client_fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

#ifdef TCP_USER_TIMEOUT
    const unsigned int user_timeout_ms =
        static_cast<unsigned int>(std::max(1000, 2 * std::max(50, send_timeout_ms)));
    (void)::setsockopt(
        client_fd, IPPROTO_TCP, TCP_USER_TIMEOUT, &user_timeout_ms, sizeof(user_timeout_ms));
#else
    (void)send_timeout_ms;
#endif
}

bool parse_ack_seq(const std::vector<uint8_t> &payload, uint64_t &ack_seq_out) noexcept
{
    if (payload.empty() || payload.size() > kMaxWsClientPayloadBytes) {
        return false;
    }
    const auto parsed = nlohmann::json::parse(
        payload.begin(), payload.end(), nullptr, /*allow_exceptions=*/false);
    if (parsed.is_discarded() || !parsed.is_object()) {
        return false;
    }
    const auto it = parsed.find("ack");
    if (it == parsed.end()) {
        return false;
    }
    if (it->is_number_unsigned()) {
        ack_seq_out = it->get<uint64_t>();
        return true;
    }
    if (it->is_number_integer()) {
        const int64_t signed_val = it->get<int64_t>();
        if (signed_val >= 0) {
            ack_seq_out = static_cast<uint64_t>(signed_val);
            return true;
        }
    }
    return false;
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

struct WsFrameParseResult {
    enum class Status {
        NeedMore,
        FrameReady,
        ProtocolError,
        MessageTooBig
    };
    Status status = Status::NeedMore;
    bool fin = false;
    uint8_t opcode = 0;
    std::vector<uint8_t> payload;
};

WsFrameParseResult try_parse_client_ws_frame(std::vector<uint8_t> &rx_buf)
{
    WsFrameParseResult res;
    if (rx_buf.size() < 2u) {
        res.status = WsFrameParseResult::Status::NeedMore;
        return res;
    }

    const uint8_t b0 = rx_buf[0];
    const uint8_t b1 = rx_buf[1];
    const bool fin = (b0 & 0x80u) != 0;
    const uint8_t rsv = static_cast<uint8_t>(b0 & 0x70u);
    const uint8_t opcode = static_cast<uint8_t>(b0 & 0x0Fu);
    const bool masked = (b1 & 0x80u) != 0;

    if (rsv != 0 || !masked) {
        res.status = WsFrameParseResult::Status::ProtocolError;
        return res;
    }

    const bool is_control = (opcode & 0x08u) != 0;
    if (is_control) {
        if (!fin || (opcode != kWsOpcodeClose && opcode != kWsOpcodePing && opcode != kWsOpcodePong)) {
            res.status = WsFrameParseResult::Status::ProtocolError;
            return res;
        }
    } else if (opcode != kWsOpcodeCont && opcode != kWsOpcodeText && opcode != kWsOpcodeBinary) {
        res.status = WsFrameParseResult::Status::ProtocolError;
        return res;
    }

    uint64_t payload_len = static_cast<uint64_t>(b1 & 0x7Fu);
    size_t hdr_len = 2u;
    if (payload_len == 126u) {
        if (rx_buf.size() < 4u) {
            res.status = WsFrameParseResult::Status::NeedMore;
            return res;
        }
        payload_len = (static_cast<uint64_t>(rx_buf[2]) << 8u) |
                      static_cast<uint64_t>(rx_buf[3]);
        hdr_len = 4u;
    } else if (payload_len == 127u) {
        if (rx_buf.size() < 10u) {
            res.status = WsFrameParseResult::Status::NeedMore;
            return res;
        }
        if ((rx_buf[2] & 0x80u) != 0) {
            res.status = WsFrameParseResult::Status::ProtocolError;
            return res;
        }
        payload_len = 0;
        for (size_t i = 0; i < 8u; ++i) {
            payload_len = (payload_len << 8u) | static_cast<uint64_t>(rx_buf[2u + i]);
        }
        hdr_len = 10u;
    }

    if (is_control && payload_len > 125u) {
        res.status = WsFrameParseResult::Status::ProtocolError;
        return res;
    }
    if (payload_len > kMaxWsClientPayloadBytes) {
        res.status = WsFrameParseResult::Status::MessageTooBig;
        return res;
    }

    const size_t total_len = hdr_len + 4u + static_cast<size_t>(payload_len);
    if (rx_buf.size() < total_len) {
        res.status = WsFrameParseResult::Status::NeedMore;
        return res;
    }

    const uint8_t mask[4] = {
        rx_buf[hdr_len + 0u],
        rx_buf[hdr_len + 1u],
        rx_buf[hdr_len + 2u],
        rx_buf[hdr_len + 3u],
    };

    res.payload.resize(static_cast<size_t>(payload_len));
    const size_t payload_offset = hdr_len + 4u;
    for (size_t i = 0; i < static_cast<size_t>(payload_len); ++i) {
        res.payload[i] = static_cast<uint8_t>(rx_buf[payload_offset + i] ^ mask[i & 3u]);
    }

    rx_buf.erase(rx_buf.begin(), rx_buf.begin() + static_cast<std::ptrdiff_t>(total_len));
    res.fin = fin;
    res.opcode = opcode;
    res.status = WsFrameParseResult::Status::FrameReady;
    return res;
}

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

    if (config.http_send_queue_size <= 0) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "MjpegHttpSink: http_send_queue_size must be positive (got %d)",
            config.http_send_queue_size);
        return -1;
    }

    if (config.http_reconnect_interval_ms <= 0) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "MjpegHttpSink: http_reconnect_interval_ms must be positive");
        return -1;
    }

    const uint64_t seq_id = g_session_counter.fetch_add(1, std::memory_order_relaxed) + 1u;
    m_session_id = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
                   "-" + std::to_string(seq_id);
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
        m_frame_cache.clear();
        m_jpeg_seq = 0;
        m_has_encoded = false;
        m_last_fps = 0.0;
    }

    m_active_ws_clients.store(0, std::memory_order_release);
    m_pending_snapshots.store(0, std::memory_order_release);
    m_frames_presented.store(0, std::memory_order_relaxed);
    m_jpeg_encoded_count.store(0, std::memory_order_relaxed);
    m_frames_dropped.store(0, std::memory_order_relaxed);
    m_bound_port.store(ntohs(bound_addr.sin_port), std::memory_order_release);

    m_running.store(true, std::memory_order_release);
    m_open.store(true, std::memory_order_release);

    m_accept_thread = std::thread(&MjpegHttpSink::_accept_loop, this);
    RCLCPP_INFO(
        rclcpp::get_logger(kLoggerName),
        "MjpegHttpSink: listening on http://%s:%u/ (WebSocket /ws, queue_size=%d)",
        m_config.http_bind_address.empty() ? "0.0.0.0" : m_config.http_bind_address.c_str(),
        static_cast<unsigned int>(m_bound_port.load(std::memory_order_acquire)),
        m_config.http_send_queue_size);
    return 0;
}

void MjpegHttpSink::close() noexcept
{
    m_running.store(false, std::memory_order_release);
    m_open.store(false, std::memory_order_release);

    _notify_accept_wakeup();
    m_frame_cv.notify_all();

    auto wake_all_clients = [this]() {
        std::lock_guard<std::mutex> lock(m_clients_mutex);
        for (int fd : m_client_fds) {
            (void)::shutdown(fd, SHUT_RDWR);
        }
        const uint8_t byte = 1;
        for (int wfd : m_ws_wakeup_fds) {
            const ssize_t ignored = ::write(wfd, &byte, 1);
            (void)ignored;
        }
    };

    wake_all_clients();

    if (m_accept_thread.joinable()) {
        m_accept_thread.join();
    }

    // Wake once more after accept thread exits so any just-accepted client exits promptly.
    wake_all_clients();
    m_frame_cv.notify_all();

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
        m_active_ws_clients.load(std::memory_order_acquire) > 0 ||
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
    return m_active_ws_clients.load(std::memory_order_acquire) > 0 ||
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
        const size_t capacity = static_cast<size_t>(std::max(1, m_config.http_send_queue_size));
        while (m_frame_cache.size() >= capacity) {
            // Only count evictions of frames that were never delivered to any WebSocket client.
            if (!m_frame_cache.front().delivered) {
                m_frames_dropped.fetch_add(1, std::memory_order_relaxed);
            }
            m_frame_cache.pop_front();
        }
        ++m_jpeg_seq;
        m_frame_cache.push_back(CachedFrame{m_jpeg_seq, std::move(jpeg_bytes), false});
        m_last_encode_time = std::chrono::steady_clock::now();
        m_has_encoded = true;
    }

    m_jpeg_encoded_count.fetch_add(1, std::memory_order_relaxed);
    m_frame_cv.notify_all();
    _notify_ws_clients();
    return 0;
}

uint16_t MjpegHttpSink::get_bound_port() const noexcept
{
    return m_bound_port.load(std::memory_order_acquire);
}

size_t MjpegHttpSink::get_active_client_count() const noexcept
{
    return m_active_ws_clients.load(std::memory_order_acquire);
}

uint64_t MjpegHttpSink::get_frames_presented_count() const noexcept
{
    return m_frames_presented.load(std::memory_order_relaxed);
}

uint64_t MjpegHttpSink::get_jpeg_encoded_count() const noexcept
{
    return m_jpeg_encoded_count.load(std::memory_order_relaxed);
}

uint64_t MjpegHttpSink::get_frames_dropped_count() const noexcept
{
    return m_frames_dropped.load(std::memory_order_relaxed);
}

void MjpegHttpSink::_notify_accept_wakeup() noexcept
{
    if (m_wakeup_pipe[1] >= 0) {
        const uint8_t byte = 1;
        const ssize_t ignored = ::write(m_wakeup_pipe[1], &byte, 1);
        (void)ignored;
    }
}

void MjpegHttpSink::_notify_ws_clients() noexcept
{
    std::lock_guard<std::mutex> lock(m_clients_mutex);
    const uint8_t byte = 1;
    for (int wfd : m_ws_wakeup_fds) {
        const ssize_t ignored = ::write(wfd, &byte, 1);
        (void)ignored;
    }
}

bool MjpegHttpSink::_try_acquire_ws_slot() noexcept
{
    const size_t limit = static_cast<size_t>(std::max(1, m_config.http_max_clients));
    size_t current = m_active_ws_clients.load(std::memory_order_acquire);
    while (current < limit) {
        if (m_active_ws_clients.compare_exchange_weak(
                current, current + 1u, std::memory_order_acq_rel, std::memory_order_acquire)) {
            return true;
        }
    }
    return false;
}

void MjpegHttpSink::_release_ws_slot() noexcept
{
    m_active_ws_clients.fetch_sub(1, std::memory_order_acq_rel);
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
    if (m_active_worker_threads > 0) {
        --m_active_worker_threads;
    }
    if (m_active_worker_threads == 0) {
        m_workers_cv.notify_all();
    }
}

void MjpegHttpSink::_register_ws_wakeup_fd(int wakeup_write_fd)
{
    std::lock_guard<std::mutex> lock(m_clients_mutex);
    m_ws_wakeup_fds.insert(wakeup_write_fd);
}

void MjpegHttpSink::_unregister_ws_wakeup_fd(int wakeup_write_fd)
{
    std::lock_guard<std::mutex> lock(m_clients_mutex);
    m_ws_wakeup_fds.erase(wakeup_write_fd);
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
                const int client_fd =
                    ::accept4(m_listen_fd, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
                if (client_fd < 0) {
                    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                        break;
                    }
                    break;
                }

                configure_client_socket(client_fd, m_config.http_send_timeout_ms);
                _register_client_fd(client_fd);

                if (!m_running.load(std::memory_order_acquire)) {
                    (void)::shutdown(client_fd, SHUT_RDWR);
                    (void)::close(client_fd);
                    _unregister_client_fd(client_fd);
                    break;
                }

                try {
                    std::thread(&MjpegHttpSink::_handle_client, this, client_fd).detach();
                } catch (...) {
                    (void)::close(client_fd);
                    _unregister_client_fd(client_fd);
                }
            }
        }
    }
}

void MjpegHttpSink::_handle_client(int client_fd)
{
    HttpRequest request;
    if (m_running.load(std::memory_order_acquire) &&
        read_http_request(client_fd, request, m_running)) {
        if (request.path == "/ws") {
            if (request.method != "GET") {
                _serve_simple_response(
                    client_fd, 405, "Method Not Allowed", "text/plain", "Method Not Allowed\n");
            } else {
                _serve_ws(client_fd, request.headers, request.version, request.extra_bytes);
            }
        } else if (request.method != "GET" && request.method != "HEAD") {
            _serve_simple_response(
                client_fd, 405, "Method Not Allowed", "text/plain", "Method Not Allowed\n");
        } else {
            const bool head_only = (request.method == "HEAD");
            if (request.path == "/" || request.path == "/index.html") {
                _serve_index(client_fd, head_only);
            } else if (request.path == "/health") {
                _serve_health(client_fd, head_only);
            } else if (request.path == "/snapshot.jpg") {
                _serve_snapshot(client_fd, head_only);
            } else {
                _serve_simple_response(
                    client_fd, 404, "Not Found", "text/plain", "Not Found\n", head_only);
            }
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
                                           const std::string &body,
                                           bool head_only,
                                           const std::string &extra_headers) const
{
    std::ostringstream oss;
    oss << "HTTP/1.1 " << status_code << ' ' << status_text << "\r\n"
        << "Content-Type: " << content_type << "\r\n"
        << "Content-Length: " << body.size() << "\r\n"
        << "Cache-Control: no-store\r\n"
        << extra_headers
        << "Connection: close\r\n\r\n";
    if (!head_only) {
        oss << body;
    }
    const std::string response = oss.str();
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(m_config.http_send_timeout_ms);
    (void)send_all_with_deadline(
        client_fd, -1, response.data(), response.size(), deadline, m_running);
}

void MjpegHttpSink::_serve_index(int client_fd, bool head_only) const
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
const wsUrl = (location.protocol === 'https:' ? 'wss:' : 'ws:') + '//' + location.host + '/ws';
let stopped = false;
let ws = null;
let reconnectTimer = null;
let activeConnId = 0;
let currentUrl = null;
let pendingUrl = null;
let pendingSeq = null;
let decoding = false;
const queue = [];

function revokeUrl(url) {
  if (url) {
    URL.revokeObjectURL(url);
  }
}

function resetMedia() {
  queue.length = 0;
  decoding = false;
  pendingSeq = null;
  revokeUrl(pendingUrl);
  pendingUrl = null;
  revokeUrl(currentUrl);
  currentUrl = null;
  stream.hidden = true;
  stream.removeAttribute('src');
}

function sendAck(connId, seq) {
  if (stopped || connId !== activeConnId || !ws || ws.readyState !== WebSocket.OPEN) {
    return;
  }
  ws.send('{"ack":' + seq.toString() + '}');
}

function pumpDecode(connId) {
  if (stopped || connId !== activeConnId || decoding || queue.length === 0) {
    return;
  }
  const next = queue.shift();
  decoding = true;
  pendingSeq = next.seq;
  pendingUrl = URL.createObjectURL(next.blob);
  stream.src = pendingUrl;
}

stream.onload = () => {
  const connId = activeConnId;
  if (stopped || !decoding || !pendingUrl || stream.src !== pendingUrl) {
    return;
  }
  const seq = pendingSeq;
  const loadedUrl = pendingUrl;
  pendingSeq = null;
  pendingUrl = null;
  decoding = false;
  revokeUrl(currentUrl);
  currentUrl = loadedUrl;
  stream.hidden = false;
  status.textContent = 'Live';
  if (seq !== null) {
    sendAck(connId, seq);
  }
  pumpDecode(connId);
};

stream.onerror = () => {
  const connId = activeConnId;
  if (stopped || !decoding || !pendingUrl || stream.src !== pendingUrl) {
    return;
  }
  const seq = pendingSeq;
  const failedUrl = pendingUrl;
  pendingSeq = null;
  pendingUrl = null;
  decoding = false;
  revokeUrl(failedUrl);
  if (!currentUrl) {
    stream.hidden = true;
    stream.removeAttribute('src');
  }
  if (seq !== null) {
    sendAck(connId, seq);
  }
  pumpDecode(connId);
};

function scheduleReconnect() {
  if (stopped || reconnectTimer !== null) {
    return;
  }
  reconnectTimer = setTimeout(() => {
    reconnectTimer = null;
    connect();
  }, interval);
}

function handleDisconnect(connId) {
  if (stopped || connId !== activeConnId) {
    return;
  }
  activeConnId++;
  if (ws) {
    const oldWs = ws;
    ws = null;
    oldWs.onopen = oldWs.onmessage = oldWs.onerror = oldWs.onclose = null;
    try {
      if (oldWs.readyState === WebSocket.OPEN || oldWs.readyState === WebSocket.CONNECTING) {
        oldWs.close();
      }
    } catch (_) {}
  }
  resetMedia();
  status.textContent = 'Disconnected — reconnecting';
  scheduleReconnect();
}

function connect() {
  if (stopped) {
    return;
  }
  if (reconnectTimer !== null) {
    clearTimeout(reconnectTimer);
    reconnectTimer = null;
  }
  if (ws) {
    const oldWs = ws;
    ws = null;
    oldWs.onopen = oldWs.onmessage = oldWs.onerror = oldWs.onclose = null;
    try {
      oldWs.close();
    } catch (_) {}
  }
  const connId = ++activeConnId;
  resetMedia();
  const sock = new WebSocket(wsUrl);
  sock.binaryType = 'arraybuffer';
  ws = sock;

  sock.onopen = () => {
    if (stopped || connId !== activeConnId) {
      try {
        sock.close();
      } catch (_) {}
      return;
    }
    status.textContent = 'Connecting';
  };

  sock.onmessage = (event) => {
    if (stopped || connId !== activeConnId) {
      return;
    }
    if (!(event.data instanceof ArrayBuffer) || event.data.byteLength < 8) {
      return;
    }
    const view = new DataView(event.data);
    const seq = view.getBigUint64(0, false);
    const blob = new Blob([new Uint8Array(event.data, 8)], {type: 'image/jpeg'});
    queue.push({seq, blob});
    pumpDecode(connId);
  };

  sock.onerror = () => {
    handleDisconnect(connId);
  };

  sock.onclose = () => {
    handleDisconnect(connId);
  };
}

window.addEventListener('pagehide', () => {
  stopped = true;
  if (reconnectTimer !== null) {
    clearTimeout(reconnectTimer);
    reconnectTimer = null;
  }
  activeConnId++;
  resetMedia();
  if (ws) {
    const sock = ws;
    ws = null;
    sock.onopen = sock.onmessage = sock.onerror = sock.onclose = null;
    try {
      sock.close(1000, 'pagehide');
    } catch (_) {}
  }
});

connect();
</script></body></html>
)HTML";
    _serve_simple_response(client_fd, 200, "OK", "text/html; charset=utf-8", html, head_only);
}

void MjpegHttpSink::_serve_health(int client_fd, bool head_only) const
{
    double fps = 0.0;
    {
        std::lock_guard<std::mutex> lock(m_frame_mutex);
        fps = m_last_fps;
    }

    char fps_buf[64];
    std::snprintf(fps_buf, sizeof(fps_buf), "%.2f", fps);

    std::ostringstream oss;
    oss << "{\"frames_presented\":" << m_frames_presented.load(std::memory_order_relaxed)
        << ",\"jpeg_encoded_count\":" << m_jpeg_encoded_count.load(std::memory_order_relaxed)
        << ",\"active_clients\":" << m_active_ws_clients.load(std::memory_order_acquire)
        << ",\"send_queue_size\":" << m_config.http_send_queue_size
        << ",\"frames_dropped\":" << m_frames_dropped.load(std::memory_order_relaxed)
        << ",\"session_id\":\"" << m_session_id << "\""
        << ",\"fps\":" << fps_buf
        << "}\n";
    _serve_simple_response(client_fd, 200, "OK", "application/json", oss.str(), head_only);
}

void MjpegHttpSink::_serve_snapshot(int client_fd, bool head_only)
{
    std::shared_ptr<const std::vector<uint8_t>> jpeg;
    {
        std::unique_lock<std::mutex> lock(m_frame_mutex);
        const bool have_warm_cache =
            !m_frame_cache.empty() && m_frame_cache.back().jpeg &&
            !m_frame_cache.back().jpeg->empty() &&
            (m_active_ws_clients.load(std::memory_order_acquire) > 0 ||
             m_config.http_keep_latest_snapshot);

        if (have_warm_cache) {
            jpeg = m_frame_cache.back().jpeg;
        } else {
            AtomicCounterScope pending_guard(m_pending_snapshots);
            const uint64_t initial_seq = m_jpeg_seq;
            if (m_config.http_snapshot_wait_ms > 0) {
                m_frame_cv.wait_for(
                    lock,
                    std::chrono::milliseconds(m_config.http_snapshot_wait_ms),
                    [&]() {
                        return !m_running.load(std::memory_order_acquire) ||
                               (m_jpeg_seq > initial_seq && !m_frame_cache.empty() &&
                                m_frame_cache.back().jpeg &&
                                !m_frame_cache.back().jpeg->empty());
                    });
            }
            if (!m_frame_cache.empty()) {
                jpeg = m_frame_cache.back().jpeg;
            }
        }
    }

    if (!jpeg || jpeg->empty()) {
        _serve_simple_response(
            client_fd,
            503,
            "Service Unavailable",
            "text/plain",
            "No frame available yet\n",
            head_only);
        return;
    }

    std::ostringstream hdr;
    hdr << "HTTP/1.1 200 OK\r\n"
        << "Content-Type: image/jpeg\r\n"
        << "Content-Length: " << jpeg->size() << "\r\n"
        << "Cache-Control: no-store\r\n"
        << "Connection: close\r\n\r\n";
    const std::string header_str = hdr.str();
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(m_config.http_send_timeout_ms);
    if (!send_all_with_deadline(
            client_fd, -1, header_str.data(), header_str.size(), deadline, m_running)) {
        return;
    }
    if (!head_only) {
        (void)send_all_with_deadline(
            client_fd, -1, jpeg->data(), jpeg->size(), deadline, m_running);
    }
}

void MjpegHttpSink::_serve_ws(int client_fd,
                              const std::map<std::string, std::string> &headers,
                              const std::string &http_version,
                              const std::vector<uint8_t> &extra_bytes)
{
    const auto upgrade_it = headers.find("upgrade");
    const auto connection_it = headers.find("connection");
    if (upgrade_it == headers.end() || connection_it == headers.end() ||
        !header_contains_token(upgrade_it->second, "websocket") ||
        !header_contains_token(connection_it->second, "upgrade")) {
        _serve_simple_response(
            client_fd,
            426,
            "Upgrade Required",
            "text/plain",
            "WebSocket upgrade required\n",
            false,
            "Upgrade: websocket\r\nConnection: Upgrade\r\n");
        return;
    }

    if (http_version != "HTTP/1.1") {
        _serve_simple_response(
            client_fd,
            426,
            "Upgrade Required",
            "text/plain",
            "HTTP/1.1 required for WebSocket upgrade\n",
            false,
            "Upgrade: websocket\r\nConnection: Upgrade\r\n");
        return;
    }

    const auto version_it = headers.find("sec-websocket-version");
    if (version_it == headers.end()) {
        _serve_simple_response(
            client_fd,
            400,
            "Bad Request",
            "text/plain",
            "Missing Sec-WebSocket-Version header\n");
        return;
    }
    if (trim_ascii(version_it->second) != "13") {
        _serve_simple_response(
            client_fd,
            426,
            "Upgrade Required",
            "text/plain",
            "Unsupported Sec-WebSocket-Version\n",
            false,
            "Sec-WebSocket-Version: 13\r\n");
        return;
    }

    const auto key_it = headers.find("sec-websocket-key");
    if (key_it == headers.end() || !is_valid_ws_key(trim_ascii(key_it->second))) {
        _serve_simple_response(
            client_fd,
            400,
            "Bad Request",
            "text/plain",
            "Invalid or missing Sec-WebSocket-Key header\n");
        return;
    }

    if (!_try_acquire_ws_slot()) {
        _serve_simple_response(
            client_fd,
            503,
            "Service Unavailable",
            "text/plain",
            "Too many WebSocket clients\n");
        return;
    }

    struct WsSlotGuard {
        MjpegHttpSink *sink;
        ~WsSlotGuard() noexcept
        {
            sink->_release_ws_slot();
        }
    } slot_guard{this};

    int client_wakeup_pipe[2] = {-1, -1};
    if (::pipe2(client_wakeup_pipe, O_NONBLOCK | O_CLOEXEC) != 0) {
        _serve_simple_response(
            client_fd,
            503,
            "Service Unavailable",
            "text/plain",
            "Failed to allocate client wakeup pipe\n");
        return;
    }

    _register_ws_wakeup_fd(client_wakeup_pipe[1]);
    struct WsWakeupGuard {
        MjpegHttpSink *sink;
        int (&pipe_fds)[2];
        ~WsWakeupGuard() noexcept
        {
            sink->_unregister_ws_wakeup_fd(pipe_fds[1]);
            if (pipe_fds[0] >= 0) {
                (void)::close(pipe_fds[0]);
                pipe_fds[0] = -1;
            }
            if (pipe_fds[1] >= 0) {
                (void)::close(pipe_fds[1]);
                pipe_fds[1] = -1;
            }
        }
    } wakeup_guard{this, client_wakeup_pipe};

    const std::string accept_key = compute_ws_accept(trim_ascii(key_it->second));
    std::ostringstream handshake;
    handshake << "HTTP/1.1 101 Switching Protocols\r\n"
              << "Upgrade: websocket\r\n"
              << "Connection: Upgrade\r\n"
              << "Sec-WebSocket-Accept: " << accept_key << "\r\n\r\n";
    const std::string handshake_str = handshake.str();
    const auto handshake_deadline = std::chrono::steady_clock::now() +
                                    std::chrono::milliseconds(m_config.http_send_timeout_ms);
    if (!send_all_with_deadline(
            client_fd,
            client_wakeup_pipe[0],
            handshake_str.data(),
            handshake_str.size(),
            handshake_deadline,
            m_running)) {
        return;
    }

    const size_t max_credits = static_cast<size_t>(std::max(1, m_config.http_send_queue_size));
    size_t credits = max_credits;
    uint64_t last_sent_seq = 0;
    uint64_t last_acked_seq = 0;
    std::deque<uint64_t> in_flight_seqs;

    std::vector<uint8_t> rx_buf = extra_bytes;
    bool in_fragmented_msg = false;
    uint8_t fragmented_opcode = 0;
    std::vector<uint8_t> fragmented_payload;

    const auto ping_interval =
        std::chrono::milliseconds(std::max(1000, m_config.http_send_timeout_ms));
    const auto liveness_timeout =
        std::chrono::milliseconds(std::max(2000, 2 * m_config.http_send_timeout_ms));
    auto last_peer_activity = std::chrono::steady_clock::now();
    bool ping_outstanding = false;

    auto process_rx_frames = [&]() -> bool {
        while (true) {
            auto frame = try_parse_client_ws_frame(rx_buf);
            if (frame.status == WsFrameParseResult::Status::NeedMore) {
                if (rx_buf.size() > kMaxWsClientPayloadBytes + 14u) {
                    send_ws_close_code(client_fd, 1009u, m_running);
                    return false;
                }
                return true;
            }
            if (frame.status == WsFrameParseResult::Status::ProtocolError) {
                send_ws_close_code(client_fd, 1002u, m_running);
                return false;
            }
            if (frame.status == WsFrameParseResult::Status::MessageTooBig) {
                send_ws_close_code(client_fd, 1009u, m_running);
                return false;
            }

            if (frame.opcode == kWsOpcodeClose) {
                const auto close_deadline =
                    std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
                const size_t echo_len = (frame.payload.size() >= 2u) ? 2u : 0u;
                (void)send_ws_control_frame(
                    client_fd,
                    -1,
                    kWsOpcodeClose,
                    echo_len > 0u ? frame.payload.data() : nullptr,
                    echo_len,
                    close_deadline,
                    m_running);
                return false;
            }
            if (frame.opcode == kWsOpcodePing) {
                last_peer_activity = std::chrono::steady_clock::now();
                ping_outstanding = false;
                const auto pong_deadline =
                    std::chrono::steady_clock::now() +
                    std::chrono::milliseconds(m_config.http_send_timeout_ms);
                if (!send_ws_control_frame(
                        client_fd,
                        client_wakeup_pipe[0],
                        kWsOpcodePong,
                        frame.payload.empty() ? nullptr : frame.payload.data(),
                        frame.payload.size(),
                        pong_deadline,
                        m_running)) {
                    return false;
                }
                continue;
            }
            if (frame.opcode == kWsOpcodePong) {
                last_peer_activity = std::chrono::steady_clock::now();
                ping_outstanding = false;
                continue;
            }

            // Data frames (Cont / Text / Binary).
            uint8_t msg_opcode = frame.opcode;
            std::vector<uint8_t> complete_payload;
            if (frame.opcode == kWsOpcodeCont) {
                if (!in_fragmented_msg) {
                    send_ws_close_code(client_fd, 1002u, m_running);
                    return false;
                }
                if (fragmented_payload.size() + frame.payload.size() > kMaxWsClientPayloadBytes) {
                    send_ws_close_code(client_fd, 1009u, m_running);
                    return false;
                }
                fragmented_payload.insert(
                    fragmented_payload.end(), frame.payload.begin(), frame.payload.end());
                if (!frame.fin) {
                    continue;
                }
                msg_opcode = fragmented_opcode;
                complete_payload.swap(fragmented_payload);
                in_fragmented_msg = false;
                fragmented_opcode = 0;
            } else {
                if (in_fragmented_msg) {
                    send_ws_close_code(client_fd, 1002u, m_running);
                    return false;
                }
                if (!frame.fin) {
                    in_fragmented_msg = true;
                    fragmented_opcode = frame.opcode;
                    fragmented_payload = std::move(frame.payload);
                    continue;
                }
                complete_payload = std::move(frame.payload);
            }

            if (msg_opcode == kWsOpcodeText) {
                uint64_t ack_seq = 0;
                if (parse_ack_seq(complete_payload, ack_seq) &&
                    ack_seq > last_acked_seq &&
                    ack_seq <= last_sent_seq &&
                    std::binary_search(in_flight_seqs.begin(), in_flight_seqs.end(), ack_seq)) {
                    while (!in_flight_seqs.empty() && in_flight_seqs.front() <= ack_seq) {
                        in_flight_seqs.pop_front();
                        ++credits;
                    }
                    last_acked_seq = ack_seq;
                    last_peer_activity = std::chrono::steady_clock::now();
                    ping_outstanding = false;
                }
            }
        }
    };

    auto drain_incoming = [&]() -> bool {
        uint8_t buf[2048];
        while (true) {
            const ssize_t n = ::recv(client_fd, buf, sizeof(buf), 0);
            if (n > 0) {
                rx_buf.insert(rx_buf.end(), buf, buf + n);
                if (!process_rx_frames()) {
                    return false;
                }
                continue;
            }
            if (n == 0) {
                return false;
            }
            if (errno == EINTR) {
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                return true;
            }
            return false;
        }
    };

    // Process any client frames that arrived pipelined right after the HTTP Upgrade headers.
    if (!rx_buf.empty() && !process_rx_frames()) {
        return;
    }

    while (m_running.load(std::memory_order_acquire)) {
        // 1. Deliver available cached frames while client has credit.
        while (credits > 0u && m_running.load(std::memory_order_acquire)) {
            // Non-blocking check for incoming Close/FIN/ACK before each send.
            pollfd quick{};
            quick.fd = client_fd;
            quick.events = POLLIN | POLLRDHUP;
            const int qrc = ::poll(&quick, 1, 0);
            if (qrc < 0 && errno != EINTR) {
                return;
            }
            if (qrc > 0) {
                if ((quick.revents & POLLIN) != 0) {
                    if (!drain_incoming()) {
                        return;
                    }
                }
                if ((quick.revents & (POLLERR | POLLHUP | POLLRDHUP | POLLNVAL)) != 0) {
                    return;
                }
            }

            uint64_t next_seq = 0;
            std::shared_ptr<const std::vector<uint8_t>> next_jpeg;
            {
                std::lock_guard<std::mutex> lock(m_frame_mutex);
                for (auto &entry : m_frame_cache) {
                    if (entry.seq > last_sent_seq && entry.jpeg && !entry.jpeg->empty()) {
                        next_seq = entry.seq;
                        next_jpeg = entry.jpeg;
                        entry.delivered = true;
                        break;
                    }
                }
            }

            if (!next_jpeg) {
                break;
            }

            const auto send_deadline = std::chrono::steady_clock::now() +
                                       std::chrono::milliseconds(m_config.http_send_timeout_ms);
            if (!send_ws_binary_video_frame(
                    client_fd,
                    client_wakeup_pipe[0],
                    next_seq,
                    next_jpeg->data(),
                    next_jpeg->size(),
                    send_deadline,
                    m_running)) {
                return;
            }

            last_sent_seq = next_seq;
            in_flight_seqs.push_back(next_seq);
            --credits;
        }

        if (!m_running.load(std::memory_order_acquire)) {
            break;
        }

        // 2. Enforce Ping/Pong liveness timeouts for idle or silently stalled peers.
        const auto now = std::chrono::steady_clock::now();
        const auto silence = now - last_peer_activity;
        if (ping_outstanding && silence >= liveness_timeout) {
            send_ws_close_code(client_fd, 1001u, m_running);
            return;
        }
        if (!ping_outstanding && silence >= ping_interval) {
            static constexpr uint8_t kPingPayload[4] = {'p', 'i', 'n', 'g'};
            const auto ping_deadline =
                now + std::chrono::milliseconds(std::min(m_config.http_send_timeout_ms, 500));
            if (!send_ws_control_frame(
                    client_fd,
                    client_wakeup_pipe[0],
                    kWsOpcodePing,
                    kPingPayload,
                    sizeof(kPingPayload),
                    ping_deadline,
                    m_running)) {
                return;
            }
            ping_outstanding = true;
        }

        // 3. Sleep in poll() until client traffic, disconnect, new frame wakeup, or next liveness tick.
        const auto next_timer = last_peer_activity + (ping_outstanding ? liveness_timeout : ping_interval);
        const auto after_ping = std::chrono::steady_clock::now();
        int poll_timeout_ms = 1;
        if (next_timer > after_ping) {
            const auto diff_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(next_timer - after_ping)
                    .count();
            poll_timeout_ms = std::max(1, static_cast<int>(std::min<int64_t>(diff_ms + 1, 60000)));
        }

        pollfd pfds[2];
        pfds[0].fd = client_fd;
        pfds[0].events = POLLIN | POLLRDHUP;
        pfds[0].revents = 0;
        pfds[1].fd = client_wakeup_pipe[0];
        pfds[1].events = POLLIN;
        pfds[1].revents = 0;

        const int ready = ::poll(pfds, 2, poll_timeout_ms);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            return;
        }

        if ((pfds[1].revents & POLLIN) != 0) {
            uint8_t drain[32];
            while (::read(client_wakeup_pipe[0], drain, sizeof(drain)) > 0) {
            }
            if (!m_running.load(std::memory_order_acquire)) {
                break;
            }
        }

        if ((pfds[0].revents & POLLIN) != 0) {
            if (!drain_incoming()) {
                return;
            }
        }

        if ((pfds[0].revents & (POLLERR | POLLHUP | POLLRDHUP | POLLNVAL)) != 0) {
            return;
        }
    }
}

} // namespace redoxi_works::video_viewer
