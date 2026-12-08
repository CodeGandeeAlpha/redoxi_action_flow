#pragma once

#include "redoxi_basic_cpp/visibility_control.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <type_traits>

#include <boost/uuid/uuid.hpp>

namespace redoxi_works::perf
{

/**
 * @brief Convert a 16-byte array to a canonical UUID byte array.
 * @param arr Input 16-byte array.
 * @return Copy of the 16-byte array.
 */
inline std::array<uint8_t, 16> to_uuid_array(const std::array<uint8_t, 16> &arr) noexcept
{
    return arr;
}

/**
 * @brief Convert a Boost UUID to a canonical 16-byte array.
 * @param uuid Input Boost UUID.
 * @return 16-byte array containing the UUID bytes.
 */
inline std::array<uint8_t, 16> to_uuid_array(const boost::uuids::uuid &uuid) noexcept
{
    std::array<uint8_t, 16> out{};
    std::copy(uuid.begin(), uuid.end(), out.begin());
    return out;
}

/**
 * @brief Copy a C-string into a fixed-size character buffer safely.
 * @tparam N Destination buffer capacity including null terminator.
 * @param dst Destination fixed-size array.
 * @param src Source string (may be nullptr).
 * @param fallback Value to write when @p src is nullptr or empty.
 */
template <std::size_t N>
inline void copy_fixed_str(char (&dst)[N], const char *src, const char *fallback = "") noexcept
{
    static_assert(N > 0, "Fixed string capacity must be positive");
    const char *effective = (src && src[0] != '\0') ? src : (fallback ? fallback : "");
    std::size_t i = 0;
    for (; i + 1 < N && effective[i] != '\0'; ++i) {
        dst[i] = effective[i];
    }
    dst[i] = '\0';
}

/**
 * @brief Copy a string_view into a fixed-size character buffer safely.
 * @tparam N Destination buffer capacity including null terminator.
 * @param dst Destination fixed-size array.
 * @param src Source string view.
 * @param fallback Value to write when @p src is empty.
 */
template <std::size_t N>
inline void copy_fixed_str(char (&dst)[N], std::string_view src, const char *fallback = "") noexcept
{
    static_assert(N > 0, "Fixed string capacity must be positive");
    if (src.empty()) {
        copy_fixed_str(dst, nullptr, fallback);
        return;
    }
    const std::size_t len = std::min(src.size(), N - 1);
    for (std::size_t i = 0; i < len; ++i) {
        dst[i] = src[i];
    }
    dst[len] = '\0';
}

/**
 * @brief Sanitize a ROS node name into a fixed-size filename-safe character buffer.
 *
 * Leading slashes are stripped. ASCII alphanumeric characters and `_`, `-`, `.`
 * are preserved; all other characters are replaced with `_`.
 *
 * @tparam N Destination buffer capacity including null terminator.
 * @param src Source node name string view.
 * @param dst Destination fixed-size array.
 * @param fallback Value to write when @p src is empty after stripping leading slashes.
 */
template <std::size_t N>
inline void sanitize_node_name(std::string_view src, char (&dst)[N], const char *fallback = "") noexcept
{
    static_assert(N > 0, "Fixed string capacity must be positive");
    while (!src.empty() && src.front() == '/') {
        src.remove_prefix(1);
    }
    if (src.empty()) {
        copy_fixed_str(dst, nullptr, fallback);
        return;
    }
    std::size_t out_idx = 0;
    for (std::size_t i = 0; i < src.size() && out_idx + 1 < N; ++i) {
        const unsigned char c = static_cast<unsigned char>(src[i]);
        const bool is_alnum = (c >= '0' && c <= '9') ||
                              (c >= 'A' && c <= 'Z') ||
                              (c >= 'a' && c <= 'z');
        if (is_alnum || c == '_' || c == '-' || c == '.') {
            dst[out_idx++] = static_cast<char>(c);
        } else {
            dst[out_idx++] = '_';
        }
    }
    dst[out_idx] = '\0';
}

/**
 * @brief Thread-local profiling context inherited by nested events and scopes.
 */
struct PerfContext {
    char node[48] = {};
    char peer[48] = "-";
    std::array<uint8_t, 16> msg_uuid{};
    std::array<uint8_t, 16> source_task_id{};
    int64_t frame_num = -1;
    std::array<uint8_t, 16> goal_uuid{};
};

/**
 * @brief Single recorded profiling event with fixed-size metadata fields.
 */
struct PerfEvent {
    int64_t ts_mono_ns = 0;
    int64_t dur_ns = 0;
    uint32_t tid = 0;
    char node[48] = {};
    char stage[48] = {};
    char peer[48] = "-";
    std::array<uint8_t, 16> msg_uuid{};
    std::array<uint8_t, 16> source_task_id{};
    int64_t frame_num = -1;
    std::array<uint8_t, 16> goal_uuid{};
    int64_t extra = 0;
};

/**
 * @brief Aggregated statistics for idle `_step()` polling iterations.
 */
struct IdleStepStats {
    uint64_t count = 0;
    int64_t sum_ns = 0;
    int64_t min_ns = std::numeric_limits<int64_t>::max();
    int64_t max_ns = 0;
};

/**
 * @brief Low-overhead thread-safe performance profiler for ROS 2 pipeline nodes.
 *
 * Events are buffered per-thread in pre-reserved thread-local vectors and merged
 * into a shared registry on thread exit or flush, avoiding disk/stdout I/O on
 * the hot path.
 */
class REDOXI_BASIC_CPP_PUBLIC PerfProfiler
{
  public:
    /**
     * @brief Get current monotonic timestamp in nanoseconds (`CLOCK_MONOTONIC`).
     * @return Monotonic timestamp in nanoseconds.
     */
    static int64_t now_ns() noexcept
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }

    /**
     * @brief Get OS thread ID (`SYS_gettid`) cached per thread.
     * @return Calling thread's kernel thread ID.
     */
    static uint32_t current_tid() noexcept;

    /**
     * @brief Set the process-wide fallback ROS node name used when no thread-local node override is active.
     * @param node_name Node name string (leading slashes are stripped).
     */
    static void set_process_node(const char *node_name) noexcept;

    /**
     * @brief Set the process-wide fallback ROS node name from a string view.
     * @param node_name Node name string view.
     */
    static void set_process_node(std::string_view node_name) noexcept;

    /**
     * @brief Set or clear the calling thread's per-node override (`PerfContext::node`).
     * @param node_name Node name string (leading slashes are stripped; nullptr or empty clears override).
     */
    static void set_thread_node(const char *node_name) noexcept;

    /**
     * @brief Set or clear the calling thread's per-node override from a string view.
     * @param node_name Node name string view (empty clears override).
     */
    static void set_thread_node(std::string_view node_name) noexcept;

    /**
     * @brief Resolve the active node name for the calling thread.
     *
     * Returns the thread-local @ref PerfContext::node override when non-empty,
     * otherwise falls back to the process-wide node name set via @ref set_process_node.
     *
     * @return Null-terminated active node name, or empty string if neither is set.
     */
    static const char *active_node_name() noexcept;

    /**
     * @brief Read the active thread-local profiling context.
     * @return Reference to the calling thread's active PerfContext.
     */
    static const PerfContext &current_context() noexcept;

    /**
     * @brief Replace the calling thread's active profiling context.
     * @param ctx New context to activate.
     */
    static void set_thread_context(const PerfContext &ctx) noexcept;

    /**
     * @brief Record a fully populated PerfEvent into the thread-local buffer.
     * @param event Event to record (tid and node are filled if unset).
     */
    static void record_raw_event(const PerfEvent &event) noexcept;

    /**
     * @brief Record an event inheriting the active thread-local PerfContext.
     * @param stage Stage or handoff identifier.
     * @param dur_ns Event duration in nanoseconds (0 for point events).
     * @param extra Auxiliary numeric value (e.g. retry count, queue size, bytes).
     */
    static void record_event(const char *stage,
                             int64_t dur_ns = 0,
                             int64_t extra = 0) noexcept;

    /**
     * @brief Record an event with an explicit timestamp and optional peer override.
     * @param stage Stage or handoff identifier.
     * @param ts_mono_ns Monotonic start timestamp in nanoseconds.
     * @param dur_ns Event duration in nanoseconds.
     * @param peer Peer/port disambiguator (nullptr or empty inherits context peer).
     * @param extra Auxiliary numeric value.
     */
    static void record_event_explicit(const char *stage,
                                      int64_t ts_mono_ns,
                                      int64_t dur_ns,
                                      const char *peer = nullptr,
                                      int64_t extra = 0) noexcept;

    /**
     * @brief Record an event with explicit metadata fields.
     * @param stage Stage or handoff identifier.
     * @param peer Peer/port disambiguator (nullptr or empty uses "-").
     * @param ts_mono_ns Monotonic start timestamp in nanoseconds.
     * @param dur_ns Event duration in nanoseconds.
     * @param msg_uuid Per-hop message UUID (16 bytes).
     * @param source_task_id End-to-end source task UUID (16 bytes).
     * @param frame_num Frame sequence number (-1 if unset).
     * @param goal_uuid ROS action goal UUID (16 bytes, all zero if unset).
     * @param extra Auxiliary numeric value.
     */
    static void record_event_with_meta(const char *stage,
                                       const char *peer,
                                       int64_t ts_mono_ns,
                                       int64_t dur_ns,
                                       const std::array<uint8_t, 16> &msg_uuid,
                                       const std::array<uint8_t, 16> &source_task_id,
                                       int64_t frame_num,
                                       const std::array<uint8_t, 16> &goal_uuid = {},
                                       int64_t extra = 0) noexcept;

    /**
     * @brief Accumulate an idle `_step()` polling duration for the active node without emitting a per-poll TSV row.
     * @param dur_ns Duration of the idle poll in nanoseconds.
     */
    static void record_idle_step(int64_t dur_ns) noexcept;

    /**
     * @brief Flush buffered events and per-node summaries to `<node>_pid<pid>.tsv` and `_summary.json`.
     *
     * Emits one TSV and JSON summary per distinct observed node using atomic temporary-file
     * replacement. Repeated calls (e.g., as multiple composed nodes stop or during `atexit`)
     * accumulate any newly recorded events or idle steps and atomically rewrite affected node
     * snapshots, while returning false when no new data has arrived since the previous flush.
     *
     * Output directory defaults to `/tmp/rdx_perf` unless `RDX_PERF_OUTPUT_DIR` is set.
     * @return true if one or more snapshot files were written during this call, false if unchanged.
     */
    static bool flush() noexcept;

    /**
     * @brief Reset all buffered events, flushed snapshots, and idle statistics (for unit tests).
     * @param clear_node Whether to also clear the process node name and calling thread's node override.
     */
    static void reset_for_testing(bool clear_node = false) noexcept;

    /**
     * @brief Build the output file base name (`<active_node_or_proc>_pid<pid>`) for the calling thread.
     * @return Output base name without extension.
     */
    static std::string get_output_basename();

    /**
     * @brief Build the output file base name (`<node>_pid<pid>`) for an explicit node name.
     * @param node_name Logical node name (sanitized; empty falls back to active/process node).
     * @return Output base name without extension.
     */
    static std::string get_output_basename(std::string_view node_name);
};

/**
 * @brief RAII guard that activates a thread-local per-node override and restores the prior node on exit.
 *
 * Overrides @ref PerfContext::node for the calling thread while preserving all other
 * context fields (peer, UUIDs, frame number). When constructed with a null, empty, or
 * slash-only name, the previous thread-local node override is kept unchanged.
 */
class REDOXI_BASIC_CPP_PUBLIC PerfNodeScope
{
  public:
    /**
     * @brief Activate a thread-local node override from a C-string.
     * @param node_name Node name string (leading slashes are stripped; nullptr or empty keeps prior node).
     */
    explicit PerfNodeScope(const char *node_name) noexcept
        : PerfNodeScope(node_name != nullptr ? std::string_view(node_name) : std::string_view{})
    {
    }

    /**
     * @brief Activate a thread-local node override from a string view.
     * @param node_name Node name string view (empty keeps prior node).
     */
    explicit PerfNodeScope(std::string_view node_name) noexcept
    {
        copy_fixed_str(m_prev_node, PerfProfiler::current_context().node, "");
        char sanitized[48] = {};
        sanitize_node_name(node_name, sanitized, "");
        if (sanitized[0] != '\0') {
            PerfProfiler::set_thread_node(sanitized);
        }
    }

    /**
     * @brief Activate a thread-local node override from a std::string.
     * @param node_name Node name string (empty keeps prior node).
     */
    explicit PerfNodeScope(const std::string &node_name) noexcept
        : PerfNodeScope(std::string_view(node_name))
    {
    }

    ~PerfNodeScope() noexcept
    {
        PerfProfiler::set_thread_node(m_prev_node);
    }

    PerfNodeScope(const PerfNodeScope &) = delete;
    PerfNodeScope &operator=(const PerfNodeScope &) = delete;
    PerfNodeScope(PerfNodeScope &&) = delete;
    PerfNodeScope &operator=(PerfNodeScope &&) = delete;

  private:
    char m_prev_node[48] = {};
};

/**
 * @brief RAII guard that pushes a thread-local PerfContext and restores the prior context on exit.
 */
class REDOXI_BASIC_CPP_PUBLIC PerfContextScope
{
  public:
    /**
     * @brief Activate a complete PerfContext for the lifetime of this scope.
     *
     * If @p ctx.node is empty, the calling thread's existing node override is preserved.
     * @param ctx New context to activate.
     */
    explicit PerfContextScope(const PerfContext &ctx) noexcept
        : m_prev(PerfProfiler::current_context())
    {
        PerfContext next = ctx;
        if (next.node[0] == '\0') {
            copy_fixed_str(next.node, m_prev.node, "");
        } else {
            char sanitized[48] = {};
            sanitize_node_name(std::string_view(next.node), sanitized, "");
            copy_fixed_str(next.node, sanitized[0] != '\0' ? sanitized : m_prev.node, "");
        }
        PerfProfiler::set_thread_context(next);
    }

    /**
     * @brief Override only the peer field while inheriting all other context fields.
     * @param peer New peer/port identifier (nullptr or empty keeps existing peer).
     */
    explicit PerfContextScope(const char *peer) noexcept
        : m_prev(PerfProfiler::current_context())
    {
        PerfContext next = m_prev;
        if (peer && peer[0] != '\0') {
            copy_fixed_str(next.peer, peer, "-");
        }
        PerfProfiler::set_thread_context(next);
    }

    /**
     * @brief Override only the peer field from a std::string while inheriting all other context fields.
     * @param peer New peer/port identifier (empty keeps existing peer).
     */
    explicit PerfContextScope(const std::string &peer) noexcept
        : PerfContextScope(peer.empty() ? nullptr : peer.c_str())
    {
    }

    /**
     * @brief Update message correlation metadata while inheriting the current peer.
     * @param msg_uuid Per-hop message UUID.
     * @param source_task_id End-to-end source task UUID.
     * @param frame_num Frame sequence number.
     * @param goal_uuid ROS action goal UUID.
     */
    PerfContextScope(const std::array<uint8_t, 16> &msg_uuid,
                     const std::array<uint8_t, 16> &source_task_id,
                     int64_t frame_num,
                     const std::array<uint8_t, 16> &goal_uuid = {}) noexcept
        : m_prev(PerfProfiler::current_context())
    {
        PerfContext next = m_prev;
        next.msg_uuid = msg_uuid;
        next.source_task_id = source_task_id;
        next.frame_num = frame_num;
        next.goal_uuid = goal_uuid;
        PerfProfiler::set_thread_context(next);
    }

    /**
     * @brief Update peer and all message correlation metadata for this scope.
     * @param peer Peer/port identifier (nullptr or empty inherits existing peer).
     * @param msg_uuid Per-hop message UUID.
     * @param source_task_id End-to-end source task UUID.
     * @param frame_num Frame sequence number.
     * @param goal_uuid ROS action goal UUID.
     */
    PerfContextScope(const char *peer,
                     const std::array<uint8_t, 16> &msg_uuid,
                     const std::array<uint8_t, 16> &source_task_id,
                     int64_t frame_num,
                     const std::array<uint8_t, 16> &goal_uuid = {}) noexcept
        : m_prev(PerfProfiler::current_context())
    {
        PerfContext next = m_prev;
        if (peer && peer[0] != '\0') {
            copy_fixed_str(next.peer, peer, "-");
        }
        next.msg_uuid = msg_uuid;
        next.source_task_id = source_task_id;
        next.frame_num = frame_num;
        next.goal_uuid = goal_uuid;
        PerfProfiler::set_thread_context(next);
    }

    ~PerfContextScope() noexcept
    {
        PerfProfiler::set_thread_context(m_prev);
    }

    PerfContextScope(const PerfContextScope &) = delete;
    PerfContextScope &operator=(const PerfContextScope &) = delete;
    PerfContextScope(PerfContextScope &&) = delete;
    PerfContextScope &operator=(PerfContextScope &&) = delete;

  private:
    PerfContext m_prev;
};

/**
 * @brief RAII scope timer that measures duration from construction to destruction.
 */
class REDOXI_BASIC_CPP_PUBLIC PerfScope
{
  public:
    /**
     * @brief Start a timed scope inheriting the active thread-local PerfContext.
     * @param stage Stage identifier.
     */
    explicit PerfScope(const char *stage) noexcept
        : m_stage(stage)
        , m_start_ns(PerfProfiler::now_ns())
        , m_extra(0)
        , m_ctx(PerfProfiler::current_context())
    {
    }

    /**
     * @brief Start a timed scope with an auxiliary numeric value, inheriting active PerfContext.
     * @tparam IntT Integral type for @p extra.
     * @param stage Stage identifier.
     * @param extra Auxiliary numeric value.
     */
    template <typename IntT, std::enable_if_t<std::is_integral_v<IntT>, int> = 0>
    PerfScope(const char *stage, IntT extra) noexcept
        : m_stage(stage)
        , m_start_ns(PerfProfiler::now_ns())
        , m_extra(static_cast<int64_t>(extra))
        , m_ctx(PerfProfiler::current_context())
    {
    }

    /**
     * @brief Start a timed scope with an explicit peer override.
     * @param stage Stage identifier.
     * @param peer Peer/port disambiguator (nullptr or empty inherits context peer).
     * @param extra Auxiliary numeric value.
     */
    PerfScope(const char *stage, const char *peer, int64_t extra = 0) noexcept
        : m_stage(stage)
        , m_start_ns(PerfProfiler::now_ns())
        , m_extra(extra)
        , m_ctx(PerfProfiler::current_context())
    {
        if (peer && peer[0] != '\0') {
            copy_fixed_str(m_ctx.peer, peer, "-");
        }
    }

    /**
     * @brief Start a timed scope with an explicit std::string peer override.
     * @param stage Stage identifier.
     * @param peer Peer/port disambiguator (empty inherits context peer).
     * @param extra Auxiliary numeric value.
     */
    PerfScope(const char *stage, const std::string &peer, int64_t extra = 0) noexcept
        : PerfScope(stage, peer.empty() ? nullptr : peer.c_str(), extra)
    {
    }

    /**
     * @brief Start a timed scope with explicit peer and correlation metadata.
     * @param stage Stage identifier.
     * @param peer Peer/port disambiguator.
     * @param msg_uuid Per-hop message UUID.
     * @param source_task_id End-to-end source task UUID.
     * @param frame_num Frame sequence number.
     * @param goal_uuid ROS action goal UUID.
     * @param extra Auxiliary numeric value.
     */
    PerfScope(const char *stage,
              const char *peer,
              const std::array<uint8_t, 16> &msg_uuid,
              const std::array<uint8_t, 16> &source_task_id,
              int64_t frame_num,
              const std::array<uint8_t, 16> &goal_uuid = {},
              int64_t extra = 0) noexcept
        : m_stage(stage)
        , m_start_ns(PerfProfiler::now_ns())
        , m_extra(extra)
    {
        copy_fixed_str(m_ctx.node, PerfProfiler::current_context().node, "");
        copy_fixed_str(m_ctx.peer, peer, "-");
        m_ctx.msg_uuid = msg_uuid;
        m_ctx.source_task_id = source_task_id;
        m_ctx.frame_num = frame_num;
        m_ctx.goal_uuid = goal_uuid;
    }

    /**
     * @brief Update the auxiliary numeric field before scope exit.
     * @param extra New extra value.
     */
    void set_extra(int64_t extra) noexcept
    {
        m_extra = extra;
    }

    /**
     * @brief Update the peer field before scope exit.
     * @param peer New peer/port identifier.
     */
    void set_peer(const char *peer) noexcept
    {
        copy_fixed_str(m_ctx.peer, peer, "-");
    }

    /**
     * @brief Update the peer field from a std::string before scope exit.
     * @param peer New peer/port identifier.
     */
    void set_peer(const std::string &peer) noexcept
    {
        copy_fixed_str(m_ctx.peer, peer, "-");
    }

    /**
     * @brief Update the frame number before scope exit.
     * @param frame_num Frame sequence number.
     */
    void set_frame_num(int64_t frame_num) noexcept
    {
        m_ctx.frame_num = frame_num;
    }

    /**
     * @brief Update the goal UUID before scope exit.
     * @param goal_uuid ROS action goal UUID.
     */
    void set_goal_uuid(const std::array<uint8_t, 16> &goal_uuid) noexcept
    {
        m_ctx.goal_uuid = goal_uuid;
    }

    ~PerfScope() noexcept
    {
        const int64_t end_ns = PerfProfiler::now_ns();
        const int64_t dur_ns = end_ns >= m_start_ns ? (end_ns - m_start_ns) : 0;
        PerfEvent ev{};
        ev.ts_mono_ns = m_start_ns;
        ev.dur_ns = dur_ns;
        copy_fixed_str(ev.node, m_ctx.node, "");
        copy_fixed_str(ev.stage, m_stage, "-");
        copy_fixed_str(ev.peer, m_ctx.peer, "-");
        ev.msg_uuid = m_ctx.msg_uuid;
        ev.source_task_id = m_ctx.source_task_id;
        ev.frame_num = m_ctx.frame_num;
        ev.goal_uuid = m_ctx.goal_uuid;
        ev.extra = m_extra;
        PerfProfiler::record_raw_event(ev);
    }

    PerfScope(const PerfScope &) = delete;
    PerfScope &operator=(const PerfScope &) = delete;
    PerfScope(PerfScope &&) = delete;
    PerfScope &operator=(PerfScope &&) = delete;

  private:
    const char *m_stage;
    int64_t m_start_ns;
    int64_t m_extra;
    PerfContext m_ctx;
};

} // namespace redoxi_works::perf

#define RDX_PERF_DETAIL_CONCAT_IMPL(a, b) a##b
#define RDX_PERF_DETAIL_CONCAT(a, b) RDX_PERF_DETAIL_CONCAT_IMPL(a, b)

#ifdef RDX_ENABLE_PERF_PROFILE

#    define RDX_PERF_SET_NODE(node_name) \
        ::redoxi_works::perf::PerfProfiler::set_process_node(node_name)

#    define RDX_PERF_NODE_SCOPE(node_name) \
        ::redoxi_works::perf::PerfNodeScope RDX_PERF_DETAIL_CONCAT(_rdx_perf_node_scope_, __LINE__)(node_name)

#    define RDX_PERF_CTX_SCOPE(...) \
        ::redoxi_works::perf::PerfContextScope RDX_PERF_DETAIL_CONCAT(_rdx_perf_ctx_, __LINE__)(__VA_ARGS__)

#    define RDX_PERF_SCOPE(...) \
        ::redoxi_works::perf::PerfScope RDX_PERF_DETAIL_CONCAT(_rdx_perf_scope_, __LINE__)(__VA_ARGS__)

#    define RDX_PERF_SCOPE_META(...) \
        ::redoxi_works::perf::PerfScope RDX_PERF_DETAIL_CONCAT(_rdx_perf_scope_meta_, __LINE__)(__VA_ARGS__)

#    define RDX_PERF_SCOPE_NAMED(var_name, ...) \
        ::redoxi_works::perf::PerfScope var_name(__VA_ARGS__)

#    define RDX_PERF_SCOPE_SET_EXTRA(var_name, val) \
        (var_name).set_extra(val)

#    define RDX_PERF_SCOPE_SET_PEER(var_name, val) \
        (var_name).set_peer(val)

#    define RDX_PERF_SCOPE_SET_FRAME(var_name, val) \
        (var_name).set_frame_num(val)

#    define RDX_PERF_SCOPE_SET_GOAL(var_name, val) \
        (var_name).set_goal_uuid(val)

#    define RDX_PERF_EVENT(...) \
        ::redoxi_works::perf::PerfProfiler::record_event(__VA_ARGS__)

#    define RDX_PERF_EVENT_EXPLICIT(...) \
        ::redoxi_works::perf::PerfProfiler::record_event_explicit(__VA_ARGS__)

#    define RDX_PERF_EVENT_META(...) \
        ::redoxi_works::perf::PerfProfiler::record_event_with_meta(__VA_ARGS__)

#    define RDX_PERF_IDLE_STEP(dur_ns) \
        ::redoxi_works::perf::PerfProfiler::record_idle_step(dur_ns)

#    define RDX_PERF_FLUSH() \
        ((void)::redoxi_works::perf::PerfProfiler::flush())

#else

#    define RDX_PERF_SET_NODE(node_name) ((void)0)
#    define RDX_PERF_NODE_SCOPE(node_name) ((void)0)
#    define RDX_PERF_CTX_SCOPE(...) ((void)0)
#    define RDX_PERF_SCOPE(...) ((void)0)
#    define RDX_PERF_SCOPE_META(...) ((void)0)
#    define RDX_PERF_SCOPE_NAMED(var_name, ...) ((void)0)
#    define RDX_PERF_SCOPE_SET_EXTRA(var_name, val) ((void)0)
#    define RDX_PERF_SCOPE_SET_PEER(var_name, val) ((void)0)
#    define RDX_PERF_SCOPE_SET_FRAME(var_name, val) ((void)0)
#    define RDX_PERF_SCOPE_SET_GOAL(var_name, val) ((void)0)
#    define RDX_PERF_EVENT(...) ((void)0)
#    define RDX_PERF_EVENT_EXPLICIT(...) ((void)0)
#    define RDX_PERF_EVENT_META(...) ((void)0)
#    define RDX_PERF_IDLE_STEP(dur_ns) ((void)0)
#    define RDX_PERF_FLUSH() ((void)0)

#endif
