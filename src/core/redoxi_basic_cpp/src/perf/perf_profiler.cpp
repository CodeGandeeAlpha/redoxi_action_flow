#include "redoxi_basic_cpp/perf/perf_profiler.hpp"

#include <sys/syscall.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace redoxi_works::perf
{

namespace
{

constexpr std::size_t kDefaultThreadBufferReserve = 32768;

struct NodeIdleEntry {
    char node[48] = {};
    IdleStepStats stats;
};

void merge_idle_stats(IdleStepStats &dst, const IdleStepStats &src) noexcept
{
    if (src.count == 0) {
        return;
    }
    dst.count += src.count;
    dst.sum_ns += src.sum_ns;
    if (src.min_ns < dst.min_ns) {
        dst.min_ns = src.min_ns;
    }
    if (src.max_ns > dst.max_ns) {
        dst.max_ns = src.max_ns;
    }
}

struct ThreadBuffer {
    std::mutex mutex;
    std::vector<PerfEvent> events;
    std::vector<NodeIdleEntry> idle_stats;
    bool active = true;
};

struct Registry {
    // Strict lock acquisition order: flush_io_mutex -> mutex -> ThreadBuffer::mutex.
    std::mutex flush_io_mutex;
    std::mutex mutex;
    char process_node[48] = {};
    std::atomic<uint64_t> node_version{0};
    std::vector<std::shared_ptr<ThreadBuffer>> active_buffers;
    std::vector<PerfEvent> retired_events;
    std::unordered_map<std::string, IdleStepStats> retired_idle_stats_by_node;

    // Guarded exclusively by flush_io_mutex.
    std::unordered_map<std::string, std::vector<PerfEvent>> flushed_events_by_node;
    std::unordered_map<std::string, IdleStepStats> flushed_idle_stats_by_node;
    std::string last_output_dir;
    bool has_flushed = false;

    // Guarded by mutex.
    bool atexit_registered = false;
};

std::shared_ptr<Registry> get_registry()
{
    static auto *instance = new std::shared_ptr<Registry>(std::make_shared<Registry>());
    return *instance;
}

void atexit_flush_handler() noexcept
{
    PerfProfiler::flush();
}

void ensure_atexit_registered(const std::shared_ptr<Registry> &reg) noexcept
{
    if (!reg->atexit_registered) {
        reg->atexit_registered = true;
        std::atexit(&atexit_flush_handler);
    }
}

std::string resolve_node_key(std::string_view raw_node, const std::string &fallback_node)
{
    if (raw_node.empty() || raw_node == "-") {
        return fallback_node;
    }
    char sanitized[48] = {};
    sanitize_node_name(raw_node, sanitized, "");
    if (sanitized[0] == '\0' || (sanitized[0] == '-' && sanitized[1] == '\0')) {
        return fallback_node;
    }
    return std::string(sanitized);
}

std::string read_proc_comm()
{
    std::ifstream ifs("/proc/self/comm");
    std::string name;
    if (ifs.is_open() && std::getline(ifs, name)) {
        while (!name.empty() && (name.back() == '\n' || name.back() == '\r')) {
            name.pop_back();
        }
    }
    if (name.empty()) {
        return "rdx_proc";
    }
    return name;
}

bool is_zero_uuid(const std::array<uint8_t, 16> &uuid) noexcept
{
    for (uint8_t b : uuid) {
        if (b != 0) {
            return false;
        }
    }
    return true;
}

void format_uuid_to_buf(const std::array<uint8_t, 16> &uuid, char *out) noexcept
{
    if (is_zero_uuid(uuid)) {
        out[0] = '0';
        out[1] = '\0';
        return;
    }
    static constexpr char kHex[] = "0123456789abcdef";
    for (std::size_t i = 0; i < 16; ++i) {
        out[i * 2] = kHex[(uuid[i] >> 4) & 0x0F];
        out[i * 2 + 1] = kHex[uuid[i] & 0x0F];
    }
    out[32] = '\0';
}

std::string escape_json_string(std::string_view s)
{
    std::string out;
    out.reserve(s.size() + 4);
    for (char c : s) {
        switch (c) {
            case '"':
                out += "\\\"";
                break;
            case '\\':
                out += "\\\\";
                break;
            case '\b':
                out += "\\b";
                break;
            case '\f':
                out += "\\f";
                break;
            case '\n':
                out += "\\n";
                break;
            case '\r':
                out += "\\r";
                break;
            case '\t':
                out += "\\t";
                break;
            default:
                if (static_cast<unsigned char>(c) < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned int>(static_cast<unsigned char>(c)));
                    out += buf;
                } else {
                    out += c;
                }
                break;
        }
    }
    return out;
}

double percentile_ms(const std::vector<int64_t> &sorted_ns, double q) noexcept
{
    if (sorted_ns.empty()) {
        return 0.0;
    }
    const double idx_d = q * static_cast<double>(sorted_ns.size() - 1);
    const std::size_t lo = static_cast<std::size_t>(std::floor(idx_d));
    const std::size_t hi = static_cast<std::size_t>(std::ceil(idx_d));
    const double frac = idx_d - static_cast<double>(lo);
    const double ns = static_cast<double>(sorted_ns[lo]) * (1.0 - frac) +
                      static_cast<double>(sorted_ns[hi]) * frac;
    return ns / 1.0e6;
}

class ThreadLocalCollector
{
  public:
    ThreadLocalCollector()
        : m_registry(get_registry())
        , m_buffer(std::make_shared<ThreadBuffer>())
        , m_tid(static_cast<uint32_t>(::syscall(SYS_gettid)))
    {
        std::lock_guard<std::mutex> lock(m_registry->mutex);
        ensure_atexit_registered(m_registry);
        m_registry->active_buffers.push_back(m_buffer);
        copy_fixed_str(m_cached_node, m_registry->process_node, "");
        m_cached_node_version = m_registry->node_version.load(std::memory_order_acquire);
    }

    ~ThreadLocalCollector() noexcept
    {
        try {
            std::lock_guard<std::mutex> reg_lock(m_registry->mutex);
            {
                std::lock_guard<std::mutex> buf_lock(m_buffer->mutex);
                m_buffer->active = false;
                if (!m_buffer->events.empty()) {
                    m_registry->retired_events.insert(
                        m_registry->retired_events.end(),
                        m_buffer->events.begin(),
                        m_buffer->events.end());
                    m_buffer->events.clear();
                }
                for (const auto &entry : m_buffer->idle_stats) {
                    if (entry.stats.count > 0) {
                        merge_idle_stats(
                            m_registry->retired_idle_stats_by_node[std::string(entry.node)],
                            entry.stats);
                    }
                }
                m_buffer->idle_stats.clear();
            }
            auto &active = m_registry->active_buffers;
            active.erase(std::remove(active.begin(), active.end(), m_buffer), active.end());
        } catch (...) {
        }
    }

    uint32_t tid() const noexcept
    {
        return m_tid;
    }

    const char *process_node_name() noexcept
    {
        const uint64_t ver = m_registry->node_version.load(std::memory_order_acquire);
        if (ver != m_cached_node_version) {
            std::lock_guard<std::mutex> reg_lock(m_registry->mutex);
            copy_fixed_str(m_cached_node, m_registry->process_node, "");
            m_cached_node_version = m_registry->node_version.load(std::memory_order_acquire);
        }
        return m_cached_node;
    }

    const char *active_node_name() noexcept
    {
        if (context.node[0] != '\0') {
            return context.node;
        }
        return process_node_name();
    }

    void push_event(PerfEvent ev, bool node_already_sanitized = false) noexcept
    {
        try {
            if (ev.tid == 0) {
                ev.tid = m_tid;
            }
            if (ev.dur_ns < 0) {
                ev.dur_ns = 0;
            }
            if (ev.node[0] == '\0') {
                copy_fixed_str(ev.node, active_node_name(), "");
            } else if (!node_already_sanitized) {
                char sanitized[48] = {};
                sanitize_node_name(std::string_view(ev.node), sanitized, "");
                copy_fixed_str(ev.node, sanitized, "");
            }
            if (ev.peer[0] == '\0') {
                copy_fixed_str(ev.peer, "-", "-");
            }
            if (ev.stage[0] == '\0') {
                copy_fixed_str(ev.stage, "-", "-");
            }
            std::lock_guard<std::mutex> buf_lock(m_buffer->mutex);
            if (m_buffer->events.capacity() == 0) {
                m_buffer->events.reserve(kDefaultThreadBufferReserve);
            }
            m_buffer->events.push_back(ev);
        } catch (...) {
        }
    }

    void add_idle_step(int64_t dur_ns) noexcept
    {
        try {
            const int64_t clamped = dur_ns >= 0 ? dur_ns : 0;
            const char *node = active_node_name();
            std::lock_guard<std::mutex> buf_lock(m_buffer->mutex);
            NodeIdleEntry *target = nullptr;
            for (auto &entry : m_buffer->idle_stats) {
                if (std::strcmp(entry.node, node) == 0) {
                    target = &entry;
                    break;
                }
            }
            if (target == nullptr) {
                m_buffer->idle_stats.emplace_back();
                target = &m_buffer->idle_stats.back();
                copy_fixed_str(target->node, node, "");
            }
            auto &s = target->stats;
            ++s.count;
            s.sum_ns += clamped;
            if (clamped < s.min_ns) {
                s.min_ns = clamped;
            }
            if (clamped > s.max_ns) {
                s.max_ns = clamped;
            }
        } catch (...) {
        }
    }

    PerfContext context;

  private:
    std::shared_ptr<Registry> m_registry;
    std::shared_ptr<ThreadBuffer> m_buffer;
    uint32_t m_tid = 0;
    char m_cached_node[48] = {};
    uint64_t m_cached_node_version = 0;
};

ThreadLocalCollector &get_thread_collector() noexcept
{
    thread_local ThreadLocalCollector collector;
    return collector;
}

struct StageKey {
    std::string node;
    std::string stage;
    std::string peer;

    bool operator==(const StageKey &other) const noexcept
    {
        return node == other.node && stage == other.stage && peer == other.peer;
    }
};

struct StageKeyHash {
    std::size_t operator()(const StageKey &k) const noexcept
    {
        std::size_t h1 = std::hash<std::string>{}(k.node);
        std::size_t h2 = std::hash<std::string>{}(k.stage);
        std::size_t h3 = std::hash<std::string>{}(k.peer);
        return h1 ^ (h2 << 1) ^ (h3 << 2);
    }
};

bool write_node_snapshot(const std::filesystem::path &output_dir,
                         const std::string &node_str,
                         long pid,
                         std::vector<PerfEvent> &events,
                         const IdleStepStats &idle_stats)
{
    const std::string base = node_str + "_pid" + std::to_string(pid);
    const std::filesystem::path tsv_path = output_dir / (base + ".tsv");
    const std::filesystem::path tsv_tmp = output_dir / (base + ".tsv.tmp");
    const std::filesystem::path json_path = output_dir / (base + "_summary.json");
    const std::filesystem::path json_tmp = output_dir / (base + "_summary.json.tmp");

    std::stable_sort(events.begin(), events.end(), [](const PerfEvent &a, const PerfEvent &b) {
        return std::tie(a.ts_mono_ns, a.tid) < std::tie(b.ts_mono_ns, b.tid);
    });

    bool wrote_tsv = false;
    {
        std::ofstream tsv(tsv_tmp, std::ios::out | std::ios::trunc);
        if (tsv.is_open()) {
            tsv << "ts_mono_ns\tdur_ns\ttid\tnode\tstage\tpeer\tmsg_uuid\tsource_task_id\tframe_num\tgoal_uuid\textra\n";
            char msg_hex[33];
            char task_hex[33];
            char goal_hex[33];
            for (const auto &ev : events) {
                format_uuid_to_buf(ev.msg_uuid, msg_hex);
                format_uuid_to_buf(ev.source_task_id, task_hex);
                format_uuid_to_buf(ev.goal_uuid, goal_hex);
                const char *ev_stage = (ev.stage[0] != '\0') ? ev.stage : "-";
                const char *ev_peer = (ev.peer[0] != '\0') ? ev.peer : "-";
                tsv << ev.ts_mono_ns << '\t'
                    << ev.dur_ns << '\t'
                    << ev.tid << '\t'
                    << node_str << '\t'
                    << ev_stage << '\t'
                    << ev_peer << '\t'
                    << msg_hex << '\t'
                    << task_hex << '\t'
                    << ev.frame_num << '\t'
                    << goal_hex << '\t'
                    << ev.extra << '\n';
            }
            if (idle_stats.count > 0) {
                tsv << 0 << '\t'
                    << idle_stats.sum_ns << '\t'
                    << 0 << '\t'
                    << node_str << '\t'
                    << "node_step_idle" << '\t'
                    << "-" << '\t'
                    << "0" << '\t'
                    << "0" << '\t'
                    << -1 << '\t'
                    << "0" << '\t'
                    << static_cast<int64_t>(idle_stats.count) << '\n';
            }
            tsv.flush();
            const bool ok = tsv.good();
            tsv.close();
            if (ok) {
                std::error_code ec;
                std::filesystem::rename(tsv_tmp, tsv_path, ec);
                wrote_tsv = !ec;
            }
            if (!wrote_tsv) {
                std::error_code rm_ec;
                std::filesystem::remove(tsv_tmp, rm_ec);
            }
        }
    }

    // Aggregate summary per (node, stage, peer)
    std::unordered_map<StageKey, std::vector<int64_t>, StageKeyHash> grouped;
    for (const auto &ev : events) {
        StageKey key{
            node_str,
            (ev.stage[0] != '\0') ? std::string(ev.stage) : std::string("-"),
            (ev.peer[0] != '\0') ? std::string(ev.peer) : std::string("-")};
        grouped[std::move(key)].push_back(ev.dur_ns);
    }

    std::vector<StageKey> sorted_keys;
    sorted_keys.reserve(grouped.size());
    for (const auto &kv : grouped) {
        sorted_keys.push_back(kv.first);
    }
    std::sort(sorted_keys.begin(), sorted_keys.end(), [](const StageKey &a, const StageKey &b) {
        return std::tie(a.node, a.stage, a.peer) < std::tie(b.node, b.stage, b.peer);
    });

    bool wrote_json = false;
    {
        std::ofstream js(json_tmp, std::ios::out | std::ios::trunc);
        if (js.is_open()) {
            js << std::fixed << std::setprecision(6);
            js << "{\n";
            js << "  \"node\": \"" << escape_json_string(node_str) << "\",\n";
            js << "  \"pid\": " << pid << ",\n";
            js << "  \"stages\": [\n";
            for (std::size_t i = 0; i < sorted_keys.size(); ++i) {
                const auto &key = sorted_keys[i];
                auto &durs = grouped[key];
                std::sort(durs.begin(), durs.end());
                int64_t sum_ns = 0;
                for (int64_t d : durs) {
                    sum_ns += d;
                }
                const double sum_ms = static_cast<double>(sum_ns) / 1.0e6;
                const double mean_ms = sum_ms / static_cast<double>(durs.size());
                const double min_ms = static_cast<double>(durs.front()) / 1.0e6;
                const double max_ms = static_cast<double>(durs.back()) / 1.0e6;
                const double p50_ms = percentile_ms(durs, 0.50);
                const double p95_ms = percentile_ms(durs, 0.95);
                const double p99_ms = percentile_ms(durs, 0.99);

                js << "    {\n";
                js << "      \"node\": \"" << escape_json_string(key.node) << "\",\n";
                js << "      \"stage\": \"" << escape_json_string(key.stage) << "\",\n";
                js << "      \"peer\": \"" << escape_json_string(key.peer) << "\",\n";
                js << "      \"count\": " << durs.size() << ",\n";
                js << "      \"sum_ms\": " << sum_ms << ",\n";
                js << "      \"mean_ms\": " << mean_ms << ",\n";
                js << "      \"min_ms\": " << min_ms << ",\n";
                js << "      \"p50_ms\": " << p50_ms << ",\n";
                js << "      \"p95_ms\": " << p95_ms << ",\n";
                js << "      \"p99_ms\": " << p99_ms << ",\n";
                js << "      \"max_ms\": " << max_ms << "\n";
                js << "    }" << (i + 1 < sorted_keys.size() ? "," : "") << "\n";
            }
            js << "  ],\n";

            const double idle_sum_ms = static_cast<double>(idle_stats.sum_ns) / 1.0e6;
            const double idle_mean_ms = idle_stats.count > 0
                                            ? idle_sum_ms / static_cast<double>(idle_stats.count)
                                            : 0.0;
            const double idle_min_ms = idle_stats.count > 0
                                           ? static_cast<double>(idle_stats.min_ns) / 1.0e6
                                           : 0.0;
            const double idle_max_ms = idle_stats.count > 0
                                           ? static_cast<double>(idle_stats.max_ns) / 1.0e6
                                           : 0.0;

            js << "  \"node_step_idle\": {\n";
            js << "    \"node\": \"" << escape_json_string(node_str) << "\",\n";
            js << "    \"count\": " << idle_stats.count << ",\n";
            js << "    \"sum_ms\": " << idle_sum_ms << ",\n";
            js << "    \"mean_ms\": " << idle_mean_ms << ",\n";
            js << "    \"min_ms\": " << idle_min_ms << ",\n";
            js << "    \"max_ms\": " << idle_max_ms << "\n";
            js << "  }\n";
            js << "}\n";
            js.flush();
            const bool ok = js.good();
            js.close();
            if (ok) {
                std::error_code ec;
                std::filesystem::rename(json_tmp, json_path, ec);
                wrote_json = !ec;
            }
            if (!wrote_json) {
                std::error_code rm_ec;
                std::filesystem::remove(json_tmp, rm_ec);
            }
        }
    }

    return wrote_tsv || wrote_json;
}

} // namespace

uint32_t PerfProfiler::current_tid() noexcept
{
    return get_thread_collector().tid();
}

void PerfProfiler::set_process_node(const char *node_name) noexcept
{
    set_process_node(node_name ? std::string_view(node_name) : std::string_view{});
}

void PerfProfiler::set_process_node(std::string_view node_name) noexcept
{
    try {
        auto reg = get_registry();
        std::lock_guard<std::mutex> lock(reg->mutex);
        ensure_atexit_registered(reg);
        sanitize_node_name(node_name, reg->process_node, "");
        reg->node_version.fetch_add(1, std::memory_order_release);
    } catch (...) {
    }
}

void PerfProfiler::set_thread_node(const char *node_name) noexcept
{
    set_thread_node(node_name != nullptr ? std::string_view(node_name) : std::string_view{});
}

void PerfProfiler::set_thread_node(std::string_view node_name) noexcept
{
    auto &tc = get_thread_collector();
    if (node_name.empty()) {
        tc.context.node[0] = '\0';
        return;
    }
    sanitize_node_name(node_name, tc.context.node, "");
}

const char *PerfProfiler::active_node_name() noexcept
{
    return get_thread_collector().active_node_name();
}

const PerfContext &PerfProfiler::current_context() noexcept
{
    return get_thread_collector().context;
}

void PerfProfiler::set_thread_context(const PerfContext &ctx) noexcept
{
    auto &tc = get_thread_collector();
    tc.context = ctx;
    if (tc.context.node[0] != '\0') {
        char sanitized[48] = {};
        sanitize_node_name(std::string_view(tc.context.node), sanitized, "");
        copy_fixed_str(tc.context.node, sanitized, "");
    }
}

void PerfProfiler::record_raw_event(const PerfEvent &event) noexcept
{
    get_thread_collector().push_event(event);
}

void PerfProfiler::record_event(const char *stage, int64_t dur_ns, int64_t extra) noexcept
{
    auto &tc = get_thread_collector();
    PerfEvent ev{};
    ev.ts_mono_ns = now_ns();
    ev.dur_ns = dur_ns >= 0 ? dur_ns : 0;
    ev.tid = tc.tid();
    copy_fixed_str(ev.node, tc.active_node_name(), "");
    copy_fixed_str(ev.stage, stage, "-");
    copy_fixed_str(ev.peer, tc.context.peer, "-");
    ev.msg_uuid = tc.context.msg_uuid;
    ev.source_task_id = tc.context.source_task_id;
    ev.frame_num = tc.context.frame_num;
    ev.goal_uuid = tc.context.goal_uuid;
    ev.extra = extra;
    tc.push_event(ev, true);
}

void PerfProfiler::record_event_explicit(const char *stage,
                                         int64_t ts_mono_ns,
                                         int64_t dur_ns,
                                         const char *peer,
                                         int64_t extra) noexcept
{
    auto &tc = get_thread_collector();
    PerfEvent ev{};
    ev.ts_mono_ns = ts_mono_ns;
    ev.dur_ns = dur_ns >= 0 ? dur_ns : 0;
    ev.tid = tc.tid();
    copy_fixed_str(ev.node, tc.active_node_name(), "");
    copy_fixed_str(ev.stage, stage, "-");
    const char *effective_peer = (peer && peer[0] != '\0') ? peer : tc.context.peer;
    copy_fixed_str(ev.peer, effective_peer, "-");
    ev.msg_uuid = tc.context.msg_uuid;
    ev.source_task_id = tc.context.source_task_id;
    ev.frame_num = tc.context.frame_num;
    ev.goal_uuid = tc.context.goal_uuid;
    ev.extra = extra;
    tc.push_event(ev, true);
}

void PerfProfiler::record_event_with_meta(const char *stage,
                                          const char *peer,
                                          int64_t ts_mono_ns,
                                          int64_t dur_ns,
                                          const std::array<uint8_t, 16> &msg_uuid,
                                          const std::array<uint8_t, 16> &source_task_id,
                                          int64_t frame_num,
                                          const std::array<uint8_t, 16> &goal_uuid,
                                          int64_t extra) noexcept
{
    auto &tc = get_thread_collector();
    PerfEvent ev{};
    ev.ts_mono_ns = ts_mono_ns;
    ev.dur_ns = dur_ns >= 0 ? dur_ns : 0;
    ev.tid = tc.tid();
    copy_fixed_str(ev.node, tc.active_node_name(), "");
    copy_fixed_str(ev.stage, stage, "-");
    copy_fixed_str(ev.peer, peer, "-");
    ev.msg_uuid = msg_uuid;
    ev.source_task_id = source_task_id;
    ev.frame_num = frame_num;
    ev.goal_uuid = goal_uuid;
    ev.extra = extra;
    tc.push_event(ev, true);
}

void PerfProfiler::record_idle_step(int64_t dur_ns) noexcept
{
    get_thread_collector().add_idle_step(dur_ns);
}

std::string PerfProfiler::get_output_basename()
{
    const char *active = active_node_name();
    return get_output_basename(active != nullptr ? std::string_view(active) : std::string_view{});
}

std::string PerfProfiler::get_output_basename(std::string_view node_name)
{
    std::string node;
    if (!node_name.empty()) {
        char buf[48] = {};
        sanitize_node_name(node_name, buf, "");
        node = buf;
    }
    if (node.empty()) {
        auto reg = get_registry();
        std::lock_guard<std::mutex> lock(reg->mutex);
        if (reg->process_node[0] != '\0') {
            node = reg->process_node;
        }
    }
    if (node.empty()) {
        char buf[48] = {};
        sanitize_node_name(read_proc_comm(), buf, "rdx_proc");
        node = buf;
    }
    return node + "_pid" + std::to_string(static_cast<long>(::getpid()));
}

bool PerfProfiler::flush() noexcept
{
    try {
        auto reg = get_registry();
        std::lock_guard<std::mutex> io_lock(reg->flush_io_mutex);

        std::vector<PerfEvent> drained_events;
        std::unordered_map<std::string, IdleStepStats> drained_idle;
        std::string fallback_node;

        {
            std::lock_guard<std::mutex> lock(reg->mutex);
            if (reg->process_node[0] != '\0') {
                fallback_node = reg->process_node;
            } else {
                char buf[48] = {};
                sanitize_node_name(read_proc_comm(), buf, "rdx_proc");
                fallback_node = buf;
            }

            drained_events.swap(reg->retired_events);
            drained_idle.swap(reg->retired_idle_stats_by_node);

            for (const auto &buf : reg->active_buffers) {
                std::lock_guard<std::mutex> buf_lock(buf->mutex);
                if (!buf->events.empty()) {
                    drained_events.insert(drained_events.end(), buf->events.begin(), buf->events.end());
                    buf->events.clear();
                }
                for (const auto &entry : buf->idle_stats) {
                    if (entry.stats.count > 0) {
                        merge_idle_stats(drained_idle[std::string(entry.node)], entry.stats);
                    }
                }
                buf->idle_stats.clear();
            }
        }

        const char *env_dir = std::getenv("RDX_PERF_OUTPUT_DIR");
        const std::string output_dir = (env_dir && env_dir[0] != '\0') ? std::string(env_dir) : std::string("/tmp/rdx_perf");

        std::set<std::string> dirty_nodes;
        if (reg->has_flushed && reg->last_output_dir != output_dir) {
            for (const auto &kv : reg->flushed_events_by_node) {
                dirty_nodes.insert(kv.first);
            }
            for (const auto &kv : reg->flushed_idle_stats_by_node) {
                dirty_nodes.insert(kv.first);
            }
        }

        for (auto &ev : drained_events) {
            const std::string node_key = resolve_node_key(ev.node, fallback_node);
            copy_fixed_str(ev.node, node_key, fallback_node.c_str());
            reg->flushed_events_by_node[node_key].push_back(ev);
            dirty_nodes.insert(node_key);
        }

        for (const auto &kv : drained_idle) {
            if (kv.second.count == 0) {
                continue;
            }
            const std::string node_key = resolve_node_key(kv.first, fallback_node);
            merge_idle_stats(reg->flushed_idle_stats_by_node[node_key], kv.second);
            dirty_nodes.insert(node_key);
        }

        if (!reg->has_flushed &&
            dirty_nodes.empty() &&
            reg->flushed_events_by_node.empty() &&
            reg->flushed_idle_stats_by_node.empty()) {
            dirty_nodes.insert(fallback_node);
        }

        if (dirty_nodes.empty()) {
            return false;
        }

        std::error_code ec;
        std::filesystem::create_directories(output_dir, ec);
        const std::filesystem::path out_dir_path(output_dir);
        const long pid = static_cast<long>(::getpid());

        bool wrote_any = false;
        for (const auto &node_key : dirty_nodes) {
            auto &node_events = reg->flushed_events_by_node[node_key];
            const auto idle_it = reg->flushed_idle_stats_by_node.find(node_key);
            const IdleStepStats node_idle =
                (idle_it != reg->flushed_idle_stats_by_node.end()) ? idle_it->second : IdleStepStats{};
            if (write_node_snapshot(out_dir_path, node_key, pid, node_events, node_idle)) {
                wrote_any = true;
            }
        }

        if (wrote_any) {
            reg->has_flushed = true;
            reg->last_output_dir = output_dir;
        }
        return wrote_any;
    } catch (...) {
        return false;
    }
}

void PerfProfiler::reset_for_testing(bool clear_node) noexcept
{
    try {
        auto reg = get_registry();
        {
            std::lock_guard<std::mutex> io_lock(reg->flush_io_mutex);
            reg->flushed_events_by_node.clear();
            reg->flushed_idle_stats_by_node.clear();
            reg->last_output_dir.clear();
            reg->has_flushed = false;

            std::lock_guard<std::mutex> lock(reg->mutex);
            reg->retired_events.clear();
            reg->retired_idle_stats_by_node.clear();
            if (clear_node) {
                reg->process_node[0] = '\0';
                reg->node_version.fetch_add(1, std::memory_order_release);
            }
            for (const auto &buf : reg->active_buffers) {
                std::lock_guard<std::mutex> buf_lock(buf->mutex);
                buf->events.clear();
                buf->idle_stats.clear();
            }
        }
        if (clear_node) {
            get_thread_collector().context.node[0] = '\0';
        }
    } catch (...) {
    }
}

} // namespace redoxi_works::perf
