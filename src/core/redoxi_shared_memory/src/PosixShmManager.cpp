#include <redoxi_shared_memory/PosixShmManager.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <mutex>
#include <utility>

#if RDX_ENABLE_INTER_PROCESS
#include <rclcpp/rclcpp.hpp>
#endif

namespace redoxi_works::shared_memory
{

namespace
{

#if RDX_ENABLE_INTER_PROCESS

std::string to_lower_trimmed(const char *raw)
{
    if (raw == nullptr) {
        return {};
    }
    std::string s(raw);
    auto is_space = [](unsigned char c) { return std::isspace(c) != 0; };
    s.erase(s.begin(), std::find_if(s.begin(), s.end(), [&](unsigned char c) { return !is_space(c); }));
    s.erase(std::find_if(s.rbegin(), s.rend(), [&](unsigned char c) { return !is_space(c); }).base(), s.end());
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s;
}

std::string default_process_comm_name()
{
    std::ifstream ifs("/proc/self/comm");
    std::string line;
    if (ifs && std::getline(ifs, line) && !line.empty()) {
        return line;
    }
    return "rdx_proc";
}

uint64_t align_up_4k(uint64_t bytes) noexcept
{
    constexpr uint64_t kAlign = 4096ULL;
    const uint64_t clamped = std::max<uint64_t>(bytes, kAlign);
    const uint64_t rem = clamped % kAlign;
    if (rem == 0ULL) {
        return clamped;
    }
    const uint64_t pad = kAlign - rem;
    if (clamped > std::numeric_limits<uint64_t>::max() - pad) {
        return clamped;
    }
    return clamped + pad;
}

void copy_cstr_truncated(char *dst, std::size_t dst_size, std::string_view src) noexcept
{
    if (dst == nullptr || dst_size == 0) {
        return;
    }
    const std::size_t copy_len = std::min(src.size(), dst_size - 1);
    if (copy_len > 0) {
        std::memcpy(dst, src.data(), copy_len);
    }
    dst[copy_len] = '\0';
}

#endif // RDX_ENABLE_INTER_PROCESS

} // namespace

const char *PosixShmManager::cv_type_to_dtype_string(int cv_type) noexcept
{
    switch (CV_MAT_DEPTH(cv_type)) {
        case CV_8U:
            return "uint8";
        case CV_8S:
            return "int8";
        case CV_16U:
            return "uint16";
        case CV_16S:
            return "int16";
        case CV_32S:
            return "int32";
        case CV_32F:
            return "float32";
        case CV_64F:
            return "float64";
        default:
            return "";
    }
}

int PosixShmManager::dtype_string_to_cv_depth(std::string_view dtype) noexcept
{
    if (dtype == "uint8") {
        return CV_8U;
    }
    if (dtype == "int8") {
        return CV_8S;
    }
    if (dtype == "uint16") {
        return CV_16U;
    }
    if (dtype == "int16") {
        return CV_16S;
    }
    if (dtype == "int32") {
        return CV_32S;
    }
    if (dtype == "float32") {
        return CV_32F;
    }
    if (dtype == "float64") {
        return CV_64F;
    }
    return -1;
}

bool PosixShmManager::is_runtime_posix_shm_enabled() noexcept
{
#if !RDX_ENABLE_INTER_PROCESS
    return false;
#else
    try {
        const std::string enable_val = to_lower_trimmed(std::getenv(config_keys::env::ShmEnable.data()));
        if (!enable_val.empty()) {
            if (enable_val == "0" || enable_val == "false" || enable_val == "no" || enable_val == "off") {
                return false;
            }
        }

        const std::string service_val = to_lower_trimmed(std::getenv(config_keys::env::ServiceType.data()));
        if (!service_val.empty()) {
            if (service_val == PosixShmServiceType || service_val == "auto") {
                return true;
            }
            // Explicit non-posix_shm service (e.g. "none", "inline", "v6d", "boostshm") disables POSIX SHM.
            return false;
        }
        return true;
    } catch (...) {
        return false;
    }
#endif
}

PosixShmManager &PosixShmManager::instance()
{
    static PosixShmManager mgr;
    return mgr;
}

#if RDX_ENABLE_INTER_PROCESS

namespace detail
{

struct PosixShmProducerState {
    mutable std::mutex mutex;
    rdx_shm_producer_t *raw{nullptr};

    explicit PosixShmProducerState(rdx_shm_producer_t *producer) noexcept
        : raw(producer)
    {
    }

    ~PosixShmProducerState() noexcept
    {
        destroy_now();
    }

    void destroy_now() noexcept
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (raw != nullptr) {
            rdx_shm_producer_destroy(raw);
            raw = nullptr;
        }
    }

    void release_slot(const std::string &region_key, int64_t object_id) noexcept
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (raw != nullptr) {
            (void)rdx_shm_producer_release(raw, region_key.c_str(), object_id);
        }
    }
};

struct PosixShmConsumerState {
    rdx_shm_consumer_t *raw{nullptr};

    PosixShmConsumerState() noexcept
    {
        (void)rdx_shm_consumer_create(&raw);
    }

    ~PosixShmConsumerState() noexcept
    {
        if (raw != nullptr) {
            rdx_shm_consumer_destroy(raw);
            raw = nullptr;
        }
    }
};

} // namespace detail

PosixShmLeaseHandle::PosixShmLeaseHandle(std::shared_ptr<detail::PosixShmProducerState> producer_state,
                                         std::string region_key,
                                         int64_t object_id,
                                         uint64_t generation,
                                         uint32_t slot_idx,
                                         uint64_t payload_size,
                                         const rdx_shm_slot_meta_t &meta) noexcept
    : m_producer_state(std::move(producer_state)),
      m_region_key(std::move(region_key)),
      m_object_id(object_id),
      m_generation(generation),
      m_slot_idx(slot_idx),
      m_payload(nullptr),
      m_payload_size(payload_size),
      m_meta(meta),
      m_is_consumer(false)
{
}

PosixShmLeaseHandle::PosixShmLeaseHandle(std::shared_ptr<detail::PosixShmConsumerState> consumer_state,
                                         const rdx_shm_lease_view_t &view) noexcept
    : m_consumer_state(std::move(consumer_state)),
      m_consumer_lease(view.lease),
      m_region_key(view.region_key),
      m_object_id(rdx_shm_pack_object_id(view.generation, view.slot_idx)),
      m_generation(view.generation),
      m_slot_idx(view.slot_idx),
      m_payload(view.payload),
      m_payload_size(view.payload_size),
      m_meta(view.meta),
      m_is_consumer(true)
{
}

PosixShmLeaseHandle::~PosixShmLeaseHandle() noexcept
{
    release();
}

void PosixShmLeaseHandle::release() const noexcept
{
    if (m_released.exchange(true, std::memory_order_acq_rel)) {
        return;
    }
    try {
        if (m_is_consumer) {
            if (m_consumer_state != nullptr && m_consumer_state->raw != nullptr &&
                m_consumer_lease != nullptr) {
                (void)rdx_shm_consumer_release(m_consumer_state->raw, m_consumer_lease);
                m_consumer_lease = nullptr;
            }
        } else {
            if (m_producer_state != nullptr && !m_region_key.empty() && m_object_id > 0) {
                m_producer_state->release_slot(m_region_key, m_object_id);
            }
        }
    } catch (...) {
        // Never allow exceptions to escape release/destructor.
    }
}

struct PosixShmManager::Impl {
    mutable std::mutex mutex;
    std::string node_name;
    std::shared_ptr<detail::PosixShmProducerState> producer_state;
    std::shared_ptr<detail::PosixShmConsumerState> consumer_state;
    std::atomic<bool> ros_shutdown_registered{false};

    Impl()
        : node_name(default_process_comm_name()),
          consumer_state(std::make_shared<detail::PosixShmConsumerState>())
    {
    }
};

PosixShmManager::PosixShmManager()
    : m_impl(std::make_unique<Impl>())
{
}

PosixShmManager::~PosixShmManager()
{
    shutdown();
}

void PosixShmManager::set_node_name(const std::string &node_name)
{
    if (node_name.empty()) {
        return;
    }
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    m_impl->node_name = node_name;
}

bool PosixShmManager::has_producer() const noexcept
{
    try {
        std::lock_guard<std::mutex> lock(m_impl->mutex);
        return m_impl->producer_state != nullptr;
    } catch (...) {
        return false;
    }
}

void PosixShmManager::_register_ros_shutdown_hook()
{
    if (m_impl->ros_shutdown_registered.exchange(true, std::memory_order_acq_rel)) {
        return;
    }
    try {
        if (rclcpp::ok()) {
            rclcpp::on_shutdown([]() {
                PosixShmManager::instance().shutdown();
            });
        } else {
            m_impl->ros_shutdown_registered.store(false, std::memory_order_release);
        }
    } catch (...) {
        m_impl->ros_shutdown_registered.store(false, std::memory_order_release);
    }
}

int32_t PosixShmManager::_ensure_producer_locked(uint64_t initial_capacity_hint,
                                                 std::shared_ptr<detail::PosixShmProducerState> &out_state)
{
    if (m_impl->producer_state != nullptr) {
        out_state = m_impl->producer_state;
        return RDX_SHM_OK;
    }

    rdx_shm_producer_config_t cfg{};
    cfg.node_name = m_impl->node_name.empty() ? "rdx_proc" : m_impl->node_name.c_str();
    cfg.slot_count = 0; // Respect RDX_SHM_SLOT_COUNT env or default 24.
    cfg.flags = 0;      // Run startup dead-PID orphan sweep.
    cfg.initial_slot_capacity = align_up_4k(initial_capacity_hint);

    rdx_shm_producer_t *raw = nullptr;
    const int32_t rc = rdx_shm_producer_create(&cfg, &raw);
    if (rc != RDX_SHM_OK || raw == nullptr) {
        return (rc != RDX_SHM_OK) ? rc : RDX_SHM_ERR_SYS;
    }

    m_impl->producer_state = std::make_shared<detail::PosixShmProducerState>(raw);
    out_state = m_impl->producer_state;
    return RDX_SHM_OK;
}

int32_t PosixShmManager::put_bytes(const void *data,
                                   uint64_t size,
                                   const rdx_shm_slot_meta_t *meta,
                                   PosixShmTokenData *out_token,
                                   PosixShmFrameLease *out_lease)
{
    if (out_token == nullptr || out_lease == nullptr) {
        return RDX_SHM_ERR_INVALID_ARG;
    }
    *out_lease = nullptr;
    *out_token = PosixShmTokenData{};

    if (size > 0 && data == nullptr) {
        return RDX_SHM_ERR_INVALID_ARG;
    }

    std::shared_ptr<detail::PosixShmProducerState> state;
    {
        std::lock_guard<std::mutex> lock(m_impl->mutex);
        const int32_t rc = _ensure_producer_locked(size, state);
        if (rc != RDX_SHM_OK) {
            return rc;
        }
    }
    _register_ros_shutdown_hook();

    rdx_shm_slot_meta_t local_meta{};
    if (meta != nullptr) {
        local_meta = *meta;
    } else {
        local_meta.cv_type = -1;
    }
    local_meta.payload_size = size;
    if (local_meta.timestamp_ns == 0ULL) {
        const auto now = std::chrono::system_clock::now();
        const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
        local_meta.timestamp_ns = (ns > 0) ? static_cast<uint64_t>(ns) : 0ULL;
    }

    rdx_shm_token_t c_tok{};
    {
        std::lock_guard<std::mutex> plock(state->mutex);
        if (state->raw == nullptr) {
            return RDX_SHM_ERR_NOT_FOUND;
        }
        const int32_t rc = rdx_shm_producer_put(state->raw, data, size, &local_meta, &c_tok);
        if (rc != RDX_SHM_OK) {
            return rc;
        }
    }

    std::string region_key(c_tok.region_key);
    std::shared_ptr<PosixShmLeaseHandle> handle(new PosixShmLeaseHandle(
        state, region_key, c_tok.object_id, c_tok.generation, c_tok.slot_idx, c_tok.payload_size, local_meta));

    out_token->region_key = std::move(region_key);
    out_token->object_id = c_tok.object_id;
    out_token->generation = c_tok.generation;
    out_token->slot_idx = c_tok.slot_idx;
    out_token->payload_size = c_tok.payload_size;
    out_token->timestamp_ns = local_meta.timestamp_ns;
    out_token->rows = local_meta.rows;
    out_token->cols = local_meta.cols;
    out_token->channels = local_meta.channels;
    out_token->cv_type = local_meta.cv_type;
    out_token->row_stride = local_meta.row_stride;
    out_token->encoding = std::string(local_meta.encoding);
    out_token->dtype = std::string(local_meta.dtype);

    *out_lease = std::move(handle);
    return RDX_SHM_OK;
}

int32_t PosixShmManager::put_mat(const cv::Mat &mat,
                                 const std::string &encoding,
                                 PosixShmTokenData *out_token,
                                 PosixShmFrameLease *out_lease)
{
    if (mat.empty() || out_token == nullptr || out_lease == nullptr) {
        if (out_lease != nullptr) {
            *out_lease = nullptr;
        }
        return RDX_SHM_ERR_INVALID_ARG;
    }

    cv::Mat contiguous = mat.isContinuous() ? mat : mat.clone();
    const uint64_t byte_size = static_cast<uint64_t>(contiguous.total() * contiguous.elemSize());

    rdx_shm_slot_meta_t meta{};
    meta.payload_size = byte_size;
    meta.timestamp_ns = 0; // Let libredoxi_shm_c populate CLOCK_REALTIME.
    meta.rows = contiguous.rows;
    meta.cols = contiguous.cols;
    meta.channels = contiguous.channels();
    meta.cv_type = contiguous.type();
    meta.row_stride = static_cast<uint64_t>(contiguous.step[0]);
    copy_cstr_truncated(meta.encoding, sizeof(meta.encoding), encoding);
    copy_cstr_truncated(meta.dtype, sizeof(meta.dtype), cv_type_to_dtype_string(contiguous.type()));

    return put_bytes(contiguous.data, byte_size, &meta, out_token, out_lease);
}

int32_t PosixShmManager::acquire_lease(const std::string &region_key,
                                       int64_t object_id,
                                       PosixShmFrameLease *out_lease) const
{
    if (out_lease == nullptr) {
        return RDX_SHM_ERR_INVALID_ARG;
    }
    *out_lease = nullptr;

    if (region_key.empty() || object_id <= 0) {
        return RDX_SHM_ERR_INVALID_ARG;
    }

    auto consumer = m_impl->consumer_state;
    if (consumer == nullptr || consumer->raw == nullptr) {
        return RDX_SHM_ERR_SYS;
    }

    rdx_shm_lease_view_t view{};
    const int32_t rc = rdx_shm_consumer_acquire(consumer->raw, region_key.c_str(), object_id, &view);
    if (rc != RDX_SHM_OK || view.lease == nullptr) {
        return (rc != RDX_SHM_OK) ? rc : RDX_SHM_ERR_EXPIRED;
    }

    std::shared_ptr<PosixShmLeaseHandle> handle(new PosixShmLeaseHandle(std::move(consumer), view));
    *out_lease = std::move(handle);
    return RDX_SHM_OK;
}

bool PosixShmManager::is_live(const std::string &region_key, int64_t object_id) const noexcept
{
    if (region_key.empty() || object_id <= 0) {
        return false;
    }
    try {
        auto consumer = m_impl->consumer_state;
        if (consumer == nullptr || consumer->raw == nullptr) {
            return false;
        }
        return rdx_shm_consumer_is_live(consumer->raw, region_key.c_str(), object_id) != 0;
    } catch (...) {
        return false;
    }
}

int32_t PosixShmManager::topic_try_read(const std::string &region_key,
                                        int64_t object_id,
                                        std::vector<uint8_t> &out_bytes,
                                        rdx_shm_slot_meta_t *out_meta) const
{
    if (region_key.empty() || object_id <= 0) {
        out_bytes.clear();
        return RDX_SHM_ERR_INVALID_ARG;
    }

    auto consumer = m_impl->consumer_state;
    if (consumer == nullptr || consumer->raw == nullptr) {
        out_bytes.clear();
        return RDX_SHM_ERR_SYS;
    }

    uint64_t required_size = 0;
    rdx_shm_slot_meta_t local_meta{};
    int32_t rc = rdx_shm_consumer_topic_try_read(
        consumer->raw, region_key.c_str(), object_id,
        out_bytes.empty() ? nullptr : out_bytes.data(),
        static_cast<uint64_t>(out_bytes.size()),
        &required_size, &local_meta);

    if (rc == RDX_SHM_ERR_BUF_TOO_SMALL && required_size > 0) {
        out_bytes.resize(static_cast<std::size_t>(required_size));
        rc = rdx_shm_consumer_topic_try_read(
            consumer->raw, region_key.c_str(), object_id,
            out_bytes.data(), static_cast<uint64_t>(out_bytes.size()),
            &required_size, &local_meta);
    }

    if (rc != RDX_SHM_OK) {
        out_bytes.clear();
        return rc;
    }

    out_bytes.resize(static_cast<std::size_t>(required_size));
    if (out_meta != nullptr) {
        *out_meta = local_meta;
    }
    return RDX_SHM_OK;
}

uint64_t PosixShmManager::reclaim_dead_leases()
{
    std::shared_ptr<detail::PosixShmProducerState> state;
    {
        std::lock_guard<std::mutex> lock(m_impl->mutex);
        state = m_impl->producer_state;
    }
    if (state == nullptr) {
        return 0;
    }
    std::lock_guard<std::mutex> plock(state->mutex);
    if (state->raw == nullptr) {
        return 0;
    }
    return rdx_shm_producer_reclaim_dead_leases(state->raw);
}

int32_t PosixShmManager::get_producer_stats(rdx_shm_producer_stats_t *out_stats) const
{
    if (out_stats == nullptr) {
        return RDX_SHM_ERR_INVALID_ARG;
    }
    std::memset(out_stats, 0, sizeof(*out_stats));

    std::shared_ptr<detail::PosixShmProducerState> state;
    {
        std::lock_guard<std::mutex> lock(m_impl->mutex);
        state = m_impl->producer_state;
    }
    if (state == nullptr) {
        return RDX_SHM_OK;
    }
    std::lock_guard<std::mutex> plock(state->mutex);
    if (state->raw == nullptr) {
        return RDX_SHM_OK;
    }
    return rdx_shm_producer_get_stats(state->raw, out_stats);
}

int32_t PosixShmManager::get_slot_refcount(const std::string &region_key,
                                           int64_t object_id,
                                           uint32_t *out_refcount) const
{
    if (out_refcount == nullptr) {
        return RDX_SHM_ERR_INVALID_ARG;
    }
    *out_refcount = 0;

    std::shared_ptr<detail::PosixShmProducerState> state;
    {
        std::lock_guard<std::mutex> lock(m_impl->mutex);
        state = m_impl->producer_state;
    }
    if (state == nullptr) {
        return RDX_SHM_ERR_NOT_FOUND;
    }
    std::lock_guard<std::mutex> plock(state->mutex);
    if (state->raw == nullptr) {
        return RDX_SHM_ERR_NOT_FOUND;
    }
    return rdx_shm_producer_get_slot_refcount(state->raw, region_key.c_str(), object_id, out_refcount);
}

std::size_t PosixShmManager::prune_dead_regions() const
{
    auto consumer = m_impl->consumer_state;
    if (consumer == nullptr || consumer->raw == nullptr) {
        return 0;
    }
    return rdx_shm_consumer_prune_dead_regions(consumer->raw);
}

std::size_t PosixShmManager::cached_region_count() const noexcept
{
    try {
        auto consumer = m_impl->consumer_state;
        if (consumer == nullptr || consumer->raw == nullptr) {
            return 0;
        }
        return rdx_shm_consumer_cached_region_count(consumer->raw);
    } catch (...) {
        return 0;
    }
}

void PosixShmManager::shutdown()
{
    std::shared_ptr<detail::PosixShmProducerState> old_state;
    {
        std::lock_guard<std::mutex> lock(m_impl->mutex);
        old_state = std::move(m_impl->producer_state);
        m_impl->ros_shutdown_registered.store(false, std::memory_order_release);
    }
    if (old_state != nullptr) {
        old_state->destroy_now();
    }
    (void)prune_dead_regions();
}

#endif // RDX_ENABLE_INTER_PROCESS

} // namespace redoxi_works::shared_memory
