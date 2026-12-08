#include <redoxi_common_cpp/_pch.hpp>

#include <redoxi_common_cpp/inproc/InProcFrameStore.hpp>

#include <unistd.h>

#if RDX_ENABLE_INTRA_PROCESS
#include <atomic>
#include <chrono>
#include <mutex>
#include <shared_mutex>
#include <unordered_map>
#include <utility>
#include <redoxi_common_cpp/image_proc/utils.hpp>
#include <redoxi_common_cpp/inproc/InProcFramePool.hpp>
#endif

namespace redoxi_works::inproc
{

const std::string &current_process_region_key()
{
    static const std::string key = "pid_" + std::to_string(static_cast<long long>(::getpid()));
    return key;
}

#if RDX_ENABLE_INTRA_PROCESS

namespace detail
{

struct InProcFrameStoreState {
    mutable std::shared_mutex mutex;
    std::unordered_map<uint64_t, std::weak_ptr<InProcFrameEntry>> entries;
    std::atomic<uint64_t> next_id{1};
};

} // namespace detail

namespace
{
thread_local InProcLeaseScope *g_active_lease_scope = nullptr;
} // namespace

InProcFrameEntry::InProcFrameEntry(uint64_t entry_id,
                                   cv::Mat entry_mat,
                                   std::string entry_encoding,
                                   std::weak_ptr<detail::InProcFrameStoreState> store_state) noexcept
    : id(entry_id),
      mat(std::move(entry_mat)),
      encoding(std::move(entry_encoding)),
      m_store(std::move(store_state))
{
}

InProcFrameEntry::~InProcFrameEntry() noexcept
{
    try {
        if (auto store = m_store.lock()) {
            std::unique_lock<std::shared_mutex> lock(store->mutex);
            const auto it = store->entries.find(id);
            if (it != store->entries.end() && it->second.expired()) {
                store->entries.erase(it);
            }
        }
    } catch (...) {
        // Never allow exceptions to escape destructor.
    }
}

InProcFrameStore &InProcFrameStore::instance()
{
    static InProcFrameStore store;
    return store;
}

InProcFrameStore::InProcFrameStore()
    : m_state(std::make_shared<detail::InProcFrameStoreState>())
{
}

InProcFrameStore::~InProcFrameStore() = default;

InProcFrameLease InProcFrameStore::put(const cv::Mat &mat,
                                       const std::string &encoding,
                                       redoxi_public_msgs::msg::SharedMemoryToken *out_token)
{
    if (mat.empty()) {
        if (out_token != nullptr) {
            *out_token = redoxi_public_msgs::msg::SharedMemoryToken{};
        }
        return nullptr;
    }

    cv::Mat owned_mat = mat;
    if (owned_mat.u == nullptr) {
        // Non-owning cv::Mat (e.g., borrowing sensor_msgs::Image::data): copy into a pooled
        // buffer so the store entry owns its backing pixel memory independently.
        cv::Mat pooled = InProcFramePool::instance().acquire_mat(mat.rows, mat.cols, mat.type());
        mat.copyTo(pooled);
        owned_mat = std::move(pooled);
    }

    const uint64_t id = m_state->next_id.fetch_add(1, std::memory_order_relaxed);
    std::shared_ptr<InProcFrameEntry> entry(
        new InProcFrameEntry(id, std::move(owned_mat), encoding, m_state));

    {
        std::unique_lock<std::shared_mutex> lock(m_state->mutex);
        m_state->entries.emplace(id, entry);
    }

    if (out_token != nullptr) {
        *out_token = redoxi_public_msgs::msg::SharedMemoryToken{};
        out_token->service_type = std::string(InProcServiceType);
        out_token->region_key = current_process_region_key();
        out_token->object_id = static_cast<int64_t>(id);
        out_token->object_size = static_cast<int64_t>(entry->mat.total() * entry->mat.elemSize());
        out_token->object_key.clear();
        out_token->alive_duration_microsec =
            redoxi_public_msgs::msg::SharedMemoryToken::INVALID_ALIVE_DURATION_MICROSEC;

        const auto now = std::chrono::system_clock::now();
        const auto ns_since_epoch =
            std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
        out_token->time_created.sec = static_cast<int32_t>(ns_since_epoch / 1000000000LL);
        out_token->time_created.nanosec = static_cast<uint32_t>(ns_since_epoch % 1000000000LL);

        out_token->tensor_metadata.shape = {
            static_cast<int64_t>(entry->mat.rows),
            static_cast<int64_t>(entry->mat.cols),
            static_cast<int64_t>(entry->mat.channels()),
        };
        out_token->tensor_metadata.dtype = image_utils::cv_type_to_string(entry->mat.type());
    }

    return entry;
}

InProcFrameLease InProcFrameStore::acquire_lease(const redoxi_public_msgs::msg::SharedMemoryToken &token) const
{
    if (!is_local_inproc_token(token)) {
        return nullptr;
    }
    return acquire_lease(static_cast<uint64_t>(token.object_id));
}

InProcFrameLease InProcFrameStore::acquire_lease(uint64_t object_id) const
{
    if (object_id == 0) {
        return nullptr;
    }
    std::shared_lock<std::shared_mutex> lock(m_state->mutex);
    const auto it = m_state->entries.find(object_id);
    if (it == m_state->entries.end()) {
        return nullptr;
    }
    return it->second.lock();
}

bool InProcFrameStore::contains(const redoxi_public_msgs::msg::SharedMemoryToken &token) const noexcept
{
    if (!is_local_inproc_token(token)) {
        return false;
    }
    try {
        std::shared_lock<std::shared_mutex> lock(m_state->mutex);
        const auto it = m_state->entries.find(static_cast<uint64_t>(token.object_id));
        return it != m_state->entries.end() && !it->second.expired();
    } catch (...) {
        return false;
    }
}

bool InProcFrameStore::get_mat(const redoxi_public_msgs::msg::SharedMemoryToken &token,
                               cv::Mat &out_mat,
                               std::string *out_encoding) const
{
    auto lease = acquire_lease(token);
    if (!lease || lease->mat.empty()) {
        out_mat = cv::Mat();
        return false;
    }
    out_mat = lease->mat;
    if (out_encoding != nullptr) {
        *out_encoding = lease->encoding;
    }
    return true;
}

std::size_t InProcFrameStore::active_count() const
{
    std::shared_lock<std::shared_mutex> lock(m_state->mutex);
    std::size_t count = 0;
    for (const auto &kv : m_state->entries) {
        if (!kv.second.expired()) {
            ++count;
        }
    }
    return count;
}

std::size_t InProcFrameStore::map_size() const
{
    std::shared_lock<std::shared_mutex> lock(m_state->mutex);
    return m_state->entries.size();
}

InProcLeaseScope::InProcLeaseScope() noexcept
    : m_previous(g_active_lease_scope)
{
    g_active_lease_scope = this;
}

InProcLeaseScope::~InProcLeaseScope() noexcept
{
    g_active_lease_scope = m_previous;
}

bool InProcLeaseScope::is_active() noexcept
{
    return g_active_lease_scope != nullptr;
}

void InProcLeaseScope::record(InProcFrameLease lease)
{
    if (g_active_lease_scope != nullptr && lease != nullptr) {
        g_active_lease_scope->add_lease(std::move(lease));
    }
}

void InProcLeaseScope::add_lease(InProcFrameLease lease)
{
    if (!lease) {
        return;
    }
    for (const auto &existing : m_leases) {
        if (existing && existing->id == lease->id) {
            return;
        }
    }
    m_leases.push_back(std::move(lease));
}

#endif // RDX_ENABLE_INTRA_PROCESS

} // namespace redoxi_works::inproc
