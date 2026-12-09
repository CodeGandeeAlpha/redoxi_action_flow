#include <redoxi_shared_memory/PosixShmClient.hpp>

#include <chrono>
#include <cstring>
#include <utility>

namespace redoxi_works::shared_memory
{

namespace
{

struct PosixShmKeyValueStore : public detail::DefaultKeyValueStore {
    PosixShmKeyValueStore() = default;
};

struct PosixShmDataBlock : public detail::DefaultDataBlock {
    PosixShmDataBlock() = default;

#if RDX_ENABLE_INTER_PROCESS
    void set_from_lease(PosixShmFrameLease lease)
    {
        m_lease = std::move(lease);
        if (!m_lease || !m_lease->is_consumer_lease() || m_lease->payload() == nullptr) {
            m_data.reset();
            m_is_writable = false;
            m_has_remote_data = false;
            m_has_local_data = false;
            return;
        }

        const auto &meta = m_lease->meta();
        auto *raw_ptr = const_cast<uint8_t *>(m_lease->payload());
        if (meta.rows > 0 && meta.cols > 0 && meta.cv_type >= 0) {
            const std::size_t stride = meta.row_stride > 0
                                           ? static_cast<std::size_t>(meta.row_stride)
                                           : static_cast<std::size_t>(cv::Mat::AUTO_STEP);
            m_data = cv::Mat(meta.rows, meta.cols, meta.cv_type, raw_ptr, stride);
        } else {
            m_data = cv::Mat(static_cast<int>(m_lease->payload_size()), 1, CV_8UC1, raw_ptr);
        }
        m_is_writable = false;
        m_has_remote_data = true;
        m_has_local_data = false;
    }

  private:
    PosixShmFrameLease m_lease;
#endif
};

} // namespace

PosixShmClient::PosixShmClient() = default;

PosixShmClient::~PosixShmClient()
{
    (void)close();
}

int PosixShmClient::connect(const SharedMemoryConfig &config,
                            std::shared_ptr<KeyValueStore> additional_params)
{
#if !RDX_ENABLE_INTER_PROCESS
    (void)config;
    (void)additional_params;
    return -1;
#else
    if (config.service_type != config_values::service_types::PosixShm) {
        return -1;
    }
    std::lock_guard<std::mutex> lock(m_mutex);
    m_config = config;
    m_connection_params = std::move(additional_params);
    m_default_alive_duration = config.default_alive_duration;
    m_max_alive_duration = config.max_alive_duration;
    m_connected.store(true, std::memory_order_release);
    return 0;
#endif
}

const SharedMemoryConfig &PosixShmClient::get_shm_config() const
{
    return m_config;
}

std::shared_ptr<const KeyValueStore> PosixShmClient::get_connection_params() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_connection_params;
}

int PosixShmClient::put_data(ObjectIdentifier *output_object_id,
                             const DataBlock *data_block,
                             const KeyValueStore *metadata,
                             std::optional<ShmPutOptions> put_options)
{
#if !RDX_ENABLE_INTER_PROCESS
    (void)output_object_id;
    (void)data_block;
    (void)metadata;
    (void)put_options;
    return -1;
#else
    (void)metadata;
    if (!m_connected.load(std::memory_order_acquire) || output_object_id == nullptr || data_block == nullptr) {
        return -1;
    }

    if (m_auto_evict_enabled.load(std::memory_order_acquire)) {
        _evict_expired_data_blocks(false);
    }

    PosixShmTokenData token_data;
    PosixShmFrameLease lease;
    int32_t rc = RDX_SHM_ERR_INVALID_ARG;

    cv::Mat mat;
    if (data_block->get_as_cvmat(&mat) == 0 && !mat.empty()) {
        std::string encoding;
        if (mat.channels() == 3 && mat.depth() == CV_8U) {
            encoding = "bgr8";
        } else if (mat.channels() == 1 && mat.depth() == CV_8U) {
            encoding = "mono8";
        }
        rc = PosixShmManager::instance().put_mat(mat, encoding, &token_data, &lease);
    } else {
        uint8_t *bytes = nullptr;
        size_t size = 0;
        if (data_block->get_as_bytes_ref(&bytes, &size) == 0) {
            rc = PosixShmManager::instance().put_bytes(bytes, static_cast<uint64_t>(size), nullptr, &token_data, &lease);
        }
    }

    if (rc != RDX_SHM_OK || !lease) {
        return -1;
    }

    std::optional<TimePoint_t> expire_at;
    std::optional<TimeUnit_t> alive = put_options.has_value() ? put_options->alive_duration : std::nullopt;
    if (!alive.has_value()) {
        std::lock_guard<std::mutex> lock(m_mutex);
        alive = m_default_alive_duration;
    }
    if (alive.has_value() && alive->count() > 0) {
        expire_at = std::chrono::system_clock::now() + *alive;
    }

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_config.region_key = token_data.region_key;
        m_owned_leases[OwnedLeaseKey{token_data.region_key, token_data.object_id}] =
            OwnedLeaseEntry{std::move(lease), expire_at};
    }

    output_object_id->id = token_data.object_id;
    output_object_id->key = std::nullopt;
    return 0;
#endif
}

int PosixShmClient::get_data(DataBlock *output_data_block,
                             KeyValueStore *output_metadata,
                             const ObjectIdentifier &identifier)
{
#if !RDX_ENABLE_INTER_PROCESS
    (void)output_data_block;
    (void)output_metadata;
    (void)identifier;
    return -1;
#else
    (void)output_metadata;
    if (!m_connected.load(std::memory_order_acquire) || !identifier.id.has_value() || *identifier.id <= 0) {
        return -1;
    }

    std::string region_key;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        region_key = identifier.key.has_value() && !identifier.key->empty()
                         ? *identifier.key
                         : m_config.region_key;
    }
    if (region_key.empty()) {
        return -1;
    }

    if (output_data_block == nullptr) {
        return PosixShmManager::instance().is_live(region_key, *identifier.id) ? 0 : -1;
    }

    PosixShmFrameLease lease;
    const int32_t rc = PosixShmManager::instance().acquire_lease(region_key, *identifier.id, &lease);
    if (rc != RDX_SHM_OK || !lease) {
        return -1;
    }

    if (auto *shm_block = dynamic_cast<PosixShmDataBlock *>(output_data_block)) {
        shm_block->set_from_lease(std::move(lease));
        return 0;
    }

    // Fallback for callers supplying a non-PosixShmDataBlock implementation: clone into an
    // owning cv::Mat so no raw pointer outlives the local PosixShmFrameLease.
    const auto &meta = lease->meta();
    auto *raw_ptr = const_cast<uint8_t *>(lease->payload());
    if (meta.rows > 0 && meta.cols > 0 && meta.cv_type >= 0) {
        const std::size_t stride = meta.row_stride > 0
                                       ? static_cast<std::size_t>(meta.row_stride)
                                       : static_cast<std::size_t>(cv::Mat::AUTO_STEP);
        cv::Mat view(meta.rows, meta.cols, meta.cv_type, raw_ptr, stride);
        output_data_block->from_cvmat(view.clone());
    } else {
        const std::size_t byte_len = static_cast<std::size_t>(lease->payload_size());
        cv::Mat owned_bytes(static_cast<int>(byte_len), 1, CV_8UC1);
        if (byte_len > 0 && lease->payload() != nullptr) {
            std::memcpy(owned_bytes.data, lease->payload(), byte_len);
        }
        output_data_block->from_cvmat(owned_bytes);
    }
    return 0;
#endif
}

bool PosixShmClient::is_connected() const
{
    return m_connected.load(std::memory_order_acquire);
}

int PosixShmClient::delete_object(const ObjectIdentifier &identifier,
                                  const KeyValueStore *metadata)
{
    (void)metadata;
    if (!identifier.id.has_value()) {
        return -1;
    }
#if RDX_ENABLE_INTER_PROCESS
    std::lock_guard<std::mutex> lock(m_mutex);
    if (identifier.key.has_value() && !identifier.key->empty()) {
        m_owned_leases.erase(OwnedLeaseKey{*identifier.key, *identifier.id});
        return 0;
    }
    const auto active_it = m_owned_leases.find(OwnedLeaseKey{m_config.region_key, *identifier.id});
    if (active_it != m_owned_leases.end()) {
        m_owned_leases.erase(active_it);
        return 0;
    }
    for (auto it = m_owned_leases.begin(); it != m_owned_leases.end(); ++it) {
        if (it->first.second == *identifier.id) {
            m_owned_leases.erase(it);
            break;
        }
    }
    return 0;
#else
    return -1;
#endif
}

int PosixShmClient::close()
{
    std::lock_guard<std::mutex> lock(m_mutex);
#if RDX_ENABLE_INTER_PROCESS
    m_owned_leases.clear();
#endif
    m_connected.store(false, std::memory_order_release);
    return 0;
}

std::shared_ptr<DataBlock> PosixShmClient::create_datablock() const
{
    return std::make_shared<PosixShmDataBlock>();
}

std::shared_ptr<KeyValueStore> PosixShmClient::create_kvstore() const
{
    return std::make_shared<PosixShmKeyValueStore>();
}

void PosixShmClient::set_default_alive_duration(std::optional<TimeUnit_t> default_alive_duration)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_default_alive_duration = default_alive_duration;
}

void PosixShmClient::set_max_alive_duration(std::optional<TimeUnit_t> max_alive_duration)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_max_alive_duration = max_alive_duration;
}

std::optional<SharedMemoryClient::TimeUnit_t> PosixShmClient::get_default_alive_duration() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_default_alive_duration;
}

std::optional<SharedMemoryClient::TimeUnit_t> PosixShmClient::get_max_alive_duration() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_max_alive_duration;
}

void PosixShmClient::_evict_expired_data_blocks(bool force)
{
#if RDX_ENABLE_INTER_PROCESS
    std::lock_guard<std::mutex> lock(m_mutex);
    if (force) {
        m_owned_leases.clear();
        return;
    }
    const auto now = std::chrono::system_clock::now();
    for (auto it = m_owned_leases.begin(); it != m_owned_leases.end();) {
        if (it->second.expire_at.has_value() && now >= *it->second.expire_at) {
            it = m_owned_leases.erase(it);
        } else {
            ++it;
        }
    }
#else
    (void)force;
#endif
}

void PosixShmClient::_set_auto_evict_enabled(bool enable)
{
    m_auto_evict_enabled.store(enable, std::memory_order_release);
}

bool PosixShmClient::_get_auto_evict_enabled() const
{
    return m_auto_evict_enabled.load(std::memory_order_acquire);
}

} // namespace redoxi_works::shared_memory
