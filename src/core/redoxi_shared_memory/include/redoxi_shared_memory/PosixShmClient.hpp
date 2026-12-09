#pragma once

/**
 * @file PosixShmClient.hpp
 * @brief SharedMemoryClient implementation backed by daemonless POSIX shared memory (PosixShmManager).
 */

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#include <redoxi_shared_memory/PosixShmManager.hpp>
#include <redoxi_shared_memory/SharedMemoryClient.hpp>
#include <redoxi_shared_memory/visibility_control.h>

namespace redoxi_works::shared_memory
{

/**
 * @brief SharedMemoryClient adapter backed by daemonless POSIX shared memory ("posix_shm").
 * @details Instantiated directly by SharedMemoryFactory when config.service_type == "posix_shm"
 *          without requiring pluginlib XML discovery. Uses PosixShmManager for single-writer slab
 *          allocation and split-permission PROT_READ consumer mapping.
 */
class REDOXI_SHARED_MEMORY_PUBLIC PosixShmClient : public SharedMemoryClient
{
  public:
    /**
     * @brief Construct an unconnected PosixShmClient.
     */
    PosixShmClient();

    /**
     * @brief Release all owned client leases and close the connection.
     */
    ~PosixShmClient() override;

    /**
     * @brief Connect the client to the "posix_shm" service using the provided configuration.
     * @param config Shared-memory configuration (service_type must be "posix_shm").
     * @param additional_params Optional key-value connection parameters.
     * @return 0 on success, -1 on invalid config or when RDX_ENABLE_INTER_PROCESS == 0.
     */
    int connect(const SharedMemoryConfig &config,
                std::shared_ptr<KeyValueStore> additional_params = nullptr) override;

    /** @brief Return the active SharedMemoryConfig (region_key tracks the latest producer slab if written). */
    const SharedMemoryConfig &get_shm_config() const override;

    /** @brief Return the optional connection parameters provided to connect(). */
    std::shared_ptr<const KeyValueStore> get_connection_params() const override;

    /**
     * @brief Publish a DataBlock into POSIX shared memory and return its packed ObjectIdentifier.
     * @param output_object_id Output identifier receiving the packed positive object_id.
     * @param data_block Input DataBlock (cv::Mat or byte reference).
     * @param metadata Optional metadata (unused by raw slab storage).
     * @param put_options Optional put options.
     * @return 0 on success, -1 on failure.
     */
    int put_data(ObjectIdentifier *output_object_id,
                 const DataBlock *data_block,
                 const KeyValueStore *metadata = nullptr,
                 std::optional<ShmPutOptions> put_options = std::nullopt) override;

    /**
     * @brief Retrieve a read-only zero-copy DataBlock from POSIX shared memory by ObjectIdentifier.
     * @param output_data_block Destination DataBlock (if nullptr, checks slot liveness only).
     * @param output_metadata Optional destination metadata store.
     * @param identifier ObjectIdentifier containing the packed object_id (and optional region_key in key).
     * @return 0 on success, -1 on expiration, missing region, or error.
     */
    int get_data(DataBlock *output_data_block,
                 KeyValueStore *output_metadata,
                 const ObjectIdentifier &identifier) override;

    /** @brief Check whether this client is currently connected. */
    bool is_connected() const override;

    /**
     * @brief Release this client's retained producer lease for identifier, if held.
     * @param identifier Object identifier to release.
     * @param metadata Unused optional metadata.
     * @return 0 if released or not held, -1 on invalid identifier.
     */
    int delete_object(const ObjectIdentifier &identifier,
                      const KeyValueStore *metadata = nullptr) override;

    /** @brief Release all retained producer leases and disconnect this client. */
    int close() override;

    /** @brief Create a PosixShm-compatible DataBlock capable of holding read-only leased views. */
    std::shared_ptr<DataBlock> create_datablock() const override;

    /** @brief Create a default KeyValueStore for optional metadata exchange. */
    std::shared_ptr<KeyValueStore> create_kvstore() const override;

    void set_default_alive_duration(std::optional<TimeUnit_t> default_alive_duration) override;
    void set_max_alive_duration(std::optional<TimeUnit_t> max_alive_duration) override;
    std::optional<TimeUnit_t> get_default_alive_duration() const override;
    std::optional<TimeUnit_t> get_max_alive_duration() const override;
    void _evict_expired_data_blocks(bool force = false) override;
    void _set_auto_evict_enabled(bool enable) override;
    bool _get_auto_evict_enabled() const override;

  private:
    mutable std::mutex m_mutex;
    SharedMemoryConfig m_config;
    std::shared_ptr<KeyValueStore> m_connection_params;
    std::atomic<bool> m_connected{false};
    std::optional<TimeUnit_t> m_default_alive_duration;
    std::optional<TimeUnit_t> m_max_alive_duration;
    std::atomic<bool> m_auto_evict_enabled{false};

#if RDX_ENABLE_INTER_PROCESS
    struct OwnedLeaseEntry {
        PosixShmFrameLease lease;
        std::optional<TimePoint_t> expire_at;
    };
    using OwnedLeaseKey = std::pair<std::string, int64_t>;
    std::map<OwnedLeaseKey, OwnedLeaseEntry> m_owned_leases;
#endif
};

} // namespace redoxi_works::shared_memory
