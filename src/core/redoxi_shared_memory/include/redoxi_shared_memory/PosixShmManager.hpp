#pragma once

/**
 * @file PosixShmManager.hpp
 * @brief Process-wide POSIX shared-memory producer/consumer manager and RAII lease handle.
 */

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>
#include <opencv2/core.hpp>
#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#include <redoxi_shared_memory/SharedMemoryTypes.hpp>
#include <redoxi_shared_memory/redoxi_shm_c.h>
#include <redoxi_shared_memory/visibility_control.h>

namespace redoxi_works::shared_memory
{

/**
 * @brief SharedMemoryToken::service_type value identifying daemonless POSIX shared memory.
 */
inline constexpr std::string_view PosixShmServiceType = config_values::service_types::PosixShm;

/**
 * @brief Lightweight C++ description of a published POSIX shared-memory slot token and image metadata.
 * @details Avoids coupling redoxi_shared_memory to ROS message generation packages; callers in
 *          redoxi_common_cpp convert this struct directly into redoxi_public_msgs::msg::SharedMemoryToken.
 */
struct PosixShmTokenData {
    std::string region_key;   //!< Canonical POSIX SHM region key (without leading '/').
    int64_t object_id{0};     //!< Packed (generation << 16) | (slot_idx & 0xFFFFu), strictly positive.
    uint64_t generation{0};   //!< Monotonic 47-bit slot generation (>= 1).
    uint32_t slot_idx{0};     //!< Zero-based slot index within the producer slab.
    uint64_t payload_size{0}; //!< Valid payload byte count stored in the slot.
    uint64_t timestamp_ns{0}; //!< Producer wall-clock publish timestamp (ns since Unix epoch).
    int32_t rows{0};          //!< Image/tensor height in rows (0 for untyped bytes).
    int32_t cols{0};          //!< Image/tensor width in columns (0 for untyped bytes).
    int32_t channels{0};      //!< Image/tensor channel count (0 for untyped bytes).
    int32_t cv_type{-1};      //!< OpenCV matrix type (e.g., CV_8UC3), or -1 if untyped.
    uint64_t row_stride{0};   //!< Contiguous row stride in bytes (0 if untyped).
    std::string encoding;     //!< ROS image encoding string (e.g., "bgr8").
    std::string dtype;        //!< NumPy-compatible dtype string (e.g., "uint8").
};

#if RDX_ENABLE_INTER_PROCESS

namespace detail
{
struct PosixShmProducerState;
struct PosixShmConsumerState;
} // namespace detail

/**
 * @brief RAII lease handle pinning one POSIX shared-memory slot generation (and consumer mmap).
 * @details Managed via PosixShmFrameLease (std::shared_ptr<const PosixShmLeaseHandle>).
 *          Supports both producer-originated leases (from put_mat()/put_bytes()) and consumer-acquired
 *          read-only leases (from acquire_lease()). Releasing or destroying the final shared_ptr
 *          deterministically releases the underlying C ABI lease and auto-unmaps retired/dead regions.
 */
class REDOXI_SHARED_MEMORY_PUBLIC PosixShmLeaseHandle
{
  public:
    PosixShmLeaseHandle(const PosixShmLeaseHandle &) = delete;
    PosixShmLeaseHandle &operator=(const PosixShmLeaseHandle &) = delete;
    PosixShmLeaseHandle(PosixShmLeaseHandle &&) = delete;
    PosixShmLeaseHandle &operator=(PosixShmLeaseHandle &&) = delete;

    /**
     * @brief Release the underlying POSIX SHM slot lease (and consumer region pin) idempotently.
     */
    ~PosixShmLeaseHandle() noexcept;

    /**
     * @brief Return the canonical POSIX SHM region key owning this slot.
     * @return Const reference to the region key string.
     */
    const std::string &region_key() const noexcept
    {
        return m_region_key;
    }

    /**
     * @brief Return the packed positive object_id ((generation << 16) | slot_idx).
     * @return Packed object_id.
     */
    int64_t object_id() const noexcept
    {
        return m_object_id;
    }

    /**
     * @brief Return the monotonic slot generation locked by this lease.
     * @return 47-bit generation number (>= 1).
     */
    uint64_t generation() const noexcept
    {
        return m_generation;
    }

    /**
     * @brief Return the zero-based slot index locked by this lease.
     * @return Slot index within the slab.
     */
    uint32_t slot_idx() const noexcept
    {
        return m_slot_idx;
    }

    /**
     * @brief Return the PROT_READ mapped payload pointer for consumer leases, or nullptr for producer-only leases.
     * @return Read-only payload byte pointer (valid for the lifetime of this handle).
     */
    const uint8_t *payload() const noexcept
    {
        return m_payload;
    }

    /**
     * @brief Return the valid payload size in bytes.
     * @return Payload byte count.
     */
    uint64_t payload_size() const noexcept
    {
        return m_payload_size;
    }

    /**
     * @brief Return the slot metadata snapshot captured when the lease was created or acquired.
     * @return Const reference to rdx_shm_slot_meta_t.
     */
    const rdx_shm_slot_meta_t &meta() const noexcept
    {
        return m_meta;
    }

    /**
     * @brief Return true if this lease owns a PROT_READ consumer mapping view.
     * @return True for consumer leases, false for producer-originated leases.
     */
    bool is_consumer_lease() const noexcept
    {
        return m_is_consumer;
    }

    /**
     * @brief Explicitly release the underlying C ABI lease early (idempotent and thread-safe).
     */
    void release() const noexcept;

  private:
    friend class PosixShmManager;

    PosixShmLeaseHandle(std::shared_ptr<detail::PosixShmProducerState> producer_state,
                        std::string region_key,
                        int64_t object_id,
                        uint64_t generation,
                        uint32_t slot_idx,
                        uint64_t payload_size,
                        const rdx_shm_slot_meta_t &meta) noexcept;

    PosixShmLeaseHandle(std::shared_ptr<detail::PosixShmConsumerState> consumer_state,
                        const rdx_shm_lease_view_t &view) noexcept;

    std::shared_ptr<detail::PosixShmProducerState> m_producer_state;
    std::shared_ptr<detail::PosixShmConsumerState> m_consumer_state;
    mutable rdx_shm_lease_t *m_consumer_lease{nullptr};
    std::string m_region_key;
    int64_t m_object_id{0};
    uint64_t m_generation{0};
    uint32_t m_slot_idx{0};
    const uint8_t *m_payload{nullptr};
    uint64_t m_payload_size{0};
    rdx_shm_slot_meta_t m_meta{};
    bool m_is_consumer{false};
    mutable std::atomic<bool> m_released{false};
};

/**
 * @brief Shared RAII lease pinning a POSIX shared-memory slot alive across frames, scopes, and cv::Mat copies.
 */
using PosixShmFrameLease = std::shared_ptr<const PosixShmLeaseHandle>;

#endif // RDX_ENABLE_INTER_PROCESS

/**
 * @brief Exported process-wide manager for daemonless single-writer POSIX shared-memory slabs.
 * @details Lazily creates one single-writer producer slab on the first put_mat() / put_bytes() call
 *          (never creating `/dev/shm/rdx_*` files in composed intra-process or forwarder-only processes)
 *          and maintains one shared thread-safe consumer mapping cache with split-permission PROT_READ
 *          payload mappings. Exported via REDOXI_SHARED_MEMORY_PUBLIC so all dlopen'd ROS 2 component
 *          plugins inside one OS process share a single manager instance.
 */
class REDOXI_SHARED_MEMORY_PUBLIC PosixShmManager
{
  public:
    /**
     * @brief Access the process-wide PosixShmManager singleton.
     * @return Reference to the exported manager instance.
     */
    static PosixShmManager &instance();

    PosixShmManager(const PosixShmManager &) = delete;
    PosixShmManager &operator=(const PosixShmManager &) = delete;
    PosixShmManager(PosixShmManager &&) = delete;
    PosixShmManager &operator=(PosixShmManager &&) = delete;

    /**
     * @brief Query whether daemonless POSIX shared memory is enabled at runtime.
     * @details Returns false unconditionally when RDX_ENABLE_INTER_PROCESS == 0.
     *          Otherwise dynamically inspects environment variables RDX_SHM_ENABLE and
     *          RDX_SHM_SERVICE_TYPE: enabled by default, disabled if RDX_SHM_ENABLE is
     *          "0"/"false"/"no"/"off" or RDX_SHM_SERVICE_TYPE is set to a non-posix_shm
     *          value (such as "none", "inline", or "v6d").
     * @return True if Auto inter-process edges should use POSIX shared memory.
     */
    static bool is_runtime_posix_shm_enabled() noexcept;

    /**
     * @brief Convert an OpenCV matrix type (e.g. CV_8UC3) to its NumPy dtype string (e.g. "uint8").
     * @param cv_type OpenCV matrix type or depth.
     * @return Static NUL-terminated dtype string, or "" if unsupported.
     */
    static const char *cv_type_to_dtype_string(int cv_type) noexcept;

    /**
     * @brief Convert a NumPy dtype string (e.g. "uint8") to an OpenCV depth constant (e.g. CV_8U).
     * @param dtype NumPy dtype name.
     * @return OpenCV depth constant (CV_8U..CV_64F), or -1 if unsupported.
     */
    static int dtype_string_to_cv_depth(std::string_view dtype) noexcept;

#if RDX_ENABLE_INTER_PROCESS
    /**
     * @brief Hint the logical node/process name used when lazily creating this process's producer slab.
     * @param node_name Logical node or process name (sanitized into `/dev/shm/rdx_<name>_<pid>_<gen>`).
     */
    void set_node_name(const std::string &node_name);

    /**
     * @brief Check whether this process has lazily initialized a producer slab yet.
     * @return True if a producer handle is currently active, false otherwise.
     */
    bool has_producer() const noexcept;

    /**
     * @brief Publish arbitrary raw bytes into this process's single-writer POSIX SHM slab.
     * @details Lazily initializes the process producer slab on first call. Caller receives an RAII
     *          PosixShmFrameLease owning the initial refcount=1 producer lease.
     * @param data Source byte pointer (may be nullptr only if size == 0).
     * @param size Payload byte count.
     * @param meta Optional slot metadata (may be nullptr).
     * @param out_token Output token metadata describing the published slot.
     * @param out_lease Output RAII lease pinning the published slot until released.
     * @return RDX_SHM_OK (0) on success, RDX_SHM_ERR_NO_SPACE, RDX_SHM_ERR_SLAB_FULL, or other error code.
     */
    int32_t put_bytes(const void *data,
                      uint64_t size,
                      const rdx_shm_slot_meta_t *meta,
                      PosixShmTokenData *out_token,
                      PosixShmFrameLease *out_lease);

    /**
     * @brief Publish a cv::Mat image into this process's single-writer POSIX SHM slab.
     * @details Copies pixels tightly packed (handling non-contiguous ROI/strided mats cleanly) and
     *          records image dimensions, OpenCV type, ROS encoding, and NumPy dtype in slot metadata.
     * @param mat Non-empty cv::Mat image to publish.
     * @param encoding ROS image encoding string (e.g., "bgr8", "rgb8", "mono8").
     * @param out_token Output token metadata describing the published slot.
     * @param out_lease Output RAII lease pinning the published slot until released.
     * @return RDX_SHM_OK (0) on success, or negative rdx_shm_status_t error code on failure.
     */
    int32_t put_mat(const cv::Mat &mat,
                    const std::string &encoding,
                    PosixShmTokenData *out_token,
                    PosixShmFrameLease *out_lease);

    /**
     * @brief Acquire an independent consumer-PID RAII lease for a published POSIX SHM slot.
     * @details Maps region_key lazily with split permissions (PROT_READ payload) and pins the
     *          slot generation and region mapping for the lifetime of the returned lease.
     * @param region_key Canonical POSIX SHM region key (without leading '/').
     * @param object_id Packed positive object_id ((generation << 16) | slot_idx).
     * @param out_lease Output RAII consumer lease handle (reset to nullptr on failure).
     * @return RDX_SHM_OK (0) on success, RDX_SHM_ERR_EXPIRED, RDX_SHM_ERR_NOT_FOUND, or other error code.
     */
    int32_t acquire_lease(const std::string &region_key,
                          int64_t object_id,
                          PosixShmFrameLease *out_lease) const;

    /**
     * @brief Non-mutating check of whether a POSIX SHM slot generation is currently live.
     * @param region_key Canonical POSIX SHM region key.
     * @param object_id Packed positive object_id.
     * @return True if the slot exists and matches the exact published generation with refcount > 0.
     */
    bool is_live(const std::string &region_key, int64_t object_id) const noexcept;

    /**
     * @brief Perform a lock-free generation-checked best-effort topic read into a byte vector.
     * @details Never modifies slot refcounts or PID lease tables.
     * @param region_key Canonical POSIX SHM region key.
     * @param object_id Packed positive object_id.
     * @param out_bytes Destination vector resized to hold the copied payload bytes.
     * @param out_meta Optional output receiving the slot metadata snapshot.
     * @return RDX_SHM_OK (0) on clean read, RDX_SHM_ERR_EXPIRED, RDX_SHM_ERR_TORN, or other error code.
     */
    int32_t topic_try_read(const std::string &region_key,
                           int64_t object_id,
                           std::vector<uint8_t> &out_bytes,
                           rdx_shm_slot_meta_t *out_meta = nullptr) const;

    /**
     * @brief Reclaim any abandoned leases held by dead or zombie PIDs on this process's producer slabs.
     * @return Total number of abandoned lease refcounts reclaimed.
     */
    uint64_t reclaim_dead_leases();

    /**
     * @brief Capture producer statistics for this process's lazy producer slab.
     * @param out_stats Output stats structure (zeroed if no producer has been created yet).
     * @return RDX_SHM_OK (0) on success, or RDX_SHM_ERR_INVALID_ARG if out_stats is nullptr.
     */
    int32_t get_producer_stats(rdx_shm_producer_stats_t *out_stats) const;

    /**
     * @brief Inspect the current atomic reference count of a slot owned by this process's producer.
     * @param region_key Canonical region key owned by this process's producer.
     * @param object_id Packed positive object_id.
     * @param out_refcount Output receiving the slot's current reference count.
     * @return RDX_SHM_OK (0) on success, RDX_SHM_ERR_NOT_FOUND, or RDX_SHM_ERR_INVALID_ARG.
     */
    int32_t get_slot_refcount(const std::string &region_key,
                              int64_t object_id,
                              uint32_t *out_refcount) const;

    /**
     * @brief Evict and munmap all cached consumer regions whose producer exited or retired the slab.
     * @return Number of stale mapped regions unmapped.
     */
    std::size_t prune_dead_regions() const;

    /**
     * @brief Return the number of shared-memory regions currently cached by the consumer.
     * @return Cached region count.
     */
    std::size_t cached_region_count() const noexcept;

    /**
     * @brief Cleanly destroy and unlink this process's producer slabs and prune stale consumer regions.
     * @details Idempotent and thread-safe. Automatically invoked on ROS 2 shutdown and process exit.
     */
    void shutdown();

  private:
    PosixShmManager();
    ~PosixShmManager();

    int32_t _ensure_producer_locked(uint64_t initial_capacity_hint,
                                    std::shared_ptr<detail::PosixShmProducerState> &out_state);
    void _register_ros_shutdown_hook();

    struct Impl;
    std::unique_ptr<Impl> m_impl;
#else
  private:
    PosixShmManager() = default;
    ~PosixShmManager() = default;
#endif // RDX_ENABLE_INTER_PROCESS
};

} // namespace redoxi_works::shared_memory
