#ifndef REDOXI_SHARED_MEMORY__REDOXI_SHM_C_H_
#define REDOXI_SHARED_MEMORY__REDOXI_SHM_C_H_

/**
 * @file redoxi_shm_c.h
 * @brief Zero-dependency C11 ABI for daemonless single-writer POSIX shared-memory frame transport.
 * @details Provides single-writer `/dev/shm/rdx_<node>_<pid>_<gen>` producer slabs,
 *          split-permission consumer mappings (RW page-aligned control header, PROT_READ payload),
 *          lock-free 64-bit atomic generation/refcount/PID lease ownership, zombie-safe SIGKILL
 *          crash reclamation, startup dead-PID orphan sweeping, dynamic slab growth/retirement,
 *          automatic consumer stale-region unmapping, and lock-free generation-checked topic reads.
 */

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32) || defined(__CYGWIN__)
#if defined(REDOXI_SHM_C_BUILDING_LIBRARY)
#define RDX_SHM_API __declspec(dllexport)
#else
#define RDX_SHM_API __declspec(dllimport)
#endif
#elif defined(__GNUC__) && (__GNUC__ >= 4)
#define RDX_SHM_API __attribute__((visibility("default")))
#else
#define RDX_SHM_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Current binary ABI version returned by rdx_shm_abi_version(). */
#define RDX_SHM_ABI_VERSION 1u

/** @brief Magic tag stored in each slab control header ("RDXSHM01"). */
#define RDX_SHM_MAGIC 0x52445853484D3031ULL

/** @brief Maximum canonical region_key buffer length including NUL terminator (max 63 chars). */
#define RDX_SHM_REGION_KEY_MAX 64u

/** @brief Maximum ROS image encoding string buffer length including NUL terminator. */
#define RDX_SHM_ENCODING_MAX 32u

/** @brief Maximum NumPy dtype string buffer length including NUL terminator. */
#define RDX_SHM_DTYPE_MAX 16u

/** @brief Maximum distinct live PID lease entries tracked concurrently per slot. */
#define RDX_SHM_MAX_LEASES_PER_SLOT 16u

/** @brief Default number of slots per producer slab when RDX_SHM_SLOT_COUNT is unset. */
#define RDX_SHM_DEFAULT_SLOT_COUNT 24u

/** @brief Minimum allowed slot count per producer slab. */
#define RDX_SHM_MIN_SLOT_COUNT 2u

/** @brief Maximum allowed slot count per producer slab. */
#define RDX_SHM_MAX_SLOT_COUNT 1024u

/** @brief SIMD/NEON payload slot alignment in bytes. */
#define RDX_SHM_PAYLOAD_ALIGN 64u

/** @brief Producer config flag: disable startup dead-PID /dev/shm/rdx_* orphan sweep. */
#define RDX_SHM_PRODUCER_FLAG_NO_ORPHAN_SWEEP (1u << 0)

/**
 * @brief Status codes returned by libredoxi_shm_c functions.
 */
typedef enum rdx_shm_status {
    RDX_SHM_OK = 0,                   /**< Operation succeeded. */
    RDX_SHM_ERR_INVALID_ARG = -1,     /**< Null pointer or out-of-range argument. */
    RDX_SHM_ERR_NO_MEM = -2,          /**< Heap allocation failed. */
    RDX_SHM_ERR_NO_SPACE = -3,        /**< Insufficient backing space in /dev/shm (ENOSPC). */
    RDX_SHM_ERR_SLAB_FULL = -4,       /**< All slab slots are currently leased by live holders. */
    RDX_SHM_ERR_NOT_FOUND = -5,       /**< Shared-memory region does not exist or cannot be opened. */
    RDX_SHM_ERR_EXPIRED = -6,         /**< Slot generation mismatch, writing in progress, or refcount == 0. */
    RDX_SHM_ERR_TORN = -7,            /**< Concurrent overwrite detected during lock-free topic read. */
    RDX_SHM_ERR_LEASE_TABLE_FULL = -8,/**< Per-slot bounded PID lease table has no free entry. */
    RDX_SHM_ERR_BUF_TOO_SMALL = -9,   /**< Caller destination buffer is smaller than payload_size. */
    RDX_SHM_ERR_CORRUPT = -10,        /**< Shared-memory header failed magic/ABI/bounds validation. */
    RDX_SHM_ERR_SYS = -11             /**< Underlying POSIX/OS syscall failed. */
} rdx_shm_status_t;

/** @brief Opaque single-writer POSIX SHM producer handle. */
typedef struct rdx_shm_producer rdx_shm_producer_t;

/** @brief Opaque multi-region POSIX SHM consumer handle with split-permission mapping cache. */
typedef struct rdx_shm_consumer rdx_shm_consumer_t;

/** @brief Opaque acquired consumer lease handle pinning one slot generation and its region mapping. */
typedef struct rdx_shm_lease rdx_shm_lease_t;

/**
 * @brief Fixed-size metadata stored alongside each published slot payload.
 * @details Naturally aligned 88-byte layout with zero internal padding holes across x86_64 and aarch64.
 */
typedef struct rdx_shm_slot_meta {
    uint64_t payload_size;               /**< Actual payload byte size stored in the slot. */
    uint64_t timestamp_ns;               /**< Wall-clock publish timestamp (ns since Unix epoch). */
    int32_t rows;                        /**< Image/tensor rows (height), or 0 for untyped bytes. */
    int32_t cols;                        /**< Image/tensor cols (width), or 0 for untyped bytes. */
    int32_t channels;                    /**< Channel count (e.g., 1, 3, 4), or 0 for untyped bytes. */
    int32_t cv_type;                     /**< OpenCV matrix type (e.g., CV_8UC3), or -1 if unset. */
    uint64_t row_stride;                 /**< Row stride in bytes (0 if untyped/contiguous default). */
    char encoding[RDX_SHM_ENCODING_MAX]; /**< NUL-terminated ROS image encoding (e.g., "bgr8"). */
    char dtype[RDX_SHM_DTYPE_MAX];       /**< NUL-terminated NumPy dtype string (e.g., "uint8"). */
} rdx_shm_slot_meta_t;

/**
 * @brief Lightweight C token addressing one published slot generation in a producer slab.
 * @details Naturally aligned 96-byte layout with zero internal padding holes across x86_64 and aarch64.
 */
typedef struct rdx_shm_token {
    char region_key[RDX_SHM_REGION_KEY_MAX]; /**< Canonical POSIX SHM region key (without leading '/'). */
    int64_t object_id;                       /**< Packed (generation << 16) | (slot_idx & 0xFFFFu), > 0. */
    uint64_t generation;                     /**< Monotonic 47-bit slot generation (>= 1). */
    uint32_t slot_idx;                       /**< Zero-based slot index within the slab. */
    uint32_t reserved;                       /**< Reserved padding (always 0). */
    uint64_t payload_size;                   /**< Valid payload size in bytes. */
} rdx_shm_token_t;

/**
 * @brief Read-only view returned upon acquiring a consumer lease for a slot generation.
 * @details Payload memory is mapped strictly PROT_READ; writing through payload triggers SIGSEGV.
 *          Both the slot lease and underlying mmap remain valid until rdx_shm_consumer_release().
 */
typedef struct rdx_shm_lease_view {
    rdx_shm_lease_t *lease;                  /**< Opaque handle passed to rdx_shm_consumer_release(). */
    const uint8_t *payload;                  /**< Pointer to PROT_READ mapped payload bytes. */
    uint64_t payload_size;                   /**< Valid payload size in bytes. */
    uint64_t generation;                     /**< Slot generation locked by this lease. */
    uint32_t slot_idx;                       /**< Slot index locked by this lease. */
    uint32_t reserved;                       /**< Reserved padding (always 0). */
    rdx_shm_slot_meta_t meta;                /**< Snapshot of slot metadata captured at acquire time. */
    char region_key[RDX_SHM_REGION_KEY_MAX]; /**< Canonical region_key owning this slot. */
} rdx_shm_lease_view_t;

/**
 * @brief Configuration options passed to rdx_shm_producer_create().
 */
typedef struct rdx_shm_producer_config {
    const char *node_name;          /**< Logical node/process name sanitized into region_key (NULL => "proc"). */
    uint32_t slot_count;            /**< Slots per slab (0 => env RDX_SHM_SLOT_COUNT or default 24). */
    uint32_t flags;                 /**< Bitmask of RDX_SHM_PRODUCER_FLAG_* flags. */
    uint64_t initial_slot_capacity; /**< Initial per-slot capacity in bytes (0 => defer first slab to first put). */
} rdx_shm_producer_config_t;

/**
 * @brief Diagnostic counters and active slab properties for a producer.
 */
typedef struct rdx_shm_producer_stats {
    uint32_t active_slab_gen;                       /**< Slab generation number of the active slab (0 if unallocated). */
    uint32_t slot_count;                            /**< Configured slot count per slab. */
    uint64_t slot_capacity_bytes;                   /**< Current active slab per-slot payload capacity in bytes. */
    uint32_t active_leased_slots;                   /**< Active slab slots with refcount > 0. */
    uint32_t retired_slab_count;                    /**< Retired predecessor slabs awaiting lease drain. */
    uint64_t total_puts;                            /**< Cumulative successful publishes. */
    uint64_t total_growths;                         /**< Cumulative dynamic slab replacements. */
    uint64_t total_reclaimed_leases;                /**< Cumulative lease refcounts reclaimed from dead/zombie PIDs. */
    uint64_t total_swept_orphans;                   /**< Dead-PID /dev/shm/rdx_* orphan files unlinked by this producer. */
    char active_region_key[RDX_SHM_REGION_KEY_MAX]; /**< Canonical region_key of active slab (empty if unallocated). */
} rdx_shm_producer_stats_t;

/**
 * @brief Return the compiled ABI version of libredoxi_shm_c.so.
 * @return RDX_SHM_ABI_VERSION (currently 1).
 */
RDX_SHM_API uint32_t rdx_shm_abi_version(void);

/**
 * @brief Convert an rdx_shm_status_t error code into a static human-readable string.
 * @param status Status code returned by any library function.
 * @return Constant NUL-terminated status description string.
 */
RDX_SHM_API const char *rdx_shm_status_str(int32_t status);

/**
 * @brief Pack a 47-bit generation (>= 1) and 16-bit slot index into a positive int64_t object_id.
 * @param generation Monotonic slot generation in [1, (1ULL << 47) - 1].
 * @param slot_idx Zero-based slot index in [0, 65535].
 * @return Positive packed object_id, or 0 if generation or slot_idx is out of range.
 */
RDX_SHM_API int64_t rdx_shm_pack_object_id(uint64_t generation, uint32_t slot_idx);

/**
 * @brief Unpack a positive int64_t object_id into its 47-bit generation and 16-bit slot index.
 * @param object_id Packed object_id (> 0).
 * @param out_generation Optional output receiving the slot generation (>= 1).
 * @param out_slot_idx Optional output receiving the zero-based slot index.
 * @return RDX_SHM_OK on success, or RDX_SHM_ERR_INVALID_ARG if object_id is invalid.
 */
RDX_SHM_API int32_t rdx_shm_unpack_object_id(int64_t object_id,
                                             uint64_t *out_generation,
                                             uint32_t *out_slot_idx);

/**
 * @brief Sweep stale /dev/shm/rdx_* slab files owned by dead or zombie PIDs.
 * @details Safely inspects PID liveness (kill(pid, 0) + /proc/<pid>/stat zombie & start_ticks check)
 *          without disturbing slabs owned by live producers.
 * @return Number of orphaned /dev/shm/rdx_* files unlinked.
 */
RDX_SHM_API uint64_t rdx_shm_sweep_orphans(void);

/**
 * @brief Create a single-writer POSIX shared-memory producer.
 * @details Unless RDX_SHM_PRODUCER_FLAG_NO_ORPHAN_SWEEP is set, sweeps dead-PID /dev/shm/rdx_*
 *          orphans on startup. If config->initial_slot_capacity > 0, immediately creates and
 *          reserves backing space for the initial slab via posix_fallocate().
 * @param config Optional producer configuration (NULL uses defaults).
 * @param out_producer Output pointer receiving the newly created producer handle.
 * @return RDX_SHM_OK on success, RDX_SHM_ERR_NO_SPACE on ENOSPC, or another negative error code.
 */
RDX_SHM_API int32_t rdx_shm_producer_create(const rdx_shm_producer_config_t *config,
                                            rdx_shm_producer_t **out_producer);

/**
 * @brief Destroy a producer, marking all active and retired slabs retired and unlinking them.
 * @param producer Producer handle to destroy (NULL is a safe no-op).
 */
RDX_SHM_API void rdx_shm_producer_destroy(rdx_shm_producer_t *producer);

/**
 * @brief Publish a payload into the producer's LRU free slot with initial refcount = 1.
 * @details Thread-safe within the owning process. If payload_size exceeds the active slab's
 *          per-slot capacity, allocates a larger successor slab (marking the old slab retired
 *          until all live leases drain). If all slots are leased, runs dead/zombie PID lease
 *          reclamation before returning RDX_SHM_ERR_SLAB_FULL.
 *          Caller owns the initial producer lease (refcount = 1) and must eventually release it
 *          via rdx_shm_producer_release().
 * @param producer Valid producer handle.
 * @param payload Pointer to source payload bytes (may be NULL only if payload_size == 0).
 * @param payload_size Payload byte count to write.
 * @param meta Optional slot metadata (NULL populates payload_size and timestamp_ns only).
 * @param out_token Output token describing the published slot generation.
 * @return RDX_SHM_OK on success, RDX_SHM_ERR_NO_SPACE, RDX_SHM_ERR_SLAB_FULL, or another error code.
 */
RDX_SHM_API int32_t rdx_shm_producer_put(rdx_shm_producer_t *producer,
                                         const void *payload,
                                         uint64_t payload_size,
                                         const rdx_shm_slot_meta_t *meta,
                                         rdx_shm_token_t *out_token);

/**
 * @brief Release one producer-PID lease on a previously published slot generation.
 * @details Searches both the active slab and any retired slabs by region_key. Automatically
 *          unmaps and unlinks a retired slab once all of its slots reach refcount == 0.
 *          Idempotent and safe on already-expired generations.
 * @param producer Valid producer handle.
 * @param region_key Canonical region_key from rdx_shm_token_t.
 * @param object_id Packed object_id from rdx_shm_token_t.
 * @return RDX_SHM_OK on success (or safe no-op if already expired/retired), or negative error on invalid args.
 */
RDX_SHM_API int32_t rdx_shm_producer_release(rdx_shm_producer_t *producer,
                                             const char *region_key,
                                             int64_t object_id);

/**
 * @brief Scan active and retired slabs to reclaim leases abandoned by dead or zombie PIDs.
 * @details Inspects PID liveness via kill(pid, 0) and /proc/<pid>/stat state 'Z'/'X', and also
 *          reclaims orphan refcounts whose lease sum remains zero across a 10 ms grace window.
 *          Unmaps and unlinks any retired slabs that drain to zero refcount.
 * @param producer Valid producer handle.
 * @return Total number of abandoned lease refcounts reclaimed across active and retired slabs.
 */
RDX_SHM_API uint64_t rdx_shm_producer_reclaim_dead_leases(rdx_shm_producer_t *producer);

/**
 * @brief Capture a snapshot of producer statistics and active slab metadata.
 * @param producer Valid producer handle.
 * @param out_stats Output structure populated with current producer statistics.
 * @return RDX_SHM_OK on success, or RDX_SHM_ERR_INVALID_ARG.
 */
RDX_SHM_API int32_t rdx_shm_producer_get_stats(rdx_shm_producer_t *producer,
                                               rdx_shm_producer_stats_t *out_stats);

/**
 * @brief Inspect the current atomic reference count of a specific slot generation.
 * @details Primarily intended for deterministic diagnostics and unit verification.
 * @param producer Valid producer handle.
 * @param region_key Canonical region_key of an active or retired slab owned by producer.
 * @param object_id Packed object_id identifying (generation, slot_idx).
 * @param out_refcount Output receiving current refcount (0 if slot generation has expired/moved on).
 * @return RDX_SHM_OK on success, RDX_SHM_ERR_NOT_FOUND if region_key is unknown, or RDX_SHM_ERR_INVALID_ARG.
 */
RDX_SHM_API int32_t rdx_shm_producer_get_slot_refcount(rdx_shm_producer_t *producer,
                                                       const char *region_key,
                                                       int64_t object_id,
                                                       uint32_t *out_refcount);

/**
 * @brief Create a thread-safe multi-region POSIX shared-memory consumer.
 * @param out_consumer Output pointer receiving the newly created consumer handle.
 * @return RDX_SHM_OK on success, or negative error code.
 */
RDX_SHM_API int32_t rdx_shm_consumer_create(rdx_shm_consumer_t **out_consumer);

/**
 * @brief Destroy a consumer and unmap all cached shared-memory regions.
 * @param consumer Consumer handle to destroy (NULL is a safe no-op).
 */
RDX_SHM_API void rdx_shm_consumer_destroy(rdx_shm_consumer_t *consumer);

/**
 * @brief Atomically acquire a consumer-PID lease on a slot generation and return a PROT_READ view.
 * @details Lazily maps region_key with split permissions (PROT_READ|PROT_WRITE header,
 *          PROT_READ payload). Increments slot refcount and records the caller PID in the slot's
 *          lock-free lease table. Pins the mapped region against munmap until release.
 * @param consumer Valid consumer handle.
 * @param region_key Canonical region_key (without leading '/').
 * @param object_id Packed object_id encoding (generation, slot_idx).
 * @param out_view Output view populated with lease handle, PROT_READ payload pointer, and metadata.
 * @return RDX_SHM_OK on success, RDX_SHM_ERR_EXPIRED, RDX_SHM_ERR_NOT_FOUND,
 *         RDX_SHM_ERR_LEASE_TABLE_FULL, or another negative error code.
 */
RDX_SHM_API int32_t rdx_shm_consumer_acquire(rdx_shm_consumer_t *consumer,
                                             const char *region_key,
                                             int64_t object_id,
                                             rdx_shm_lease_view_t *out_view);

/**
 * @brief Release a previously acquired consumer lease and auto-unmap dead/retired regions.
 * @details Decrements the caller PID lease entry and slot refcount atomically, frees the lease
 *          handle, and immediately unmaps and evicts the region from the consumer cache if its
 *          local pin count reaches zero and the slab is retired or its owner PID has exited.
 * @param consumer Valid consumer handle.
 * @param lease Lease handle from rdx_shm_lease_view_t (NULL is a safe no-op).
 * @return RDX_SHM_OK on success, or RDX_SHM_ERR_INVALID_ARG if consumer is NULL.
 */
RDX_SHM_API int32_t rdx_shm_consumer_release(rdx_shm_consumer_t *consumer,
                                             rdx_shm_lease_t *lease);

/**
 * @brief Non-mutating check of whether a slot generation is currently live (published and refcount > 0).
 * @details Never modifies slot refcounts or PID lease tables.
 * @param consumer Valid consumer handle.
 * @param region_key Canonical region_key.
 * @param object_id Packed object_id.
 * @return 1 if the region exists and the exact slot generation is published with refcount > 0, 0 otherwise.
 */
RDX_SHM_API int32_t rdx_shm_consumer_is_live(rdx_shm_consumer_t *consumer,
                                             const char *region_key,
                                             int64_t object_id);

/**
 * @brief Perform a lock-free generation-checked best-effort copy of a slot payload for topics.
 * @details Never mutates slot refcounts or PID lease tables. Reads slot state before and after
 *          copying payload bytes, returning RDX_SHM_ERR_EXPIRED if the generation does not match
 *          or writing is in progress, RDX_SHM_ERR_TORN if the producer began overwriting the slot
 *          during the copy, or RDX_SHM_ERR_BUF_TOO_SMALL (setting *out_payload_size) if out_buf
 *          cannot hold payload_size bytes.
 * @param consumer Valid consumer handle.
 * @param region_key Canonical region_key.
 * @param object_id Packed object_id.
 * @param out_buf Caller-allocated destination buffer (may be NULL to query required payload size).
 * @param out_buf_capacity Capacity of out_buf in bytes.
 * @param out_payload_size Optional output receiving payload byte size.
 * @param out_meta Optional output receiving slot metadata snapshot.
 * @return RDX_SHM_OK on clean read, RDX_SHM_ERR_EXPIRED, RDX_SHM_ERR_TORN,
 *         RDX_SHM_ERR_BUF_TOO_SMALL, RDX_SHM_ERR_NOT_FOUND, or another negative error code.
 */
RDX_SHM_API int32_t rdx_shm_consumer_topic_try_read(rdx_shm_consumer_t *consumer,
                                                    const char *region_key,
                                                    int64_t object_id,
                                                    void *out_buf,
                                                    uint64_t out_buf_capacity,
                                                    uint64_t *out_payload_size,
                                                    rdx_shm_slot_meta_t *out_meta);

/**
 * @brief Evict and munmap all cached regions with zero local pins whose producer exited or retired the slab.
 * @param consumer Valid consumer handle.
 * @return Number of stale regions evicted and unmapped.
 */
RDX_SHM_API size_t rdx_shm_consumer_prune_dead_regions(rdx_shm_consumer_t *consumer);

/**
 * @brief Return the number of shared-memory regions currently cached by the consumer.
 * @param consumer Valid consumer handle (NULL returns 0).
 * @return Number of cached mapped regions.
 */
RDX_SHM_API size_t rdx_shm_consumer_cached_region_count(const rdx_shm_consumer_t *consumer);

#ifdef __cplusplus
}
#endif

#endif /* REDOXI_SHARED_MEMORY__REDOXI_SHM_C_H_ */
