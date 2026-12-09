#define _POSIX_C_SOURCE 200809L

#include <redoxi_shared_memory/redoxi_shm_c.h>

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

/* ============================================================================
 * Bit-packing constants and shared-memory on-disk layout
 * ============================================================================ */

#define RDX_STATE_GEN_SHIFT 17u
#define RDX_STATE_WRITING_BIT (1ULL << 16)
#define RDX_STATE_REFCOUNT_MASK 0xFFFFULL
#define RDX_STATE_GEN_MASK 0x7FFFFFFFFFFFULL /* 47 bits */

#define RDX_ORPHAN_GRACE_NS 10000000ULL /* 10 ms */
#define RDX_DEFAULT_INITIAL_CAPACITY 4096ULL

typedef struct rdx_shm_slab_header {
    uint64_t magic;
    uint32_t abi_version;
    uint32_t header_flags;
    uint32_t owner_pid;
    uint32_t slab_gen;
    uint64_t owner_start_ticks;
    uint32_t slot_count;
    uint32_t page_size;
    uint64_t header_region_bytes;
    uint64_t slot_capacity_bytes;
    uint64_t slot_stride;
    uint64_t total_bytes;
    _Atomic uint32_t retired;
    _Atomic uint32_t ready;
    _Atomic uint64_t next_lru_seq;
    uint64_t reserved0;
    char region_key[RDX_SHM_REGION_KEY_MAX];
    uint8_t reserved1[32];
} rdx_shm_slab_header_t;

typedef struct rdx_shm_slot_header {
    _Atomic uint64_t state;
    _Atomic uint64_t last_used_seq;
    _Atomic uint64_t orphan_since_ns;
    uint64_t reserved0;
    rdx_shm_slot_meta_t meta;
    uint64_t reserved1;
    _Atomic uint64_t leases[RDX_SHM_MAX_LEASES_PER_SLOT];
} rdx_shm_slot_header_t;

_Static_assert(sizeof(rdx_shm_slot_meta_t) == 88u, "rdx_shm_slot_meta_t ABI layout mismatch");
_Static_assert(sizeof(rdx_shm_token_t) == 96u, "rdx_shm_token_t ABI layout mismatch");
_Static_assert(sizeof(rdx_shm_producer_stats_t) == 120u, "rdx_shm_producer_stats_t ABI layout mismatch");
_Static_assert(sizeof(rdx_shm_slab_header_t) == 192u, "rdx_shm_slab_header_t must be 64B-aligned");
_Static_assert(sizeof(rdx_shm_slot_header_t) == 256u, "rdx_shm_slot_header_t must be 4 cache lines");

/* ============================================================================
 * Internal data structures
 * ============================================================================ */

typedef struct rdx_shm_producer_slab {
    char region_key[RDX_SHM_REGION_KEY_MAX];
    char shm_name[RDX_SHM_REGION_KEY_MAX + 2u];
    uint32_t slab_gen;
    uint32_t slot_count;
    uint64_t header_region_bytes;
    uint64_t slot_capacity_bytes;
    uint64_t slot_stride;
    uint64_t payload_region_bytes;
    rdx_shm_slab_header_t *hdr;
    rdx_shm_slot_header_t *slots;
    uint8_t *payload_base;
    struct rdx_shm_producer_slab *next_retired;
} rdx_shm_producer_slab_t;

struct rdx_shm_producer {
    pthread_mutex_t mutex;
    char node_name[40];
    uint32_t owner_pid;
    uint64_t owner_start_ticks;
    uint32_t slot_count;
    uint32_t flags;
    rdx_shm_producer_slab_t *active_slab;
    rdx_shm_producer_slab_t *retired_head;
    uint32_t retired_count;
    uint64_t total_puts;
    uint64_t total_growths;
    uint64_t total_reclaimed_leases;
    uint64_t total_swept_orphans;
};

typedef struct rdx_shm_mapped_region {
    char region_key[RDX_SHM_REGION_KEY_MAX];
    uint32_t owner_pid;
    uint64_t owner_start_ticks;
    uint32_t slot_count;
    uint64_t header_region_bytes;
    uint64_t slot_capacity_bytes;
    uint64_t slot_stride;
    uint64_t payload_region_bytes;
    rdx_shm_slab_header_t *hdr;
    rdx_shm_slot_header_t *slots;
    const uint8_t *payload_base;
    _Atomic uint32_t pin_count;
    bool in_cache;
    struct rdx_shm_mapped_region *next;
} rdx_shm_mapped_region_t;

struct rdx_shm_consumer {
    pthread_mutex_t mutex;
    rdx_shm_mapped_region_t *regions_head;
    _Atomic size_t cached_count;
};

struct rdx_shm_lease {
    rdx_shm_mapped_region_t *region;
    uint64_t generation;
    uint32_t slot_idx;
    uint32_t owner_pid;
};

/* Process-wide monotonic slab generation counter so multiple producers in one PID never collide. */
static _Atomic uint32_t g_process_slab_gen = 0u;

/* ============================================================================
 * Helper utilities
 * ============================================================================ */

static inline uint64_t rdx_state_gen(uint64_t s)
{
    return (s >> RDX_STATE_GEN_SHIFT) & RDX_STATE_GEN_MASK;
}

static inline uint64_t rdx_state_writing(uint64_t s)
{
    return (s & RDX_STATE_WRITING_BIT) != 0ULL ? 1ULL : 0ULL;
}

static inline uint64_t rdx_state_refcount(uint64_t s)
{
    return s & RDX_STATE_REFCOUNT_MASK;
}

static inline uint64_t rdx_state_make(uint64_t gen, uint64_t writing, uint64_t refcount)
{
    return ((gen & RDX_STATE_GEN_MASK) << RDX_STATE_GEN_SHIFT) |
           (writing ? RDX_STATE_WRITING_BIT : 0ULL) |
           (refcount & RDX_STATE_REFCOUNT_MASK);
}

static inline uint32_t rdx_lease_pid(uint64_t v)
{
    return (uint32_t)(v >> 32);
}

static inline uint16_t rdx_lease_gen_tag(uint64_t v)
{
    return (uint16_t)((v >> 16) & 0xFFFFULL);
}

static inline uint16_t rdx_lease_count(uint64_t v)
{
    return (uint16_t)(v & 0xFFFFULL);
}

static inline uint64_t rdx_lease_make(uint32_t pid, uint16_t gen_tag, uint16_t count)
{
    return (((uint64_t)pid) << 32) | (((uint64_t)gen_tag) << 16) | ((uint64_t)count);
}

static bool rdx_align_up_u64(uint64_t value, uint64_t align, uint64_t *out)
{
    if (align == 0ULL) {
        return false;
    }
    uint64_t rem = value % align;
    if (rem == 0ULL) {
        *out = value;
        return true;
    }
    uint64_t pad = align - rem;
    if (value > UINT64_MAX - pad) {
        return false;
    }
    *out = value + pad;
    return true;
}

static uint64_t rdx_get_page_size(void)
{
    long ps = sysconf(_SC_PAGESIZE);
    if (ps <= 0) {
        return 4096ULL;
    }
    return (uint64_t)ps;
}

static uint64_t rdx_monotonic_now_ns(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0ULL;
    }
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static uint64_t rdx_realtime_now_ns(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_REALTIME, &ts) != 0) {
        return 0ULL;
    }
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static bool rdx_is_valid_region_key(const char *key)
{
    if (key == NULL || key[0] == '\0') {
        return false;
    }
    size_t len = 0u;
    for (; key[len] != '\0'; ++len) {
        if (len >= RDX_SHM_REGION_KEY_MAX - 1u) {
            return false;
        }
        if (key[len] == '/') {
            return false;
        }
    }
    if ((len == 1u && key[0] == '.') || (len == 2u && key[0] == '.' && key[1] == '.')) {
        return false;
    }
    return true;
}

static void rdx_sanitize_node_name(const char *raw, char *out, size_t out_cap)
{
    if (out == NULL || out_cap < 2u) {
        return;
    }
    size_t w = 0u;
    bool prev_us = true;
    if (raw != NULL) {
        for (size_t i = 0u; raw[i] != '\0' && w + 1u < out_cap; ++i) {
            unsigned char ch = (unsigned char)raw[i];
            if (isalnum(ch)) {
                out[w++] = (char)tolower(ch);
                prev_us = false;
            } else if (!prev_us && w + 1u < out_cap) {
                out[w++] = '_';
                prev_us = true;
            }
        }
    }
    while (w > 0u && out[w - 1u] == '_') {
        --w;
    }
    if (w == 0u) {
        const char *fallback = "proc";
        size_t flen = strlen(fallback);
        if (flen >= out_cap) {
            flen = out_cap - 1u;
        }
        memcpy(out, fallback, flen);
        w = flen;
    }
    out[w] = '\0';
}

/* Read Linux /proc/<pid>/stat to extract state (field 3) and starttime (field 22).
 * Returns true if /proc/<pid>/stat was read and parsed cleanly. */
static bool rdx_read_proc_stat(uint32_t pid, char *out_state, uint64_t *out_start_ticks)
{
    if (pid == 0u) {
        return false;
    }
    char path[64];
    int n = snprintf(path, sizeof(path), "/proc/%u/stat", pid);
    if (n <= 0 || (size_t)n >= sizeof(path)) {
        return false;
    }

    int fd = open(path, O_RDONLY);
    if (fd < 0) {
        return false;
    }

    char buf[1024];
    ssize_t bytes_read = read(fd, buf, sizeof(buf) - 1u);
    close(fd);
    if (bytes_read <= 0) {
        return false;
    }
    buf[(size_t)bytes_read] = '\0';

    /* Field 2 is (comm) which may contain spaces and ')'; locate the LAST ')'. */
    const char *rparen = strrchr(buf, ')');
    if (rparen == NULL) {
        return false;
    }

    const char *p = rparen + 1;
    while (*p == ' ') {
        ++p;
    }
    if (*p == '\0') {
        return false;
    }
    if (out_state != NULL) {
        *out_state = *p;
    }

    /* Advance past field 3 (state) and skip fields 4..21 (18 whitespace-separated tokens). */
    while (*p != '\0' && *p != ' ') {
        ++p;
    }
    for (int field = 4; field <= 21; ++field) {
        while (*p == ' ') {
            ++p;
        }
        if (*p == '\0') {
            return false;
        }
        while (*p != '\0' && *p != ' ') {
            ++p;
        }
    }
    while (*p == ' ') {
        ++p;
    }
    if (*p == '\0') {
        return false;
    }

    char *endptr = NULL;
    errno = 0;
    unsigned long long ticks = strtoull(p, &endptr, 10);
    if (errno != 0 || endptr == p) {
        return false;
    }
    if (out_start_ticks != NULL) {
        *out_start_ticks = (uint64_t)ticks;
    }
    return true;
}

/* Zombie-safe OS PID liveness check. */
static bool rdx_is_pid_alive(uint32_t pid)
{
    if (pid == 0u) {
        return false;
    }
    if (pid == (uint32_t)getpid()) {
        return true;
    }

    if (kill((pid_t)pid, 0) != 0) {
        if (errno == ESRCH) {
            return false;
        }
        /* EPERM: process exists under another UID; inspect /proc if readable. */
    }

    char state = '\0';
    uint64_t ticks = 0ULL;
    if (!rdx_read_proc_stat(pid, &state, &ticks)) {
        /* If /proc/<pid>/stat vanished between kill() and open(), verify via kill() again. */
        if (kill((pid_t)pid, 0) != 0 && errno == ESRCH) {
            return false;
        }
        /* If /proc is restricted/unavailable but kill(pid, 0) succeeded, assume alive. */
        return true;
    }

    if (state == 'Z' || state == 'X' || state == 'x') {
        return false;
    }
    return true;
}

static bool rdx_is_owner_alive(uint32_t owner_pid, uint64_t owner_start_ticks)
{
    if (owner_pid == 0u) {
        return false;
    }
    if (owner_pid == (uint32_t)getpid()) {
        return true;
    }
    if (kill((pid_t)owner_pid, 0) != 0 && errno == ESRCH) {
        return false;
    }
    char state = '\0';
    uint64_t current_ticks = 0ULL;
    if (!rdx_read_proc_stat(owner_pid, &state, &current_ticks)) {
        if (kill((pid_t)owner_pid, 0) != 0 && errno == ESRCH) {
            return false;
        }
        return true;
    }
    if (state == 'Z' || state == 'X' || state == 'x') {
        return false;
    }
    if (owner_start_ticks != 0ULL && current_ticks != 0ULL && current_ticks != owner_start_ticks) {
        /* PID was recycled by the OS after the original producer exited. */
        return false;
    }
    return true;
}

static uint32_t rdx_resolve_slot_count(uint32_t requested, int32_t *out_err)
{
    *out_err = RDX_SHM_OK;
    if (requested != 0u) {
        if (requested < RDX_SHM_MIN_SLOT_COUNT || requested > RDX_SHM_MAX_SLOT_COUNT) {
            *out_err = RDX_SHM_ERR_INVALID_ARG;
            return 0u;
        }
        return requested;
    }

    const char *env_val = getenv("RDX_SHM_SLOT_COUNT");
    if (env_val != NULL && env_val[0] != '\0') {
        char *endptr = NULL;
        errno = 0;
        unsigned long parsed = strtoul(env_val, &endptr, 10);
        if (errno == 0 && endptr != env_val && *endptr == '\0' &&
            parsed >= RDX_SHM_MIN_SLOT_COUNT && parsed <= RDX_SHM_MAX_SLOT_COUNT) {
            return (uint32_t)parsed;
        }
    }
    return RDX_SHM_DEFAULT_SLOT_COUNT;
}

/* ============================================================================
 * Lock-free slot lease primitives (shared by producer and consumer)
 * ============================================================================ */

static int32_t rdx_slot_acquire_lease(rdx_shm_slot_header_t *slot,
                                      uint64_t expected_gen,
                                      uint32_t caller_pid)
{
    uint64_t cur = atomic_load_explicit(&slot->state, memory_order_acquire);
    for (;;) {
        if (rdx_state_gen(cur) != expected_gen ||
            rdx_state_writing(cur) != 0ULL ||
            rdx_state_refcount(cur) == 0ULL ||
            rdx_state_refcount(cur) >= RDX_STATE_REFCOUNT_MASK) {
            return RDX_SHM_ERR_EXPIRED;
        }
        uint64_t next = cur + 1ULL;
        if (atomic_compare_exchange_weak_explicit(
                &slot->state, &cur, next, memory_order_acq_rel, memory_order_acquire)) {
            break;
        }
    }

    const uint16_t gen_tag = (uint16_t)(expected_gen & 0xFFFFu);
    bool recorded = false;
    for (int attempt = 0; attempt < 64 && !recorded; ++attempt) {
        /* Pass 1: coalesce into an existing entry for (caller_pid, gen_tag). */
        for (uint32_t i = 0u; i < RDX_SHM_MAX_LEASES_PER_SLOT; ++i) {
            uint64_t entry = atomic_load_explicit(&slot->leases[i], memory_order_acquire);
            if (entry != 0ULL &&
                rdx_lease_pid(entry) == caller_pid &&
                rdx_lease_gen_tag(entry) == gen_tag) {
                uint16_t cnt = rdx_lease_count(entry);
                if (cnt > 0u && cnt < 0xFFFFu) {
                    uint64_t updated = rdx_lease_make(caller_pid, gen_tag, (uint16_t)(cnt + 1u));
                    if (atomic_compare_exchange_strong_explicit(
                            &slot->leases[i], &entry, updated,
                            memory_order_acq_rel, memory_order_acquire)) {
                        recorded = true;
                        break;
                    }
                }
            }
        }
        if (recorded) {
            break;
        }

        /* Pass 2: claim an empty lease entry. */
        for (uint32_t i = 0u; i < RDX_SHM_MAX_LEASES_PER_SLOT; ++i) {
            uint64_t empty = 0ULL;
            uint64_t fresh = rdx_lease_make(caller_pid, gen_tag, 1u);
            if (atomic_compare_exchange_strong_explicit(
                    &slot->leases[i], &empty, fresh,
                    memory_order_acq_rel, memory_order_acquire)) {
                recorded = true;
                break;
            }
        }
    }

    if (!recorded) {
        /* Roll back refcount increment cleanly on lease table exhaustion. */
        uint64_t rb = atomic_load_explicit(&slot->state, memory_order_acquire);
        while (rdx_state_gen(rb) == expected_gen &&
               rdx_state_writing(rb) == 0ULL &&
               rdx_state_refcount(rb) > 0ULL) {
            uint64_t prev = rb - 1ULL;
            if (atomic_compare_exchange_weak_explicit(
                    &slot->state, &rb, prev, memory_order_acq_rel, memory_order_acquire)) {
                break;
            }
        }
        return RDX_SHM_ERR_LEASE_TABLE_FULL;
    }

    return RDX_SHM_OK;
}

static void rdx_slot_release_lease(rdx_shm_slot_header_t *slot,
                                   uint64_t expected_gen,
                                   uint32_t caller_pid)
{
    uint64_t cur = atomic_load_explicit(&slot->state, memory_order_acquire);
    if (rdx_state_gen(cur) != expected_gen ||
        rdx_state_writing(cur) != 0ULL ||
        rdx_state_refcount(cur) == 0ULL) {
        return;
    }

    /* Step 1: decrement (caller_pid, gen_tag) in leases[] while state.refcount >= 1
     * prevents the producer from recycling the slot underneath us. */
    const uint16_t gen_tag = (uint16_t)(expected_gen & 0xFFFFu);
    bool removed_entry = false;
    for (int attempt = 0; attempt < 64 && !removed_entry; ++attempt) {
        bool saw_match = false;
        for (uint32_t i = 0u; i < RDX_SHM_MAX_LEASES_PER_SLOT; ++i) {
            uint64_t entry = atomic_load_explicit(&slot->leases[i], memory_order_acquire);
            if (entry != 0ULL &&
                rdx_lease_pid(entry) == caller_pid &&
                rdx_lease_gen_tag(entry) == gen_tag) {
                uint16_t cnt = rdx_lease_count(entry);
                if (cnt == 0u) {
                    continue;
                }
                saw_match = true;
                uint64_t next_entry = (cnt == 1u)
                                          ? 0ULL
                                          : rdx_lease_make(caller_pid, gen_tag, (uint16_t)(cnt - 1u));
                if (atomic_compare_exchange_strong_explicit(
                        &slot->leases[i], &entry, next_entry,
                        memory_order_acq_rel, memory_order_acquire)) {
                    removed_entry = true;
                    break;
                }
            }
        }
        if (!saw_match) {
            /* Lease was already reclaimed or never existed; do not underflow refcount. */
            return;
        }
    }

    if (!removed_entry) {
        return;
    }

    /* Step 2: decrement state.refcount via generation-checked CAS. */
    cur = atomic_load_explicit(&slot->state, memory_order_acquire);
    while (rdx_state_gen(cur) == expected_gen &&
           rdx_state_writing(cur) == 0ULL &&
           rdx_state_refcount(cur) > 0ULL) {
        uint64_t next = cur - 1ULL;
        if (atomic_compare_exchange_weak_explicit(
                &slot->state, &cur, next, memory_order_acq_rel, memory_order_acquire)) {
            break;
        }
    }
}

/* ============================================================================
 * Producer slab lifecycle and dead-lease reclamation
 * ============================================================================ */

static void rdx_producer_slab_destroy(rdx_shm_producer_slab_t *slab, bool unlink_shm)
{
    if (slab == NULL) {
        return;
    }
    if (slab->hdr != NULL) {
        atomic_store_explicit(&slab->hdr->retired, 1u, memory_order_release);
    }
    if (unlink_shm && slab->shm_name[0] != '\0') {
        shm_unlink(slab->shm_name);
    }
    if (slab->payload_base != NULL && slab->payload_region_bytes > 0ULL) {
        munmap(slab->payload_base, (size_t)slab->payload_region_bytes);
    }
    if (slab->hdr != NULL && slab->header_region_bytes > 0ULL) {
        munmap(slab->hdr, (size_t)slab->header_region_bytes);
    }
    free(slab);
}

static int32_t rdx_producer_slab_create(rdx_shm_producer_t *producer,
                                        uint64_t slot_capacity_bytes,
                                        rdx_shm_producer_slab_t **out_slab)
{
    const uint64_t page_size = rdx_get_page_size();
    const uint32_t slot_count = producer->slot_count;

    if (slot_capacity_bytes < RDX_SHM_PAYLOAD_ALIGN) {
        slot_capacity_bytes = RDX_SHM_PAYLOAD_ALIGN;
    }

    uint64_t slot_stride = 0ULL;
    if (!rdx_align_up_u64(slot_capacity_bytes, RDX_SHM_PAYLOAD_ALIGN, &slot_stride)) {
        return RDX_SHM_ERR_NO_SPACE;
    }

    const uint64_t raw_header_bytes =
        (uint64_t)sizeof(rdx_shm_slab_header_t) +
        (uint64_t)slot_count * (uint64_t)sizeof(rdx_shm_slot_header_t);
    uint64_t header_region_bytes = 0ULL;
    if (!rdx_align_up_u64(raw_header_bytes, page_size, &header_region_bytes)) {
        return RDX_SHM_ERR_NO_SPACE;
    }

    if (slot_stride > UINT64_MAX / (uint64_t)slot_count) {
        return RDX_SHM_ERR_NO_SPACE;
    }
    const uint64_t payload_region_bytes = slot_stride * (uint64_t)slot_count;
    if (payload_region_bytes > UINT64_MAX - header_region_bytes) {
        return RDX_SHM_ERR_NO_SPACE;
    }
    const uint64_t total_bytes = header_region_bytes + payload_region_bytes;
    if (total_bytes > (uint64_t)INT64_MAX || (uint64_t)(size_t)payload_region_bytes != payload_region_bytes) {
        return RDX_SHM_ERR_NO_SPACE;
    }

    rdx_shm_producer_slab_t *slab = (rdx_shm_producer_slab_t *)calloc(1u, sizeof(*slab));
    if (slab == NULL) {
        return RDX_SHM_ERR_NO_MEM;
    }

    int fd = -1;
    uint32_t slab_gen = 0u;
    for (int retry = 0; retry < 16; ++retry) {
        slab_gen = atomic_fetch_add_explicit(&g_process_slab_gen, 1u, memory_order_relaxed) + 1u;
        int n = snprintf(slab->region_key, sizeof(slab->region_key),
                         "rdx_%s_%u_%u", producer->node_name, producer->owner_pid, slab_gen);
        if (n <= 0 || (size_t)n >= sizeof(slab->region_key)) {
            /* Trim node name further if needed so key always fits <= 63 chars. */
            n = snprintf(slab->region_key, sizeof(slab->region_key),
                         "rdx_%.24s_%u_%u", producer->node_name, producer->owner_pid, slab_gen);
            if (n <= 0 || (size_t)n >= sizeof(slab->region_key)) {
                free(slab);
                return RDX_SHM_ERR_INVALID_ARG;
            }
        }
        slab->shm_name[0] = '/';
        memcpy(slab->shm_name + 1u, slab->region_key, (size_t)n + 1u);

        fd = shm_open(slab->shm_name, O_CREAT | O_EXCL | O_RDWR, 0600);
        if (fd >= 0) {
            break;
        }
        if (errno != EEXIST) {
            int saved_err = errno;
            free(slab);
            return (saved_err == ENOSPC || saved_err == EDQUOT) ? RDX_SHM_ERR_NO_SPACE : RDX_SHM_ERR_SYS;
        }
    }

    if (fd < 0) {
        free(slab);
        return RDX_SHM_ERR_SYS;
    }

    if (ftruncate(fd, (off_t)total_bytes) != 0) {
        int saved_err = errno;
        close(fd);
        shm_unlink(slab->shm_name);
        free(slab);
        return (saved_err == ENOSPC || saved_err == EFBIG || saved_err == EDQUOT || saved_err == EINVAL)
                   ? RDX_SHM_ERR_NO_SPACE
                   : RDX_SHM_ERR_SYS;
    }

    /* Up-front backing-space verification to prevent mid-frame SIGBUS on constrained tmpfs. */
    int falloc_rc = 0;
    do {
        falloc_rc = posix_fallocate(fd, 0, (off_t)total_bytes);
    } while (falloc_rc == EINTR);

    if (falloc_rc != 0) {
        if (falloc_rc == ENOSPC || falloc_rc == EFBIG || falloc_rc == EDQUOT) {
            close(fd);
            shm_unlink(slab->shm_name);
            free(slab);
            return RDX_SHM_ERR_NO_SPACE;
        }
        if (falloc_rc != EOPNOTSUPP && falloc_rc != ENOTSUP && falloc_rc != EINVAL) {
            close(fd);
            shm_unlink(slab->shm_name);
            free(slab);
            return RDX_SHM_ERR_SYS;
        }
        /* EOPNOTSUPP/ENOTSUP: fall back to ftruncate backing already completed above. */
    }

    void *hdr_map = mmap(NULL, (size_t)header_region_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (hdr_map == MAP_FAILED) {
        int saved_err = errno;
        close(fd);
        shm_unlink(slab->shm_name);
        free(slab);
        return (saved_err == ENOMEM) ? RDX_SHM_ERR_NO_MEM : RDX_SHM_ERR_SYS;
    }

    void *payload_map = mmap(NULL, (size_t)payload_region_bytes, PROT_READ | PROT_WRITE, MAP_SHARED,
                             fd, (off_t)header_region_bytes);
    close(fd);
    if (payload_map == MAP_FAILED) {
        int saved_err = errno;
        munmap(hdr_map, (size_t)header_region_bytes);
        shm_unlink(slab->shm_name);
        free(slab);
        return (saved_err == ENOMEM) ? RDX_SHM_ERR_NO_MEM : RDX_SHM_ERR_SYS;
    }

    memset(hdr_map, 0, (size_t)header_region_bytes);

    slab->slab_gen = slab_gen;
    slab->slot_count = slot_count;
    slab->header_region_bytes = header_region_bytes;
    slab->slot_capacity_bytes = slot_capacity_bytes;
    slab->slot_stride = slot_stride;
    slab->payload_region_bytes = payload_region_bytes;
    slab->hdr = (rdx_shm_slab_header_t *)hdr_map;
    slab->slots = (rdx_shm_slot_header_t *)((uint8_t *)hdr_map + sizeof(rdx_shm_slab_header_t));
    slab->payload_base = (uint8_t *)payload_map;

    slab->hdr->magic = RDX_SHM_MAGIC;
    slab->hdr->abi_version = RDX_SHM_ABI_VERSION;
    slab->hdr->header_flags = 0u;
    slab->hdr->owner_pid = producer->owner_pid;
    slab->hdr->slab_gen = slab_gen;
    slab->hdr->owner_start_ticks = producer->owner_start_ticks;
    slab->hdr->slot_count = slot_count;
    slab->hdr->page_size = (uint32_t)page_size;
    slab->hdr->header_region_bytes = header_region_bytes;
    slab->hdr->slot_capacity_bytes = slot_capacity_bytes;
    slab->hdr->slot_stride = slot_stride;
    slab->hdr->total_bytes = total_bytes;
    atomic_init(&slab->hdr->retired, 0u);
    atomic_init(&slab->hdr->next_lru_seq, 0ULL);
    memcpy(slab->hdr->region_key, slab->region_key, RDX_SHM_REGION_KEY_MAX);

    for (uint32_t i = 0u; i < slot_count; ++i) {
        atomic_init(&slab->slots[i].state, 0ULL);
        atomic_init(&slab->slots[i].last_used_seq, 0ULL);
        atomic_init(&slab->slots[i].orphan_since_ns, 0ULL);
        for (uint32_t j = 0u; j < RDX_SHM_MAX_LEASES_PER_SLOT; ++j) {
            atomic_init(&slab->slots[i].leases[j], 0ULL);
        }
    }

    /* Publish header readiness with release semantics so consumers see initialized fields. */
    atomic_store_explicit(&slab->hdr->ready, 1u, memory_order_release);

    *out_slab = slab;
    return RDX_SHM_OK;
}

static uint64_t rdx_reclaim_dead_leases_on_slab(rdx_shm_producer_slab_t *slab, uint32_t producer_pid)
{
    if (slab == NULL) {
        return 0ULL;
    }
    uint64_t total_reclaimed = 0ULL;

    for (uint32_t idx = 0u; idx < slab->slot_count; ++idx) {
        rdx_shm_slot_header_t *slot = &slab->slots[idx];
        uint64_t s = atomic_load_explicit(&slot->state, memory_order_acquire);
        if (rdx_state_writing(s) != 0ULL || rdx_state_refcount(s) == 0ULL) {
            atomic_store_explicit(&slot->orphan_since_ns, 0ULL, memory_order_relaxed);
            continue;
        }

        const uint64_t gen = rdx_state_gen(s);
        const uint16_t gen_tag = (uint16_t)(gen & 0xFFFFu);

        for (uint32_t i = 0u; i < RDX_SHM_MAX_LEASES_PER_SLOT; ++i) {
            uint64_t entry = atomic_load_explicit(&slot->leases[i], memory_order_acquire);
            if (entry == 0ULL) {
                continue;
            }
            const uint32_t pid = rdx_lease_pid(entry);
            const uint16_t tag = rdx_lease_gen_tag(entry);
            const uint16_t cnt = rdx_lease_count(entry);
            if (cnt == 0u || tag != gen_tag) {
                continue;
            }
            if (pid != producer_pid && !rdx_is_pid_alive(pid)) {
                if (atomic_compare_exchange_strong_explicit(
                        &slot->leases[i], &entry, 0ULL,
                        memory_order_acq_rel, memory_order_acquire)) {
                    uint64_t cur = atomic_load_explicit(&slot->state, memory_order_acquire);
                    while (rdx_state_gen(cur) == gen &&
                           rdx_state_writing(cur) == 0ULL &&
                           rdx_state_refcount(cur) > 0ULL) {
                        uint64_t rc = rdx_state_refcount(cur);
                        uint64_t dec = ((uint64_t)cnt <= rc) ? (uint64_t)cnt : rc;
                        uint64_t next = rdx_state_make(gen, 0ULL, rc - dec);
                        if (atomic_compare_exchange_weak_explicit(
                                &slot->state, &cur, next,
                                memory_order_acq_rel, memory_order_acquire)) {
                            total_reclaimed += dec;
                            break;
                        }
                    }
                }
            }
        }

        /* Orphan grace check (10 ms): handles SIGKILL in the narrow window between
         * state.refcount++ and leases[] insert, or between leases[] clear and state.refcount--. */
        s = atomic_load_explicit(&slot->state, memory_order_acquire);
        if (rdx_state_gen(s) == gen && rdx_state_writing(s) == 0ULL && rdx_state_refcount(s) > 0ULL) {
            uint64_t lease_sum = 0ULL;
            for (uint32_t i = 0u; i < RDX_SHM_MAX_LEASES_PER_SLOT; ++i) {
                uint64_t entry = atomic_load_explicit(&slot->leases[i], memory_order_acquire);
                if (entry != 0ULL && rdx_lease_gen_tag(entry) == gen_tag) {
                    lease_sum += (uint64_t)rdx_lease_count(entry);
                }
            }
            if (lease_sum == 0ULL) {
                uint64_t now_ns = rdx_monotonic_now_ns();
                uint64_t since = atomic_load_explicit(&slot->orphan_since_ns, memory_order_relaxed);
                if (since == 0ULL) {
                    atomic_store_explicit(&slot->orphan_since_ns, now_ns, memory_order_relaxed);
                } else if (now_ns >= since && (now_ns - since) >= RDX_ORPHAN_GRACE_NS) {
                    /* Double-check leases are still empty before zeroing refcount. */
                    uint64_t verify_sum = 0ULL;
                    for (uint32_t i = 0u; i < RDX_SHM_MAX_LEASES_PER_SLOT; ++i) {
                        uint64_t entry = atomic_load_explicit(&slot->leases[i], memory_order_acquire);
                        if (entry != 0ULL && rdx_lease_gen_tag(entry) == gen_tag) {
                            verify_sum += (uint64_t)rdx_lease_count(entry);
                        }
                    }
                    if (verify_sum == 0ULL) {
                        uint64_t expected = s;
                        uint64_t zeroed = rdx_state_make(gen, 0ULL, 0ULL);
                        if (atomic_compare_exchange_strong_explicit(
                                &slot->state, &expected, zeroed,
                                memory_order_acq_rel, memory_order_acquire)) {
                            total_reclaimed += rdx_state_refcount(s);
                            atomic_store_explicit(&slot->orphan_since_ns, 0ULL, memory_order_relaxed);
                        }
                    } else {
                        atomic_store_explicit(&slot->orphan_since_ns, 0ULL, memory_order_relaxed);
                    }
                }
            } else {
                atomic_store_explicit(&slot->orphan_since_ns, 0ULL, memory_order_relaxed);
            }
        } else {
            atomic_store_explicit(&slot->orphan_since_ns, 0ULL, memory_order_relaxed);
        }
    }

    return total_reclaimed;
}

static bool rdx_slab_has_any_live_lease(const rdx_shm_producer_slab_t *slab)
{
    if (slab == NULL) {
        return false;
    }
    for (uint32_t i = 0u; i < slab->slot_count; ++i) {
        uint64_t s = atomic_load_explicit(&slab->slots[i].state, memory_order_acquire);
        if (rdx_state_writing(s) != 0ULL || rdx_state_refcount(s) > 0ULL) {
            return true;
        }
    }
    return false;
}

/* Reap drained retired slabs (caller holds producer->mutex). */
static void rdx_reap_retired_slabs_locked(rdx_shm_producer_t *producer, bool reclaim_dead)
{
    rdx_shm_producer_slab_t **pp = &producer->retired_head;
    while (*pp != NULL) {
        rdx_shm_producer_slab_t *cur = *pp;
        if (reclaim_dead && rdx_slab_has_any_live_lease(cur)) {
            producer->total_reclaimed_leases +=
                rdx_reclaim_dead_leases_on_slab(cur, producer->owner_pid);
        }
        if (!rdx_slab_has_any_live_lease(cur)) {
            *pp = cur->next_retired;
            if (producer->retired_count > 0u) {
                --producer->retired_count;
            }
            rdx_producer_slab_destroy(cur, true);
        } else {
            pp = &cur->next_retired;
        }
    }
}

static rdx_shm_producer_slab_t *rdx_find_producer_slab_locked(rdx_shm_producer_t *producer,
                                                              const char *region_key)
{
    if (producer->active_slab != NULL &&
        strcmp(producer->active_slab->region_key, region_key) == 0) {
        return producer->active_slab;
    }
    for (rdx_shm_producer_slab_t *cur = producer->retired_head; cur != NULL; cur = cur->next_retired) {
        if (strcmp(cur->region_key, region_key) == 0) {
            return cur;
        }
    }
    return NULL;
}

static int32_t rdx_select_lru_free_slot(const rdx_shm_producer_slab_t *slab,
                                        uint32_t *out_idx,
                                        uint64_t *out_state)
{
    bool found = false;
    uint32_t best_idx = 0u;
    uint64_t best_seq = UINT64_MAX;
    uint64_t best_state = 0ULL;

    for (uint32_t i = 0u; i < slab->slot_count; ++i) {
        uint64_t s = atomic_load_explicit(&slab->slots[i].state, memory_order_acquire);
        if (rdx_state_writing(s) == 0ULL && rdx_state_refcount(s) == 0ULL) {
            uint64_t seq = atomic_load_explicit(&slab->slots[i].last_used_seq, memory_order_relaxed);
            if (!found || seq < best_seq) {
                found = true;
                best_idx = i;
                best_seq = seq;
                best_state = s;
                if (seq == 0ULL) {
                    /* Never-used slot is optimal; stop immediately. */
                    break;
                }
            }
        }
    }

    if (!found) {
        return RDX_SHM_ERR_SLAB_FULL;
    }
    *out_idx = best_idx;
    *out_state = best_state;
    return RDX_SHM_OK;
}

/* ============================================================================
 * Consumer mapped-region cache and split-permission mmap
 * ============================================================================ */

static void rdx_mapped_region_unmap_and_free(rdx_shm_mapped_region_t *region)
{
    if (region == NULL) {
        return;
    }
    if (region->payload_base != NULL && region->payload_region_bytes > 0ULL) {
        munmap((void *)(uintptr_t)region->payload_base, (size_t)region->payload_region_bytes);
    }
    if (region->hdr != NULL && region->header_region_bytes > 0ULL) {
        munmap(region->hdr, (size_t)region->header_region_bytes);
    }
    free(region);
}

static bool rdx_mapped_region_is_stale(const rdx_shm_mapped_region_t *region)
{
    if (region == NULL || region->hdr == NULL) {
        return true;
    }
    if (atomic_load_explicit(&region->hdr->retired, memory_order_acquire) != 0u) {
        return true;
    }
    if (!rdx_is_owner_alive(region->owner_pid, region->owner_start_ticks)) {
        return true;
    }
    return false;
}

static void rdx_consumer_unlink_from_cache_locked(rdx_shm_consumer_t *consumer,
                                                  rdx_shm_mapped_region_t *target)
{
    rdx_shm_mapped_region_t **pp = &consumer->regions_head;
    while (*pp != NULL) {
        if (*pp == target) {
            *pp = target->next;
            target->next = NULL;
            target->in_cache = false;
            atomic_fetch_sub_explicit(&consumer->cached_count, 1u, memory_order_release);
            return;
        }
        pp = &(*pp)->next;
    }
}

/* Collect all pin_count == 0 stale regions into a detached list to unmap outside mutex. */
static rdx_shm_mapped_region_t *rdx_consumer_detach_stale_locked(rdx_shm_consumer_t *consumer,
                                                                 size_t *out_count)
{
    rdx_shm_mapped_region_t *evicted_head = NULL;
    size_t count = 0u;

    rdx_shm_mapped_region_t **pp = &consumer->regions_head;
    while (*pp != NULL) {
        rdx_shm_mapped_region_t *cur = *pp;
        if (atomic_load_explicit(&cur->pin_count, memory_order_acquire) == 0u &&
            rdx_mapped_region_is_stale(cur)) {
            *pp = cur->next;
            cur->in_cache = false;
            cur->next = evicted_head;
            evicted_head = cur;
            atomic_fetch_sub_explicit(&consumer->cached_count, 1u, memory_order_release);
            ++count;
        } else {
            pp = &cur->next;
        }
    }

    if (out_count != NULL) {
        *out_count = count;
    }
    return evicted_head;
}

static void rdx_consumer_free_region_list(rdx_shm_mapped_region_t *head)
{
    while (head != NULL) {
        rdx_shm_mapped_region_t *next = head->next;
        rdx_mapped_region_unmap_and_free(head);
        head = next;
    }
}

static int32_t rdx_consumer_open_region(const char *region_key,
                                        rdx_shm_mapped_region_t **out_region)
{
    char shm_name[RDX_SHM_REGION_KEY_MAX + 2u];
    const size_t key_len = strlen(region_key);
    shm_name[0] = '/';
    memcpy(shm_name + 1u, region_key, key_len + 1u);

    int fd = shm_open(shm_name, O_RDWR, 0);
    if (fd < 0) {
        int saved = errno;
        if (saved == ENOENT) {
            return RDX_SHM_ERR_NOT_FOUND;
        }
        return RDX_SHM_ERR_SYS;
    }

    struct stat st;
    if (fstat(fd, &st) != 0) {
        close(fd);
        return RDX_SHM_ERR_SYS;
    }
    if (st.st_size < (off_t)sizeof(rdx_shm_slab_header_t)) {
        close(fd);
        return RDX_SHM_ERR_CORRUPT;
    }

    const uint64_t page_size = rdx_get_page_size();
    uint64_t probe_bytes = 0ULL;
    if (!rdx_align_up_u64(sizeof(rdx_shm_slab_header_t), page_size, &probe_bytes)) {
        close(fd);
        return RDX_SHM_ERR_CORRUPT;
    }
    if ((uint64_t)st.st_size < probe_bytes) {
        probe_bytes = (uint64_t)st.st_size;
    }

    void *probe_map = mmap(NULL, (size_t)probe_bytes, PROT_READ, MAP_SHARED, fd, 0);
    if (probe_map == MAP_FAILED) {
        int saved = errno;
        close(fd);
        return (saved == ENOMEM) ? RDX_SHM_ERR_NO_MEM : RDX_SHM_ERR_SYS;
    }

    const rdx_shm_slab_header_t *probe_hdr = (const rdx_shm_slab_header_t *)probe_map;
    uint32_t ready = atomic_load_explicit(&probe_hdr->ready, memory_order_acquire);
    for (int spin = 0; ready == 0u && spin < 20; ++spin) {
        struct timespec ts = {0, 50000L}; /* 50 us */
        nanosleep(&ts, NULL);
        ready = atomic_load_explicit(&probe_hdr->ready, memory_order_acquire);
    }

    bool header_ok = false;
    uint32_t owner_pid = 0u;
    uint64_t owner_start_ticks = 0ULL;
    uint32_t slot_count = 0u;
    uint64_t header_region_bytes = 0ULL;
    uint64_t slot_capacity_bytes = 0ULL;
    uint64_t slot_stride = 0ULL;
    uint64_t payload_region_bytes = 0ULL;

    if (ready == 1u &&
        probe_hdr->magic == RDX_SHM_MAGIC &&
        probe_hdr->abi_version == RDX_SHM_ABI_VERSION &&
        probe_hdr->slot_count >= RDX_SHM_MIN_SLOT_COUNT &&
        probe_hdr->slot_count <= RDX_SHM_MAX_SLOT_COUNT &&
        probe_hdr->header_region_bytes >=
            (uint64_t)sizeof(rdx_shm_slab_header_t) +
                (uint64_t)probe_hdr->slot_count * (uint64_t)sizeof(rdx_shm_slot_header_t) &&
        (probe_hdr->header_region_bytes % page_size) == 0ULL &&
        probe_hdr->slot_stride >= probe_hdr->slot_capacity_bytes &&
        probe_hdr->slot_stride >= RDX_SHM_PAYLOAD_ALIGN &&
        (probe_hdr->slot_stride % RDX_SHM_PAYLOAD_ALIGN) == 0ULL &&
        probe_hdr->slot_stride <= UINT64_MAX / (uint64_t)probe_hdr->slot_count) {
        payload_region_bytes = probe_hdr->slot_stride * (uint64_t)probe_hdr->slot_count;
        if (payload_region_bytes <= UINT64_MAX - probe_hdr->header_region_bytes) {
            uint64_t expected_total = probe_hdr->header_region_bytes + payload_region_bytes;
            if (probe_hdr->total_bytes == expected_total &&
                (uint64_t)st.st_size >= expected_total &&
                strncmp(probe_hdr->region_key, region_key, RDX_SHM_REGION_KEY_MAX) == 0) {
                owner_pid = probe_hdr->owner_pid;
                owner_start_ticks = probe_hdr->owner_start_ticks;
                slot_count = probe_hdr->slot_count;
                header_region_bytes = probe_hdr->header_region_bytes;
                slot_capacity_bytes = probe_hdr->slot_capacity_bytes;
                slot_stride = probe_hdr->slot_stride;
                header_ok = true;
            }
        }
    }

    munmap(probe_map, (size_t)probe_bytes);
    if (!header_ok) {
        close(fd);
        return RDX_SHM_ERR_CORRUPT;
    }

    /* Split-permission mmap:
     *   1) Control header region [0, header_region_bytes) -> PROT_READ | PROT_WRITE (atomic leases)
     *   2) Bulk payload region [header_region_bytes, total) -> strictly PROT_READ (hardware RO) */
    void *hdr_map = mmap(NULL, (size_t)header_region_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (hdr_map == MAP_FAILED) {
        int saved = errno;
        close(fd);
        return (saved == ENOMEM) ? RDX_SHM_ERR_NO_MEM : RDX_SHM_ERR_SYS;
    }

    void *payload_map = mmap(NULL, (size_t)payload_region_bytes, PROT_READ, MAP_SHARED,
                             fd, (off_t)header_region_bytes);
    close(fd);
    if (payload_map == MAP_FAILED) {
        int saved = errno;
        munmap(hdr_map, (size_t)header_region_bytes);
        return (saved == ENOMEM) ? RDX_SHM_ERR_NO_MEM : RDX_SHM_ERR_SYS;
    }

    rdx_shm_mapped_region_t *region = (rdx_shm_mapped_region_t *)calloc(1u, sizeof(*region));
    if (region == NULL) {
        munmap(payload_map, (size_t)payload_region_bytes);
        munmap(hdr_map, (size_t)header_region_bytes);
        return RDX_SHM_ERR_NO_MEM;
    }

    memcpy(region->region_key, region_key, key_len + 1u);
    region->owner_pid = owner_pid;
    region->owner_start_ticks = owner_start_ticks;
    region->slot_count = slot_count;
    region->header_region_bytes = header_region_bytes;
    region->slot_capacity_bytes = slot_capacity_bytes;
    region->slot_stride = slot_stride;
    region->payload_region_bytes = payload_region_bytes;
    region->hdr = (rdx_shm_slab_header_t *)hdr_map;
    region->slots = (rdx_shm_slot_header_t *)((uint8_t *)hdr_map + sizeof(rdx_shm_slab_header_t));
    region->payload_base = (const uint8_t *)payload_map;
    atomic_init(&region->pin_count, 1u);
    region->in_cache = false;
    region->next = NULL;

    *out_region = region;
    return RDX_SHM_OK;
}

static int32_t rdx_consumer_get_and_pin_region(rdx_shm_consumer_t *consumer,
                                               const char *region_key,
                                               rdx_shm_mapped_region_t **out_region)
{
    pthread_mutex_lock(&consumer->mutex);
    for (rdx_shm_mapped_region_t *cur = consumer->regions_head; cur != NULL; cur = cur->next) {
        if (strcmp(cur->region_key, region_key) == 0) {
            atomic_fetch_add_explicit(&cur->pin_count, 1u, memory_order_acq_rel);
            pthread_mutex_unlock(&consumer->mutex);
            *out_region = cur;
            return RDX_SHM_OK;
        }
    }
    pthread_mutex_unlock(&consumer->mutex);

    rdx_shm_mapped_region_t *fresh = NULL;
    int32_t rc = rdx_consumer_open_region(region_key, &fresh);
    if (rc != RDX_SHM_OK) {
        return rc;
    }

    rdx_shm_mapped_region_t *evicted = NULL;
    rdx_shm_mapped_region_t *duplicate = NULL;

    pthread_mutex_lock(&consumer->mutex);
    /* Opportunistically evict any dead/retired regions with zero local pins on cache miss. */
    evicted = rdx_consumer_detach_stale_locked(consumer, NULL);

    /* Re-check in case another thread mapped region_key concurrently. */
    for (rdx_shm_mapped_region_t *cur = consumer->regions_head; cur != NULL; cur = cur->next) {
        if (strcmp(cur->region_key, region_key) == 0) {
            atomic_fetch_add_explicit(&cur->pin_count, 1u, memory_order_acq_rel);
            duplicate = fresh;
            fresh = cur;
            break;
        }
    }

    if (duplicate == NULL) {
        fresh->in_cache = true;
        fresh->next = consumer->regions_head;
        consumer->regions_head = fresh;
        atomic_fetch_add_explicit(&consumer->cached_count, 1u, memory_order_release);
    }
    pthread_mutex_unlock(&consumer->mutex);

    if (duplicate != NULL) {
        rdx_mapped_region_unmap_and_free(duplicate);
    }
    if (evicted != NULL) {
        rdx_consumer_free_region_list(evicted);
    }

    *out_region = fresh;
    return RDX_SHM_OK;
}

static void rdx_consumer_unpin_region(rdx_shm_consumer_t *consumer,
                                      rdx_shm_mapped_region_t *region)
{
    if (consumer == NULL || region == NULL) {
        return;
    }

    rdx_shm_mapped_region_t *to_unmap = NULL;

    pthread_mutex_lock(&consumer->mutex);
    uint32_t prev_pins = atomic_fetch_sub_explicit(&region->pin_count, 1u, memory_order_acq_rel);
    if (prev_pins == 1u) {
        if (!region->in_cache) {
            to_unmap = region;
        } else if (rdx_mapped_region_is_stale(region)) {
            rdx_consumer_unlink_from_cache_locked(consumer, region);
            to_unmap = region;
        }
    }
    pthread_mutex_unlock(&consumer->mutex);

    if (to_unmap != NULL) {
        rdx_mapped_region_unmap_and_free(to_unmap);
    }
}

/* ============================================================================
 * Public C11 ABI implementation
 * ============================================================================ */

uint32_t rdx_shm_abi_version(void)
{
    return RDX_SHM_ABI_VERSION;
}

const char *rdx_shm_status_str(int32_t status)
{
    switch ((rdx_shm_status_t)status) {
        case RDX_SHM_OK:
            return "RDX_SHM_OK";
        case RDX_SHM_ERR_INVALID_ARG:
            return "RDX_SHM_ERR_INVALID_ARG";
        case RDX_SHM_ERR_NO_MEM:
            return "RDX_SHM_ERR_NO_MEM";
        case RDX_SHM_ERR_NO_SPACE:
            return "RDX_SHM_ERR_NO_SPACE";
        case RDX_SHM_ERR_SLAB_FULL:
            return "RDX_SHM_ERR_SLAB_FULL";
        case RDX_SHM_ERR_NOT_FOUND:
            return "RDX_SHM_ERR_NOT_FOUND";
        case RDX_SHM_ERR_EXPIRED:
            return "RDX_SHM_ERR_EXPIRED";
        case RDX_SHM_ERR_TORN:
            return "RDX_SHM_ERR_TORN";
        case RDX_SHM_ERR_LEASE_TABLE_FULL:
            return "RDX_SHM_ERR_LEASE_TABLE_FULL";
        case RDX_SHM_ERR_BUF_TOO_SMALL:
            return "RDX_SHM_ERR_BUF_TOO_SMALL";
        case RDX_SHM_ERR_CORRUPT:
            return "RDX_SHM_ERR_CORRUPT";
        case RDX_SHM_ERR_SYS:
            return "RDX_SHM_ERR_SYS";
        default:
            return "RDX_SHM_ERR_UNKNOWN";
    }
}

int64_t rdx_shm_pack_object_id(uint64_t generation, uint32_t slot_idx)
{
    if (generation == 0ULL || generation > RDX_STATE_GEN_MASK || slot_idx > 0xFFFFu) {
        return 0;
    }
    return (int64_t)((generation << 16) | ((uint64_t)slot_idx & 0xFFFFULL));
}

int32_t rdx_shm_unpack_object_id(int64_t object_id,
                                 uint64_t *out_generation,
                                 uint32_t *out_slot_idx)
{
    if (object_id <= 0) {
        return RDX_SHM_ERR_INVALID_ARG;
    }
    const uint64_t raw = (uint64_t)object_id;
    const uint64_t gen = raw >> 16;
    const uint32_t idx = (uint32_t)(raw & 0xFFFFULL);
    if (gen == 0ULL || gen > RDX_STATE_GEN_MASK) {
        return RDX_SHM_ERR_INVALID_ARG;
    }
    if (out_generation != NULL) {
        *out_generation = gen;
    }
    if (out_slot_idx != NULL) {
        *out_slot_idx = idx;
    }
    return RDX_SHM_OK;
}

static bool rdx_parse_pid_from_region_name(const char *name, uint32_t *out_pid)
{
    /* Expected pattern: rdx_<node>_<pid>_<gen> */
    if (strncmp(name, "rdx_", 4u) != 0) {
        return false;
    }
    const char *last_us = strrchr(name, '_');
    if (last_us == NULL || last_us <= name + 4) {
        return false;
    }
    /* Verify trailing <gen> is digits only. */
    const char *gen_p = last_us + 1;
    if (*gen_p == '\0') {
        return false;
    }
    for (const char *p = gen_p; *p != '\0'; ++p) {
        if (!isdigit((unsigned char)*p)) {
            return false;
        }
    }

    const char *prev_us = last_us - 1;
    while (prev_us > name && *prev_us != '_') {
        --prev_us;
    }
    if (*prev_us != '_' || prev_us + 1 >= last_us) {
        return false;
    }

    char pid_buf[16];
    const size_t pid_len = (size_t)(last_us - (prev_us + 1));
    if (pid_len == 0u || pid_len >= sizeof(pid_buf)) {
        return false;
    }
    for (size_t i = 0u; i < pid_len; ++i) {
        if (!isdigit((unsigned char)prev_us[1u + i])) {
            return false;
        }
    }
    memcpy(pid_buf, prev_us + 1, pid_len);
    pid_buf[pid_len] = '\0';

    char *endptr = NULL;
    errno = 0;
    unsigned long parsed = strtoul(pid_buf, &endptr, 10);
    if (errno != 0 || endptr == pid_buf || *endptr != '\0' || parsed == 0UL || parsed > UINT32_MAX) {
        return false;
    }
    *out_pid = (uint32_t)parsed;
    return true;
}

uint64_t rdx_shm_sweep_orphans(void)
{
    DIR *dir = opendir("/dev/shm");
    if (dir == NULL) {
        return 0ULL;
    }

    const uint32_t my_pid = (uint32_t)getpid();
    uint64_t swept = 0ULL;
    struct dirent *ent = NULL;

    while ((ent = readdir(dir)) != NULL) {
        const char *name = ent->d_name;
        if (strncmp(name, "rdx_", 4u) != 0) {
            continue;
        }
        if (!rdx_is_valid_region_key(name)) {
            continue;
        }

        uint32_t pid_from_name = 0u;
        if (!rdx_parse_pid_from_region_name(name, &pid_from_name)) {
            continue;
        }
        if (pid_from_name == my_pid) {
            continue;
        }

        char shm_name[RDX_SHM_REGION_KEY_MAX + 2u];
        const size_t nlen = strlen(name);
        shm_name[0] = '/';
        memcpy(shm_name + 1u, name, nlen + 1u);

        bool should_unlink = false;
        if (!rdx_is_pid_alive(pid_from_name)) {
            should_unlink = true;
        } else {
            /* PID is alive: inspect header start_ticks in case the OS reused the PID. */
            int fd = shm_open(shm_name, O_RDONLY, 0);
            if (fd >= 0) {
                struct stat st;
                if (fstat(fd, &st) == 0 && st.st_size >= (off_t)sizeof(rdx_shm_slab_header_t)) {
                    void *m = mmap(NULL, sizeof(rdx_shm_slab_header_t), PROT_READ, MAP_SHARED, fd, 0);
                    if (m != MAP_FAILED) {
                        const rdx_shm_slab_header_t *hdr = (const rdx_shm_slab_header_t *)m;
                        if (atomic_load_explicit(&hdr->ready, memory_order_acquire) == 1u &&
                            hdr->magic == RDX_SHM_MAGIC &&
                            hdr->abi_version == RDX_SHM_ABI_VERSION) {
                            if (!rdx_is_owner_alive(hdr->owner_pid, hdr->owner_start_ticks)) {
                                should_unlink = true;
                            }
                        }
                        munmap(m, sizeof(rdx_shm_slab_header_t));
                    }
                }
                close(fd);
            }
        }

        if (should_unlink) {
            if (shm_unlink(shm_name) == 0) {
                ++swept;
            }
        }
    }

    closedir(dir);
    return swept;
}

int32_t rdx_shm_producer_create(const rdx_shm_producer_config_t *config,
                                rdx_shm_producer_t **out_producer)
{
    if (out_producer == NULL) {
        return RDX_SHM_ERR_INVALID_ARG;
    }
    *out_producer = NULL;

    int32_t slot_err = RDX_SHM_OK;
    const uint32_t requested_slots = (config != NULL) ? config->slot_count : 0u;
    const uint32_t slot_count = rdx_resolve_slot_count(requested_slots, &slot_err);
    if (slot_err != RDX_SHM_OK) {
        return slot_err;
    }

    rdx_shm_producer_t *producer = (rdx_shm_producer_t *)calloc(1u, sizeof(*producer));
    if (producer == NULL) {
        return RDX_SHM_ERR_NO_MEM;
    }

    if (pthread_mutex_init(&producer->mutex, NULL) != 0) {
        free(producer);
        return RDX_SHM_ERR_SYS;
    }

    rdx_sanitize_node_name((config != NULL) ? config->node_name : NULL,
                           producer->node_name, sizeof(producer->node_name));
    producer->owner_pid = (uint32_t)getpid();
    producer->owner_start_ticks = 0ULL;
    (void)rdx_read_proc_stat(producer->owner_pid, NULL, &producer->owner_start_ticks);
    producer->slot_count = slot_count;
    producer->flags = (config != NULL) ? config->flags : 0u;

    if ((producer->flags & RDX_SHM_PRODUCER_FLAG_NO_ORPHAN_SWEEP) == 0u) {
        producer->total_swept_orphans = rdx_shm_sweep_orphans();
    }

    const uint64_t init_cap = (config != NULL) ? config->initial_slot_capacity : 0ULL;
    if (init_cap > 0ULL) {
        int32_t rc = rdx_producer_slab_create(producer, init_cap, &producer->active_slab);
        if (rc != RDX_SHM_OK) {
            pthread_mutex_destroy(&producer->mutex);
            free(producer);
            return rc;
        }
    }

    *out_producer = producer;
    return RDX_SHM_OK;
}

void rdx_shm_producer_destroy(rdx_shm_producer_t *producer)
{
    if (producer == NULL) {
        return;
    }

    pthread_mutex_lock(&producer->mutex);
    rdx_shm_producer_slab_t *active = producer->active_slab;
    rdx_shm_producer_slab_t *retired = producer->retired_head;
    producer->active_slab = NULL;
    producer->retired_head = NULL;
    producer->retired_count = 0u;
    pthread_mutex_unlock(&producer->mutex);

    rdx_producer_slab_destroy(active, true);
    while (retired != NULL) {
        rdx_shm_producer_slab_t *next = retired->next_retired;
        rdx_producer_slab_destroy(retired, true);
        retired = next;
    }

    pthread_mutex_destroy(&producer->mutex);
    free(producer);
}

int32_t rdx_shm_producer_put(rdx_shm_producer_t *producer,
                             const void *payload,
                             uint64_t payload_size,
                             const rdx_shm_slot_meta_t *meta,
                             rdx_shm_token_t *out_token)
{
    if (producer == NULL || out_token == NULL) {
        return RDX_SHM_ERR_INVALID_ARG;
    }
    if (payload_size > 0ULL && payload == NULL) {
        return RDX_SHM_ERR_INVALID_ARG;
    }

    pthread_mutex_lock(&producer->mutex);

    /* Opportunistically reap drained retired slabs. */
    rdx_reap_retired_slabs_locked(producer, false);

    /* Lazily create first slab or dynamically grow when payload exceeds slot capacity. */
    if (producer->active_slab == NULL) {
        uint64_t target_cap = payload_size > RDX_DEFAULT_INITIAL_CAPACITY
                                  ? payload_size
                                  : RDX_DEFAULT_INITIAL_CAPACITY;
        uint64_t aligned_cap = 0ULL;
        if (!rdx_align_up_u64(target_cap, 4096ULL, &aligned_cap)) {
            pthread_mutex_unlock(&producer->mutex);
            return RDX_SHM_ERR_NO_SPACE;
        }
        int32_t rc = rdx_producer_slab_create(producer, aligned_cap, &producer->active_slab);
        if (rc != RDX_SHM_OK) {
            pthread_mutex_unlock(&producer->mutex);
            return rc;
        }
    } else if (payload_size > producer->active_slab->slot_capacity_bytes) {
        uint64_t aligned_req = 0ULL;
        if (!rdx_align_up_u64(payload_size, 4096ULL, &aligned_req)) {
            pthread_mutex_unlock(&producer->mutex);
            return RDX_SHM_ERR_NO_SPACE;
        }
        const uint64_t old_cap = producer->active_slab->slot_capacity_bytes;
        const uint64_t doubled = (old_cap <= UINT64_MAX / 2ULL) ? (old_cap * 2ULL) : aligned_req;
        const uint64_t new_cap = (aligned_req > doubled) ? aligned_req : doubled;

        rdx_shm_producer_slab_t *new_slab = NULL;
        int32_t rc = rdx_producer_slab_create(producer, new_cap, &new_slab);
        if (rc != RDX_SHM_OK) {
            /* Keep old active slab intact on growth failure (e.g. ENOSPC). */
            pthread_mutex_unlock(&producer->mutex);
            return rc;
        }

        rdx_shm_producer_slab_t *old_slab = producer->active_slab;
        atomic_store_explicit(&old_slab->hdr->retired, 1u, memory_order_release);
        producer->active_slab = new_slab;
        ++producer->total_growths;

        if (!rdx_slab_has_any_live_lease(old_slab)) {
            rdx_producer_slab_destroy(old_slab, true);
        } else {
            old_slab->next_retired = producer->retired_head;
            producer->retired_head = old_slab;
            ++producer->retired_count;
        }
    }

    rdx_shm_producer_slab_t *slab = producer->active_slab;
    uint32_t slot_idx = 0u;
    uint64_t old_state = 0ULL;

    int32_t sel_rc = rdx_select_lru_free_slot(slab, &slot_idx, &old_state);
    if (sel_rc != RDX_SHM_OK) {
        /* All slots leased: run zombie-safe dead-PID reclamation and retry. */
        producer->total_reclaimed_leases +=
            rdx_reclaim_dead_leases_on_slab(slab, producer->owner_pid);
        rdx_reap_retired_slabs_locked(producer, true);
        sel_rc = rdx_select_lru_free_slot(slab, &slot_idx, &old_state);
        if (sel_rc != RDX_SHM_OK) {
            pthread_mutex_unlock(&producer->mutex);
            return RDX_SHM_ERR_SLAB_FULL;
        }
    }

    rdx_shm_slot_header_t *slot = &slab->slots[slot_idx];
    uint64_t old_gen = rdx_state_gen(old_state);
    uint64_t new_gen = old_gen + 1ULL;
    if (new_gen == 0ULL || new_gen > RDX_STATE_GEN_MASK) {
        new_gen = 1ULL;
    }

    uint64_t expected = rdx_state_make(old_gen, 0ULL, 0ULL);
    uint64_t writing_state = rdx_state_make(new_gen, 1ULL, 0ULL);
    if (!atomic_compare_exchange_strong_explicit(
            &slot->state, &expected, writing_state,
            memory_order_acq_rel, memory_order_acquire)) {
        pthread_mutex_unlock(&producer->mutex);
        return RDX_SHM_ERR_SLAB_FULL;
    }

    /* Full barrier ensures weak-memory architectures (ARM64) publish writing=1 before
     * any payload byte or metadata write begins (seqlock writer ordering). */
    atomic_thread_fence(memory_order_seq_cst);

    for (uint32_t i = 0u; i < RDX_SHM_MAX_LEASES_PER_SLOT; ++i) {
        atomic_store_explicit(&slot->leases[i], 0ULL, memory_order_relaxed);
    }
    atomic_store_explicit(&slot->orphan_since_ns, 0ULL, memory_order_relaxed);

    if (payload_size > 0ULL) {
        uint8_t *dst = slab->payload_base + ((size_t)slot_idx * (size_t)slab->slot_stride);
        memcpy(dst, payload, (size_t)payload_size);
    }

    rdx_shm_slot_meta_t local_meta;
    if (meta != NULL) {
        local_meta = *meta;
    } else {
        memset(&local_meta, 0, sizeof(local_meta));
        local_meta.cv_type = -1;
    }
    local_meta.payload_size = payload_size;
    if (local_meta.timestamp_ns == 0ULL) {
        local_meta.timestamp_ns = rdx_realtime_now_ns();
    }
    local_meta.encoding[RDX_SHM_ENCODING_MAX - 1u] = '\0';
    local_meta.dtype[RDX_SHM_DTYPE_MAX - 1u] = '\0';
    slot->meta = local_meta;

    const uint16_t gen_tag = (uint16_t)(new_gen & 0xFFFFu);
    atomic_store_explicit(&slot->leases[0],
                          rdx_lease_make(producer->owner_pid, gen_tag, 1u),
                          memory_order_relaxed);

    uint64_t seq = atomic_fetch_add_explicit(&slab->hdr->next_lru_seq, 1ULL, memory_order_relaxed) + 1ULL;
    atomic_store_explicit(&slot->last_used_seq, seq, memory_order_relaxed);

    /* Publish slot with writing=0, refcount=1 using release semantics. */
    const uint64_t published_state = rdx_state_make(new_gen, 0ULL, 1ULL);
    atomic_store_explicit(&slot->state, published_state, memory_order_release);

    ++producer->total_puts;

    memset(out_token, 0, sizeof(*out_token));
    memcpy(out_token->region_key, slab->region_key, RDX_SHM_REGION_KEY_MAX);
    out_token->generation = new_gen;
    out_token->slot_idx = slot_idx;
    out_token->object_id = rdx_shm_pack_object_id(new_gen, slot_idx);
    out_token->payload_size = payload_size;

    pthread_mutex_unlock(&producer->mutex);
    return RDX_SHM_OK;
}

int32_t rdx_shm_producer_release(rdx_shm_producer_t *producer,
                                 const char *region_key,
                                 int64_t object_id)
{
    if (producer == NULL || !rdx_is_valid_region_key(region_key)) {
        return RDX_SHM_ERR_INVALID_ARG;
    }
    uint64_t gen = 0ULL;
    uint32_t slot_idx = 0u;
    if (rdx_shm_unpack_object_id(object_id, &gen, &slot_idx) != RDX_SHM_OK) {
        return RDX_SHM_ERR_INVALID_ARG;
    }

    pthread_mutex_lock(&producer->mutex);
    rdx_shm_producer_slab_t *slab = rdx_find_producer_slab_locked(producer, region_key);
    if (slab != NULL && slot_idx < slab->slot_count) {
        rdx_slot_release_lease(&slab->slots[slot_idx], gen, producer->owner_pid);
        if (slab != producer->active_slab) {
            rdx_reap_retired_slabs_locked(producer, false);
        }
    }
    pthread_mutex_unlock(&producer->mutex);
    return RDX_SHM_OK;
}

uint64_t rdx_shm_producer_reclaim_dead_leases(rdx_shm_producer_t *producer)
{
    if (producer == NULL) {
        return 0ULL;
    }

    pthread_mutex_lock(&producer->mutex);
    uint64_t reclaimed = 0ULL;
    if (producer->active_slab != NULL) {
        reclaimed += rdx_reclaim_dead_leases_on_slab(producer->active_slab, producer->owner_pid);
    }
    for (rdx_shm_producer_slab_t *cur = producer->retired_head; cur != NULL; cur = cur->next_retired) {
        reclaimed += rdx_reclaim_dead_leases_on_slab(cur, producer->owner_pid);
    }
    producer->total_reclaimed_leases += reclaimed;
    rdx_reap_retired_slabs_locked(producer, false);
    pthread_mutex_unlock(&producer->mutex);

    return reclaimed;
}

int32_t rdx_shm_producer_get_stats(rdx_shm_producer_t *producer,
                                   rdx_shm_producer_stats_t *out_stats)
{
    if (producer == NULL || out_stats == NULL) {
        return RDX_SHM_ERR_INVALID_ARG;
    }

    memset(out_stats, 0, sizeof(*out_stats));

    pthread_mutex_lock(&producer->mutex);
    out_stats->slot_count = producer->slot_count;
    out_stats->retired_slab_count = producer->retired_count;
    out_stats->total_puts = producer->total_puts;
    out_stats->total_growths = producer->total_growths;
    out_stats->total_reclaimed_leases = producer->total_reclaimed_leases;
    out_stats->total_swept_orphans = producer->total_swept_orphans;

    if (producer->active_slab != NULL) {
        const rdx_shm_producer_slab_t *slab = producer->active_slab;
        out_stats->active_slab_gen = slab->slab_gen;
        out_stats->slot_capacity_bytes = slab->slot_capacity_bytes;
        memcpy(out_stats->active_region_key, slab->region_key, RDX_SHM_REGION_KEY_MAX);

        uint32_t leased = 0u;
        for (uint32_t i = 0u; i < slab->slot_count; ++i) {
            uint64_t s = atomic_load_explicit(&slab->slots[i].state, memory_order_acquire);
            if (rdx_state_writing(s) != 0ULL || rdx_state_refcount(s) > 0ULL) {
                ++leased;
            }
        }
        out_stats->active_leased_slots = leased;
    }
    pthread_mutex_unlock(&producer->mutex);

    return RDX_SHM_OK;
}

int32_t rdx_shm_producer_get_slot_refcount(rdx_shm_producer_t *producer,
                                           const char *region_key,
                                           int64_t object_id,
                                           uint32_t *out_refcount)
{
    if (producer == NULL || !rdx_is_valid_region_key(region_key) || out_refcount == NULL) {
        return RDX_SHM_ERR_INVALID_ARG;
    }
    uint64_t gen = 0ULL;
    uint32_t slot_idx = 0u;
    if (rdx_shm_unpack_object_id(object_id, &gen, &slot_idx) != RDX_SHM_OK) {
        return RDX_SHM_ERR_INVALID_ARG;
    }

    pthread_mutex_lock(&producer->mutex);
    rdx_shm_producer_slab_t *slab = rdx_find_producer_slab_locked(producer, region_key);
    if (slab == NULL) {
        pthread_mutex_unlock(&producer->mutex);
        return RDX_SHM_ERR_NOT_FOUND;
    }
    if (slot_idx >= slab->slot_count) {
        pthread_mutex_unlock(&producer->mutex);
        return RDX_SHM_ERR_INVALID_ARG;
    }

    uint64_t s = atomic_load_explicit(&slab->slots[slot_idx].state, memory_order_acquire);
    if (rdx_state_gen(s) == gen && rdx_state_writing(s) == 0ULL) {
        *out_refcount = (uint32_t)rdx_state_refcount(s);
    } else {
        *out_refcount = 0u;
    }
    pthread_mutex_unlock(&producer->mutex);
    return RDX_SHM_OK;
}

int32_t rdx_shm_consumer_create(rdx_shm_consumer_t **out_consumer)
{
    if (out_consumer == NULL) {
        return RDX_SHM_ERR_INVALID_ARG;
    }
    *out_consumer = NULL;

    rdx_shm_consumer_t *consumer = (rdx_shm_consumer_t *)calloc(1u, sizeof(*consumer));
    if (consumer == NULL) {
        return RDX_SHM_ERR_NO_MEM;
    }
    if (pthread_mutex_init(&consumer->mutex, NULL) != 0) {
        free(consumer);
        return RDX_SHM_ERR_SYS;
    }
    atomic_init(&consumer->cached_count, 0u);

    *out_consumer = consumer;
    return RDX_SHM_OK;
}

void rdx_shm_consumer_destroy(rdx_shm_consumer_t *consumer)
{
    if (consumer == NULL) {
        return;
    }

    pthread_mutex_lock(&consumer->mutex);
    rdx_shm_mapped_region_t *head = consumer->regions_head;
    consumer->regions_head = NULL;
    atomic_store_explicit(&consumer->cached_count, 0u, memory_order_release);
    pthread_mutex_unlock(&consumer->mutex);

    rdx_consumer_free_region_list(head);
    pthread_mutex_destroy(&consumer->mutex);
    free(consumer);
}

int32_t rdx_shm_consumer_acquire(rdx_shm_consumer_t *consumer,
                                 const char *region_key,
                                 int64_t object_id,
                                 rdx_shm_lease_view_t *out_view)
{
    if (consumer == NULL || !rdx_is_valid_region_key(region_key) || out_view == NULL) {
        return RDX_SHM_ERR_INVALID_ARG;
    }
    memset(out_view, 0, sizeof(*out_view));

    uint64_t gen = 0ULL;
    uint32_t slot_idx = 0u;
    if (rdx_shm_unpack_object_id(object_id, &gen, &slot_idx) != RDX_SHM_OK) {
        return RDX_SHM_ERR_INVALID_ARG;
    }

    rdx_shm_mapped_region_t *region = NULL;
    int32_t rc = rdx_consumer_get_and_pin_region(consumer, region_key, &region);
    if (rc != RDX_SHM_OK) {
        return rc;
    }

    if (slot_idx >= region->slot_count) {
        rdx_consumer_unpin_region(consumer, region);
        return RDX_SHM_ERR_INVALID_ARG;
    }

    const uint32_t caller_pid = (uint32_t)getpid();
    rdx_shm_slot_header_t *slot = &region->slots[slot_idx];
    rc = rdx_slot_acquire_lease(slot, gen, caller_pid);
    if (rc != RDX_SHM_OK) {
        rdx_consumer_unpin_region(consumer, region);
        return rc;
    }

    rdx_shm_slot_meta_t local_meta = slot->meta;
    if (local_meta.payload_size > region->slot_capacity_bytes) {
        rdx_slot_release_lease(slot, gen, caller_pid);
        rdx_consumer_unpin_region(consumer, region);
        return RDX_SHM_ERR_CORRUPT;
    }
    local_meta.encoding[RDX_SHM_ENCODING_MAX - 1u] = '\0';
    local_meta.dtype[RDX_SHM_DTYPE_MAX - 1u] = '\0';

    rdx_shm_lease_t *lease = (rdx_shm_lease_t *)calloc(1u, sizeof(*lease));
    if (lease == NULL) {
        rdx_slot_release_lease(slot, gen, caller_pid);
        rdx_consumer_unpin_region(consumer, region);
        return RDX_SHM_ERR_NO_MEM;
    }

    lease->region = region;
    lease->generation = gen;
    lease->slot_idx = slot_idx;
    lease->owner_pid = caller_pid;

    out_view->lease = lease;
    out_view->payload = region->payload_base + ((size_t)slot_idx * (size_t)region->slot_stride);
    out_view->payload_size = local_meta.payload_size;
    out_view->generation = gen;
    out_view->slot_idx = slot_idx;
    out_view->reserved = 0u;
    out_view->meta = local_meta;
    memcpy(out_view->region_key, region->region_key, RDX_SHM_REGION_KEY_MAX);

    return RDX_SHM_OK;
}

int32_t rdx_shm_consumer_release(rdx_shm_consumer_t *consumer, rdx_shm_lease_t *lease)
{
    if (consumer == NULL) {
        return RDX_SHM_ERR_INVALID_ARG;
    }
    if (lease == NULL) {
        return RDX_SHM_OK;
    }

    rdx_shm_mapped_region_t *region = lease->region;
    if (region != NULL && lease->slot_idx < region->slot_count) {
        rdx_slot_release_lease(&region->slots[lease->slot_idx], lease->generation, lease->owner_pid);
    }

    free(lease);

    if (region != NULL) {
        rdx_consumer_unpin_region(consumer, region);
    }
    return RDX_SHM_OK;
}

int32_t rdx_shm_consumer_is_live(rdx_shm_consumer_t *consumer,
                                 const char *region_key,
                                 int64_t object_id)
{
    if (consumer == NULL || !rdx_is_valid_region_key(region_key)) {
        return 0;
    }

    uint64_t gen = 0ULL;
    uint32_t slot_idx = 0u;
    if (rdx_shm_unpack_object_id(object_id, &gen, &slot_idx) != RDX_SHM_OK) {
        return 0;
    }

    rdx_shm_mapped_region_t *region = NULL;
    if (rdx_consumer_get_and_pin_region(consumer, region_key, &region) != RDX_SHM_OK) {
        return 0;
    }

    int32_t live = 0;
    if (slot_idx < region->slot_count) {
        uint64_t s = atomic_load_explicit(&region->slots[slot_idx].state, memory_order_acquire);
        if (rdx_state_gen(s) == gen &&
            rdx_state_writing(s) == 0ULL &&
            rdx_state_refcount(s) > 0ULL) {
            live = 1;
        }
    }

    rdx_consumer_unpin_region(consumer, region);
    return live;
}

int32_t rdx_shm_consumer_topic_try_read(rdx_shm_consumer_t *consumer,
                                        const char *region_key,
                                        int64_t object_id,
                                        void *out_buf,
                                        uint64_t out_buf_capacity,
                                        uint64_t *out_payload_size,
                                        rdx_shm_slot_meta_t *out_meta)
{
    if (consumer == NULL || !rdx_is_valid_region_key(region_key)) {
        return RDX_SHM_ERR_INVALID_ARG;
    }

    uint64_t gen = 0ULL;
    uint32_t slot_idx = 0u;
    if (rdx_shm_unpack_object_id(object_id, &gen, &slot_idx) != RDX_SHM_OK) {
        return RDX_SHM_ERR_INVALID_ARG;
    }

    rdx_shm_mapped_region_t *region = NULL;
    int32_t rc = rdx_consumer_get_and_pin_region(consumer, region_key, &region);
    if (rc != RDX_SHM_OK) {
        return rc;
    }

    if (slot_idx >= region->slot_count) {
        rdx_consumer_unpin_region(consumer, region);
        return RDX_SHM_ERR_INVALID_ARG;
    }

    const rdx_shm_slot_header_t *slot = &region->slots[slot_idx];

    /* Pure read-only seqlock against slot->state: never touches refcount or leases[]. */
    const uint64_t s1 = atomic_load_explicit(&slot->state, memory_order_acquire);
    if (rdx_state_gen(s1) != gen || rdx_state_writing(s1) != 0ULL) {
        rdx_consumer_unpin_region(consumer, region);
        return RDX_SHM_ERR_EXPIRED;
    }

    rdx_shm_slot_meta_t local_meta = slot->meta;
    if (local_meta.payload_size > region->slot_capacity_bytes) {
        atomic_thread_fence(memory_order_acquire);
        const uint64_t s_chk = atomic_load_explicit(&slot->state, memory_order_acquire);
        rdx_consumer_unpin_region(consumer, region);
        return ((s_chk >> 16) != (s1 >> 16)) ? RDX_SHM_ERR_TORN : RDX_SHM_ERR_CORRUPT;
    }

    if (local_meta.payload_size > 0ULL && (out_buf == NULL || out_buf_capacity < local_meta.payload_size)) {
        atomic_thread_fence(memory_order_acquire);
        const uint64_t s_chk = atomic_load_explicit(&slot->state, memory_order_acquire);
        rdx_consumer_unpin_region(consumer, region);
        if ((s_chk >> 16) != (s1 >> 16)) {
            return RDX_SHM_ERR_TORN;
        }
        if (out_payload_size != NULL) {
            *out_payload_size = local_meta.payload_size;
        }
        if (out_meta != NULL) {
            local_meta.encoding[RDX_SHM_ENCODING_MAX - 1u] = '\0';
            local_meta.dtype[RDX_SHM_DTYPE_MAX - 1u] = '\0';
            *out_meta = local_meta;
        }
        return RDX_SHM_ERR_BUF_TOO_SMALL;
    }

    if (local_meta.payload_size > 0ULL) {
        const uint8_t *src = region->payload_base + ((size_t)slot_idx * (size_t)region->slot_stride);
        memcpy(out_buf, src, (size_t)local_meta.payload_size);
    }

    atomic_thread_fence(memory_order_acquire);
    const uint64_t s2 = atomic_load_explicit(&slot->state, memory_order_acquire);
    rdx_consumer_unpin_region(consumer, region);

    if ((s2 >> 16) != (s1 >> 16)) {
        return RDX_SHM_ERR_TORN;
    }

    if (out_payload_size != NULL) {
        *out_payload_size = local_meta.payload_size;
    }
    if (out_meta != NULL) {
        local_meta.encoding[RDX_SHM_ENCODING_MAX - 1u] = '\0';
        local_meta.dtype[RDX_SHM_DTYPE_MAX - 1u] = '\0';
        *out_meta = local_meta;
    }
    return RDX_SHM_OK;
}

size_t rdx_shm_consumer_prune_dead_regions(rdx_shm_consumer_t *consumer)
{
    if (consumer == NULL) {
        return 0u;
    }

    size_t evicted_count = 0u;
    pthread_mutex_lock(&consumer->mutex);
    rdx_shm_mapped_region_t *evicted = rdx_consumer_detach_stale_locked(consumer, &evicted_count);
    pthread_mutex_unlock(&consumer->mutex);

    rdx_consumer_free_region_list(evicted);
    return evicted_count;
}

size_t rdx_shm_consumer_cached_region_count(const rdx_shm_consumer_t *consumer)
{
    if (consumer == NULL) {
        return 0u;
    }
    return atomic_load_explicit(&consumer->cached_count, memory_order_acquire);
}
