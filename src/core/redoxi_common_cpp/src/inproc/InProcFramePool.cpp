#include <redoxi_common_cpp/_pch.hpp>

#include <redoxi_basic_cpp/configs/process_resources.hpp>
#include <redoxi_common_cpp/inproc/InProcFramePool.hpp>

#if RDX_ENABLE_INTRA_PROCESS

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <new>
#include <stdlib.h>
#include <unordered_map>
#include <utility>
#include <vector>

namespace redoxi_works::inproc
{

struct InProcFramePool::PoolState {
    explicit PoolState(std::size_t cache_cap) : max_cached_per_bucket(cache_cap) {}

    mutable std::mutex mutex;
    std::unordered_map<std::size_t, std::vector<void *>> buckets;
    std::size_t max_cached_per_bucket;
    InProcFramePoolStats stats{};
    std::atomic<bool> shutting_down{false};

    void *acquire_buffer(std::size_t capacity)
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (!shutting_down.load(std::memory_order_acquire)) {
                auto it = buckets.find(capacity);
                if (it != buckets.end() && !it->second.empty()) {
                    void *ptr = it->second.back();
                    it->second.pop_back();
                    if (it->second.empty()) {
                        buckets.erase(it);
                    }
                    ++stats.hits;
                    --stats.current_cached_buffers;
                    stats.current_cached_bytes -= capacity;
                    stats.bucket_count = buckets.size();
                    return ptr;
                }
            }
            ++stats.misses;
        }

        void *ptr = nullptr;
        const int rc = ::posix_memalign(&ptr, InProcFramePool::kBufferAlignment, capacity);
        if (rc != 0 || ptr == nullptr) {
            throw std::bad_alloc();
        }
        return ptr;
    }

    void release_buffer(void *ptr, std::size_t capacity) noexcept
    {
        if (ptr == nullptr) {
            return;
        }

        bool should_free = false;
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (shutting_down.load(std::memory_order_acquire) || max_cached_per_bucket == 0) {
                ++stats.returns_freed;
                should_free = true;
            } else {
                auto &bucket = buckets[capacity];
                if (bucket.size() < max_cached_per_bucket) {
                    bucket.push_back(ptr);
                    ++stats.returns_cached;
                    ++stats.current_cached_buffers;
                    stats.current_cached_bytes += capacity;
                    stats.bucket_count = buckets.size();
                } else {
                    if (bucket.empty()) {
                        buckets.erase(capacity);
                    }
                    ++stats.returns_freed;
                    stats.bucket_count = buckets.size();
                    should_free = true;
                }
            }
        }

        if (should_free) {
            std::free(ptr);
        }
    }

    void set_max_cached_per_bucket(std::size_t max_cached)
    {
        std::vector<void *> to_free;
        {
            std::lock_guard<std::mutex> lock(mutex);
            max_cached_per_bucket = max_cached;
            for (auto it = buckets.begin(); it != buckets.end();) {
                auto &vec = it->second;
                while (vec.size() > max_cached_per_bucket) {
                    to_free.push_back(vec.back());
                    vec.pop_back();
                    --stats.current_cached_buffers;
                    stats.current_cached_bytes -= it->first;
                    ++stats.returns_freed;
                }
                if (vec.empty()) {
                    it = buckets.erase(it);
                } else {
                    ++it;
                }
            }
            stats.bucket_count = buckets.size();
        }

        for (void *ptr : to_free) {
            std::free(ptr);
        }
    }

    std::size_t get_max_cached_per_bucket() const
    {
        std::lock_guard<std::mutex> lock(mutex);
        return max_cached_per_bucket;
    }

    void drain(bool mark_shutting_down)
    {
        std::vector<void *> to_free;
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (mark_shutting_down) {
                shutting_down.store(true, std::memory_order_release);
            }
            for (auto &kv : buckets) {
                for (void *ptr : kv.second) {
                    to_free.push_back(ptr);
                }
            }
            buckets.clear();
            stats.current_cached_buffers = 0;
            stats.current_cached_bytes = 0;
            stats.bucket_count = 0;
        }

        for (void *ptr : to_free) {
            std::free(ptr);
        }
    }

    InProcFramePoolStats get_stats() const
    {
        std::lock_guard<std::mutex> lock(mutex);
        return stats;
    }

    void reset_stats()
    {
        std::lock_guard<std::mutex> lock(mutex);
        stats.hits = 0;
        stats.misses = 0;
        stats.returns_cached = 0;
        stats.returns_freed = 0;
    }
};

class InProcFramePool::PooledMatAllocator
    : public cv::MatAllocator,
      public std::enable_shared_from_this<PooledMatAllocator>
{
  public:
    explicit PooledMatAllocator(std::shared_ptr<PoolState> state) noexcept
        : m_state(std::move(state))
    {
    }

    ~PooledMatAllocator() override = default;

    cv::UMatData *allocate(int dims,
                           const int *sizes,
                           int type,
                           void *data0,
                           size_t *step,
                           cv::AccessFlag flags,
                           cv::UMatUsageFlags usageFlags) const override
    {
        if (data0 != nullptr || dims <= 0 || sizes == nullptr) {
            return cv::Mat::getStdAllocator()->allocate(dims, sizes, type, data0, step, flags, usageFlags);
        }

        std::size_t total = CV_ELEM_SIZE(type);
        for (int i = dims - 1; i >= 0; --i) {
            if (sizes[i] < 0) {
                return cv::Mat::getStdAllocator()->allocate(dims, sizes, type, data0, step, flags, usageFlags);
            }
            if (step != nullptr) {
                step[i] = total;
            }
            total *= static_cast<std::size_t>(sizes[i]);
        }

        const std::size_t capacity = InProcFramePool::align_capacity(total);
        void *raw_ptr = m_state->acquire_buffer(capacity);

        std::unique_ptr<AllocationMeta> meta;
        cv::UMatData *u = nullptr;
        try {
            meta = std::make_unique<AllocationMeta>();
            meta->state = m_state;
            meta->allocator_keep_alive = shared_from_this();
            meta->raw_ptr = raw_ptr;
            meta->capacity = capacity;
            u = new cv::UMatData(this);
        } catch (...) {
            m_state->release_buffer(raw_ptr, capacity);
            throw;
        }

        u->data = u->origdata = static_cast<uchar *>(raw_ptr);
        u->size = total;
        u->userdata = meta.release();
        return u;
    }

    bool allocate(cv::UMatData *u,
                  cv::AccessFlag /*accessFlags*/,
                  cv::UMatUsageFlags /*usageFlags*/) const override
    {
        return u != nullptr;
    }

    void deallocate(cv::UMatData *u) const override
    {
        if (u == nullptr) {
            return;
        }
        CV_Assert(u->urefcount == 0);
        CV_Assert(u->refcount == 0);

        auto *meta = static_cast<AllocationMeta *>(u->userdata);
        u->userdata = nullptr;
        u->data = nullptr;
        u->origdata = nullptr;
        delete u;

        if (meta == nullptr) {
            return;
        }

        std::shared_ptr<PoolState> state = std::move(meta->state);
        std::shared_ptr<const PooledMatAllocator> keep_alive = std::move(meta->allocator_keep_alive);
        void *raw_ptr = meta->raw_ptr;
        const std::size_t capacity = meta->capacity;
        delete meta;

        if (raw_ptr != nullptr) {
            if (state) {
                state->release_buffer(raw_ptr, capacity);
            } else {
                std::free(raw_ptr);
            }
        }
        // keep_alive drops here without touching `this` again, guaranteeing shutdown safety.
    }

  private:
    struct AllocationMeta {
        std::shared_ptr<PoolState> state;
        std::shared_ptr<const PooledMatAllocator> allocator_keep_alive;
        void *raw_ptr{nullptr};
        std::size_t capacity{0};
    };

    std::shared_ptr<PoolState> m_state;
};

InProcFramePool &InProcFramePool::instance()
{
    static InProcFramePool pool;
    return pool;
}

InProcFramePool::InProcFramePool()
    : m_state(std::make_shared<PoolState>(get_process_resources().inproc_max_cached_per_bucket)),
      m_allocator(std::make_shared<PooledMatAllocator>(m_state))
{
}

InProcFramePool::~InProcFramePool()
{
    if (m_state) {
        m_state->drain(true);
    }
}

cv::Mat InProcFramePool::acquire_mat(int rows, int cols, int type)
{
    if (rows <= 0 || cols <= 0) {
        return cv::Mat();
    }
    cv::Mat mat;
    mat.allocator = m_allocator.get();
    mat.create(rows, cols, type);
    return mat;
}

cv::Mat InProcFramePool::acquire_mat(cv::Size size, int type)
{
    return acquire_mat(size.height, size.width, type);
}

void InProcFramePool::set_max_cached_per_bucket(std::size_t max_cached)
{
    m_state->set_max_cached_per_bucket(max_cached);
}

std::size_t InProcFramePool::get_max_cached_per_bucket() const
{
    return m_state->get_max_cached_per_bucket();
}

void InProcFramePool::clear()
{
    m_state->drain(false);
}

InProcFramePoolStats InProcFramePool::get_stats() const
{
    return m_state->get_stats();
}

void InProcFramePool::reset_stats()
{
    m_state->reset_stats();
}

std::size_t InProcFramePool::align_capacity(std::size_t byte_size) noexcept
{
    const std::size_t clamped = std::max<std::size_t>(byte_size, kBufferAlignment);
    const std::size_t rem = clamped % kBufferAlignment;
    if (rem == 0) {
        return clamped;
    }
    const std::size_t pad = kBufferAlignment - rem;
    if (clamped > std::numeric_limits<std::size_t>::max() - pad) {
        return clamped;
    }
    return clamped + pad;
}

} // namespace redoxi_works::inproc

#endif // RDX_ENABLE_INTRA_PROCESS
