#pragma once

#include <cstddef>
#include <memory>
#include <opencv2/core.hpp>
#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#include <redoxi_common_cpp/visibility_control.h>

#if RDX_ENABLE_INTRA_PROCESS

namespace redoxi_works::inproc
{

/**
 * @brief Diagnostic counters and resident cache telemetry for InProcFramePool.
 */
struct InProcFramePoolStats {
    std::size_t hits{0};                   //!< Number of buffer acquisitions satisfied from a bucket freelist.
    std::size_t misses{0};                 //!< Number of buffer acquisitions that required a fresh OS allocation.
    std::size_t returns_cached{0};         //!< Number of released buffers retained in a bucket freelist.
    std::size_t returns_freed{0};          //!< Number of released buffers freed back to the OS (over cap or shutdown).
    std::size_t current_cached_buffers{0}; //!< Current count of idle buffers retained across all buckets.
    std::size_t current_cached_bytes{0};   //!< Current total byte capacity retained across all idle buffers.
    std::size_t bucket_count{0};           //!< Number of buckets currently holding at least one cached buffer.
};

/**
 * @brief Thread-safe, bounded, bucketed in-process cv::Mat buffer pool.
 * @details Uses a custom cv::MatAllocator backed by a shutdown-safe shared PoolState so
 *          cv::Mat instances returned by acquire_mat() behave as ordinary refcounted OpenCV
 *          matrices and automatically return their 64-byte-aligned backing buffers to the
 *          matching capacity bucket when the final cv::Mat reference drops.
 *          Exported from libredoxi_common_cpp.so so all dlopen'd ROS 2 component plugins
 *          within one process share the same pool instance.
 */
class REDOXI_COMMON_CPP_PUBLIC InProcFramePool
{
  public:
    /** @brief Default maximum number of idle buffers retained per capacity bucket. */
    static constexpr std::size_t kDefaultMaxCachedPerBucket = 16;

    /** @brief Byte alignment applied to pooled buffer capacities and base addresses. */
    static constexpr std::size_t kBufferAlignment = 64;

    /**
     * @brief Access the process-wide InProcFramePool singleton.
     * @return Reference to the exported process-local pool instance.
     */
    static InProcFramePool &instance();

    InProcFramePool(const InProcFramePool &) = delete;
    InProcFramePool &operator=(const InProcFramePool &) = delete;
    InProcFramePool(InProcFramePool &&) = delete;
    InProcFramePool &operator=(InProcFramePool &&) = delete;

    /**
     * @brief Acquire a cv::Mat backed by a pooled 64-byte-aligned memory buffer.
     * @param rows Image height in pixels (returns empty cv::Mat if <= 0).
     * @param cols Image width in pixels (returns empty cv::Mat if <= 0).
     * @param type OpenCV matrix element type (e.g., CV_8UC3).
     * @return Refcounted cv::Mat whose backing allocation returns to the pool upon final release.
     */
    cv::Mat acquire_mat(int rows, int cols, int type);

    /**
     * @brief Acquire a cv::Mat of the given cv::Size backed by a pooled memory buffer.
     * @param size Image dimensions (width x height; returns empty cv::Mat if width <= 0 or height <= 0).
     * @param type OpenCV matrix element type (e.g., CV_8UC3).
     * @return Refcounted cv::Mat whose backing allocation returns to the pool upon final release.
     */
    cv::Mat acquire_mat(cv::Size size, int type);

    /**
     * @brief Override the active pool cap for low-level allocator tests.
     * @details Immediately trims any existing buckets exceeding the new cap and frees excess
     *          buffers back to the OS outside the internal pool lock. Setting 0 disables caching.
     *          Production code initializes the cap once through process_resources.
     * @param max_cached Maximum cached buffers retained per bucket.
     */
    void set_max_cached_per_bucket(std::size_t max_cached);

    /**
     * @brief Get the currently configured per-bucket cached buffer cap.
     * @return Maximum idle buffers retained per capacity bucket.
     */
    std::size_t get_max_cached_per_bucket() const;

    /**
     * @brief Release all currently cached idle buffers back to the OS.
     * @details Does not affect buffers currently owned by live cv::Mat instances.
     */
    void clear();

    /**
     * @brief Capture a consistent snapshot of pool statistics.
     * @return Snapshot of hits, misses, cache counts, and retained bytes.
     */
    InProcFramePoolStats get_stats() const;

    /**
     * @brief Reset cumulative pool counters (hits, misses, returns_cached, returns_freed).
     * @details Preserves currently cached idle buffers and bucket counts.
     */
    void reset_stats();

    /**
     * @brief Round a byte size up to the pool's 64-byte-aligned bucket capacity.
     * @param byte_size Requested minimum byte size.
     * @return Aligned non-zero bucket capacity (at least kBufferAlignment bytes).
     */
    static std::size_t align_capacity(std::size_t byte_size) noexcept;

  private:
    InProcFramePool();
    ~InProcFramePool();

    struct PoolState;
    class PooledMatAllocator;

    std::shared_ptr<PoolState> m_state;
    std::shared_ptr<PooledMatAllocator> m_allocator;
};

} // namespace redoxi_works::inproc

#endif // RDX_ENABLE_INTRA_PROCESS
