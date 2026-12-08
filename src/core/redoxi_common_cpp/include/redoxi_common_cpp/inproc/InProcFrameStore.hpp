#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>
#include <opencv2/core.hpp>
#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#include <redoxi_common_cpp/visibility_control.h>
#include <redoxi_public_msgs/msg/shared_memory_token.hpp>

namespace redoxi_works::inproc
{

/**
 * @brief SharedMemoryToken::service_type value identifying process-local in-process frame handles.
 */
inline constexpr std::string_view InProcServiceType = "inproc";

/**
 * @brief Return the process-scoped region_key string ("pid_<getpid()>") for this process.
 * @return Const reference to the cached process-scoped region key string.
 */
REDOXI_COMMON_CPP_PUBLIC const std::string &current_process_region_key();

/**
 * @brief Check whether a SharedMemoryToken declares the "inproc" service type.
 * @param token SharedMemoryToken to inspect.
 * @return True if token.service_type == "inproc", false otherwise.
 */
inline bool is_inproc_token(const redoxi_public_msgs::msg::SharedMemoryToken &token) noexcept
{
    return token.service_type == InProcServiceType;
}

/**
 * @brief Check whether a SharedMemoryToken is a syntactically valid same-PID "inproc" token.
 * @details Verifies service_type == "inproc", region_key matches current_process_region_key(),
 *          object_id > 0 (not INVALID_OBJECT_ID), and object_size >= 0 (not INVALID_OBJECT_SIZE).
 *          Does not check whether the entry is still live in InProcFrameStore.
 * @param token SharedMemoryToken to validate.
 * @return True if token addresses a well-formed handle in the current process, false otherwise.
 */
inline bool is_local_inproc_token(const redoxi_public_msgs::msg::SharedMemoryToken &token) noexcept
{
    return token.service_type == InProcServiceType &&
           token.region_key == current_process_region_key() &&
           token.object_id != redoxi_public_msgs::msg::SharedMemoryToken::INVALID_OBJECT_ID &&
           token.object_id > 0 &&
           token.object_size != redoxi_public_msgs::msg::SharedMemoryToken::INVALID_OBJECT_SIZE &&
           token.object_size >= 0;
}

#if RDX_ENABLE_INTRA_PROCESS

namespace detail
{
struct InProcFrameStoreState;
} // namespace detail

/**
 * @brief Reference-counted in-process frame record owned by one or more InProcFrameLease handles.
 * @details When the final InProcFrameLease referencing an entry drops, ~InProcFrameEntry()
 *          removes the entry's ID from InProcFrameStore and releases its cv::Mat (returning
 *          pooled backing buffers to InProcFramePool once no cv::Mat views remain).
 */
struct REDOXI_COMMON_CPP_PUBLIC InProcFrameEntry {
    uint64_t id{0};       //!< Monotonic handle ID stored in SharedMemoryToken::object_id.
    cv::Mat mat;          //!< Owned cv::Mat holding the frame pixel buffer.
    std::string encoding; //!< ROS image encoding string (e.g., "bgr8", "rgb8", "mono8").

    InProcFrameEntry(const InProcFrameEntry &) = delete;
    InProcFrameEntry &operator=(const InProcFrameEntry &) = delete;
    InProcFrameEntry(InProcFrameEntry &&) = delete;
    InProcFrameEntry &operator=(InProcFrameEntry &&) = delete;

    /**
     * @brief Remove this handle from InProcFrameStore (if still alive) and drop the cv::Mat.
     */
    ~InProcFrameEntry() noexcept;

  private:
    friend class InProcFrameStore;

    InProcFrameEntry(uint64_t entry_id,
                     cv::Mat entry_mat,
                     std::string entry_encoding,
                     std::weak_ptr<detail::InProcFrameStoreState> store_state) noexcept;

    std::weak_ptr<detail::InProcFrameStoreState> m_store;
};

/**
 * @brief RAII lease pinning an InProcFrameEntry alive in InProcFrameStore.
 */
using InProcFrameLease = std::shared_ptr<const InProcFrameEntry>;

/**
 * @brief Process-local weak-referenced handle table for zero-copy in-process frame transfer.
 * @details Maps monotonic uint64_t handle IDs to std::weak_ptr<InProcFrameEntry> under a
 *          std::shared_mutex. Lifetime is governed deterministically by RAII InProcFrameLease
 *          handles; dropping the last lease immediately erases the handle table entry and
 *          releases the cv::Mat pixel buffer.
 *          Exported from libredoxi_common_cpp.so so all dlopen'd component plugins share one table.
 */
class REDOXI_COMMON_CPP_PUBLIC InProcFrameStore
{
  public:
    /**
     * @brief Access the process-wide InProcFrameStore singleton.
     * @return Reference to the exported process-local store instance.
     */
    static InProcFrameStore &instance();

    InProcFrameStore(const InProcFrameStore &) = delete;
    InProcFrameStore &operator=(const InProcFrameStore &) = delete;
    InProcFrameStore(InProcFrameStore &&) = delete;
    InProcFrameStore &operator=(InProcFrameStore &&) = delete;

    /**
     * @brief Register a cv::Mat in the process-local handle table and populate its "inproc" token.
     * @details Zero-copy when mat owns its buffer (mat.u != nullptr, including pooled cv::Mat).
     *          If mat is a non-owning external view (mat.u == nullptr), copies pixels into a
     *          pooled cv::Mat so the store never retains a dangling pointer.
     * @param mat Image matrix to store (if empty, resets *out_token and returns nullptr).
     * @param encoding ROS image encoding string for the image (e.g., "bgr8").
     * @param out_token Optional output token populated with service_type="inproc", same-PID
     *                  region_key, object_id, object_size, timestamp, and tensor_metadata.
     * @return Live InProcFrameLease owning the stored entry, or nullptr if mat is empty.
     */
    InProcFrameLease put(const cv::Mat &mat,
                         const std::string &encoding,
                         redoxi_public_msgs::msg::SharedMemoryToken *out_token);

    /**
     * @brief Acquire a strong RAII lease for a live same-PID "inproc" token.
     * @param token SharedMemoryToken to resolve.
     * @return Live InProcFrameLease if token is valid, same-PID, and unexpired; nullptr otherwise.
     */
    InProcFrameLease acquire_lease(const redoxi_public_msgs::msg::SharedMemoryToken &token) const;

    /**
     * @brief Acquire a strong RAII lease by numeric object handle ID.
     * @param object_id Handle ID previously assigned by put().
     * @return Live InProcFrameLease if unexpired, nullptr otherwise.
     */
    InProcFrameLease acquire_lease(uint64_t object_id) const;

    /**
     * @brief Check whether a token resolves to a live entry in this process's store.
     * @param token SharedMemoryToken to inspect.
     * @return True if token is same-PID "inproc" and its entry has not expired, false otherwise.
     */
    bool contains(const redoxi_public_msgs::msg::SharedMemoryToken &token) const noexcept;

    /**
     * @brief Resolve a live same-PID "inproc" token into a zero-copy shared cv::Mat view.
     * @details The returned cv::Mat shares the entry's OpenCV refcount so pixel memory remains
     *          valid even if all InProcFrameLease handles drop afterward.
     * @param token SharedMemoryToken to resolve.
     * @param out_mat Output shared cv::Mat view (cleared to empty on failure).
     * @param out_encoding Optional output pointer receiving the stored ROS encoding string.
     * @return True if resolved to a non-empty cv::Mat, false for foreign-PID/expired/invalid tokens.
     */
    bool get_mat(const redoxi_public_msgs::msg::SharedMemoryToken &token,
                 cv::Mat &out_mat,
                 std::string *out_encoding = nullptr) const;

    /**
     * @brief Return the number of currently live (unexpired) frame entries in the store.
     * @return Count of live entries.
     */
    std::size_t active_count() const;

    /**
     * @brief Return the raw number of entries currently present in the internal handle map.
     * @return Internal map entry count (reaches 0 once all leases have finished destroying).
     */
    std::size_t map_size() const;

  private:
    InProcFrameStore();
    ~InProcFrameStore();

    std::shared_ptr<detail::InProcFrameStoreState> m_state;
};

/**
 * @brief Thread-local RAII lease collector activated while building in-process action goals.
 * @details Supports nested scopes safely. All thread-local state accesses are implemented
 *          out-of-line in libredoxi_common_cpp.so so callers across distinct dlopen'd plugin
 *          shared libraries observe the exact same active thread-local scope.
 */
class REDOXI_COMMON_CPP_PUBLIC InProcLeaseScope
{
  public:
    /**
     * @brief Push this scope onto the current thread's active lease scope stack.
     */
    InProcLeaseScope() noexcept;

    /**
     * @brief Pop this scope from the current thread's active lease scope stack.
     */
    ~InProcLeaseScope() noexcept;

    InProcLeaseScope(const InProcLeaseScope &) = delete;
    InProcLeaseScope &operator=(const InProcLeaseScope &) = delete;
    InProcLeaseScope(InProcLeaseScope &&) = delete;
    InProcLeaseScope &operator=(InProcLeaseScope &&) = delete;

    /**
     * @brief Check whether an InProcLeaseScope is currently active on the calling thread.
     * @return True if active, false otherwise.
     */
    static bool is_active() noexcept;

    /**
     * @brief Record a lease into the currently active thread-local InProcLeaseScope, if any.
     * @param lease Lease to retain in the active scope (ignored if null or no scope is active).
     */
    static void record(InProcFrameLease lease);

    /**
     * @brief Inspect the deduplicated leases collected by this scope.
     * @return Const reference to the collected lease vector.
     */
    const std::vector<InProcFrameLease> &leases() const noexcept
    {
        return m_leases;
    }

    /**
     * @brief Move out the deduplicated leases collected by this scope.
     * @return Vector of collected InProcFrameLease handles.
     */
    std::vector<InProcFrameLease> take_leases() noexcept
    {
        return std::move(m_leases);
    }

    /**
     * @brief Add a lease directly to this scope, deduplicating by entry ID.
     * @param lease Lease to add (ignored if null or already recorded).
     */
    void add_lease(InProcFrameLease lease);

    /**
     * @brief Release all leases currently held by this scope.
     */
    void clear() noexcept
    {
        m_leases.clear();
    }

  private:
    InProcLeaseScope *m_previous{nullptr};
    std::vector<InProcFrameLease> m_leases;
};

#endif // RDX_ENABLE_INTRA_PROCESS

} // namespace redoxi_works::inproc
