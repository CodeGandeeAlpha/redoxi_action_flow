#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <utility>

namespace redoxi_works::common_nodes::drivers
{

/**
 * @brief Thread-safe reorder buffer that emits async completions in strict dispatch sequence order.
 *
 * Producers record successful completions via @ref complete() or failure tombstones via
 * @ref fail() in arbitrary arrival order using contiguous monotonic sequence numbers
 * (`0, 1, 2, ...`). A single consumer calls @ref pop_next_ready() to retrieve entries in
 * strict ascending sequence order. Barrier callers (such as `Flush` or `Terminate` handlers)
 * can synchronize with @ref wait_until_emitted(), and lifecycle teardown unblocks all waiters
 * cleanly via @ref abort() and @ref reset().
 *
 * @tparam TItem Payload type stored for succeeded completions.
 */
template <typename TItem>
class OrderedCompletionBuffer
{
  public:
    /**
     * @brief Popped completion entry representing either a succeeded payload or a failed tombstone.
     */
    struct Entry {
        //! Monotonic dispatch sequence number of this slot.
        uint64_t seq{0};
        //! True when the call succeeded and @ref item is populated; false for failure tombstones.
        bool succeeded{false};
        //! Completed payload when @ref succeeded is true.
        std::optional<TItem> item;
    };

    /**
     * @brief Construct an empty buffer starting at sequence 0.
     */
    OrderedCompletionBuffer() = default;

    /**
     * @brief Destructor.
     */
    ~OrderedCompletionBuffer() = default;

    OrderedCompletionBuffer(const OrderedCompletionBuffer &) = delete;
    OrderedCompletionBuffer &operator=(const OrderedCompletionBuffer &) = delete;
    OrderedCompletionBuffer(OrderedCompletionBuffer &&) = delete;
    OrderedCompletionBuffer &operator=(OrderedCompletionBuffer &&) = delete;

    /**
     * @brief Record a successful completion for sequence @p seq.
     *
     * Idempotent per sequence number: calls for a sequence that was already recorded or
     * already emitted (`seq < next_expected_seq`) are ignored and return false.
     *
     * @param seq Monotonic dispatch sequence number.
     * @param item Completed payload to store.
     * @return True if the completion was inserted, false if ignored as duplicate/stale.
     */
    bool complete(uint64_t seq, TItem item)
    {
        bool should_notify = false;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (seq < m_next_expected_seq || m_entries.find(seq) != m_entries.end()) {
                return false;
            }
            Entry entry;
            entry.seq = seq;
            entry.succeeded = true;
            entry.item.emplace(std::move(item));
            m_entries.emplace(seq, std::move(entry));
            should_notify = (seq == m_next_expected_seq);
        }
        if (should_notify) {
            m_cv.notify_all();
        }
        return true;
    }

    /**
     * @brief Record a failure tombstone for sequence @p seq so ordering can advance past it.
     *
     * Idempotent per sequence number: calls for a sequence that was already recorded or
     * already emitted (`seq < next_expected_seq`) are ignored and return false.
     *
     * @param seq Monotonic dispatch sequence number.
     * @return True if the tombstone was inserted, false if ignored as duplicate/stale.
     */
    bool fail(uint64_t seq)
    {
        bool should_notify = false;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (seq < m_next_expected_seq || m_entries.find(seq) != m_entries.end()) {
                return false;
            }
            Entry entry;
            entry.seq = seq;
            entry.succeeded = false;
            m_entries.emplace(seq, std::move(entry));
            should_notify = (seq == m_next_expected_seq);
        }
        if (should_notify) {
            m_cv.notify_all();
        }
        return true;
    }

    /**
     * @brief Wait until the next expected sequence is ready or the buffer is aborted, then pop it.
     *
     * Advances `next_expected_seq` by one and notifies any @ref wait_until_emitted() waiters.
     *
     * @param[out] out Popped entry on success.
     * @return True if the next in-order entry was popped, false if aborted.
     */
    bool pop_next_ready(Entry &out)
    {
        {
            std::unique_lock<std::mutex> lock(m_mutex);
            m_cv.wait(lock, [this]() {
                return m_aborted || m_entries.find(m_next_expected_seq) != m_entries.end();
            });
            if (m_aborted) {
                return false;
            }
            auto it = m_entries.find(m_next_expected_seq);
            out = std::move(it->second);
            m_entries.erase(it);
            ++m_next_expected_seq;
        }
        m_cv.notify_all();
        return true;
    }

    /**
     * @brief Block until at least @p count sequences (`0 .. count - 1`) have been popped or aborted.
     *
     * @param count Target number of popped sequences.
     * @return True if @p count sequences have been popped, false if aborted beforehand.
     */
    bool wait_until_emitted(uint64_t count)
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        m_cv.wait(lock, [this, count]() {
            return m_aborted || m_next_expected_seq >= count;
        });
        return m_next_expected_seq >= count;
    }

    /**
     * @brief Mark the buffer aborted and wake all threads blocked in @ref pop_next_ready()
     *        or @ref wait_until_emitted().
     */
    void abort()
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_aborted = true;
        }
        m_cv.notify_all();
    }

    /**
     * @brief Clear all buffered entries, reset sequence tracking to 0, and clear the abort flag.
     */
    void reset()
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_entries.clear();
            m_next_expected_seq = 0;
            m_aborted = false;
        }
        m_cv.notify_all();
    }

    /**
     * @brief Get the next expected sequence number to be popped.
     * @return Monotonic next expected sequence number.
     */
    uint64_t next_expected_seq() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_next_expected_seq;
    }

    /**
     * @brief Get the number of out-of-order entries currently buffered waiting for earlier slots.
     * @return Count of buffered entries.
     */
    std::size_t pending_count() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_entries.size();
    }

    /**
     * @brief Check whether @ref abort() is currently active.
     * @return True if aborted, false otherwise.
     */
    bool is_aborted() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_aborted;
    }

  private:
    mutable std::mutex m_mutex;
    std::condition_variable m_cv;
    std::map<uint64_t, Entry> m_entries;
    uint64_t m_next_expected_seq{0};
    bool m_aborted{false};
};

} // namespace redoxi_works::common_nodes::drivers
