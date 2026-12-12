#pragma once

#include <limits>
#include <optional>

#include <redoxi_basic_cpp/interops/strict_json_int.hpp>
#include <redoxi_basic_cpp/visibility_control.h>

namespace redoxi_works
{

/** @brief POSIX SHM policy for automatic inter-process payload delivery. */
enum class PosixShmMode { Auto, Enabled, Disabled };

/** @brief Optional startup overrides for resources shared by all nodes in one process. */
struct ProcessResourceConfig {
    using SlotCount = StrictJsonInt<2, 1024>;
    using PoolCap = StrictJsonInt<0, std::numeric_limits<int>::max()>;

    std::optional<PosixShmMode> posix_shm_mode;
    std::optional<SlotCount> posix_shm_slot_count;
    std::optional<PoolCap> inproc_max_cached_per_bucket;

    JS_OBJECT(JS_MEMBER(posix_shm_mode), JS_MEMBER(posix_shm_slot_count), JS_MEMBER(inproc_max_cached_per_bucket));
};

/** @brief Effective startup policy. The process owner returns copies of its immutable state. */
struct ProcessResourceSnapshot {
    static constexpr auto DefaultPosixShmSlotCount = 24;
    static constexpr auto DefaultInprocMaxCachedPerBucket = 16;

    PosixShmMode posix_shm_mode{PosixShmMode::Auto};
    int posix_shm_slot_count{DefaultPosixShmSlotCount};
    int inproc_max_cached_per_bucket{DefaultInprocMaxCachedPerBucket};

    /** @brief Return whether automatic inter-process edges can use POSIX SHM. */
    REDOXI_BASIC_CPP_PUBLIC bool posix_shm_enabled() const noexcept;
};

/** @brief Freeze process resources on first success, or require agreement with frozen settings.
 *  @param requested Explicit values. Omitted settings inherit the frozen values or use environment/defaults.
 *  @throws std::invalid_argument An option is invalid, unavailable, or conflicts with the frozen setting.
 */
REDOXI_BASIC_CPP_PUBLIC ProcessResourceSnapshot configure_process_resources(const ProcessResourceConfig &requested);

/** @brief Return the process snapshot, finalizing environment/defaults on first use if needed. */
REDOXI_BASIC_CPP_PUBLIC ProcessResourceSnapshot get_process_resources();

} // namespace redoxi_works

namespace JS
{

template <>
struct TypeHandler<redoxi_works::PosixShmMode> {
    static REDOXI_BASIC_CPP_PUBLIC Error to(redoxi_works::PosixShmMode &target, ParseContext &context);
    static REDOXI_BASIC_CPP_PUBLIC void from(redoxi_works::PosixShmMode source, Token &token, Serializer &serializer);
};

template <>
struct TypeHandler<redoxi_works::ProcessResourceConfig> {
    using Value = redoxi_works::ProcessResourceConfig;

    static Error to(Value &target, ParseContext &context)
    {
        const auto previous = context.allow_missing_members;
        context.allow_missing_members = false;
        const auto error = TypeHandler<Value, void *>::to(target, context);
        context.allow_missing_members = previous;
        return error;
    }

    static void from(const Value &source, Token &token, Serializer &serializer)
    {
        TypeHandler<Value, void *>::from(source, token, serializer);
    }
};

} // namespace JS
