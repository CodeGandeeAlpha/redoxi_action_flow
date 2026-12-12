#include <redoxi_basic_cpp/configs/process_resources.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdlib>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>

#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>

namespace
{

using redoxi_works::PosixShmMode;
using redoxi_works::ProcessResourceSnapshot;

std::atomic<const ProcessResourceSnapshot *> process_resources{nullptr};

std::string environment_value(const char *name)
{
    const auto *raw = std::getenv(name);
    std::string value = raw ? raw : "";
    const auto first = value.find_first_not_of(" \t\n\v\f\r");
    if (first == std::string::npos) {
        return {};
    }
    value = value.substr(first, value.find_last_not_of(" \t\n\v\f\r") - first + 1);
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return value;
}

PosixShmMode mode_from_environment()
{
    const auto enable = environment_value("RDX_SHM_ENABLE");
    const auto service = environment_value("RDX_SHM_SERVICE_TYPE");
    if (enable == "0" || enable == "false" || enable == "no" || enable == "off" ||
        (!service.empty() && service != "auto" && service != "posix_shm")) {
        return PosixShmMode::Disabled;
    }
    return PosixShmMode::Auto;
}

int slot_count_from_environment()
{
    const auto raw = environment_value("RDX_SHM_SLOT_COUNT");
    if (raw.empty()) {
        return redoxi_works::ProcessResourceSnapshot::DefaultPosixShmSlotCount;
    }
    int slot_count{};
    const auto *end = raw.data() + raw.size();
    const auto result = std::from_chars(raw.data(), end, slot_count);
    if (result.ec != std::errc{} || result.ptr != end || slot_count < 2 || slot_count > 1024) {
        throw std::invalid_argument("RDX_SHM_SLOT_COUNT must be an integer from 2 through 1024");
    }
    return slot_count;
}

template <typename T>
void check_agreement(std::optional<T> requested, T accepted, std::string_view field)
{
    if (requested && *requested != accepted) {
        throw std::invalid_argument("process_resources." + std::string(field) +
                                    " conflicts with the frozen process setting");
    }
}

} // namespace

namespace redoxi_works
{

bool ProcessResourceSnapshot::posix_shm_enabled() const noexcept
{
    return transport_config::kEnableInterProcess && posix_shm_mode != PosixShmMode::Disabled;
}

ProcessResourceSnapshot configure_process_resources(const ProcessResourceConfig &requested)
{
    static std::mutex mutex;
    static std::optional<ProcessResourceSnapshot> accepted;
    std::lock_guard<std::mutex> lock(mutex);

    const auto &mode = requested.posix_shm_mode;
    std::optional<int> slot_count;
    std::optional<int> pool_cap;
    if (mode && *mode != PosixShmMode::Auto && *mode != PosixShmMode::Disabled && *mode != PosixShmMode::Enabled) {
        throw std::invalid_argument("process_resources.posix_shm_mode must be auto, enabled, or disabled");
    }
    if (mode == PosixShmMode::Enabled && !transport_config::kEnableInterProcess) {
        throw std::invalid_argument("process_resources.posix_shm_mode=enabled requires inter-process transport in this build");
    }
    if (requested.posix_shm_slot_count) {
        slot_count = requested.posix_shm_slot_count->value;
        if (*slot_count < 2 || *slot_count > 1024) {
            throw std::invalid_argument("process_resources.posix_shm_slot_count must be from 2 through 1024");
        }
    }
    if (requested.inproc_max_cached_per_bucket) {
        pool_cap = requested.inproc_max_cached_per_bucket->value;
        if (*pool_cap < 0) {
            throw std::invalid_argument("process_resources.inproc_max_cached_per_bucket must be non-negative");
        }
    }
    if (accepted) {
        check_agreement(mode, accepted->posix_shm_mode, "posix_shm_mode");
        check_agreement(slot_count, accepted->posix_shm_slot_count, "posix_shm_slot_count");
        check_agreement(pool_cap, accepted->inproc_max_cached_per_bucket, "inproc_max_cached_per_bucket");
        return *accepted;
    }

    ProcessResourceSnapshot snapshot;
    snapshot.posix_shm_mode = mode ? *mode : mode_from_environment();
    snapshot.posix_shm_slot_count = slot_count ? *slot_count : slot_count_from_environment();
    snapshot.inproc_max_cached_per_bucket = pool_cap.value_or(snapshot.inproc_max_cached_per_bucket);
    accepted = snapshot;
    process_resources.store(&*accepted, std::memory_order_release);
    return snapshot;
}

ProcessResourceSnapshot get_process_resources()
{
    if (const auto *snapshot = process_resources.load(std::memory_order_acquire)) {
        return *snapshot;
    }
    return configure_process_resources({});
}

} // namespace redoxi_works

JS::Error JS::TypeHandler<PosixShmMode>::to(PosixShmMode &target, ParseContext &context)
{
    if (context.token.value_type != Type::String) {
        return Error::IllegalDataValue;
    }
    std::string mode;
    const auto error = TypeHandler<std::string>::to(mode, context);
    if (error != Error::NoError) {
        return error;
    }
    if (mode == "auto") {
        target = PosixShmMode::Auto;
    } else if (mode == "enabled") {
        target = PosixShmMode::Enabled;
    } else if (mode == "disabled") {
        target = PosixShmMode::Disabled;
    } else {
        return Error::IllegalDataValue;
    }
    return Error::NoError;
}

void JS::TypeHandler<PosixShmMode>::from(PosixShmMode source, Token &token, Serializer &serializer)
{
    switch (source) {
        case PosixShmMode::Auto:
            TypeHandler<std::string>::from("auto", token, serializer);
            break;
        case PosixShmMode::Enabled:
            TypeHandler<std::string>::from("enabled", token, serializer);
            break;
        case PosixShmMode::Disabled:
            TypeHandler<std::string>::from("disabled", token, serializer);
            break;
    }
}
