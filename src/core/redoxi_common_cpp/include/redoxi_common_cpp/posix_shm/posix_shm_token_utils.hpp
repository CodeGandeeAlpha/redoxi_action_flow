#pragma once

/**
 * @file posix_shm_token_utils.hpp
 * @brief Compile-time structural utilities for inspecting, pinning, adopting, and materializing
 *        POSIX shared-memory ("posix_shm") frame tokens across ROS 2 action goals and requests.
 */

#include <any>
#include <concepts>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>
#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#include <redoxi_common_cpp/image_proc/FrameMediator.hpp>
#include <redoxi_common_cpp/inproc/InProcFrameStore.hpp>
#include <redoxi_common_cpp/posix_shm/PosixShmLeaseScope.hpp>
#include <redoxi_common_cpp/redoxi_options.hpp>
#include <redoxi_public_msgs/msg/frame.hpp>
#include <redoxi_public_msgs/msg/multi_device_frame.hpp>
#include <redoxi_public_msgs/msg/shared_memory_token.hpp>
#include <redoxi_shared_memory/PosixShmManager.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace redoxi_works::posix_shm
{

/**
 * @brief SharedMemoryToken::service_type value identifying daemonless POSIX shared memory ("posix_shm").
 */
inline constexpr std::string_view PosixShmServiceType = shared_memory::PosixShmServiceType;

/**
 * @brief Check whether a SharedMemoryToken declares the "posix_shm" service type.
 * @param token SharedMemoryToken to inspect.
 * @return True if token.service_type == "posix_shm", false otherwise.
 */
inline bool is_posix_shm_token(const redoxi_public_msgs::msg::SharedMemoryToken &token) noexcept
{
    return token.service_type == PosixShmServiceType;
}

/**
 * @brief Check whether a SharedMemoryToken is a syntactically well-formed "posix_shm" token.
 * @details Validates service_type == "posix_shm", non-empty canonical region_key (no '/'),
 *          strictly positive packed object_id, and non-negative object_size.
 *          Does not check whether the slab/generation is still live in /dev/shm.
 * @param token SharedMemoryToken to validate.
 * @return True if well-formed, false otherwise.
 */
inline bool is_valid_posix_shm_token(const redoxi_public_msgs::msg::SharedMemoryToken &token) noexcept
{
    return token.service_type == PosixShmServiceType &&
           !token.region_key.empty() &&
           token.region_key.size() < RDX_SHM_REGION_KEY_MAX &&
           token.region_key.find('/') == std::string::npos &&
           token.object_id != redoxi_public_msgs::msg::SharedMemoryToken::INVALID_OBJECT_ID &&
           token.object_id > 0 &&
           token.object_size != redoxi_public_msgs::msg::SharedMemoryToken::INVALID_OBJECT_SIZE &&
           token.object_size >= 0;
}

/**
 * @brief Populate a ROS SharedMemoryToken message from PosixShmTokenData.
 * @param src Source POSIX SHM token data returned by PosixShmManager::put_mat()/put_bytes().
 * @param dst Destination ROS SharedMemoryToken message to overwrite.
 */
inline void populate_ros_shm_token(const shared_memory::PosixShmTokenData &src,
                                   redoxi_public_msgs::msg::SharedMemoryToken &dst)
{
    dst = redoxi_public_msgs::msg::SharedMemoryToken{};
    dst.service_type = std::string(PosixShmServiceType);
    dst.region_key = src.region_key;
    dst.object_id = src.object_id;
    dst.object_size = static_cast<int64_t>(src.payload_size);
    dst.object_key.clear();
    dst.alive_duration_microsec =
        redoxi_public_msgs::msg::SharedMemoryToken::INVALID_ALIVE_DURATION_MICROSEC;
    dst.time_created.sec = static_cast<int32_t>(src.timestamp_ns / 1000000000ULL);
    dst.time_created.nanosec = static_cast<uint32_t>(src.timestamp_ns % 1000000000ULL);
    if (src.rows > 0 && src.cols > 0 && src.channels > 0) {
        dst.tensor_metadata.shape = {
            static_cast<int64_t>(src.rows),
            static_cast<int64_t>(src.cols),
            static_cast<int64_t>(src.channels),
        };
    }
    dst.tensor_metadata.dtype = src.dtype;
}

namespace detail
{

template <typename T>
struct IsVariantWithFrame : std::false_type {};

template <typename... Ts>
struct IsVariantWithFrame<std::variant<Ts...>>
    : std::bool_constant<(std::is_same_v<Ts, redoxi_public_msgs::msg::Frame> || ...)> {};

template <typename T>
struct IsOptional : std::false_type {};

template <typename U>
struct IsOptional<std::optional<U>> : std::true_type {};

template <typename T>
concept HasFrameVariantData = requires(const T &holder) {
    requires IsVariantWithFrame<std::remove_cvref_t<decltype(holder.data)>>::value;
};

template <typename T>
concept HasConstFrameBundleMember = requires(const T &obj) {
    {
        obj.frame_bundle
    } -> std::convertible_to<const redoxi_public_msgs::msg::MultiDeviceFrame &>;
};

template <typename T>
concept HasMutableFrameBundleMember = requires(T &obj) {
    {
        obj.frame_bundle
    } -> std::same_as<redoxi_public_msgs::msg::MultiDeviceFrame &>;
};

template <typename T>
concept HasConstDocumentFrameBundleMember = requires(const T &obj) {
    {
        obj.document.frame_bundle
    } -> std::convertible_to<const redoxi_public_msgs::msg::MultiDeviceFrame &>;
};

template <typename T>
concept HasMutableDocumentFrameBundleMember = requires(T &obj) {
    {
        obj.document.frame_bundle
    } -> std::same_as<redoxi_public_msgs::msg::MultiDeviceFrame &>;
};

template <typename T>
concept HasConstFrameMember = requires(const T &obj) {
    {
        obj.frame
    } -> std::convertible_to<const redoxi_public_msgs::msg::Frame &>;
};

template <typename T>
concept HasMutableFrameMember = requires(T &obj) {
    {
        obj.frame
    } -> std::same_as<redoxi_public_msgs::msg::Frame &>;
};

template <typename T>
concept HasGetSourceDataMethod = requires(const T &req) {
    req.get_source_data();
};

template <typename T>
concept HasPrimaryFrameMethod = requires(const T &src) {
    src.get_primary_frame();
};

template <typename T>
concept HasSecondaryFramesMethod = requires(const T &src) {
    src.get_secondary_frames();
};

template <typename T>
concept HasOptionalFrameDataMember = requires(const T &src) {
    requires IsOptional<std::remove_cvref_t<decltype(src.frame_data)>>::value;
};

template <typename T>
concept HasGetFrameBundleMethod = requires(const T &src) {
    {
        src.get_frame_bundle()
    } -> std::convertible_to<const redoxi_public_msgs::msg::MultiDeviceFrame &>;
};

template <typename T>
concept HasGetDocumentFrameBundleMethod = requires(const T &src) {
    {
        src.get_document().frame_bundle
    } -> std::convertible_to<const redoxi_public_msgs::msg::MultiDeviceFrame &>;
};

template <typename T>
concept HasAnyAuxiliaryDataMember = requires(const T &obj) {
    {
        obj.auxiliary_data
    } -> std::convertible_to<const std::any &>;
};

template <typename T>
concept HasAdlMaterializeFramesToRawInplace = requires(T &goal) {
    {
        materialize_posix_shm_frames_to_raw_inplace(goal)
    } -> std::convertible_to<int>;
};

#if RDX_ENABLE_INTER_PROCESS
template <typename T>
concept HasAdlPinRequestShmTokens = requires(const T &req, std::vector<PosixShmFrameLease> &out_leases) {
    pin_request_shm_tokens_inplace(req, out_leases);
};

template <typename T>
concept HasAdlAdoptGoalShmLeases = requires(const T &goal, std::vector<PosixShmFrameLease> &out_leases) {
    {
        adopt_goal_shm_leases_inplace(goal, out_leases)
    } -> std::convertible_to<bool>;
};

template <typename T>
concept HasAdlMaterializeGoalToPosixShm = requires(T &goal, std::vector<PosixShmFrameLease> &out_leases) {
    {
        materialize_goal_to_posix_shm_inplace(goal, out_leases)
    } -> std::convertible_to<int>;
};
#endif

} // namespace detail

/**
 * @brief Check whether a Frame carries a "posix_shm" shared-memory token.
 * @param frame Frame message to inspect.
 * @return True if frame.shm_token.service_type == "posix_shm", false otherwise.
 */
inline bool frame_has_posix_shm_token(const redoxi_public_msgs::msg::Frame &frame) noexcept
{
    return is_posix_shm_token(frame.shm_token);
}

/**
 * @brief Check whether any primary or secondary frame in a MultiDeviceFrame carries a "posix_shm" token.
 * @param frame_bundle Multi-device frame bundle to inspect.
 * @return True if at least one frame carries a "posix_shm" token, false otherwise.
 */
inline bool frame_bundle_has_posix_shm_tokens(const redoxi_public_msgs::msg::MultiDeviceFrame &frame_bundle) noexcept
{
    if (frame_has_posix_shm_token(frame_bundle.primary_frame)) {
        return true;
    }
    for (const auto &secondary : frame_bundle.secondary_frames) {
        if (frame_has_posix_shm_token(secondary)) {
            return true;
        }
    }
    return false;
}

/**
 * @brief Check at compile time whether an action goal carries any "posix_shm" frame tokens.
 * @tparam Goal Action goal type.
 * @param goal Goal message to inspect.
 * @return True if any frame field in goal carries a "posix_shm" token, false otherwise.
 */
template <typename Goal>
inline bool goal_has_posix_shm_tokens(const Goal &goal) noexcept
{
    if constexpr (detail::HasConstFrameBundleMember<Goal>) {
        if (frame_bundle_has_posix_shm_tokens(goal.frame_bundle)) {
            return true;
        }
    }
    if constexpr (detail::HasConstDocumentFrameBundleMember<Goal>) {
        if (frame_bundle_has_posix_shm_tokens(goal.document.frame_bundle)) {
            return true;
        }
    }
    if constexpr (detail::HasConstFrameMember<Goal>) {
        if (frame_has_posix_shm_token(goal.frame)) {
            return true;
        }
    }
    (void)goal;
    return false;
}

/**
 * @brief Materialize a Frame's "posix_shm" or "inproc" token into inline raw_image bytes and clear shm_token.
 * @details No-op returning 0 if the frame carries neither a "posix_shm" nor an "inproc" token.
 *          If raw_image is already populated, clears shm_token and returns 0. Otherwise resolves pixels
 *          through FrameMediator under StorageType::RosSerialized. Clears shm_token and returns -1
 *          if the token cannot be resolved (expired, missing, or transport disabled at compile time).
 * @param frame Mutable Frame message to materialize in place.
 * @return 0 on success (or no-op), non-zero if a token could not be materialized.
 */
inline int materialize_frame_to_raw(redoxi_public_msgs::msg::Frame &frame)
{
    const bool is_shm = is_posix_shm_token(frame.shm_token);
    const bool is_inproc = inproc::is_inproc_token(frame.shm_token);
    if (!is_shm && !is_inproc) {
        return 0;
    }
    if (!frame.raw_image.data.empty()) {
        frame.shm_token = redoxi_public_msgs::msg::SharedMemoryToken{};
        return 0;
    }

    image_utils::FrameMediator fm(&frame);
    if (!fm.has_image_data()) {
        frame.shm_token = redoxi_public_msgs::msg::SharedMemoryToken{};
        return -1;
    }
    options::MessageStorageOptions opts;
    opts.storage_type = options::MessageStorageOptions::StorageType::RosSerialized;
    return fm.to_frame_msg(frame, std::nullopt, opts);
}

/**
 * @brief Materialize all "posix_shm" / "inproc" frame tokens inside a MultiDeviceFrame into inline raw_image bytes.
 * @param frame_bundle Mutable frame bundle to materialize in place.
 * @return 0 if all frames succeeded, or the first non-zero error code encountered.
 */
inline int materialize_frame_bundle_to_raw(redoxi_public_msgs::msg::MultiDeviceFrame &frame_bundle)
{
    int first_error = materialize_frame_to_raw(frame_bundle.primary_frame);
    for (auto &secondary : frame_bundle.secondary_frames) {
        const int ret = materialize_frame_to_raw(secondary);
        if (ret != 0 && first_error == 0) {
            first_error = ret;
        }
    }
    return first_error;
}

/**
 * @brief Materialize any "posix_shm" or "inproc" frame tokens inside an action goal into inline raw_image bytes.
 * @details Checks ADL hook materialize_posix_shm_frames_to_raw_inplace(goal) first; otherwise inspects
 *          goal.frame_bundle, goal.document.frame_bundle, and goal.frame at compile time.
 * @tparam Goal Mutable action goal type.
 * @param goal Action goal to materialize in place for inline ROS serialization or data topics.
 * @return 0 on success, non-zero if any token failed to materialize.
 */
template <typename Goal>
requires(!std::is_const_v<Goal>)
inline int materialize_goal_to_raw(Goal &goal)
{
    if constexpr (detail::HasAdlMaterializeFramesToRawInplace<Goal>) {
        return materialize_posix_shm_frames_to_raw_inplace(goal);
    } else {
        int first_error = 0;
        if constexpr (detail::HasMutableFrameBundleMember<Goal>) {
            const int ret = materialize_frame_bundle_to_raw(goal.frame_bundle);
            if (ret != 0 && first_error == 0) {
                first_error = ret;
            }
        }
        if constexpr (detail::HasMutableDocumentFrameBundleMember<Goal>) {
            const int ret = materialize_frame_bundle_to_raw(goal.document.frame_bundle);
            if (ret != 0 && first_error == 0) {
                first_error = ret;
            }
        }
        if constexpr (detail::HasMutableFrameMember<Goal>) {
            const int ret = materialize_frame_to_raw(goal.frame);
            if (ret != 0 && first_error == 0) {
                first_error = ret;
            }
        }
        (void)goal;
        return first_error;
    }
}

#if RDX_ENABLE_INTER_PROCESS

/**
 * @brief Append a PosixShmFrameLease to a lease vector, deduplicating by (region_key, object_id).
 * @param out_leases Destination lease vector.
 * @param lease Lease to append (ignored if null or already present for the same slot generation).
 */
inline void append_unique_lease(std::vector<PosixShmFrameLease> &out_leases, PosixShmFrameLease lease)
{
    if (!lease) {
        return;
    }
    for (const auto &existing : out_leases) {
        if (existing &&
            existing->object_id() == lease->object_id() &&
            existing->region_key() == lease->region_key()) {
            return;
        }
    }
    out_leases.push_back(std::move(lease));
}

/**
 * @brief Merge unique non-null PosixShmFrameLease handles from src into dst.
 * @param dst Destination lease vector.
 * @param src Source lease vector.
 */
inline void append_unique_leases(std::vector<PosixShmFrameLease> &dst,
                                 const std::vector<PosixShmFrameLease> &src)
{
    for (const auto &lease : src) {
        append_unique_lease(dst, lease);
    }
}

/**
 * @brief Pin a Frame's "posix_shm" token into out_leases if present.
 * @param frame Frame message to inspect.
 * @param out_leases Destination lease vector receiving any acquired lease.
 * @return True if the frame had no "posix_shm" token or if the lease was acquired cleanly;
 *         false if the frame carried a "posix_shm" token that failed acquisition.
 */
inline bool pin_frame_shm_token(const redoxi_public_msgs::msg::Frame &frame,
                                std::vector<PosixShmFrameLease> &out_leases)
{
    if (!is_posix_shm_token(frame.shm_token)) {
        return true;
    }
    if (!is_valid_posix_shm_token(frame.shm_token)) {
        return false;
    }
    PosixShmFrameLease lease;
    const int32_t rc = shared_memory::PosixShmManager::instance().acquire_lease(
        frame.shm_token.region_key, frame.shm_token.object_id, &lease);
    if (rc != RDX_SHM_OK || !lease) {
        return false;
    }
    append_unique_lease(out_leases, std::move(lease));
    return true;
}

/**
 * @brief Pin all "posix_shm" tokens inside a MultiDeviceFrame into out_leases.
 * @param frame_bundle Multi-device frame bundle to inspect.
 * @param out_leases Destination lease vector receiving any acquired leases.
 * @return True if every "posix_shm" token in primary and secondary frames succeeded, false otherwise.
 */
inline bool pin_frame_bundle_shm_tokens(const redoxi_public_msgs::msg::MultiDeviceFrame &frame_bundle,
                                        std::vector<PosixShmFrameLease> &out_leases)
{
    bool ok = pin_frame_shm_token(frame_bundle.primary_frame, out_leases);
    for (const auto &secondary : frame_bundle.secondary_frames) {
        if (!pin_frame_shm_token(secondary, out_leases)) {
            ok = false;
        }
    }
    return ok;
}

/**
 * @brief Pin any "posix_shm" frame tokens stored inside a std::any auxiliary payload.
 * @details Recognizes shared_ptr<const MultiDeviceFrame>, shared_ptr<MultiDeviceFrame>,
 *          MultiDeviceFrame, shared_ptr<const Frame>, shared_ptr<Frame>, and Frame.
 *          Covers cropped Keep-mode auxiliary_data in CallActionDriverBase drivers.
 * @param any_data std::any payload to inspect.
 * @param out_leases Destination lease vector receiving any acquired leases.
 * @return True if all discovered "posix_shm" tokens succeeded (or none present), false otherwise.
 */
inline bool pin_any_shm_tokens(const std::any &any_data,
                               std::vector<PosixShmFrameLease> &out_leases)
{
    if (!any_data.has_value()) {
        return true;
    }
    if (const auto *const_bundle_ptr =
            std::any_cast<std::shared_ptr<const redoxi_public_msgs::msg::MultiDeviceFrame>>(&any_data)) {
        if (*const_bundle_ptr) {
            return pin_frame_bundle_shm_tokens(**const_bundle_ptr, out_leases);
        }
        return true;
    }
    if (const auto *bundle_ptr =
            std::any_cast<std::shared_ptr<redoxi_public_msgs::msg::MultiDeviceFrame>>(&any_data)) {
        if (*bundle_ptr) {
            return pin_frame_bundle_shm_tokens(**bundle_ptr, out_leases);
        }
        return true;
    }
    if (const auto *bundle_val = std::any_cast<redoxi_public_msgs::msg::MultiDeviceFrame>(&any_data)) {
        return pin_frame_bundle_shm_tokens(*bundle_val, out_leases);
    }
    if (const auto *const_frame_ptr =
            std::any_cast<std::shared_ptr<const redoxi_public_msgs::msg::Frame>>(&any_data)) {
        if (*const_frame_ptr) {
            return pin_frame_shm_token(**const_frame_ptr, out_leases);
        }
        return true;
    }
    if (const auto *frame_ptr =
            std::any_cast<std::shared_ptr<redoxi_public_msgs::msg::Frame>>(&any_data)) {
        if (*frame_ptr) {
            return pin_frame_shm_token(**frame_ptr, out_leases);
        }
        return true;
    }
    if (const auto *frame_val = std::any_cast<redoxi_public_msgs::msg::Frame>(&any_data)) {
        return pin_frame_shm_token(*frame_val, out_leases);
    }
    return true;
}

namespace detail
{

template <typename Holder>
inline bool pin_frame_holder_shm_tokens(const Holder &holder,
                                        std::vector<PosixShmFrameLease> &out_leases)
{
    using Decayed_t = std::remove_cvref_t<Holder>;
    if constexpr (std::is_same_v<Decayed_t, redoxi_public_msgs::msg::Frame>) {
        return pin_frame_shm_token(holder, out_leases);
    } else if constexpr (HasFrameVariantData<Decayed_t>) {
        if (std::holds_alternative<redoxi_public_msgs::msg::Frame>(holder.data)) {
            return pin_frame_shm_token(std::get<redoxi_public_msgs::msg::Frame>(holder.data), out_leases);
        }
        return true;
    } else {
        (void)holder;
        (void)out_leases;
        return true;
    }
}

} // namespace detail

/**
 * @brief Pin all "posix_shm" tokens referenced by a DeliverySourceData object.
 * @tparam SourceData Delivery source data type.
 * @param source_data Source data object to inspect.
 * @param out_leases Destination lease vector receiving any acquired leases.
 * @return True if every discovered "posix_shm" token succeeded, false if any failed acquisition.
 */
template <typename SourceData>
inline bool pin_source_data_shm_tokens(const SourceData &source_data,
                                       std::vector<PosixShmFrameLease> &out_leases)
{
    bool ok = true;
    if constexpr (detail::HasPrimaryFrameMethod<SourceData>) {
        if (!detail::pin_frame_holder_shm_tokens(source_data.get_primary_frame(), out_leases)) {
            ok = false;
        }
    }
    if constexpr (detail::HasSecondaryFramesMethod<SourceData>) {
        for (const auto &secondary : source_data.get_secondary_frames()) {
            if (!detail::pin_frame_holder_shm_tokens(secondary, out_leases)) {
                ok = false;
            }
        }
    }
    if constexpr (detail::HasOptionalFrameDataMember<SourceData>) {
        if (source_data.frame_data.has_value()) {
            if (!detail::pin_frame_holder_shm_tokens(*source_data.frame_data, out_leases)) {
                ok = false;
            }
        }
    }
    if constexpr (detail::HasGetFrameBundleMethod<SourceData>) {
        if (!pin_frame_bundle_shm_tokens(source_data.get_frame_bundle(), out_leases)) {
            ok = false;
        }
    }
    if constexpr (detail::HasGetDocumentFrameBundleMethod<SourceData>) {
        if (!pin_frame_bundle_shm_tokens(source_data.get_document().frame_bundle, out_leases)) {
            ok = false;
        }
    }
    if constexpr (detail::HasConstFrameBundleMember<SourceData>) {
        if (!pin_frame_bundle_shm_tokens(source_data.frame_bundle, out_leases)) {
            ok = false;
        }
    }
    if constexpr (detail::HasConstDocumentFrameBundleMember<SourceData>) {
        if (!pin_frame_bundle_shm_tokens(source_data.document.frame_bundle, out_leases)) {
            ok = false;
        }
    }
    if constexpr (detail::HasConstFrameMember<SourceData>) {
        if (!pin_frame_shm_token(source_data.frame, out_leases)) {
            ok = false;
        }
    }
    if constexpr (detail::HasAnyAuxiliaryDataMember<SourceData>) {
        if (!pin_any_shm_tokens(source_data.auxiliary_data, out_leases)) {
            ok = false;
        }
    }
    (void)source_data;
    (void)out_leases;
    return ok;
}

/**
 * @brief Pin all "posix_shm" tokens referenced by an action goal into out_leases.
 * @tparam Goal Action goal type.
 * @param goal Goal message to inspect.
 * @param out_leases Destination lease vector receiving any acquired leases.
 * @return True if every discovered "posix_shm" token succeeded, false if any failed acquisition.
 */
template <typename Goal>
inline bool pin_goal_shm_tokens(const Goal &goal, std::vector<PosixShmFrameLease> &out_leases)
{
    bool ok = true;
    if constexpr (detail::HasConstFrameBundleMember<Goal>) {
        if (!pin_frame_bundle_shm_tokens(goal.frame_bundle, out_leases)) {
            ok = false;
        }
    }
    if constexpr (detail::HasConstDocumentFrameBundleMember<Goal>) {
        if (!pin_frame_bundle_shm_tokens(goal.document.frame_bundle, out_leases)) {
            ok = false;
        }
    }
    if constexpr (detail::HasConstFrameMember<Goal>) {
        if (!pin_frame_shm_token(goal.frame, out_leases)) {
            ok = false;
        }
    }
    (void)goal;
    (void)out_leases;
    return ok;
}

/**
 * @brief Pin all "posix_shm" tokens referenced by an action goal and return the acquired leases.
 * @tparam Goal Action goal type.
 * @param goal Goal message to inspect.
 * @return Vector of acquired unique PosixShmFrameLease handles.
 */
template <typename Goal>
inline std::vector<PosixShmFrameLease> pin_goal_shm_tokens(const Goal &goal)
{
    std::vector<PosixShmFrameLease> leases;
    (void)pin_goal_shm_tokens(goal, leases);
    return leases;
}

/**
 * @brief Pin all "posix_shm" tokens referenced by a DeliveryRequest into out_leases.
 * @details Checks ADL hook pin_request_shm_tokens_inplace(request, out_leases) first.
 *          Otherwise inspects request.get_source_data() (and request.auxiliary_data if present),
 *          or inspects request directly when it does not expose get_source_data().
 * @tparam Request Delivery request (or source data) type.
 * @param request Request object to inspect.
 * @param out_leases Destination lease vector receiving any acquired leases.
 * @return True if every discovered "posix_shm" token succeeded, false if any failed acquisition.
 */
template <typename Request>
inline bool pin_request_shm_tokens(const Request &request,
                                   std::vector<PosixShmFrameLease> &out_leases)
{
    if constexpr (detail::HasAdlPinRequestShmTokens<Request>) {
        pin_request_shm_tokens_inplace(request, out_leases);
        return true;
    } else if constexpr (detail::HasGetSourceDataMethod<Request>) {
        bool ok = pin_source_data_shm_tokens(request.get_source_data(), out_leases);
        if constexpr (detail::HasAnyAuxiliaryDataMember<Request>) {
            if (!pin_any_shm_tokens(request.auxiliary_data, out_leases)) {
                ok = false;
            }
        }
        return ok;
    } else {
        return pin_source_data_shm_tokens(request, out_leases);
    }
}

/**
 * @brief Pin all "posix_shm" tokens referenced by a DeliveryRequest and return the leases.
 * @tparam Request Delivery request (or source data) type.
 * @param request Request object to inspect.
 * @return Vector of acquired unique PosixShmFrameLease handles.
 */
template <typename Request>
inline std::vector<PosixShmFrameLease> pin_request_shm_tokens(const Request &request)
{
    std::vector<PosixShmFrameLease> leases;
    (void)pin_request_shm_tokens(request, leases);
    return leases;
}

/**
 * @brief Strictly adopt independent consumer-PID leases for all "posix_shm" tokens in an incoming goal.
 * @details Transactional: if ANY "posix_shm" token in goal fails acquisition (expired, corrupt, or
 *          missing region), rolls back any leases acquired during this call without modifying
 *          out_leases and returns false so AsyncActionInputPort can return GoalResponse::REJECT.
 *          Goals containing zero "posix_shm" tokens succeed immediately returning true.
 * @tparam Goal Action goal type.
 * @param goal Incoming ROS 2 action goal.
 * @param out_leases Destination lease vector receiving adopted consumer-PID leases on success.
 * @return True if all "posix_shm" tokens were adopted cleanly (or none present), false on any failure.
 */
template <typename Goal>
inline bool adopt_goal_shm_leases(const Goal &goal, std::vector<PosixShmFrameLease> &out_leases)
{
    std::vector<PosixShmFrameLease> adopted;
    bool ok = true;
    if constexpr (detail::HasAdlAdoptGoalShmLeases<Goal>) {
        ok = adopt_goal_shm_leases_inplace(goal, adopted);
    } else {
        ok = pin_goal_shm_tokens(goal, adopted);
    }
    if (!ok) {
        return false;
    }
    append_unique_leases(out_leases, adopted);
    return true;
}

/**
 * @brief Lazily materialize a single Frame into POSIX shared memory, preserving live "posix_shm" tokens zero-copy.
 * @details - If frame already carries a live "posix_shm" token, acquires its lease into out_leases,
 *            clears raw_image/encoded_image, and returns 0 with zero pixel copies.
 *          - If frame is metadata-only (!has_image_data()), leaves it untouched and returns 0.
 *          - Otherwise resolves pixels (from "inproc" or inline raw_image), publishes once into
 *            PosixShmManager::instance(), populates frame.shm_token, clears raw_image/encoded_image,
 *            appends the lease to out_leases, and returns 0 (or negative error such as RDX_SHM_ERR_NO_SPACE).
 * @param frame Mutable Frame message to materialize in place.
 * @param out_leases Destination lease vector receiving the pinned or newly created lease.
 * @return 0 on success (or no-op), non-zero rdx_shm_status_t / -1 on failure.
 */
inline int materialize_frame_to_posix_shm(redoxi_public_msgs::msg::Frame &frame,
                                          std::vector<PosixShmFrameLease> &out_leases)
{
    if (is_posix_shm_token(frame.shm_token)) {
        if (!pin_frame_shm_token(frame, out_leases)) {
            return RDX_SHM_ERR_EXPIRED;
        }
        frame.raw_image = sensor_msgs::msg::Image{};
        frame.encoded_image = sensor_msgs::msg::CompressedImage{};
        return RDX_SHM_OK;
    }

    image_utils::FrameMediator fm(&frame);
    if (!fm.has_image_data()) {
        return RDX_SHM_OK;
    }

    cv::Mat shared_mat;
    if (fm.to_cv_image_shared(shared_mat) != 0) {
        return -1;
    }
    if (shared_mat.empty()) {
        return RDX_SHM_OK;
    }

    shared_memory::PosixShmTokenData token_data;
    PosixShmFrameLease lease;
    const int32_t rc = shared_memory::PosixShmManager::instance().put_mat(
        shared_mat, fm.get_encoding(), &token_data, &lease);
    if (rc != RDX_SHM_OK || !lease) {
        return rc != RDX_SHM_OK ? rc : -1;
    }

    populate_ros_shm_token(token_data, frame.shm_token);
    frame.raw_image = sensor_msgs::msg::Image{};
    frame.encoded_image = sensor_msgs::msg::CompressedImage{};
    image_utils::FrameMediator::make_metadata_compatible(&frame.metadata, shared_mat);
    append_unique_lease(out_leases, std::move(lease));
    return RDX_SHM_OK;
}

/**
 * @brief Lazily materialize all frames in a MultiDeviceFrame bundle into POSIX shared memory.
 * @param frame_bundle Mutable frame bundle to materialize in place.
 * @param out_leases Destination lease vector receiving pinned or created leases.
 * @return 0 if all frames succeeded, or the first non-zero error code encountered.
 */
inline int materialize_frame_bundle_to_posix_shm(redoxi_public_msgs::msg::MultiDeviceFrame &frame_bundle,
                                                 std::vector<PosixShmFrameLease> &out_leases)
{
    int first_error = materialize_frame_to_posix_shm(frame_bundle.primary_frame, out_leases);
    if (first_error != 0) {
        return first_error;
    }
    for (auto &secondary : frame_bundle.secondary_frames) {
        const int ret = materialize_frame_to_posix_shm(secondary, out_leases);
        if (ret != 0) {
            return ret;
        }
    }
    return 0;
}

/**
 * @brief Lazily materialize all frame payloads in an action goal into POSIX shared memory at most once.
 * @details Preserves any pre-existing live "posix_shm" tokens zero-copy and writes inline or "inproc"
 *          frames into PosixShmManager once per frame. Returns non-zero (e.g. RDX_SHM_ERR_NO_SPACE)
 *          on failure so callers can fall back cleanly to inline RosSerialized transmission.
 * @tparam Goal Mutable action goal type.
 * @param goal Action goal to materialize in place.
 * @param out_leases Destination lease vector receiving all pinned or created PosixShmFrameLease handles.
 * @return 0 on success, non-zero error code on failure.
 */
template <typename Goal>
requires(!std::is_const_v<Goal>)
inline int materialize_goal_to_posix_shm(Goal &goal, std::vector<PosixShmFrameLease> &out_leases)
{
    if constexpr (detail::HasAdlMaterializeGoalToPosixShm<Goal>) {
        return materialize_goal_to_posix_shm_inplace(goal, out_leases);
    } else {
        if constexpr (detail::HasMutableFrameBundleMember<Goal>) {
            const int ret = materialize_frame_bundle_to_posix_shm(goal.frame_bundle, out_leases);
            if (ret != 0) {
                return ret;
            }
        }
        if constexpr (detail::HasMutableDocumentFrameBundleMember<Goal>) {
            const int ret = materialize_frame_bundle_to_posix_shm(goal.document.frame_bundle, out_leases);
            if (ret != 0) {
                return ret;
            }
        }
        if constexpr (detail::HasMutableFrameMember<Goal>) {
            const int ret = materialize_frame_to_posix_shm(goal.frame, out_leases);
            if (ret != 0) {
                return ret;
            }
        }
        (void)goal;
        (void)out_leases;
        return 0;
    }
}

#endif // RDX_ENABLE_INTER_PROCESS

} // namespace redoxi_works::posix_shm
