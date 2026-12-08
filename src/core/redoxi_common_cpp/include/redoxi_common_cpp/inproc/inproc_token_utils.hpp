#pragma once

#include <any>
#include <concepts>
#include <memory>
#include <optional>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>
#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#include <redoxi_common_cpp/image_proc/FrameMediator.hpp>
#include <redoxi_common_cpp/inproc/InProcFrameStore.hpp>
#include <redoxi_common_cpp/redoxi_options.hpp>
#include <redoxi_public_msgs/msg/frame.hpp>
#include <redoxi_public_msgs/msg/multi_device_frame.hpp>
#include <redoxi_public_msgs/msg/shared_memory_token.hpp>

namespace redoxi_works::inproc
{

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
concept HasAdlMaterializeInprocFramesInplace = requires(T &goal) {
    {
        materialize_inproc_frames_inplace(goal)
    } -> std::convertible_to<int>;
};

#if RDX_ENABLE_INTRA_PROCESS
template <typename T>
concept HasAdlPinRequestInprocTokens = requires(const T &req, std::vector<InProcFrameLease> &out_leases) {
    pin_request_inproc_tokens_inplace(req, out_leases);
};
#endif

} // namespace detail

/**
 * @brief Check whether a Frame carries an "inproc" shared-memory token.
 * @param frame Frame message to inspect.
 * @return True if frame.shm_token.service_type == "inproc", false otherwise.
 */
inline bool frame_has_inproc_token(const redoxi_public_msgs::msg::Frame &frame) noexcept
{
    return is_inproc_token(frame.shm_token);
}

/**
 * @brief Check whether any primary or secondary frame in a MultiDeviceFrame carries an "inproc" token.
 * @param frame_bundle Multi-device frame bundle to inspect.
 * @return True if at least one frame carries an "inproc" token, false otherwise.
 */
inline bool frame_bundle_has_inproc_tokens(const redoxi_public_msgs::msg::MultiDeviceFrame &frame_bundle) noexcept
{
    if (frame_has_inproc_token(frame_bundle.primary_frame)) {
        return true;
    }
    for (const auto &secondary : frame_bundle.secondary_frames) {
        if (frame_has_inproc_token(secondary)) {
            return true;
        }
    }
    return false;
}

/**
 * @brief Check at compile time whether an action goal carries any "inproc" frame tokens.
 * @tparam Goal Action goal type.
 * @param goal Goal message to inspect.
 * @return True if any frame field in goal carries an "inproc" token, false otherwise.
 */
template <typename Goal>
inline bool goal_has_inproc_tokens(const Goal &goal) noexcept
{
    if constexpr (detail::HasConstFrameBundleMember<Goal>) {
        if (frame_bundle_has_inproc_tokens(goal.frame_bundle)) {
            return true;
        }
    }
    if constexpr (detail::HasConstDocumentFrameBundleMember<Goal>) {
        if (frame_bundle_has_inproc_tokens(goal.document.frame_bundle)) {
            return true;
        }
    }
    if constexpr (detail::HasConstFrameMember<Goal>) {
        if (frame_has_inproc_token(goal.frame)) {
            return true;
        }
    }
    (void)goal;
    return false;
}

/**
 * @brief Materialize a Frame's "inproc" token into inline raw_image bytes and clear shm_token.
 * @details No-op returning 0 if the frame does not carry an "inproc" token. If the frame carries
 *          an "inproc" token with empty raw_image, resolves pixels via FrameMediator using
 *          StorageType::RosSerialized so external DDS peers receive self-contained image bytes
 *          with shm_token reset to empty. Clears shm_token and returns -1 if the token cannot
 *          be resolved (foreign-PID, expired, or RDX_ENABLE_INTRA_PROCESS == 0).
 * @param frame Mutable Frame message to materialize in place.
 * @return 0 on success (or no-op), non-zero if an "inproc" token could not be materialized.
 */
inline int materialize_frame_inproc_to_raw(redoxi_public_msgs::msg::Frame &frame)
{
    if (!is_inproc_token(frame.shm_token)) {
        return 0;
    }
    if (!frame.raw_image.data.empty()) {
        frame.shm_token = redoxi_public_msgs::msg::SharedMemoryToken{};
        return 0;
    }

#if RDX_ENABLE_INTRA_PROCESS
    image_utils::FrameMediator fm(&frame);
    if (!fm.has_image_data()) {
        frame.shm_token = redoxi_public_msgs::msg::SharedMemoryToken{};
        return -1;
    }
    options::MessageStorageOptions opts;
    opts.storage_type = options::MessageStorageOptions::StorageType::RosSerialized;
    return fm.to_frame_msg(frame, std::nullopt, opts);
#else
    frame.shm_token = redoxi_public_msgs::msg::SharedMemoryToken{};
    return -1;
#endif
}

/**
 * @brief Materialize all "inproc" frame tokens inside a MultiDeviceFrame into inline raw_image bytes.
 * @param frame_bundle Mutable frame bundle to materialize in place.
 * @return 0 if all frames succeeded, or the first non-zero error code encountered.
 */
inline int materialize_frame_bundle_inproc_to_raw(redoxi_public_msgs::msg::MultiDeviceFrame &frame_bundle)
{
    int first_error = materialize_frame_inproc_to_raw(frame_bundle.primary_frame);
    for (auto &secondary : frame_bundle.secondary_frames) {
        const int ret = materialize_frame_inproc_to_raw(secondary);
        if (ret != 0 && first_error == 0) {
            first_error = ret;
        }
    }
    return first_error;
}

/**
 * @brief Lazily materialize any "inproc" frame tokens inside an action goal for DDS transmission.
 * @details Checks ADL hook materialize_inproc_frames_inplace(goal) first; otherwise inspects
 *          goal.frame_bundle, goal.document.frame_bundle, and goal.frame at compile time.
 *          Safe no-op returning 0 for goals without frame payloads or without "inproc" tokens.
 * @tparam Goal Mutable action goal type.
 * @param goal Action goal to materialize in place before ROS 2 DDS transmission.
 * @return 0 on success, non-zero if any "inproc" token failed to resolve.
 */
template <typename Goal>
requires(!std::is_const_v<Goal>)
inline int materialize_goal_inproc_frames(Goal &goal)
{
    if constexpr (detail::HasAdlMaterializeInprocFramesInplace<Goal>) {
        return materialize_inproc_frames_inplace(goal);
    } else {
        int first_error = 0;
        if constexpr (detail::HasMutableFrameBundleMember<Goal>) {
            const int ret = materialize_frame_bundle_inproc_to_raw(goal.frame_bundle);
            if (ret != 0 && first_error == 0) {
                first_error = ret;
            }
        }
        if constexpr (detail::HasMutableDocumentFrameBundleMember<Goal>) {
            const int ret = materialize_frame_bundle_inproc_to_raw(goal.document.frame_bundle);
            if (ret != 0 && first_error == 0) {
                first_error = ret;
            }
        }
        if constexpr (detail::HasMutableFrameMember<Goal>) {
            const int ret = materialize_frame_inproc_to_raw(goal.frame);
            if (ret != 0 && first_error == 0) {
                first_error = ret;
            }
        }
        (void)goal;
        return first_error;
    }
}

#if RDX_ENABLE_INTRA_PROCESS

/**
 * @brief Append an InProcFrameLease to a lease vector, deduplicating by entry ID.
 * @param out_leases Destination lease vector.
 * @param lease Lease to append (ignored if null or already present).
 */
inline void append_unique_lease(std::vector<InProcFrameLease> &out_leases, InProcFrameLease lease)
{
    if (!lease) {
        return;
    }
    for (const auto &existing : out_leases) {
        if (existing && existing->id == lease->id) {
            return;
        }
    }
    out_leases.push_back(std::move(lease));
}

/**
 * @brief Merge unique non-null InProcFrameLease handles from src into dst.
 * @param dst Destination lease vector.
 * @param src Source lease vector.
 */
inline void append_unique_leases(std::vector<InProcFrameLease> &dst,
                                 const std::vector<InProcFrameLease> &src)
{
    for (const auto &lease : src) {
        append_unique_lease(dst, lease);
    }
}

/**
 * @brief Pin a Frame's same-PID "inproc" token into out_leases if present and live.
 * @param frame Frame message to inspect.
 * @param out_leases Destination lease vector receiving any acquired lease.
 */
inline void pin_frame_inproc_token(const redoxi_public_msgs::msg::Frame &frame,
                                   std::vector<InProcFrameLease> &out_leases)
{
    if (!is_local_inproc_token(frame.shm_token)) {
        return;
    }
    if (auto lease = InProcFrameStore::instance().acquire_lease(frame.shm_token)) {
        append_unique_lease(out_leases, std::move(lease));
    }
}

/**
 * @brief Pin all same-PID "inproc" tokens inside a MultiDeviceFrame into out_leases.
 * @param frame_bundle Multi-device frame bundle to inspect.
 * @param out_leases Destination lease vector receiving any acquired leases.
 */
inline void pin_frame_bundle_inproc_tokens(const redoxi_public_msgs::msg::MultiDeviceFrame &frame_bundle,
                                           std::vector<InProcFrameLease> &out_leases)
{
    pin_frame_inproc_token(frame_bundle.primary_frame, out_leases);
    for (const auto &secondary : frame_bundle.secondary_frames) {
        pin_frame_inproc_token(secondary, out_leases);
    }
}

/**
 * @brief Pin any "inproc" frame tokens stored inside a std::any auxiliary payload.
 * @details Recognizes shared_ptr<const MultiDeviceFrame>, shared_ptr<MultiDeviceFrame>,
 *          MultiDeviceFrame, shared_ptr<const Frame>, shared_ptr<Frame>, and Frame.
 *          In particular, covers PSGPersonDetectorCppDriver cropped Keep-mode auxiliary_data.
 * @param any_data std::any payload to inspect.
 * @param out_leases Destination lease vector receiving any acquired leases.
 */
inline void pin_any_inproc_tokens(const std::any &any_data,
                                  std::vector<InProcFrameLease> &out_leases)
{
    if (!any_data.has_value()) {
        return;
    }
    if (const auto *const_bundle_ptr =
            std::any_cast<std::shared_ptr<const redoxi_public_msgs::msg::MultiDeviceFrame>>(&any_data)) {
        if (*const_bundle_ptr) {
            pin_frame_bundle_inproc_tokens(**const_bundle_ptr, out_leases);
        }
        return;
    }
    if (const auto *bundle_ptr =
            std::any_cast<std::shared_ptr<redoxi_public_msgs::msg::MultiDeviceFrame>>(&any_data)) {
        if (*bundle_ptr) {
            pin_frame_bundle_inproc_tokens(**bundle_ptr, out_leases);
        }
        return;
    }
    if (const auto *bundle_val = std::any_cast<redoxi_public_msgs::msg::MultiDeviceFrame>(&any_data)) {
        pin_frame_bundle_inproc_tokens(*bundle_val, out_leases);
        return;
    }
    if (const auto *const_frame_ptr =
            std::any_cast<std::shared_ptr<const redoxi_public_msgs::msg::Frame>>(&any_data)) {
        if (*const_frame_ptr) {
            pin_frame_inproc_token(**const_frame_ptr, out_leases);
        }
        return;
    }
    if (const auto *frame_ptr =
            std::any_cast<std::shared_ptr<redoxi_public_msgs::msg::Frame>>(&any_data)) {
        if (*frame_ptr) {
            pin_frame_inproc_token(**frame_ptr, out_leases);
        }
        return;
    }
    if (const auto *frame_val = std::any_cast<redoxi_public_msgs::msg::Frame>(&any_data)) {
        pin_frame_inproc_token(*frame_val, out_leases);
    }
}

namespace detail
{

template <typename Holder>
inline void pin_frame_holder_inproc_tokens(const Holder &holder,
                                           std::vector<InProcFrameLease> &out_leases)
{
    using Decayed_t = std::remove_cvref_t<Holder>;
    if constexpr (std::is_same_v<Decayed_t, redoxi_public_msgs::msg::Frame>) {
        pin_frame_inproc_token(holder, out_leases);
    } else if constexpr (HasFrameVariantData<Decayed_t>) {
        if (std::holds_alternative<redoxi_public_msgs::msg::Frame>(holder.data)) {
            pin_frame_inproc_token(std::get<redoxi_public_msgs::msg::Frame>(holder.data), out_leases);
        }
    } else {
        (void)holder;
        (void)out_leases;
    }
}

} // namespace detail

/**
 * @brief Pin all same-PID "inproc" tokens referenced by a DeliverySourceData object.
 * @details Uses compile-time structural inspection (C++20 concepts) to cover all port source data
 *          types (FrameWithMetadata primary/secondary frames, optional frame_data, get_frame_bundle(),
 *          get_document().frame_bundle, direct frame_bundle/frame members, and std::any auxiliary_data).
 * @tparam SourceData Delivery source data type.
 * @param source_data Source data object to inspect.
 * @param out_leases Destination lease vector receiving any acquired leases.
 */
template <typename SourceData>
inline void pin_source_data_inproc_tokens(const SourceData &source_data,
                                          std::vector<InProcFrameLease> &out_leases)
{
    if constexpr (detail::HasPrimaryFrameMethod<SourceData>) {
        detail::pin_frame_holder_inproc_tokens(source_data.get_primary_frame(), out_leases);
    }
    if constexpr (detail::HasSecondaryFramesMethod<SourceData>) {
        for (const auto &secondary : source_data.get_secondary_frames()) {
            detail::pin_frame_holder_inproc_tokens(secondary, out_leases);
        }
    }
    if constexpr (detail::HasOptionalFrameDataMember<SourceData>) {
        if (source_data.frame_data.has_value()) {
            detail::pin_frame_holder_inproc_tokens(*source_data.frame_data, out_leases);
        }
    }
    if constexpr (detail::HasGetFrameBundleMethod<SourceData>) {
        pin_frame_bundle_inproc_tokens(source_data.get_frame_bundle(), out_leases);
    }
    if constexpr (detail::HasGetDocumentFrameBundleMethod<SourceData>) {
        pin_frame_bundle_inproc_tokens(source_data.get_document().frame_bundle, out_leases);
    }
    if constexpr (detail::HasConstFrameBundleMember<SourceData>) {
        pin_frame_bundle_inproc_tokens(source_data.frame_bundle, out_leases);
    }
    if constexpr (detail::HasConstDocumentFrameBundleMember<SourceData>) {
        pin_frame_bundle_inproc_tokens(source_data.document.frame_bundle, out_leases);
    }
    if constexpr (detail::HasConstFrameMember<SourceData>) {
        pin_frame_inproc_token(source_data.frame, out_leases);
    }
    if constexpr (detail::HasAnyAuxiliaryDataMember<SourceData>) {
        pin_any_inproc_tokens(source_data.auxiliary_data, out_leases);
    }
    (void)source_data;
    (void)out_leases;
}

/**
 * @brief Pin all same-PID "inproc" tokens referenced by an action goal into out_leases.
 * @tparam Goal Action goal type.
 * @param goal Goal message to inspect.
 * @param out_leases Destination lease vector receiving any acquired leases.
 */
template <typename Goal>
inline void pin_goal_inproc_tokens(const Goal &goal, std::vector<InProcFrameLease> &out_leases)
{
    if constexpr (detail::HasConstFrameBundleMember<Goal>) {
        pin_frame_bundle_inproc_tokens(goal.frame_bundle, out_leases);
    }
    if constexpr (detail::HasConstDocumentFrameBundleMember<Goal>) {
        pin_frame_bundle_inproc_tokens(goal.document.frame_bundle, out_leases);
    }
    if constexpr (detail::HasConstFrameMember<Goal>) {
        pin_frame_inproc_token(goal.frame, out_leases);
    }
    (void)goal;
    (void)out_leases;
}

/**
 * @brief Pin all same-PID "inproc" tokens referenced by an action goal and return the leases.
 * @tparam Goal Action goal type.
 * @param goal Goal message to inspect.
 * @return Vector of acquired unique InProcFrameLease handles.
 */
template <typename Goal>
inline std::vector<InProcFrameLease> pin_goal_inproc_tokens(const Goal &goal)
{
    std::vector<InProcFrameLease> leases;
    pin_goal_inproc_tokens(goal, leases);
    return leases;
}

/**
 * @brief Pin all same-PID "inproc" tokens referenced by a DeliveryRequest into out_leases.
 * @details Checks ADL hook pin_request_inproc_tokens_inplace(request, out_leases) first.
 *          Otherwise inspects request.get_source_data() (and request.auxiliary_data if present),
 *          or inspects request directly when it does not expose get_source_data().
 * @tparam Request Delivery request (or source data) type.
 * @param request Request object to inspect.
 * @param out_leases Destination lease vector receiving any acquired leases.
 */
template <typename Request>
inline void pin_request_inproc_tokens(const Request &request,
                                      std::vector<InProcFrameLease> &out_leases)
{
    if constexpr (detail::HasAdlPinRequestInprocTokens<Request>) {
        pin_request_inproc_tokens_inplace(request, out_leases);
    } else if constexpr (detail::HasGetSourceDataMethod<Request>) {
        pin_source_data_inproc_tokens(request.get_source_data(), out_leases);
        if constexpr (detail::HasAnyAuxiliaryDataMember<Request>) {
            pin_any_inproc_tokens(request.auxiliary_data, out_leases);
        }
    } else {
        pin_source_data_inproc_tokens(request, out_leases);
    }
}

/**
 * @brief Pin all same-PID "inproc" tokens referenced by a DeliveryRequest and return the leases.
 * @tparam Request Delivery request (or source data) type.
 * @param request Request object to inspect.
 * @return Vector of acquired unique InProcFrameLease handles.
 */
template <typename Request>
inline std::vector<InProcFrameLease> pin_request_inproc_tokens(const Request &request)
{
    std::vector<InProcFrameLease> leases;
    pin_request_inproc_tokens(request, leases);
    return leases;
}

#endif // RDX_ENABLE_INTRA_PROCESS

} // namespace redoxi_works::inproc
