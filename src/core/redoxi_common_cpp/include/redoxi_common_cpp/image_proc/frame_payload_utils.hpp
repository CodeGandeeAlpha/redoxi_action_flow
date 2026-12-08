#pragma once

#include <concepts>
#include <type_traits>

#include <redoxi_public_msgs/msg/frame.hpp>
#include <redoxi_public_msgs/msg/multi_device_frame.hpp>
#include <redoxi_public_msgs/msg/shared_memory_token.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace redoxi_works::image_utils
{

/**
 * @brief Detach bulk pixel payloads and shared-memory references from a Frame message in place.
 * @details Replaces raw_image, encoded_image, and shm_token with default-constructed empty messages
 *          so pixel vector buffers are immediately released and ShmTokenTraits::is_valid() becomes
 *          false. Preserves metadata, x_uid, x_control, x_task_metadata, and any_data untouched.
 * @param frame Frame message whose bulk pixel payload should be cleared.
 */
inline void detach_frame_payload(redoxi_public_msgs::msg::Frame &frame)
{
    frame.raw_image = sensor_msgs::msg::Image{};
    frame.encoded_image = sensor_msgs::msg::CompressedImage{};
    frame.shm_token = redoxi_public_msgs::msg::SharedMemoryToken{};
}

/**
 * @brief Detach bulk pixel payloads from primary and secondary frames of a MultiDeviceFrame bundle.
 * @details Preserves bundle-level identity/control/task metadata and all per-frame metadata,
 *          identifiers, control signals, task metadata, and auxiliary data fields.
 * @param frame_bundle Multi-device frame bundle whose frames should be detached in place.
 */
inline void detach_frame_bundle_payload(redoxi_public_msgs::msg::MultiDeviceFrame &frame_bundle)
{
    detach_frame_payload(frame_bundle.primary_frame);
    for (auto &secondary_frame : frame_bundle.secondary_frames) {
        detach_frame_payload(secondary_frame);
    }
}

/**
 * @brief Copy a Frame message without copying its bulk pixel payloads or shared-memory token.
 * @details Copies x_uid, x_control, x_task_metadata, metadata, and any_data from src into dst,
 *          and resets dst's raw_image, encoded_image, and shm_token to empty defaults. Safe when
 *          src and dst alias the same object.
 * @param src Source Frame message.
 * @param dst Destination Frame message receiving metadata-only fields.
 */
inline void copy_frame_without_payload(const redoxi_public_msgs::msg::Frame &src,
                                       redoxi_public_msgs::msg::Frame &dst)
{
    if (&src == &dst) {
        detach_frame_payload(dst);
        return;
    }

    dst.x_uid = src.x_uid;
    dst.x_control = src.x_control;
    dst.x_task_metadata = src.x_task_metadata;
    dst.metadata = src.metadata;
    dst.any_data = src.any_data;
    detach_frame_payload(dst);
}

/**
 * @brief Copy a MultiDeviceFrame bundle without copying any bulk pixel payloads or SHM tokens.
 * @details Copies bundle-level headers and every primary/secondary frame's metadata and auxiliary
 *          fields while leaving all pixel buffers and SHM tokens empty. Safe when src and dst alias.
 * @param src Source MultiDeviceFrame bundle.
 * @param dst Destination MultiDeviceFrame bundle receiving metadata-only frames.
 */
inline void copy_frame_bundle_without_payload(const redoxi_public_msgs::msg::MultiDeviceFrame &src,
                                              redoxi_public_msgs::msg::MultiDeviceFrame &dst)
{
    if (&src == &dst) {
        detach_frame_bundle_payload(dst);
        return;
    }

    dst.x_uid = src.x_uid;
    dst.x_control = src.x_control;
    dst.x_task_metadata = src.x_task_metadata;
    copy_frame_without_payload(src.primary_frame, dst.primary_frame);
    dst.secondary_frames.resize(src.secondary_frames.size());
    for (std::size_t i = 0; i < src.secondary_frames.size(); ++i) {
        copy_frame_without_payload(src.secondary_frames[i], dst.secondary_frames[i]);
    }
}

namespace detail
{
template <typename T>
concept HasAdlDetachFramePayloadInplace = requires(T &goal) {
    detach_frame_payload_inplace(goal);
};

template <typename T>
concept HasFrameBundleMember = requires(T &goal) {
    {
        goal.frame_bundle
    } -> std::same_as<redoxi_public_msgs::msg::MultiDeviceFrame &>;
};

template <typename T>
concept HasDocumentFrameBundleMember = requires(T &goal) {
    {
        goal.document.frame_bundle
    } -> std::same_as<redoxi_public_msgs::msg::MultiDeviceFrame &>;
};

template <typename T>
concept HasFrameMember = requires(T &goal) {
    {
        goal.frame
    } -> std::same_as<redoxi_public_msgs::msg::Frame &>;
};
} // namespace detail

/**
 * @brief Programmatically detach frame pixel payloads from an arbitrary action goal.
 * @details Checks for an ADL customization hook `detach_frame_payload_inplace(goal)` first.
 *          Otherwise inspects `goal.frame_bundle`, `goal.document.frame_bundle`, and `goal.frame`
 *          at compile time via C++20 `if constexpr` and detaches any matching frame payloads.
 *          Acts as a safe no-op for goal types without frame payloads.
 * @tparam Goal Mutable action goal type.
 * @param goal Action goal to detach frame pixel payloads from in place.
 */
template <typename Goal>
requires(!std::is_const_v<Goal>) inline void detach_goal_frame_payload(Goal &goal)
{
    if constexpr (detail::HasAdlDetachFramePayloadInplace<Goal>) {
        detach_frame_payload_inplace(goal);
    } else {
        if constexpr (detail::HasFrameBundleMember<Goal>) {
            detach_frame_bundle_payload(goal.frame_bundle);
        }
        if constexpr (detail::HasDocumentFrameBundleMember<Goal>) {
            detach_frame_bundle_payload(goal.document.frame_bundle);
        }
        if constexpr (detail::HasFrameMember<Goal>) {
            detach_frame_payload(goal.frame);
        }
        (void)goal;
    }
}

} // namespace redoxi_works::image_utils

namespace redoxi_works
{
using image_utils::copy_frame_bundle_without_payload;
using image_utils::copy_frame_without_payload;
using image_utils::detach_frame_bundle_payload;
using image_utils::detach_frame_payload;
using image_utils::detach_goal_frame_payload;
} // namespace redoxi_works
