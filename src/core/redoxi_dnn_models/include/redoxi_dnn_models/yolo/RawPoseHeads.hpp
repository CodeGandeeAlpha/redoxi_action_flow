#pragma once

#include <redoxi_dnn_models/yolo/YoloModelBase.hpp>
#include <array>

namespace redoxi_works::inference::yolo
{
/** @brief Borrowed, contiguous NCHW float32 raw pose tensor; the caller owns its storage. */
struct RawPoseHeadView {
    const float *data = nullptr;
    std::array<int64_t, 4> shape{};
};

/** @brief Number of anchors for a valid static input at strides 8, 16 and 32. */
size_t anchor_count(const std::array<int64_t, 2> &input_hw);

/** @brief Validate a batch-one NCHW raw input and return its height and width. */
std::array<int64_t, 2> image_geometry(const ModelPortInfo::ConstPtr &input);

/** @brief Bind each stride's box, person and COCO pose tensors by channel count. */
std::array<ModelPortInfo::ConstPtr, 9> ordered_heads(
    const std::array<int64_t, 2> &input_hw,
    const ModelPortInfo::ConstPtrMap &ports, int64_t box_channels);

/** @brief Borrow checked, contiguous tensors for the lifetime of this request. */
std::array<RawPoseHeadView, 9> read_pose_heads(
    const InferenceInOutData::Ptr &request, const std::array<ModelPortInfo::ConstPtr, 9> &ports);
} // namespace redoxi_works::inference::yolo
