#pragma once

#include <redoxi_dnn_models/yolo8/Yolo8RawPoseModel.hpp>
#include <pose_common/PoseNode.hpp>

namespace redoxi_works::model_nodes::yolo8
{
/** @brief YOLOv8 raw body pose component. */
using Yolo8RawBodyPoseNode = pose::PoseNode<inference::yolo8::Yolo8RawPoseModel>;
} // namespace redoxi_works::model_nodes::yolo8
