#pragma once

#include <redoxi_dnn_models/yolo26/Yolo26RawPoseModel.hpp>
#include <pose_common/PoseNode.hpp>

namespace redoxi_works::model_nodes::yolo26
{
/** @brief YOLO26 raw body pose component. */
using Yolo26RawBodyPoseNode = pose::PoseNode<inference::yolo26::Yolo26RawPoseModel>;
} // namespace redoxi_works::model_nodes::yolo26
