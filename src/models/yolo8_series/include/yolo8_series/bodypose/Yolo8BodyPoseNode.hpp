#pragma once

#include <redoxi_dnn_models/yolo8/Yolo8PoseModel.hpp>
#include <yolo_common/YoloPoseNode.hpp>

namespace redoxi_works::model_nodes::yolo8
{
/** @brief YOLOv8 decoded body pose component. */
using Yolo8BodyPoseNode = yolo::YoloPoseNode<inference::yolo8::Yolo8PoseModel>;
} // namespace redoxi_works::model_nodes::yolo8
