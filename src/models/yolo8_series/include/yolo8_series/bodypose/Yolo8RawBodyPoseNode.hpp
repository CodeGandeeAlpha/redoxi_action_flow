#pragma once

#include <redoxi_dnn_models/yolo8/Yolo8RawPoseModel.hpp>
#include <yolo_common/YoloPoseNode.hpp>

namespace redoxi_works::model_nodes::yolo8
{
/** @brief YOLOv8 raw body pose component. */
using Yolo8RawBodyPoseNode = yolo::YoloPoseNode<inference::yolo8::Yolo8RawPoseModel>;
} // namespace redoxi_works::model_nodes::yolo8
