#pragma once

#include <redoxi_dnn_models/yolo26/Yolo26RawPoseModel.hpp>
#include <yolo_common/YoloPoseNode.hpp>

namespace redoxi_works::model_nodes::yolo26
{
/** @brief YOLO26 raw body pose component. */
using Yolo26RawBodyPoseNode = yolo::YoloPoseNode<inference::yolo26::Yolo26RawPoseModel>;
} // namespace redoxi_works::model_nodes::yolo26
