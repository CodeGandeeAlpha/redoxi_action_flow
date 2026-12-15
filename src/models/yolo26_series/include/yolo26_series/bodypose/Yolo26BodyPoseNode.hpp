#pragma once

#include <redoxi_dnn_models/yolo26/Yolo26PoseModel.hpp>
#include <yolo_common/YoloPoseNode.hpp>

namespace redoxi_works::model_nodes::yolo26
{
/** @brief YOLO26 decoded body pose component. */
using Yolo26BodyPoseNode = yolo::YoloPoseNode<inference::yolo26::Yolo26PoseModel>;
} // namespace redoxi_works::model_nodes::yolo26
