#pragma once

#include <redoxi_dnn_models/rtmo/RtmoRawPoseModel.hpp>
#include <pose_common/PoseNode.hpp>

namespace redoxi_works::model_nodes::rtmo
{
/** @brief RTMO raw body pose component. */
using RtmoRawBodyPoseNode = pose::PoseNode<inference::rtmo::RtmoRawPoseModel>;
} // namespace redoxi_works::model_nodes::rtmo
