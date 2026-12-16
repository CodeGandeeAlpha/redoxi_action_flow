#pragma once

#include <redoxi_dnn_models/rtmo/RtmoPoseModel.hpp>
#include <pose_common/PoseNode.hpp>

namespace redoxi_works::model_nodes::rtmo
{
/** @brief RTMO decoded body pose component. */
using RtmoBodyPoseNode = pose::PoseNode<inference::rtmo::RtmoPoseModel>;
} // namespace redoxi_works::model_nodes::rtmo
