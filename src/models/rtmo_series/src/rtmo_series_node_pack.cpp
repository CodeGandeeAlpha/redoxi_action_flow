#include <rtmo_series/bodypose/RtmoBodyPoseNode.hpp>
#include <rtmo_series/bodypose/RtmoRawBodyPoseNode.hpp>

namespace redoxi_works::node_pack::detection::rtmo
{
using BodyPoseDetector = model_nodes::rtmo::RtmoBodyPoseNode;
using RawBodyPoseDetector = model_nodes::rtmo::RtmoRawBodyPoseNode;
} // namespace redoxi_works::node_pack::detection::rtmo

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(redoxi_works::node_pack::detection::rtmo::BodyPoseDetector)
RCLCPP_COMPONENTS_REGISTER_NODE(redoxi_works::node_pack::detection::rtmo::RawBodyPoseDetector)
