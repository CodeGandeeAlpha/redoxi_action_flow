#include <yolo26_series/bodypose/Yolo26BodyPoseNode.hpp>
#include <yolo26_series/bodypose/Yolo26RawBodyPoseNode.hpp>

namespace redoxi_works::node_pack::detection::yolo26
{
using BodyPoseDetector = model_nodes::yolo26::Yolo26BodyPoseNode;
using RawBodyPoseDetector = model_nodes::yolo26::Yolo26RawBodyPoseNode;
} // namespace redoxi_works::node_pack::detection::yolo26

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(redoxi_works::node_pack::detection::yolo26::BodyPoseDetector)
RCLCPP_COMPONENTS_REGISTER_NODE(redoxi_works::node_pack::detection::yolo26::RawBodyPoseDetector)
