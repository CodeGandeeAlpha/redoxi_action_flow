#include <redoxi_video_viewer/FrameViewerNode.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace redoxi_works::node_pack::video_viewer
{
using FrameViewerNode = redoxi_works::video_viewer::FrameViewerNode;
} // namespace redoxi_works::node_pack::video_viewer

RCLCPP_COMPONENTS_REGISTER_NODE(redoxi_works::node_pack::video_viewer::FrameViewerNode)
