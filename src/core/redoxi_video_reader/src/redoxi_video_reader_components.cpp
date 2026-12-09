#include <redoxi_video_reader/VideoSourceFromUrl.hpp>
#include <redoxi_video_reader/FFmpegVideoReader.hpp>
#include <redoxi_video_reader/FileVideoReader.hpp>
#include <redoxi_video_reader/IpCameraVideoReader.hpp>
#include <redoxi_video_reader/UsbCameraVideoReader.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace redoxi_works::node_pack::video_readers
{
using VideoSourceFromUrl = redoxi_works::video_readers::VideoSourceFromUrl;
using FFmpegVideoReader = redoxi_works::video_readers::FFmpegVideoReader;
using FileVideoReader = redoxi_works::video_readers::FileVideoReader;
using IpCameraVideoReader = redoxi_works::video_readers::IpCameraVideoReader;
using UsbCameraVideoReader = redoxi_works::video_readers::UsbCameraVideoReader;
} // namespace redoxi_works::node_pack::video_readers

RCLCPP_COMPONENTS_REGISTER_NODE(redoxi_works::node_pack::video_readers::VideoSourceFromUrl)
RCLCPP_COMPONENTS_REGISTER_NODE(redoxi_works::node_pack::video_readers::FFmpegVideoReader)
RCLCPP_COMPONENTS_REGISTER_NODE(redoxi_works::node_pack::video_readers::FileVideoReader)
RCLCPP_COMPONENTS_REGISTER_NODE(redoxi_works::node_pack::video_readers::IpCameraVideoReader)
RCLCPP_COMPONENTS_REGISTER_NODE(redoxi_works::node_pack::video_readers::UsbCameraVideoReader)
