#pragma once

#include <memory>

#include <rclcpp/node_options.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <redoxi_video_viewer/visibility_control.h>

namespace redoxi_works::video_viewer
{

/** @brief Factory for the lifecycle node hosted by a standalone viewer process. */
using StandaloneViewerFactory =
    std::shared_ptr<rclcpp_lifecycle::LifecycleNode> (*)(const rclcpp::NodeOptions &);

/**
 * @brief Run a standalone viewer and destroy its ROS entities before shutting down the context.
 * @param argc Process argument count.
 * @param argv Process arguments, including ROS parameters and remappings.
 * @param create_viewer Factory for the executable's viewer node.
 * @return Zero after a clean shutdown or nonzero on an execution error.
 */
REDOXI_VIDEO_VIEWER_PUBLIC
int run_standalone_viewer(int argc, char **argv, StandaloneViewerFactory create_viewer);

} // namespace redoxi_works::video_viewer
