#include <redoxi_video_viewer/FrameViewerNode.hpp>
#include <redoxi_video_viewer/StandaloneViewer.hpp>

/** @brief Run the ProcessFrame viewer as a standalone lifecycle node. */
int main(int argc, char **argv)
{
    namespace viewer = redoxi_works::video_viewer;
    return viewer::run_standalone_viewer(
        argc, argv,
        [](const rclcpp::NodeOptions &options) -> std::shared_ptr<rclcpp_lifecycle::LifecycleNode> {
            return std::make_shared<viewer::FrameViewerNode>(options);
        });
}
