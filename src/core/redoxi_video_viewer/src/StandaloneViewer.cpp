#include <redoxi_video_viewer/StandaloneViewer.hpp>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <exception>
#include <system_error>

#include <rclcpp/rclcpp.hpp>

namespace redoxi_works::video_viewer
{
namespace
{

std::atomic<bool> stop_requested{false};
static_assert(std::atomic<bool>::is_always_lock_free, "Viewer signal handling requires a lock-free flag");

void request_stop(int) noexcept
{
    stop_requested.store(true, std::memory_order_relaxed);
}

void install_stop_handlers()
{
    struct sigaction action {};
    action.sa_handler = request_stop;
    action.sa_flags = SA_RESTART;
    sigemptyset(&action.sa_mask);
    if (sigaction(SIGINT, &action, nullptr) != 0 || sigaction(SIGTERM, &action, nullptr) != 0) {
        throw std::system_error(errno, std::generic_category(), "Installing viewer stop signal handlers");
    }
}

} // namespace

int run_standalone_viewer(int argc, char **argv, StandaloneViewerFactory create_viewer)
{
    int status = 0;
    try {
        install_stop_handlers();
        rclcpp::init(argc, argv, rclcpp::InitOptions{}, rclcpp::SignalHandlerOptions::None);

        rclcpp::NodeOptions options;
        options.arguments(rclcpp::remove_ros_arguments(argc, argv));
        auto viewer = create_viewer(options);
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(viewer->get_node_base_interface());

        // Return from the current callback and stop dispatching goals before
        // destroying the viewer. A bounded idle wait also handles signals
        // arriving before the executor starts waiting for work.
        while (!stop_requested.load(std::memory_order_relaxed) && rclcpp::ok()) {
            executor.spin_once(std::chrono::milliseconds(50));
        }
        executor.remove_node(viewer->get_node_base_interface());
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("standalone_viewer"), "%s", error.what());
        status = 1;
    }

    // Executor and viewer destructors run above with action publishers valid.
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return status;
}

} // namespace redoxi_works::video_viewer
