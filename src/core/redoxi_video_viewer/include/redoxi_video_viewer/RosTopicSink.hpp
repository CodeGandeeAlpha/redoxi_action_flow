#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <redoxi_video_viewer/IViewerSink.hpp>
#include <redoxi_video_viewer/visibility_control.h>

namespace redoxi_works::video_viewer
{

/**
 * @brief Demand-gated ROS 2 topic viewer sink publishing CompressedImage and optional raw Image.
 *
 * Publishes @c sensor_msgs/msg/CompressedImage (JPEG, default enabled) and optionally
 * @c sensor_msgs/msg/Image (default disabled), strictly gated by
 * @c get_subscription_count() > 0 and @c max_fps throttling so zero encoding or publishing
 * work runs when no ROS 2 subscriber is attached.
 */
class REDOXI_VIDEO_VIEWER_PUBLIC RosTopicSink : public IViewerSink
{
  public:
    /**
     * @brief Construct a ROS topic sink bound to a standard rclcpp::Node.
     * @param node Non-owning pointer to the ROS 2 node (must outlive open/present/close).
     */
    explicit RosTopicSink(rclcpp::Node *node);

    /**
     * @brief Construct a ROS topic sink bound to an rclcpp_lifecycle::LifecycleNode.
     * @param node Non-owning pointer to the lifecycle node (must outlive open/present/close).
     */
    explicit RosTopicSink(rclcpp_lifecycle::LifecycleNode *node);

    ~RosTopicSink() noexcept override;

    std::string name() const override
    {
        return "ros_topic";
    }

    int open(const ViewerSinkConfig &config) override;
    void close() noexcept override;
    bool is_open() const noexcept override;
    bool needs_frame() const override;
    bool needs_jpeg() const noexcept override;
    int present(const cv::Mat &bgr_frame, const ViewerFrameContext &context) override;

    /** @brief Return the resolved CompressedImage topic name (empty if disabled or closed). */
    std::string get_compressed_topic() const;

    /** @brief Return the resolved raw Image topic name (empty if disabled or closed). */
    std::string get_raw_topic() const;

    /** @brief Return the current subscriber count on the CompressedImage topic. */
    size_t get_compressed_subscription_count() const;

    /** @brief Return the current subscriber count on the raw Image topic. */
    size_t get_raw_subscription_count() const;

    /** @brief Return total CompressedImage messages published since open(). */
    uint64_t get_compressed_published_count() const noexcept;

    /** @brief Return total raw Image messages published since open(). */
    uint64_t get_raw_published_count() const noexcept;

    /** @brief Return total standalone JPEG encodes performed directly inside RosTopicSink. */
    uint64_t get_local_jpeg_encoded_count() const noexcept;

  private:
    builtin_interfaces::msg::Time _resolve_stamp(const ViewerFrameContext &context) const;
    bool _is_throttled_locked(std::chrono::steady_clock::time_point now) const noexcept;

    rclcpp::Node *m_node = nullptr;
    rclcpp_lifecycle::LifecycleNode *m_lifecycle_node = nullptr;

    mutable std::mutex m_mutex;
    ViewerSinkConfig m_config;
    std::string m_compressed_topic;
    std::string m_raw_topic;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr m_compressed_pub;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr m_raw_pub;
    std::chrono::steady_clock::time_point m_last_publish_time{};
    bool m_has_published{false};

    std::atomic<bool> m_open{false};
    std::atomic<uint64_t> m_compressed_published_count{0};
    std::atomic<uint64_t> m_raw_published_count{0};
    std::atomic<uint64_t> m_local_jpeg_encoded_count{0};
};

} // namespace redoxi_works::video_viewer
