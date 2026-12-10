#include <redoxi_video_viewer/RosTopicSink.hpp>
#include <redoxi_video_viewer/ViewerSinkManager.hpp>

#include <algorithm>
#include <cstring>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/logging.hpp>

namespace redoxi_works::video_viewer
{

namespace
{
constexpr const char *kLoggerName = "redoxi_video_viewer.ros_topic";

void fill_raw_image_msg(const cv::Mat &image,
                        const std::string &encoding_hint,
                        const builtin_interfaces::msg::Time &stamp,
                        const std::string &frame_id,
                        sensor_msgs::msg::Image &msg)
{
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id;
    msg.height = static_cast<uint32_t>(image.rows);
    msg.width = static_cast<uint32_t>(image.cols);
    if (image.type() == CV_8UC1) {
        msg.encoding = "mono8";
    } else if (!encoding_hint.empty()) {
        msg.encoding = encoding_hint;
    } else {
        msg.encoding = "bgr8";
    }
    msg.is_bigendian = 0;

    const size_t row_bytes = static_cast<size_t>(image.cols) * image.elemSize();
    msg.step = static_cast<uint32_t>(row_bytes);
    msg.data.resize(row_bytes * static_cast<size_t>(image.rows));

    if (image.isContinuous()) {
        std::memcpy(msg.data.data(), image.data, msg.data.size());
    } else {
        for (int r = 0; r < image.rows; ++r) {
            std::memcpy(
                msg.data.data() + static_cast<size_t>(r) * row_bytes,
                image.ptr(r),
                row_bytes);
        }
    }
}
} // namespace

RosTopicSink::RosTopicSink(rclcpp::Node *node)
    : m_node(node)
{
}

RosTopicSink::RosTopicSink(rclcpp_lifecycle::LifecycleNode *node)
    : m_lifecycle_node(node)
{
}

RosTopicSink::~RosTopicSink() noexcept
{
    close();
}

int RosTopicSink::open(const ViewerSinkConfig &config)
{
    close();

    if (m_node == nullptr && m_lifecycle_node == nullptr) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "RosTopicSink: cannot open without a valid rclcpp::Node or LifecycleNode pointer");
        return -1;
    }

    const rclcpp::QoS qos = config.reliable_qos
                                ? rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile()
                                : rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();

    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_pub;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr raw_pub;
    std::string compressed_topic;
    std::string raw_topic;

    if (config.publish_compressed) {
        compressed_topic = config.resolve_compressed_topic();
        if (m_lifecycle_node != nullptr) {
            auto lpub = m_lifecycle_node->create_publisher<sensor_msgs::msg::CompressedImage>(
                compressed_topic, qos);
            if (!lpub) {
                RCLCPP_ERROR(
                    rclcpp::get_logger(kLoggerName),
                    "RosTopicSink: failed to create CompressedImage publisher on %s",
                    compressed_topic.c_str());
                return -1;
            }
            lpub->on_activate();
            compressed_pub = lpub;
        } else {
            compressed_pub = m_node->create_publisher<sensor_msgs::msg::CompressedImage>(
                compressed_topic, qos);
            if (!compressed_pub) {
                RCLCPP_ERROR(
                    rclcpp::get_logger(kLoggerName),
                    "RosTopicSink: failed to create CompressedImage publisher on %s",
                    compressed_topic.c_str());
                return -1;
            }
        }
    }

    if (config.publish_raw) {
        raw_topic = config.resolve_raw_topic();
        if (m_lifecycle_node != nullptr) {
            auto lpub = m_lifecycle_node->create_publisher<sensor_msgs::msg::Image>(
                raw_topic, qos);
            if (!lpub) {
                RCLCPP_ERROR(
                    rclcpp::get_logger(kLoggerName),
                    "RosTopicSink: failed to create raw Image publisher on %s",
                    raw_topic.c_str());
                return -1;
            }
            lpub->on_activate();
            raw_pub = lpub;
        } else {
            raw_pub = m_node->create_publisher<sensor_msgs::msg::Image>(raw_topic, qos);
            if (!raw_pub) {
                RCLCPP_ERROR(
                    rclcpp::get_logger(kLoggerName),
                    "RosTopicSink: failed to create raw Image publisher on %s",
                    raw_topic.c_str());
                return -1;
            }
        }
    }

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_config = config;
        m_compressed_topic = std::move(compressed_topic);
        m_raw_topic = std::move(raw_topic);
        m_compressed_pub = std::move(compressed_pub);
        m_raw_pub = std::move(raw_pub);
        m_has_published = false;
    }

    m_compressed_published_count.store(0, std::memory_order_relaxed);
    m_raw_published_count.store(0, std::memory_order_relaxed);
    m_local_jpeg_encoded_count.store(0, std::memory_order_relaxed);
    m_open.store(true, std::memory_order_release);
    return 0;
}

void RosTopicSink::close() noexcept
{
    m_open.store(false, std::memory_order_release);
    std::lock_guard<std::mutex> lock(m_mutex);
    m_compressed_pub.reset();
    m_raw_pub.reset();
    m_compressed_topic.clear();
    m_raw_topic.clear();
    m_has_published = false;
}

bool RosTopicSink::is_open() const noexcept
{
    return m_open.load(std::memory_order_acquire);
}

bool RosTopicSink::_is_throttled_locked(std::chrono::steady_clock::time_point now) const noexcept
{
    if (m_config.max_fps <= 0.0 || !m_has_published) {
        return false;
    }
    const auto min_interval = std::chrono::duration<double>(1.0 / m_config.max_fps);
    return (now - m_last_publish_time) < min_interval;
}

bool RosTopicSink::needs_frame() const
{
    if (!m_open.load(std::memory_order_acquire)) {
        return false;
    }
    std::lock_guard<std::mutex> lock(m_mutex);
    const size_t compressed_subs = m_compressed_pub ? m_compressed_pub->get_subscription_count() : 0;
    const size_t raw_subs = m_raw_pub ? m_raw_pub->get_subscription_count() : 0;
    if (compressed_subs == 0 && raw_subs == 0) {
        return false;
    }
    return !_is_throttled_locked(std::chrono::steady_clock::now());
}

bool RosTopicSink::needs_jpeg() const noexcept
{
    if (!m_open.load(std::memory_order_acquire)) {
        return false;
    }
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_compressed_pub != nullptr && m_compressed_pub->get_subscription_count() > 0;
}

builtin_interfaces::msg::Time RosTopicSink::_resolve_stamp(const ViewerFrameContext &context) const
{
    if (context.stamp.sec != 0 || context.stamp.nanosec != 0) {
        return context.stamp;
    }
    if (m_lifecycle_node != nullptr) {
        return m_lifecycle_node->now();
    }
    if (m_node != nullptr) {
        return m_node->now();
    }
    return builtin_interfaces::msg::Time{};
}

int RosTopicSink::present(const cv::Mat &bgr_frame, const ViewerFrameContext &context)
{
    if (!m_open.load(std::memory_order_acquire) || bgr_frame.empty()) {
        return 0;
    }

    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_pub;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr raw_pub;
    ViewerSinkConfig cfg;
    const auto now = std::chrono::steady_clock::now();

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_open.load(std::memory_order_acquire)) {
            return 0;
        }
        const bool need_compressed =
            m_compressed_pub != nullptr && m_compressed_pub->get_subscription_count() > 0;
        const bool need_raw =
            m_raw_pub != nullptr && m_raw_pub->get_subscription_count() > 0;
        if (!need_compressed && !need_raw) {
            return 0;
        }
        if (_is_throttled_locked(now)) {
            return 0;
        }
        if (need_compressed) {
            compressed_pub = m_compressed_pub;
        }
        if (need_raw) {
            raw_pub = m_raw_pub;
        }
        cfg = m_config;
    }

    cv::Mat display_img = bgr_frame;
    if (!context.is_resized) {
        const cv::Size target = ViewerSinkManager::compute_display_size(
            bgr_frame.size(), cfg.display_width, cfg.display_height);
        if (target.width > 0 && target.height > 0 && target != bgr_frame.size()) {
            cv::resize(bgr_frame, display_img, target, 0.0, 0.0, cv::INTER_AREA);
        }
    }

    const builtin_interfaces::msg::Time stamp = _resolve_stamp(context);
    const std::string frame_id = context.frame_id.empty() ? "camera" : context.frame_id;
    bool published_any = false;

    if (compressed_pub) {
        std::shared_ptr<const std::vector<uint8_t>> jpeg_bytes = context.shared_jpeg;
        if (!jpeg_bytes || jpeg_bytes->empty()) {
            auto local_buf = std::make_shared<std::vector<uint8_t>>();
            const int quality = std::clamp(cfg.jpeg_quality, 1, 100);
            const std::vector<int> encode_params = {cv::IMWRITE_JPEG_QUALITY, quality};
            if (!cv::imencode(".jpg", display_img, *local_buf, encode_params) || local_buf->empty()) {
                RCLCPP_WARN(
                    rclcpp::get_logger(kLoggerName),
                    "RosTopicSink: cv::imencode(\".jpg\") failed");
                return -1;
            }
            m_local_jpeg_encoded_count.fetch_add(1, std::memory_order_relaxed);
            jpeg_bytes = std::move(local_buf);
        }

        sensor_msgs::msg::CompressedImage msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = frame_id;
        msg.format = "jpeg";
        msg.data = *jpeg_bytes;
        compressed_pub->publish(msg);
        m_compressed_published_count.fetch_add(1, std::memory_order_relaxed);
        published_any = true;
    }

    if (raw_pub) {
        sensor_msgs::msg::Image msg;
        fill_raw_image_msg(display_img, context.encoding, stamp, frame_id, msg);
        raw_pub->publish(msg);
        m_raw_published_count.fetch_add(1, std::memory_order_relaxed);
        published_any = true;
    }

    if (published_any) {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_last_publish_time = now;
        m_has_published = true;
    }

    return 0;
}

std::string RosTopicSink::get_compressed_topic() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_compressed_topic;
}

std::string RosTopicSink::get_raw_topic() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_raw_topic;
}

size_t RosTopicSink::get_compressed_subscription_count() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_compressed_pub ? m_compressed_pub->get_subscription_count() : 0;
}

size_t RosTopicSink::get_raw_subscription_count() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_raw_pub ? m_raw_pub->get_subscription_count() : 0;
}

uint64_t RosTopicSink::get_compressed_published_count() const noexcept
{
    return m_compressed_published_count.load(std::memory_order_relaxed);
}

uint64_t RosTopicSink::get_raw_published_count() const noexcept
{
    return m_raw_published_count.load(std::memory_order_relaxed);
}

uint64_t RosTopicSink::get_local_jpeg_encoded_count() const noexcept
{
    return m_local_jpeg_encoded_count.load(std::memory_order_relaxed);
}

} // namespace redoxi_works::video_viewer
