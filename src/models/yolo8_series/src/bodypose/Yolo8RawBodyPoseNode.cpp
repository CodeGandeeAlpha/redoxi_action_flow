#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <yolo8_series/bodypose/Yolo8RawBodyPoseNode.hpp>

namespace redoxi_works::model_nodes::yolo8
{
namespace
{
template <typename Detections>
void attach_edges(Detections &detections)
{
    std::vector<int64_t> edges;
    for (const auto &[first, second] : inference::yolo8::Yolo8RawPoseModel::get_keypoint_connections()) {
        edges.push_back(first);
        edges.push_back(second);
    }
    for (auto &detection : detections) detection.keypoints.keypoint_edges = edges;
}
} // namespace

int Yolo8RawBodyPoseNode::_process_detection_result(ByImageRequest::OutputSourceData_t *output,
                                                    const DetectionResult_t &result,
                                                    const ByImageRequest::InputSourceData_t &source,
                                                    const cv::Mat &image)
{
    RDX_PERF_SCOPE("det_to_ros_msg");
    const int status = Base::_process_detection_result(output, result, source, image);
    attach_edges(output->detections);
    return status;
}

int Yolo8RawBodyPoseNode::_process_detection_result(ByDetectionRequest::InputActionResult_t *output,
                                                    const DetectionResult_t &result,
                                                    const ByDetectionRequest::InputSourceData_t &source,
                                                    const cv::Mat &image)
{
    RDX_PERF_SCOPE("det_to_ros_msg");
    const int status = Base::_process_detection_result(output, result, source, image);
    attach_edges(output->detections);
    return status;
}

void Yolo8RawBodyPoseNode::_draw_visualization(cv::Mat &canvas, const DetectionResult_t &detections)
{
#ifndef RDX_DISABLE_DEBUG
    Base::_draw_visualization(canvas, detections);
    for (const auto &detection : detections.objects) {
        for (const auto &[first, second] : inference::yolo8::Yolo8RawPoseModel::get_keypoint_connections()) {
            const auto &start = detection.keypoints.at(first).xy;
            const auto &end = detection.keypoints.at(second).xy;
            cv::line(canvas, cv::Point(start[0], start[1]), cv::Point(end[0], end[1]), cv::Scalar(0, 255, 0), 2);
        }
    }
#else
    (void)canvas;
    (void)detections;
#endif
}
} // namespace redoxi_works::model_nodes::yolo8
