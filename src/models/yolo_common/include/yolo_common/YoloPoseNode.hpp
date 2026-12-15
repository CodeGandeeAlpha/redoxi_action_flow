#pragma once

#include <yolo_common/YoloBaseNode.hpp>
#include <redoxi_dnn_models/yolo/PoseGeometry.hpp>

namespace redoxi_works::model_nodes::yolo
{
/** @brief Publish the same COCO connections on both pose delivery paths. */
template <YoloModelConcept TModel>
class YoloPoseNode : public YoloBaseNode<TModel>
{
    using Base = YoloBaseNode<TModel>;
  public:
    using typename Base::ByDetectionRequest;
    using typename Base::ByImageRequest;
    using typename Base::DetectionResult_t;
    using Base::Base;

    /** @brief Convert an asynchronous image result and attach its skeleton edges. */
    int _process_detection_result(typename ByImageRequest::OutputSourceData_t *output,
                                  const DetectionResult_t &result,
                                  const typename ByImageRequest::InputSourceData_t &source,
                                  const cv::Mat &image) override
    {
        const int status = Base::_process_detection_result(output, result, source, image);
        if (status == 0) attach_edges(output->detections);
        return status;
    }

    /** @brief Convert a detection reply with the same skeleton as an image result. */
    int _process_detection_result(typename ByDetectionRequest::InputActionResult_t *output,
                                  const DetectionResult_t &result,
                                  const typename ByDetectionRequest::InputSourceData_t &source,
                                  const cv::Mat &image) override
    {
        const int status = Base::_process_detection_result(output, result, source, image);
        if (status == 0) attach_edges(output->detections);
        return status;
    }

    /** @brief Render the segment between each pair of connected joints. */
    void _draw_visualization(cv::Mat &canvas, const DetectionResult_t &detections) override
    {
#ifndef RDX_DISABLE_DEBUG
        Base::_draw_visualization(canvas, detections);
        for (const auto &det : detections.objects) {
            for (const auto &[a, b] : inference::yolo::coco_pose_connections()) {
                const auto &p = det.keypoints.at(a).xy;
                const auto &q = det.keypoints.at(b).xy;
                cv::line(canvas, cv::Point(p[0], p[1]), cv::Point(q[0], q[1]), cv::Scalar(0, 255, 0), 2);
            }
        }
#else
        (void)canvas;
        (void)detections;
#endif
    }

  private:
    template <typename Detections>
    static void attach_edges(Detections &detections)
    {
        static const auto edges = [] {
            std::vector<int64_t> values;
            for (const auto &[a, b] : inference::yolo::coco_pose_connections()) {
                values.push_back(a);
                values.push_back(b);
            }
            return values;
        }();
        for (auto &detection : detections) detection.keypoints.keypoint_edges = edges;
    }
};
} // namespace redoxi_works::model_nodes::yolo
