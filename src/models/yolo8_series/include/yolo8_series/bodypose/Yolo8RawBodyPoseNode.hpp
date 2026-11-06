#pragma once

#include <yolo8_series/base/Yolo8BaseNode.hpp>
#include <redoxi_dnn_models/yolo8/Yolo8RawPoseModel.hpp>

namespace redoxi_works::model_nodes::yolo8
{
/** @brief ROS action node for backend-independent raw YOLOv8 body-pose models. */
class Yolo8RawBodyPoseNode : public Yolo8BaseNode<inference::yolo8::Yolo8RawPoseModel>
{
  public:
    using Base = Yolo8BaseNode<inference::yolo8::Yolo8RawPoseModel>;
    using Base::Base;

    /** @brief Attach human-skeleton edges to image-action pose detections. */
    int _process_detection_result(ByImageRequest::OutputSourceData_t *output,
                                  const DetectionResult_t &result,
                                  const ByImageRequest::InputSourceData_t &source,
                                  const cv::Mat &image) override;

    /** @brief Attach human-skeleton edges to detection-action pose results. */
    int _process_detection_result(ByDetectionRequest::InputActionResult_t *output,
                                  const DetectionResult_t &result,
                                  const ByDetectionRequest::InputSourceData_t &source,
                                  const cv::Mat &image) override;

    /** @brief Draw model detections and human-skeleton connections. */
    void _draw_visualization(cv::Mat &canvas, const DetectionResult_t &detections) override;
};
} // namespace redoxi_works::model_nodes::yolo8
