#pragma once

#include <redoxi_dnn_models/redoxi_dnn_models.hpp>
#include <redoxi_dnn_models/pose/PoseModelTypes.hpp>
#include <redoxi_dnn_models/yolo/YoloPreprocessor.hpp>
#include <array>
#include <vector>

namespace redoxi_works::inference::yolo8
{
using namespace detection::types;
using pose::PostprocessorConfig;

/**
 * @brief Base postprocessor for YOLOv8 detection and pose models.
 */
class Postprocessor
{
  public:
    virtual ~Postprocessor() = default;

    /**
     * @brief Initialize postprocessor thresholds and class filtering configuration.
     * @param config Postprocessor thresholds and optional class selection settings.
     */
    virtual void init(const PostprocessorConfig &config);

    /**
     * @brief Postprocess a batch of decoded YOLOv8 output tensors.
     * @param output_result Output list resized to batch size; no-op when null.
     * @param model_output_batch_values_numboxes Contiguous float tensor of shape [batch, num_values, num_boxes].
     * @param model_output_shape Shape [batch, num_values, num_boxes].
     * @param preprocess_info Per-image letterbox geometry matching the batch size.
     */
    virtual void postprocess(
        SingleImageOutput::List *output_result,
        const float *model_output_batch_values_numboxes,
        const std::array<int64_t, 3> &model_output_shape,
        const ImagePreprocessInfo::List &preprocess_info) const;

    /**
     * @brief Apply single-class pose NMS and restore model-space bounding boxes and keypoints to source-image coordinates.
     * @param output_result Destination single-image output; no-op when null.
     * @param detections Pre-decoded candidate pose detections in model input pixel coordinates.
     * @param preprocess_info Letterbox geometry mapping model input coordinates back to source-image space.
     * @throws std::runtime_error If init() has not been called before postprocessing.
     */
    void postprocess_pose_detections(
        SingleImageOutput *output_result,
        std::vector<DetectedObject> detections,
        const ImagePreprocessInfo &preprocess_info) const;

  protected:
    /**
     * @brief Postprocess a single decoded YOLOv8 output tensor of shape [num_values, num_boxes].
     * @param output_result Destination single-image output; no-op when null.
     * @param model_output_values_numboxes Contiguous float tensor of shape [num_values, num_boxes].
     * @param model_output_shape Shape [num_values, num_boxes].
     * @param preprocess_info Letterbox geometry for the image.
     */
    virtual void postprocess(
        SingleImageOutput *output_result,
        const float *model_output_values_numboxes,
        const std::array<int64_t, 2> &model_output_shape,
        const ImagePreprocessInfo &preprocess_info) const = 0;

  protected:
    std::shared_ptr<PostprocessorConfig> m_config;
};

} // namespace redoxi_works::inference::yolo8
