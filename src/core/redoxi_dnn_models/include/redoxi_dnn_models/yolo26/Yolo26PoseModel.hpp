#pragma once

#include <redoxi_dnn_models/yolo/YoloModelBase.hpp>
#include <redoxi_dnn_models/pose/PoseGeometry.hpp>

namespace redoxi_works::inference::yolo26
{
namespace types = detection::types;
inline constexpr size_t MaxPeople = 300;
inline constexpr size_t Fields = 57;
inline constexpr size_t Joints = 17;
inline constexpr int64_t Side = 640;

/** @brief Decode one image from the normalized onnx-community YOLO26-Pose export. */
std::vector<types::DetectedObject> decode_rows(const float *rows, size_t elements, float threshold);

/** @brief Decode one-to-one predictions and restore coordinates in the submitted image. */
class Yolo26PoseModel : public yolo::YoloModelBase
{
  public:
    /** @brief End-to-end predictions are already selected without NMS. */
    static OutputConfig_t default_output_config();
    /** @brief Reject incompatible postprocessing before accepting a request. */
    static void validate_output_config(const OutputConfig_t &config);
    /** @brief Bind one image even when an ONNX export permits a dynamic batch. */
    int set_input_images(InferenceInOutData::Ptr request, const std::vector<cv::Mat> &images,
                         const std::string &encoding) override;
    /** @brief Return up to 300 people with their COCO joints and scores. */
    types::SingleImageOutput::List get_output_detections(
        InferenceInOutData::Ptr request, const OutputConfig_t &config) const override;

  protected:
    /** @brief Require a CPU backend for the decoded ONNX graph. */
    void validate_model_config(const InitConfig_t &config) const override;
    /** @brief Check native input and output metadata before opening. */
    void validate_output_ports(ModelPortInfo::ConstPtr input,
                               const ModelPortInfo::ConstPtrMap &outputs) const override;
    /** @brief Read one request's predictions in model-input pixels. */
    virtual std::vector<types::DetectedObject> decode(
        const InferenceInOutData::Ptr &request, float threshold) const;
};
} // namespace redoxi_works::inference::yolo26
