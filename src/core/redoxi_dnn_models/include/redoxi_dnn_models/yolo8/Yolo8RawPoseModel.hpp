#pragma once

#include <redoxi_dnn_models/yolo8/Yolo8PoseModel.hpp>
#include <array>
#include <cstdint>
#include <vector>

namespace redoxi_works::inference::yolo8
{
/** @brief Borrowed, contiguous NCHW float32 raw pose tensor; the caller owns its storage. */
struct RawPoseHeadView {
    const float *data = nullptr;
    std::array<int64_t, 4> shape{};
};

/**
 * @brief Decode YOLOv8 pose heads without copying their source tensors.
 * @param heads Box (64 channels), score (1), and pose (51) tensors for strides 8, 16, 32.
 * @param input_hw Static image height and width, both positive multiples of 32.
 * @return Contiguous [1,56,anchors] center-xy/width/height, score, and 17 xy/score triples.
 * @throws std::invalid_argument If a pointer, shape, or image dimension is incompatible.
 */
std::vector<float> decode_pose_heads(const std::array<RawPoseHeadView, 9> &heads,
                                     const std::array<int64_t, 2> &input_hw);

/** @brief Backend-independent model for the nine raw YOLOv8 human-pose output heads. */
class Yolo8RawPoseModel : public Yolo8PoseModel
{
  public:
    /** @brief Decode raw outputs and apply the existing pose suppression and coordinate restoration. */
    det_types::SingleImageOutput::List get_output_detections(
        InferenceInOutData::Ptr model_inout_data,
        const OutputConfig_t &config) const override;

    /** @brief Return the decoded logical shape; get_output_port_infos() retains all native ports. */
    std::array<int64_t, 3> get_model_output_shape() const override;

    /** @brief Return the dtype of the decoded logical output. */
    std::string get_model_output_dtype() const override;

  protected:
    /** @brief Reject an explicit RDK layout incompatible with raw-pose NCHW. */
    void validate_model_config(const InitConfig_t &config) const override;

    /** @brief Require static NCHW input and uniquely identifiable float32 raw pose heads. */
    void validate_output_ports(ModelPortInfo::ConstPtr input_port,
                               const ModelPortInfo::ConstPtrMap &output_ports) const override;
};
} // namespace redoxi_works::inference::yolo8
