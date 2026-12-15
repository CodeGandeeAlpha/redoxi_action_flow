#pragma once

#include <redoxi_dnn_models/yolo/RawPoseHeads.hpp>
#include <redoxi_dnn_models/yolo26/Yolo26PoseModel.hpp>

namespace redoxi_works::inference::yolo26
{
/** @brief Decode three sets of one-to-one box, score and joint tensors in stride order. */
std::vector<types::DetectedObject> decode_pose_heads(
    const std::array<yolo::RawPoseHeadView, 9> &heads, float threshold);

/** @brief Use the same static YOLO26 raw output contract on CPU and RDK. */
class Yolo26RawPoseModel : public Yolo26PoseModel
{
  public:
    /** @brief Logical dimensions after candidate selection. */
    std::array<int64_t, 3> get_model_output_shape() const override;
    /** @brief Host predictions use dequantized float32 values. */
    std::string get_model_output_dtype() const override;

  protected:
    /** @brief Accept CPU reference and static NCHW RDK configurations only. */
    void validate_model_config(const InitConfig_t &config) const override;
    /** @brief Require nine native tensors with four box channels per stride. */
    void validate_output_ports(ModelPortInfo::ConstPtr input,
                               const ModelPortInfo::ConstPtrMap &outputs) const override;
    /** @brief Borrow request-local raw output buffers and select the top people. */
    std::vector<types::DetectedObject> decode(
        const InferenceInOutData::Ptr &request, float threshold) const override;
};
} // namespace redoxi_works::inference::yolo26
