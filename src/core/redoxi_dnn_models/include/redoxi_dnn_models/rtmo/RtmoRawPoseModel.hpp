#pragma once

#include <redoxi_dnn_models/rtmo/RtmoPoseModel.hpp>

namespace redoxi_works::inference::rtmo
{
/** @brief Bind by shape in stride 16 then 32 order, each with person, box, visibility and pose. */
std::vector<ModelPortInfo::ConstPtr> ordered_heads(cv::Size size, const ModelPortInfo::ConstPtrMap &ports);

/** @brief Run the RTMO-s BPU primary with a lookup decoder or a mixed BPU/CPU decoder. */
class RtmoRawPoseModel : public RtmoPoseModel
{
  public:
    /** @brief Verify the manifest and the selected stages before accepting requests. */
    int open(KeyValueStore::Ptr params) override;
    /** @brief Check that every selected runtime is ready. */
    bool is_open() const override;
    /** @brief Release all stages and their bindings. */
    int close() override;

  protected:
    /** @brief Resolve a sibling model, forwarding only the RDK timeout to the DCC stage. */
    static InitConfig_t stage_config(const InitConfig_t &config, const std::string &artifact);
    /** @brief Require an RDK primary and an explicit board mode. */
    void validate_model_config(const InitConfig_t &config) const override;
    /** @brief Require eight unique static NCHW features. */
    void validate_output_ports(ModelPortInfo::ConstPtr input,
                               const ModelPortInfo::ConstPtrMap &outputs) const override;
    /** @brief Decode the request's heads into its own dets and keypoints tensors. */
    void run_decoder(const InferenceInOutData::Ptr &primary, InferenceInOutData::Ptr &decoder) const override;

  private:
    struct HeadBinding {
        std::string output, input;
        std::vector<int64_t> shape;
    };

    // The last CPU stage is lookup.onnx or finish.onnx. Only the mixed route has a selector and DCC.
    std::shared_ptr<RedoxiModelInference> m_decoder, m_selector, m_dcc;
    std::vector<HeadBinding> m_bindings;
};
} // namespace redoxi_works::inference::rtmo
