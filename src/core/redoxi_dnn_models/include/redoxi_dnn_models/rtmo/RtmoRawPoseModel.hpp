#pragma once

#include <redoxi_dnn_models/rtmo/RtmoPoseModel.hpp>

namespace redoxi_works::inference::rtmo
{
/** @brief Bind by shape in stride 16 then 32 order, each with person, box, visibility and pose. */
std::vector<ModelPortInfo::ConstPtr> ordered_heads(cv::Size size, const ModelPortInfo::ConstPtrMap &ports);

/** @brief Run a static RTMO feature network and its matched learned CPU decoder. */
class RtmoRawPoseModel : public RtmoPoseModel
{
  public:
    /** @brief Verify the manifest and both models before accepting requests. */
    int open(KeyValueStore::Ptr params) override;
    /** @brief Check that both runtimes are ready. */
    bool is_open() const override;
    /** @brief Release both stages and their bindings. */
    int close() override;

  protected:
    /** @brief Route only the companion ONNX artifact to the CPU, using no primary device options. */
    static InitConfig_t decoder_config(const InitConfig_t &config);
    /** @brief Require an explicit companion path. */
    bool uses_external_decoder() const noexcept override { return true; }
    /** @brief Accept only CPU and RDK feature networks with an ONNX decoder. */
    void validate_model_config(const InitConfig_t &config) const override;
    /** @brief Require eight unique static NCHW features. */
    void validate_output_ports(ModelPortInfo::ConstPtr input,
                               const ModelPortInfo::ConstPtrMap &outputs) const override;
    /** @brief Bind this request's features to its own CPU decoder input buffers. */
    void run_decoder(const InferenceInOutData::Ptr &primary, InferenceInOutData::Ptr &decoder) const override;

  private:
    std::shared_ptr<RedoxiModelInference> m_decoder;
    std::vector<std::pair<std::string, std::string>> m_bindings;
};
} // namespace redoxi_works::inference::rtmo
