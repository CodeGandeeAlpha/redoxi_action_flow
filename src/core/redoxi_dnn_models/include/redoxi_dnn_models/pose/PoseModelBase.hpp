#pragma once

#include <redoxi_dnn_models/redoxi_dnn_models.hpp>
#include <redoxi_inference/redoxi_inference.hpp>
#include <redoxi_dnn_models/pose/PoseModelTypes.hpp>
#include <redoxi_dnn_models/detection_types.hpp>
#include <opencv2/opencv.hpp>

namespace redoxi_works::inference::pose
{
namespace det_types = redoxi_works::inference::detection::types;
/** @brief Common backend lifetime, request and geometry contract for image detectors. */
class PoseModelBase : public RedoxiModelInference
{
  public:
    // output types
    using Keypoint_t = det_types::Keypoint;
    using DetectedObject_t = det_types::DetectedObject;
    using SingleImageOutput_t = det_types::SingleImageOutput;
    using InitConfig_t = PoseModelConfig;
    using OutputConfig_t = PostprocessorConfig;

  public:
    /** @brief Default postprocessing for detectors that use overlap suppression. */
    static OutputConfig_t default_output_config() { return {}; }
    /** @brief Family-specific validation hook for node runtime changes. */
    static void validate_output_config(const OutputConfig_t &) {}

    /** @brief Initialize the inference plugin loader. */
    PoseModelBase();
    /** @brief Allocate a typed model configuration. */
    virtual KeyValueStore::Ptr create_init_params() override;
    /** @brief Create independent input, output and geometry storage for one request. */
    virtual InferenceInOutData::Ptr create_inference_inout_data() override;
    /** @brief Return image input metadata. */
    virtual ModelPortInfo::ConstPtrMap get_input_port_infos() const override;
    /** @brief Return the backend’s native output ports. */
    virtual ModelPortInfo::ConstPtrMap get_output_port_infos() const override;
    /** @brief Open and validate a candidate before replacing the current backend. */
    virtual int open(KeyValueStore::Ptr params) override;
    /** @brief Return whether the backend is ready. */
    virtual bool is_open() const override;
    /** @brief Release the current backend and metadata. */
    virtual int close() override;
    /** @brief Return effective RDK model metadata or the wrapper's initialization settings. */
    virtual KeyValueStore::ConstPtr get_model_metadata() const override;
    /** @brief Return effective RDK runtime metadata or the wrapper's initialization settings. */
    virtual KeyValueStore::ConstPtr get_inference_metadata() const override;
    /** @brief Run a prepared request on the selected device. */
    virtual int do_inference(InferenceInOutData::Ptr inout_data) override;

  public:
    /** @brief Prepare image tensors and store request geometry. */
    virtual int set_input_images(InferenceInOutData::Ptr model_inout_data,
                                 const std::vector<cv::Mat> &images,
                                 const std::string &image_format) = 0;

    /** @brief Decode backend outputs into source-relative detections for each image. */
    virtual std::vector<SingleImageOutput_t> get_output_detections(
        InferenceInOutData::Ptr model_inout_data,
        const OutputConfig_t &config) const = 0;

    /** @brief Return the element type of the image tensor. */
    virtual std::string get_model_input_dtype() const;

    /** @brief Return image dimensions and the expected tensor layout. */
    virtual std::tuple<std::array<int64_t, 4>, inference::TensorFormat> get_model_input_shape() const;

  protected:
    /** @brief Whether this implementation receives a separate decoder artifact. */
    virtual bool uses_external_decoder() const noexcept { return false; }

    /** @brief Validate wrapper-specific configuration before creating a backend. */
    virtual void validate_model_config(const InitConfig_t &config) const;

    /**
     * @brief Validate model-specific output ports before committing a newly opened backend.
     * @param input_port The sole image input, already checked to have rank four.
     * @param output_ports Native output port metadata from the backend.
     * @throws std::runtime_error When the default decoded-output schema is incompatible.
     */
    virtual void validate_output_ports(ModelPortInfo::ConstPtr input_port,
                                       const ModelPortInfo::ConstPtrMap &output_ports) const;

    /** @brief Open one runtime with explicitly selected device, path and options. */
    std::shared_ptr<RedoxiModelInference> open_backend(const InitConfig_t &config);

    inline static constexpr auto PreprocessInfoKey = "preprocess_info";

    struct Loader;
    std::shared_ptr<Loader> m_loader;

    // the actual model
    std::shared_ptr<RedoxiModelInference> m_model;

    // information about the model input and output
    ModelPortInfo::ConstPtr m_model_input_info;
    ModelPortInfo::ConstPtr m_model_output_info;

    KeyValueStore::ConstPtr m_model_metadata;
    KeyValueStore::ConstPtr m_inference_metadata;
};
} // namespace redoxi_works::inference::pose
