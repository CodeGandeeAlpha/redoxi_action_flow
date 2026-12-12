#pragma once

#include <redoxi_dnn_models/redoxi_dnn_models.hpp>
#include <redoxi_inference/redoxi_inference.hpp>
#include <redoxi_dnn_models/yolo8/Yolo8ModelTypes.hpp>
#include <redoxi_dnn_models/detection_types.hpp>
#include <opencv2/opencv.hpp>

namespace redoxi_works::inference::yolo8
{
namespace det_types = redoxi_works::inference::detection::types;
class Yolo8ModelBase : public RedoxiModelInference
{
  public:
    // output types
    using Keypoint_t = det_types::Keypoint;
    using DetectedObject_t = det_types::DetectedObject;
    using SingleImageOutput_t = det_types::SingleImageOutput;
    using InitConfig_t = Yolo8ModelConfig;
    using OutputConfig_t = PostprocessorConfig;

  public:
    Yolo8ModelBase();
    virtual KeyValueStore::Ptr create_init_params() override;
    virtual InferenceInOutData::Ptr create_inference_inout_data() override;
    virtual ModelPortInfo::ConstPtrMap get_input_port_infos() const override;
    virtual ModelPortInfo::ConstPtrMap get_output_port_infos() const override;
    virtual int open(KeyValueStore::Ptr params) override;
    virtual bool is_open() const override;
    virtual int close() override;
    /** @brief Return effective RDK model metadata or the wrapper's initialization settings. */
    virtual KeyValueStore::ConstPtr get_model_metadata() const override;
    /** @brief Return effective RDK runtime metadata or the wrapper's initialization settings. */
    virtual KeyValueStore::ConstPtr get_inference_metadata() const override;
    virtual int do_inference(InferenceInOutData::Ptr inout_data) override;

  public:
    // Yolo8Pose specific

    // process the images, and set the data to the model input
    // image format follows the ros2 sensor_msgs::image_encodings convention
    // can be "rgb8" or "bgr8" or "mono8", all images must be of the same format
    virtual int set_input_images(InferenceInOutData::Ptr model_inout_data,
                                 const std::vector<cv::Mat> &images,
                                 const std::string &image_format);

    // postprocess the model output, and get the detections
    virtual std::vector<SingleImageOutput_t> get_output_detections(
        InferenceInOutData::Ptr model_inout_data,
        const OutputConfig_t &config) const = 0;

    virtual std::string get_model_input_dtype() const;

    // get the shape and format of the model input
    virtual std::tuple<std::array<int64_t, 4>, inference::TensorFormat> get_model_input_shape() const;

    // get the shape of the model output in (batch_size, num_values, num_boxes)
    virtual std::array<int64_t, 3> get_model_output_shape() const;
    virtual std::string get_model_output_dtype() const;

  protected:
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

    struct Impl;
    std::shared_ptr<Impl> m_impl;

    // the actual model
    std::shared_ptr<RedoxiModelInference> m_model;

    // information about the model input and output
    ModelPortInfo::ConstPtr m_model_input_info;
    ModelPortInfo::ConstPtr m_model_output_info;

    KeyValueStore::ConstPtr m_model_metadata;
    KeyValueStore::ConstPtr m_inference_metadata;

    // model-specific parameters, tied to ultralytics yolov8 architecture
    // int64_t m_num_classes{-1};                // number of classes, different for each model
    // int64_t m_dfl_reg_max{16};                // number of distribution focal loss (DFL) regression channels
    // std::vector<int64_t> m_stride{8, 16, 32}; // stride of the model
};

} // namespace redoxi_works::inference::yolo8
