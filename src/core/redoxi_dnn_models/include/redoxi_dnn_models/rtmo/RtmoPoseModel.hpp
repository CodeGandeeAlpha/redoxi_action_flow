#pragma once

#include <redoxi_dnn_models/pose/PoseModelBase.hpp>
#include <redoxi_dnn_models/pose/PoseGeometry.hpp>

namespace redoxi_works::inference::rtmo
{
namespace types = detection::types;

/** @brief Reusable storage for an RTMO image resize and unscaled planar RGB tensor. */
struct RtmoPreprocessor {
    cv::Mat resized;
    std::vector<float> tensor;

    /** @brief Resize directly to a square and return separate source and input geometry. */
    types::ImagePreprocessInfo prepare(const cv::Mat &image, const std::string &encoding, int side);
};

/** @brief Decode actual person rows in input pixels after exclusion of the graph padding row. */
std::vector<types::DetectedObject> decode_rows(const float *boxes, const float *points,
                                               size_t count, float threshold);

/** @brief Validate and read one pinned graph's paired dets and keypoints, including padding. */
std::vector<types::DetectedObject> decode_predictions(
    const ModelPortData::Ptr &boxes, const ModelPortData::Ptr &points, int side, float threshold);

/** @brief Run the original RTMO ONNX graph and publish its COCO-17 person results. */
class RtmoPoseModel : public pose::PoseModelBase
{
  public:
    /** @brief Keep the graph's suppression policy and apply the standard person threshold. */
    static OutputConfig_t default_output_config();
    /** @brief Reject invalid confidence thresholds and any duplicate suppression. */
    static void validate_output_config(const OutputConfig_t &config);
    /** @brief Allocate independent request buffers and decoder state. */
    InferenceInOutData::Ptr create_inference_inout_data() override;
    /** @brief Prepare one RGB, BGR or grayscale image. */
    int set_input_images(InferenceInOutData::Ptr request, const std::vector<cv::Mat> &images,
                         const std::string &encoding) override;
    /** @brief Execute the complete selected graph and invalidate previous results on failure. */
    int do_inference(InferenceInOutData::Ptr request) override;
    /** @brief Inspect dets and keypoints after a successful invocation of either layout. */
    InferenceInOutData::Ptr get_decoded_data(const InferenceInOutData::Ptr &request) const;
    /** @brief Restore person boxes and joints to coordinates of the submitted image. */
    types::SingleImageOutput::List get_output_detections(
        InferenceInOutData::Ptr request, const OutputConfig_t &config) const override;

  protected:
    /** @brief Validate the decoded CPU route. */
    void validate_model_config(const InitConfig_t &config) const override;
    /** @brief Validate image input and graph outputs at open. */
    void validate_output_ports(ModelPortInfo::ConstPtr input,
                               const ModelPortInfo::ConstPtrMap &outputs) const override;
    /** @brief Validate a pinned square float32 RGB input and return its side. */
    static int input_side(const ModelPortInfo::ConstPtr &input, bool dynamic_batch);
    /** @brief Validate all known dimensions before accepting a decoder. */
    static void validate_decoded_ports(const ModelPortInfo::ConstPtrMap &outputs);
    /** @brief Execute a companion decoder when the model has a separate selection graph. */
    virtual void run_decoder(const InferenceInOutData::Ptr &, InferenceInOutData::Ptr &) const {}
};
} // namespace redoxi_works::inference::rtmo
