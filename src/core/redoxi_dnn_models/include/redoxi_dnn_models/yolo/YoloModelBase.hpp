#pragma once

#include <redoxi_dnn_models/pose/PoseModelBase.hpp>

namespace redoxi_works::inference::yolo
{
/** @brief Shared letterboxing, preprocessing scratch and decoded tensor access for YOLO. */
class YoloModelBase : public pose::PoseModelBase
{
  public:
    /** @brief Keep the established RGB interpretation of incoming YOLO action frames. */
    inline static constexpr const char *RosImageEncoding = "rgb8";

    /** @brief Prepare reusable image processing state. */
    YoloModelBase();
    /** @brief Reject RTMO settings before loading any YOLO backend. */
    int open(KeyValueStore::Ptr params) override;
    /** @brief Release the backend and invalidate cached padding geometry. */
    int close() override;
    /** @brief Resize and pad equally sized rgb8, bgr8 or mono8 images. */
    int set_input_images(InferenceInOutData::Ptr model_inout_data,
                         const std::vector<cv::Mat> &images,
                         const std::string &image_format) override;

    /** @brief Return the decoded tensor dimensions for this model. */
    virtual std::array<int64_t, 3> get_model_output_shape() const;
    /** @brief Return the decoded element type. */
    virtual std::string get_model_output_dtype() const;

  protected:
    struct Impl;
    std::shared_ptr<Impl> m_impl;
};
} // namespace redoxi_works::inference::yolo
