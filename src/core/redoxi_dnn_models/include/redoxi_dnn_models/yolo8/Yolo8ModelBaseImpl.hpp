#pragma once

#include <redoxi_dnn_models/yolo8/Yolo8ModelBase.hpp>
#include <redoxi_dnn_models/yolo8/Yolo8Preprocessor.hpp>
#include <pluginlib/class_loader.hpp>
#include <cstdint>
#include <mutex>
#include <vector>

namespace redoxi_works::inference::yolo8
{
struct Yolo8ModelBase::Impl {
    struct TensorBufferGeometry {
        int64_t batch_size = 0;
        int64_t channels = 0;
        int64_t height = 0;
        int64_t width = 0;
        inference::TensorFormat format = inference::TensorFormat::UNKNOWN;
        cv::Size roi_size{0, 0};
        bool valid = false;

        bool operator==(const TensorBufferGeometry &other) const noexcept
        {
            return valid == other.valid &&
                   batch_size == other.batch_size &&
                   channels == other.channels &&
                   height == other.height &&
                   width == other.width &&
                   format == other.format &&
                   roi_size == other.roi_size;
        }

        bool operator!=(const TensorBufferGeometry &other) const noexcept
        {
            return !(*this == other);
        }
    };

    Impl()
        : loader("redoxi_inference", "redoxi_works::inference::RedoxiModelInference")
    {
    }

    // keep the loader alive during the lifetime of the class
    pluginlib::ClassLoader<RedoxiModelInference> loader;

    inline static const std::string PreprocessInfoKey = "preprocess_info";

    // Guarded reusable preprocessing buffers owned by this model instance
    std::mutex preprocess_mutex;
    Yolo8Preprocessor preprocessor;
    cv::Size configured_input_size{0, 0};
    Yolo8PreprocessorScratch preprocess_scratch;
    std::vector<float> float_tensor_buffer;
    std::vector<uint8_t> uint8_tensor_buffer;
    TensorBufferGeometry float_buffer_geometry;
    TensorBufferGeometry uint8_buffer_geometry;
};
} // namespace redoxi_works::inference::yolo8
