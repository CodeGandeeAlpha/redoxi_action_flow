#pragma once

#include <redoxi_dnn_models/redoxi_dnn_models.hpp>
#include <redoxi_dnn_models/detection_types.hpp>
#include <redoxi_common_cpp/image_proc/utils.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <type_traits>

namespace redoxi_works::inference::yolo8
{
using namespace redoxi_works::inference::detection::types;

/**
 * @brief Configuration for YOLOv8 image letterbox resizing and interpolation.
 */
class Yolo8PreprocessorConfig
{
  public:
    cv::Size model_input_image_size;
    cv::InterpolationFlags interp_method = cv::INTER_LINEAR;
};

/**
 * @brief Reusable scratch storage for Yolo8Preprocessor to avoid per-frame cv::Mat allocations.
 */
struct Yolo8PreprocessorScratch {
    cv::Mat resized_roi;
    cv::Mat converted_fallback;
};

namespace detail
{

template <typename T>
inline constexpr T convert_u8_pixel(uint8_t value) noexcept
{
    if constexpr (std::is_same_v<T, float>) {
        constexpr float kInv255 = static_cast<float>(1.0 / 255.0);
        return static_cast<float>(value) * kInv255;
    } else if constexpr (std::is_same_v<T, double>) {
        constexpr double kInv255 = 1.0 / 255.0;
        return static_cast<double>(value) * kInv255;
    } else {
        return static_cast<T>(value);
    }
}

template <typename T, int C0, int C1, int C2>
inline void write_u8c3_to_nchw(
    T *output_tensor_data,
    const cv::Mat &resized_roi,
    int model_h,
    int model_w,
    bool padding_already_zero) noexcept
{
    const int roi_h = resized_roi.rows;
    const int roi_w = resized_roi.cols;
    const size_t stride_w = static_cast<size_t>(model_w);
    const size_t plane_size = static_cast<size_t>(model_h) * stride_w;
    T *dst_r_plane = output_tensor_data;
    T *dst_g_plane = output_tensor_data + plane_size;
    T *dst_b_plane = output_tensor_data + 2 * plane_size;
    const int pad_w = model_w - roi_w;
    const int pad_h = model_h - roi_h;

    for (int y = 0; y < roi_h; ++y) {
        const uint8_t *__restrict__ src_row = resized_roi.ptr<uint8_t>(y);
        const size_t row_offset = static_cast<size_t>(y) * stride_w;
        T *__restrict__ dst_r = dst_r_plane + row_offset;
        T *__restrict__ dst_g = dst_g_plane + row_offset;
        T *__restrict__ dst_b = dst_b_plane + row_offset;

        for (int x = 0; x < roi_w; ++x) {
            const uint8_t *px = src_row + 3 * x;
            dst_r[x] = convert_u8_pixel<T>(px[C0]);
            dst_g[x] = convert_u8_pixel<T>(px[C1]);
            dst_b[x] = convert_u8_pixel<T>(px[C2]);
        }

        if (!padding_already_zero && pad_w > 0) {
            std::fill_n(dst_r + roi_w, static_cast<size_t>(pad_w), T{0});
            std::fill_n(dst_g + roi_w, static_cast<size_t>(pad_w), T{0});
            std::fill_n(dst_b + roi_w, static_cast<size_t>(pad_w), T{0});
        }
    }

    if (!padding_already_zero && pad_h > 0) {
        const size_t tail_offset = static_cast<size_t>(roi_h) * stride_w;
        const size_t tail_count = static_cast<size_t>(pad_h) * stride_w;
        std::fill_n(dst_r_plane + tail_offset, tail_count, T{0});
        std::fill_n(dst_g_plane + tail_offset, tail_count, T{0});
        std::fill_n(dst_b_plane + tail_offset, tail_count, T{0});
    }
}

template <typename T>
inline void write_u8c1_to_nchw(
    T *output_tensor_data,
    const cv::Mat &resized_roi,
    int model_h,
    int model_w,
    bool padding_already_zero) noexcept
{
    const int roi_h = resized_roi.rows;
    const int roi_w = resized_roi.cols;
    const size_t stride_w = static_cast<size_t>(model_w);
    const size_t plane_size = static_cast<size_t>(model_h) * stride_w;
    T *dst_r_plane = output_tensor_data;
    T *dst_g_plane = output_tensor_data + plane_size;
    T *dst_b_plane = output_tensor_data + 2 * plane_size;
    const int pad_w = model_w - roi_w;
    const int pad_h = model_h - roi_h;

    for (int y = 0; y < roi_h; ++y) {
        const uint8_t *__restrict__ src_row = resized_roi.ptr<uint8_t>(y);
        const size_t row_offset = static_cast<size_t>(y) * stride_w;
        T *__restrict__ dst_r = dst_r_plane + row_offset;
        T *__restrict__ dst_g = dst_g_plane + row_offset;
        T *__restrict__ dst_b = dst_b_plane + row_offset;

        for (int x = 0; x < roi_w; ++x) {
            const T val = convert_u8_pixel<T>(src_row[x]);
            dst_r[x] = val;
            dst_g[x] = val;
            dst_b[x] = val;
        }

        if (!padding_already_zero && pad_w > 0) {
            std::fill_n(dst_r + roi_w, static_cast<size_t>(pad_w), T{0});
            std::fill_n(dst_g + roi_w, static_cast<size_t>(pad_w), T{0});
            std::fill_n(dst_b + roi_w, static_cast<size_t>(pad_w), T{0});
        }
    }

    if (!padding_already_zero && pad_h > 0) {
        const size_t tail_offset = static_cast<size_t>(roi_h) * stride_w;
        const size_t tail_count = static_cast<size_t>(pad_h) * stride_w;
        std::fill_n(dst_r_plane + tail_offset, tail_count, T{0});
        std::fill_n(dst_g_plane + tail_offset, tail_count, T{0});
        std::fill_n(dst_b_plane + tail_offset, tail_count, T{0});
    }
}

template <typename T, int C0, int C1, int C2>
inline void write_u8c3_to_nhwc(
    T *output_tensor_data,
    const cv::Mat &resized_roi,
    int model_h,
    int model_w,
    bool padding_already_zero) noexcept
{
    const int roi_h = resized_roi.rows;
    const int roi_w = resized_roi.cols;
    const size_t row_elems = static_cast<size_t>(model_w) * 3;
    const int pad_w = model_w - roi_w;
    const int pad_h = model_h - roi_h;

    for (int y = 0; y < roi_h; ++y) {
        const uint8_t *__restrict__ src_row = resized_roi.ptr<uint8_t>(y);
        T *__restrict__ dst_row = output_tensor_data + static_cast<size_t>(y) * row_elems;

        if constexpr (std::is_same_v<T, uint8_t> && C0 == 0 && C1 == 1 && C2 == 2) {
            std::memcpy(dst_row, src_row, static_cast<size_t>(roi_w) * 3);
        } else {
            for (int x = 0; x < roi_w; ++x) {
                const uint8_t *px = src_row + 3 * x;
                T *out = dst_row + 3 * x;
                out[0] = convert_u8_pixel<T>(px[C0]);
                out[1] = convert_u8_pixel<T>(px[C1]);
                out[2] = convert_u8_pixel<T>(px[C2]);
            }
        }

        if (!padding_already_zero && pad_w > 0) {
            std::fill_n(dst_row + static_cast<size_t>(roi_w) * 3, static_cast<size_t>(pad_w) * 3, T{0});
        }
    }

    if (!padding_already_zero && pad_h > 0) {
        const size_t tail_offset = static_cast<size_t>(roi_h) * row_elems;
        const size_t tail_count = static_cast<size_t>(pad_h) * row_elems;
        std::fill_n(output_tensor_data + tail_offset, tail_count, T{0});
    }
}

template <typename T>
inline void write_u8c1_to_nhwc(
    T *output_tensor_data,
    const cv::Mat &resized_roi,
    int model_h,
    int model_w,
    bool padding_already_zero) noexcept
{
    const int roi_h = resized_roi.rows;
    const int roi_w = resized_roi.cols;
    const size_t row_elems = static_cast<size_t>(model_w) * 3;
    const int pad_w = model_w - roi_w;
    const int pad_h = model_h - roi_h;

    for (int y = 0; y < roi_h; ++y) {
        const uint8_t *__restrict__ src_row = resized_roi.ptr<uint8_t>(y);
        T *__restrict__ dst_row = output_tensor_data + static_cast<size_t>(y) * row_elems;

        for (int x = 0; x < roi_w; ++x) {
            const T val = convert_u8_pixel<T>(src_row[x]);
            T *out = dst_row + 3 * x;
            out[0] = val;
            out[1] = val;
            out[2] = val;
        }

        if (!padding_already_zero && pad_w > 0) {
            std::fill_n(dst_row + static_cast<size_t>(roi_w) * 3, static_cast<size_t>(pad_w) * 3, T{0});
        }
    }

    if (!padding_already_zero && pad_h > 0) {
        const size_t tail_offset = static_cast<size_t>(roi_h) * row_elems;
        const size_t tail_count = static_cast<size_t>(pad_h) * row_elems;
        std::fill_n(output_tensor_data + tail_offset, tail_count, T{0});
    }
}

template <typename T>
inline void write_typed_roi(
    T *output_tensor_data,
    inference::TensorFormat output_tensor_format,
    const cv::Mat &typed_roi,
    int model_h,
    int model_w,
    int c0,
    int c1,
    int c2,
    int src_channels,
    bool padding_already_zero) noexcept
{
    const int roi_h = typed_roi.rows;
    const int roi_w = typed_roi.cols;
    const int pad_w = model_w - roi_w;
    const int pad_h = model_h - roi_h;

    if (output_tensor_format == inference::TensorFormat::NCHW) {
        const size_t stride_w = static_cast<size_t>(model_w);
        const size_t plane_size = static_cast<size_t>(model_h) * stride_w;
        T *dst_r_plane = output_tensor_data;
        T *dst_g_plane = output_tensor_data + plane_size;
        T *dst_b_plane = output_tensor_data + 2 * plane_size;

        for (int y = 0; y < roi_h; ++y) {
            const T *src_row = typed_roi.ptr<T>(y);
            const size_t row_offset = static_cast<size_t>(y) * stride_w;
            T *dst_r = dst_r_plane + row_offset;
            T *dst_g = dst_g_plane + row_offset;
            T *dst_b = dst_b_plane + row_offset;

            if (src_channels == 1) {
                for (int x = 0; x < roi_w; ++x) {
                    const T val = src_row[x];
                    dst_r[x] = val;
                    dst_g[x] = val;
                    dst_b[x] = val;
                }
            } else {
                for (int x = 0; x < roi_w; ++x) {
                    const T *px = src_row + 3 * x;
                    dst_r[x] = px[c0];
                    dst_g[x] = px[c1];
                    dst_b[x] = px[c2];
                }
            }

            if (!padding_already_zero && pad_w > 0) {
                std::fill_n(dst_r + roi_w, static_cast<size_t>(pad_w), T{0});
                std::fill_n(dst_g + roi_w, static_cast<size_t>(pad_w), T{0});
                std::fill_n(dst_b + roi_w, static_cast<size_t>(pad_w), T{0});
            }
        }

        if (!padding_already_zero && pad_h > 0) {
            const size_t tail_offset = static_cast<size_t>(roi_h) * stride_w;
            const size_t tail_count = static_cast<size_t>(pad_h) * stride_w;
            std::fill_n(dst_r_plane + tail_offset, tail_count, T{0});
            std::fill_n(dst_g_plane + tail_offset, tail_count, T{0});
            std::fill_n(dst_b_plane + tail_offset, tail_count, T{0});
        }
    } else {
        const size_t row_elems = static_cast<size_t>(model_w) * 3;
        for (int y = 0; y < roi_h; ++y) {
            const T *src_row = typed_roi.ptr<T>(y);
            T *dst_row = output_tensor_data + static_cast<size_t>(y) * row_elems;

            if (src_channels == 1) {
                for (int x = 0; x < roi_w; ++x) {
                    const T val = src_row[x];
                    T *out = dst_row + 3 * x;
                    out[0] = val;
                    out[1] = val;
                    out[2] = val;
                }
            } else {
                for (int x = 0; x < roi_w; ++x) {
                    const T *px = src_row + 3 * x;
                    T *out = dst_row + 3 * x;
                    out[0] = px[c0];
                    out[1] = px[c1];
                    out[2] = px[c2];
                }
            }

            if (!padding_already_zero && pad_w > 0) {
                std::fill_n(dst_row + static_cast<size_t>(roi_w) * 3, static_cast<size_t>(pad_w) * 3, T{0});
            }
        }

        if (!padding_already_zero && pad_h > 0) {
            const size_t tail_offset = static_cast<size_t>(roi_h) * row_elems;
            const size_t tail_count = static_cast<size_t>(pad_h) * row_elems;
            std::fill_n(output_tensor_data + tail_offset, tail_count, T{0});
        }
    }
}

} // namespace detail

/**
 * @brief Letterbox and tensor-layout preprocessor for YOLOv8 models.
 */
class Yolo8Preprocessor
{
  public:
    // the model always expect 3 channels
    inline constexpr static int64_t ModelInputNumChannels = 3;

    // the model always expect the input image format to be "rgb8"
    inline constexpr static const char *ModelInputImageFormat = sensor_msgs::image_encodings::RGB8;

    virtual ~Yolo8Preprocessor() = default;

    /**
     * @brief Configure the preprocessor with target model input dimensions and interpolation mode.
     * @param config Preprocessor configuration to copy into internal state.
     */
    virtual void init(const Yolo8PreprocessorConfig &config);

    /**
     * @brief Preprocess a batch of images into an output tensor buffer.
     * @tparam T Output tensor element type (floating point, uint8_t, or uint16_t).
     * @param output_tensor_data Destination tensor buffer sized for the full batch.
     * @param output_tensor_format Target tensor memory layout (NCHW or NHWC).
     * @param output_preprocess_info Optional output list populated with per-image letterbox geometry.
     * @param input_images Non-empty list of input images to preprocess.
     * @param image_format Image encoding ("rgb8", "bgr8", or "mono8") following ROS2 sensor_msgs::image_encodings.
     * @param scratch Optional reusable scratch buffer; uses a thread-local buffer when null.
     * @param padding_already_zero When true, assumes letterbox padding regions in output_tensor_data are already zero-filled.
     */
    template <typename T>
    requires std::is_floating_point_v<T> || std::is_same_v<T, uint8_t> || std::is_same_v<T, uint16_t>
    void preprocess(
        T *output_tensor_data,
        inference::TensorFormat output_tensor_format,
        ImagePreprocessInfo::List *output_preprocess_info,
        const std::vector<cv::Mat> &input_images,
        const std::string &image_format,
        Yolo8PreprocessorScratch *scratch = nullptr,
        bool padding_already_zero = false) const;

  protected:
    /**
     * @brief Preprocess a single image into the model input tensor buffer.
     * @tparam T Output tensor element type (floating point, uint8_t, or uint16_t).
     * @param output_tensor_data Pointer to the single-image tensor data matching model_input_image_size and 3 channels.
     * @param output_tensor_format Format of the output tensor (NCHW or NHWC).
     * @param output_preprocess_info Optional output preprocessing geometry metadata.
     * @param input_image Input image to preprocess.
     * @param image_encoding Image encoding ("rgb8", "bgr8", or "mono8") following ROS2 sensor_msgs::image_encodings.
     * @param scratch Optional reusable scratch buffer; uses a thread-local buffer when null.
     * @param padding_already_zero When true, assumes letterbox padding regions in output_tensor_data are already zero-filled.
     */
    template <typename T>
    requires std::is_floating_point_v<T> || std::is_same_v<T, uint8_t> || std::is_same_v<T, uint16_t>
    void preprocess(
        T *output_tensor_data,
        inference::TensorFormat output_tensor_format,
        ImagePreprocessInfo *output_preprocess_info,
        const cv::Mat &input_image,
        const std::string &image_encoding,
        Yolo8PreprocessorScratch *scratch = nullptr,
        bool padding_already_zero = false) const;

  protected:
    Yolo8PreprocessorConfig m_config;
};

template <typename T>
requires std::is_floating_point_v<T> || std::is_same_v<T, uint8_t> || std::is_same_v<T, uint16_t>
void Yolo8Preprocessor::preprocess(
    T *output_tensor_data,
    inference::TensorFormat output_tensor_format,
    ImagePreprocessInfo *output_preprocess_info,
    const cv::Mat &input_image,
    const std::string &image_encoding,
    Yolo8PreprocessorScratch *scratch,
    bool padding_already_zero) const
{
    if (!output_tensor_data) {
        throw std::runtime_error("Output tensor data pointer is null");
    }
    if (input_image.empty()) {
        throw std::runtime_error("Input image is empty");
    }

    const cv::Size model_input_image_size = m_config.model_input_image_size;
    if (model_input_image_size.width <= 0 || model_input_image_size.height <= 0) {
        throw std::runtime_error("Invalid model input image size");
    }

    if (output_tensor_format != inference::TensorFormat::NCHW &&
        output_tensor_format != inference::TensorFormat::NHWC) {
        throw std::runtime_error("Unsupported tensor format");
    }

    const bool is_rgb8 = (image_encoding == sensor_msgs::image_encodings::RGB8);
    const bool is_bgr8 = (image_encoding == sensor_msgs::image_encodings::BGR8);
    const bool is_mono8 = (image_encoding == sensor_msgs::image_encodings::MONO8);
    if (!is_rgb8 && !is_bgr8 && !is_mono8) {
        throw std::runtime_error("Unsupported image format: " + image_encoding);
    }

    const int expected_channels = is_mono8 ? 1 : 3;
    if (input_image.channels() != expected_channels) {
        throw std::runtime_error("Input image channel count does not match encoding: " + image_encoding);
    }

    ImagePreprocessInfo pinfo;
    const cv::Size source_image_size(input_image.cols, input_image.rows);
    pinfo.source_image_size = source_image_size;
    pinfo.model_input_image_size = model_input_image_size;
    pinfo.roi_in_source_image = cv::Rect(0, 0, source_image_size.width, source_image_size.height);

    const auto dst_roi_size = image_utils::compute_resize_to_fit_and_keep_aspect_ratio(
        source_image_size, model_input_image_size);
    pinfo.roi_in_model_input_image = cv::Rect(0, 0, dst_roi_size.width, dst_roi_size.height);

    thread_local Yolo8PreprocessorScratch tls_scratch;
    Yolo8PreprocessorScratch &active_scratch = scratch ? *scratch : tls_scratch;

    const cv::Mat *active_roi = &input_image;
    if (source_image_size != dst_roi_size) {
        active_scratch.resized_roi.create(dst_roi_size, input_image.type());
        cv::resize(input_image, active_scratch.resized_roi, dst_roi_size, 0, 0, m_config.interp_method);
        active_roi = &active_scratch.resized_roi;
    }

    const int model_h = model_input_image_size.height;
    const int model_w = model_input_image_size.width;

    if (active_roi->depth() == CV_8U) {
        if (output_tensor_format == inference::TensorFormat::NCHW) {
            if (is_rgb8) {
                detail::write_u8c3_to_nchw<T, 0, 1, 2>(output_tensor_data, *active_roi, model_h, model_w, padding_already_zero);
            } else if (is_bgr8) {
                detail::write_u8c3_to_nchw<T, 2, 1, 0>(output_tensor_data, *active_roi, model_h, model_w, padding_already_zero);
            } else {
                detail::write_u8c1_to_nchw<T>(output_tensor_data, *active_roi, model_h, model_w, padding_already_zero);
            }
        } else {
            if (is_rgb8) {
                detail::write_u8c3_to_nhwc<T, 0, 1, 2>(output_tensor_data, *active_roi, model_h, model_w, padding_already_zero);
            } else if (is_bgr8) {
                detail::write_u8c3_to_nhwc<T, 2, 1, 0>(output_tensor_data, *active_roi, model_h, model_w, padding_already_zero);
            } else {
                detail::write_u8c1_to_nhwc<T>(output_tensor_data, *active_roi, model_h, model_w, padding_already_zero);
            }
        }
    } else {
        int output_cv_depth = 0;
        double scale = 1.0;
        if constexpr (std::is_same_v<T, float>) {
            output_cv_depth = CV_32F;
        } else if constexpr (std::is_same_v<T, double>) {
            output_cv_depth = CV_64F;
        } else if constexpr (std::is_same_v<T, uint8_t>) {
            output_cv_depth = CV_8U;
            if (active_roi->depth() == CV_32F || active_roi->depth() == CV_64F) {
                scale = 255.0;
            }
        } else if constexpr (std::is_same_v<T, uint16_t>) {
            output_cv_depth = CV_16U;
            if (active_roi->depth() == CV_32F || active_roi->depth() == CV_64F) {
                scale = 65535.0;
            }
        }

        const cv::Mat *typed_roi = active_roi;
        if (active_roi->depth() != output_cv_depth || scale != 1.0) {
            active_roi->convertTo(active_scratch.converted_fallback, output_cv_depth, scale);
            typed_roi = &active_scratch.converted_fallback;
        }

        const int c0 = is_bgr8 ? 2 : 0;
        const int c1 = is_mono8 ? 0 : 1;
        const int c2 = is_rgb8 ? 2 : 0;
        detail::write_typed_roi<T>(
            output_tensor_data, output_tensor_format, *typed_roi,
            model_h, model_w, c0, c1, c2, expected_channels, padding_already_zero);
    }

    if (output_preprocess_info) {
        *output_preprocess_info = pinfo;
    }
}

template <typename T>
requires std::is_floating_point_v<T> || std::is_same_v<T, uint8_t> || std::is_same_v<T, uint16_t>
void Yolo8Preprocessor::preprocess(
    T *output_tensor_data,
    inference::TensorFormat output_tensor_format,
    ImagePreprocessInfo::List *output_preprocess_info,
    const std::vector<cv::Mat> &input_images,
    const std::string &image_format,
    Yolo8PreprocessorScratch *scratch,
    bool padding_already_zero) const
{
    //! All images must be of the same size
    if (input_images.empty()) {
        throw std::runtime_error("No input images provided");
    }

    thread_local Yolo8PreprocessorScratch tls_scratch;
    Yolo8PreprocessorScratch &active_scratch = scratch ? *scratch : tls_scratch;

    //! Just call the single image version for each image in the batch
    ImagePreprocessInfo::List pinfo_list(input_images.size());
    const size_t image_tensor_elems =
        static_cast<size_t>(ModelInputNumChannels) *
        static_cast<size_t>(m_config.model_input_image_size.height) *
        static_cast<size_t>(m_config.model_input_image_size.width);

    for (size_t i = 0; i < input_images.size(); i++) {
        auto &pinfo = pinfo_list[i];
        T *data_ptr = output_tensor_data + i * image_tensor_elems;
        preprocess(
            data_ptr,
            output_tensor_format,
            &pinfo,
            input_images[i],
            image_format,
            &active_scratch,
            padding_already_zero);
    }

    if (output_preprocess_info) {
        *output_preprocess_info = std::move(pinfo_list);
    }
}

} // namespace redoxi_works::inference::yolo8
