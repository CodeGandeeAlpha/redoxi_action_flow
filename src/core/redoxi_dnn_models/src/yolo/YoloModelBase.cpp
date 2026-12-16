#include <redoxi_dnn_models/_pch.hpp>

#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <redoxi_dnn_models/yolo/YoloModelBase.hpp>
#include <redoxi_dnn_models/yolo/YoloPreprocessor.hpp>
#include <redoxi_dnn_models/yolo/YoloModelBaseImpl.hpp>
#include <redoxi_common_cpp/ros_utils/common.hpp>
#include <sensor_msgs/image_encodings.hpp>

namespace redoxi_works::inference::yolo
{

YoloModelBase::YoloModelBase()
    : m_impl(std::make_shared<Impl>())
{
}

int YoloModelBase::open(KeyValueStore::Ptr params)
{
    const auto config = std::dynamic_pointer_cast<InitConfig_t>(params);
    if (config && !config->rtmo_mode().empty()) {
        throw std::invalid_argument("rtmo_mode cannot be used with YOLO");
    }
    return pose::PoseModelBase::open(std::move(params));
}

int YoloModelBase::close()
{
    const int status = pose::PoseModelBase::close();
    if (m_impl) {
        std::lock_guard<std::mutex> lock(m_impl->preprocess_mutex);
        m_impl->configured_input_size = cv::Size(0, 0);
        m_impl->float_buffer_geometry.valid = false;
        m_impl->uint8_buffer_geometry.valid = false;
    }
    return status;
}

int YoloModelBase::set_input_images(InferenceInOutData::Ptr model_inout_data,
                                     const std::vector<cv::Mat> &images,
                                     const std::string &image_format)
{
    RDX_PERF_SCOPE("det_preprocess");
    // all images should be of the same size
    for (const auto &image : images) {
        if (image.empty()) {
            // all images must be non-empty
            return -1;
        }
        if (image.size() != images[0].size()) {
            // all images must be of the same size
            return -1;
        }
    }

    auto [expected_shape, expected_tensor_format] = get_model_input_shape();
    int64_t expected_batch_size = 0, expected_num_channels = 0, expected_height = 0, expected_width = 0;
    if (expected_tensor_format == inference::TensorFormat::NCHW) {
        expected_batch_size = expected_shape[0];
        expected_num_channels = expected_shape[1];
        expected_height = expected_shape[2];
        expected_width = expected_shape[3];
    } else if (expected_tensor_format == inference::TensorFormat::NHWC) {
        expected_batch_size = expected_shape[0];
        expected_height = expected_shape[1];
        expected_width = expected_shape[2];
        expected_num_channels = expected_shape[3];
    } else {
        RDX_RAISE_ERROR("[f={}] Unsupported tensor format: {}", __func__, tensor_format_to_string(expected_tensor_format));
    }

    // the model allows for dynamic batch size? if not, check batch size
    if (expected_batch_size > 0 && (int64_t)images.size() != expected_batch_size) {
        RDX_RAISE_ERROR("Expecting {} images, got {}", expected_batch_size, images.size());
    }
    if (images.empty()) {
        RDX_RAISE_ERROR("No input images provided");
    }
    if (expected_num_channels != yolo::YoloPreprocessor::ModelInputNumChannels) {
        RDX_RAISE_ERROR("Unsupported model input channel count: expected {}, got {}",
                        yolo::YoloPreprocessor::ModelInputNumChannels, expected_num_channels);
    }
    int64_t batch_size = (int64_t)images.size();

    auto port_name = m_model_input_info->get_name();
    auto port_tensor_format = expected_tensor_format;
    auto port_dtype = m_model_input_info->get_dtype_str();
    auto port_data = model_inout_data->get_input_port_data(port_name);
    if (!port_data) {
        RDX_RAISE_ERROR("Input port data not found for port: {}", port_name);
    }

    // saves the preprocess info for each image
    yolo::ImagePreprocessInfo::List preprocess_info(batch_size);

    const cv::Size model_input_size(static_cast<int>(expected_width), static_cast<int>(expected_height));
    const cv::Size dst_roi_size = image_utils::compute_resize_to_fit_and_keep_aspect_ratio(
        images[0].size(), model_input_size);
    const Impl::TensorBufferGeometry desired_geometry{
        batch_size,
        expected_num_channels,
        expected_height,
        expected_width,
        port_tensor_format,
        dst_roi_size,
        true};
    const size_t total_elements =
        static_cast<size_t>(batch_size) *
        static_cast<size_t>(expected_num_channels) *
        static_cast<size_t>(expected_height) *
        static_cast<size_t>(expected_width);

    {
        std::lock_guard<std::mutex> lock(m_impl->preprocess_mutex);
        if (m_impl->configured_input_size != model_input_size) {
            yolo::YoloPreprocessorConfig config;
            config.model_input_image_size = model_input_size;
            m_impl->preprocessor.init(config);
            m_impl->configured_input_size = model_input_size;
        }

        // for each image, do preprocess into reusable scratch buffer
        if (port_dtype == "float32") {
            const bool padding_already_zero =
                (m_impl->float_buffer_geometry == desired_geometry) &&
                (m_impl->float_tensor_buffer.size() == total_elements);
            if (!padding_already_zero) {
                m_impl->float_buffer_geometry.valid = false;
                m_impl->float_tensor_buffer.resize(total_elements);
            }
            m_impl->preprocessor.preprocess(
                m_impl->float_tensor_buffer.data(),
                port_tensor_format,
                &preprocess_info,
                images,
                image_format,
                &m_impl->preprocess_scratch,
                padding_already_zero);
            m_impl->float_buffer_geometry = desired_geometry;

            // copy the tensor to the model input
            if (port_tensor_format == inference::TensorFormat::NCHW) {
                port_data->set_tensor_data(
                    m_impl->float_tensor_buffer.data(),
                    {batch_size, expected_num_channels, expected_height, expected_width});
            } else if (port_tensor_format == inference::TensorFormat::NHWC) {
                port_data->set_tensor_data(
                    m_impl->float_tensor_buffer.data(),
                    {batch_size, expected_height, expected_width, expected_num_channels});
            } else {
                RDX_RAISE_ERROR("[f={}()] Unsupported tensor format: {}", __func__, tensor_format_to_string(port_tensor_format));
            }
        } else if (port_dtype == "uint8") {
            const bool padding_already_zero =
                (m_impl->uint8_buffer_geometry == desired_geometry) &&
                (m_impl->uint8_tensor_buffer.size() == total_elements);
            if (!padding_already_zero) {
                m_impl->uint8_buffer_geometry.valid = false;
                m_impl->uint8_tensor_buffer.resize(total_elements);
            }
            m_impl->preprocessor.preprocess(
                m_impl->uint8_tensor_buffer.data(),
                port_tensor_format,
                &preprocess_info,
                images,
                image_format,
                &m_impl->preprocess_scratch,
                padding_already_zero);
            m_impl->uint8_buffer_geometry = desired_geometry;

            // copy the tensor to the model input
            if (port_tensor_format == inference::TensorFormat::NCHW) {
                port_data->set_tensor_data(
                    m_impl->uint8_tensor_buffer.data(),
                    {batch_size, expected_num_channels, expected_height, expected_width});
            } else if (port_tensor_format == inference::TensorFormat::NHWC) {
                port_data->set_tensor_data(
                    m_impl->uint8_tensor_buffer.data(),
                    {batch_size, expected_height, expected_width, expected_num_channels});
            } else {
                RDX_RAISE_ERROR("[f={}()] Unsupported tensor format: {}", __func__, tensor_format_to_string(port_tensor_format));
            }
        } else {
            RDX_RAISE_ERROR("[f={}()] Unsupported model input dtype: {}", __func__, port_dtype);
        }
    }

    // attach the preprocess info to the model input
    auto any_data = std::make_shared<std::any>(std::move(preprocess_info));
    model_inout_data->set_any_data(PreprocessInfoKey, any_data);

    return 0;
}

std::array<int64_t, 3> YoloModelBase::get_model_output_shape() const
{
    std::array<int64_t, 3> shape{0, 0, 0};
    if (!m_model_output_info) {
        RDX_RAISE_ERROR("Decoded output metadata is unavailable; model is closed or has raw outputs");
    }
    auto shape_vec = m_model_output_info->get_shape();
    std::copy(shape_vec.begin(), shape_vec.end(), shape.begin());
    return shape;
}

std::string YoloModelBase::get_model_output_dtype() const
{
    if (!m_model_output_info) {
        RDX_RAISE_ERROR("Decoded output metadata is unavailable; model is closed or has raw outputs");
    }
    return m_model_output_info->get_dtype_str();
}

} // namespace redoxi_works::inference::yolo
