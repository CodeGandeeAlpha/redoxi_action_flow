#include <redoxi_dnn_models/_pch.hpp>

#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <redoxi_dnn_models/yolo8/Yolo8ModelBase.hpp>
#include <redoxi_dnn_models/yolo8/Yolo8Preprocessor.hpp>
#include <redoxi_dnn_models/yolo8/Yolo8Postprocessor.hpp>
#include <redoxi_dnn_models/yolo8/Yolo8ModelBaseImpl.hpp>
#include <redoxi_common_cpp/ros_utils/common.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <filesystem>
#ifndef RDX_DISABLE_DEBUG
#    define ENABLE_DEBUG_OUTPUT
#endif
#ifdef ENABLE_DEBUG_OUTPUT
#    include <xtensor/xnpy.hpp>
#endif


namespace fs = std::filesystem;
namespace redoxi_works::inference::yolo8
{

Yolo8ModelBase::Yolo8ModelBase()
    : m_impl(std::make_shared<Impl>())
{
}

KeyValueStore::Ptr Yolo8ModelBase::create_init_params()
{
    return std::make_shared<InitConfig_t>();
}

InferenceInOutData::Ptr Yolo8ModelBase::create_inference_inout_data()
{
    if (m_model) {
        return m_model->create_inference_inout_data();
    }
    return nullptr;
}

ModelPortInfo::ConstPtrMap Yolo8ModelBase::get_input_port_infos() const
{
    if (m_model) {
        return m_model->get_input_port_infos();
    }
    return {};
}

ModelPortInfo::ConstPtrMap Yolo8ModelBase::get_output_port_infos() const
{
    if (m_model) {
        return m_model->get_output_port_infos();
    }
    return {};
}

int Yolo8ModelBase::open(KeyValueStore::Ptr params)
{
    // Open the model with provided parameters
    auto _params = std::dynamic_pointer_cast<InitConfig_t>(params);
    if (!_params) {
        RDX_RAISE_ERROR("Invalid parameters, expected Yolo8ModelConfig");
    }
    _params->validate();
    validate_model_config(*_params);

    // Get model parameters
    std::string model_path, device_type;
    int64_t device_index;
    _params->get_string(&model_path, common_config_keys::ModelPath);
    _params->get_string(&device_type, common_config_keys::DeviceType);
    _params->get_int(&device_index, common_config_keys::DeviceIndex);
    RDX_INFO_DEV(nullptr, __func__, "Opening model from {}, device type {}, device index {}",
                 model_path, device_type, device_index);

    // Select the runtime explicitly; unknown devices must not fall back to ONNX.
    const bool use_rdk = device_type == common_device_types::RDK;
    std::string plugin_name;
    std::string extension;
    if (device_type == common_device_types::RKNPU) {
        plugin_name = "redoxi_works::inference::rknn::RknnModelInference";
        extension = ".rknn";
    } else if (use_rdk) {
        plugin_name = "redoxi_works::inference::rdk::RdkModelInference";
        extension = ".hbm";
    } else if (device_type == common_device_types::CPU ||
               device_type == common_device_types::CUDA ||
               device_type == common_device_types::MPS) {
        plugin_name = "redoxi_works::inference::onnx::OnnxModelInference";
        extension = ".onnx";
    } else {
        RDX_RAISE_ERROR("Unsupported model device_type: {}", device_type);
    }
    if (fs::path(model_path).extension() != extension) {
        RDX_RAISE_ERROR("Invalid model_path extension for device_type {}: expected {}, got {}",
                        device_type, extension, model_path);
    }
    if (!fs::is_regular_file(model_path)) {
        RDX_RAISE_ERROR("model_path is not an existing file: {}", model_path);
    }
    auto model = m_impl->loader.createSharedInstance(plugin_name);

    if (!model) {
        RDX_RAISE_ERROR("Failed to create model instance");
    }

    // transfer the parameters to the inner model
    auto inner_params = model->create_init_params();
    inner_params->set_string(common_config_keys::ModelPath, model_path);
    inner_params->set_string(common_config_keys::DeviceType, device_type);
    inner_params->set_int(common_config_keys::DeviceIndex, device_index);
    if (use_rdk) {
        const auto options = _params->rdk.value_or(RdkModelOptions{});
        if (inner_params->set_string(rdk_config::ModelName, options.model_name) != 0) {
            RDX_RAISE_ERROR("RDK backend rejected model_name");
        }
        if (inner_params->set_int(rdk_config::TaskTimeoutMs, options.task_timeout_ms) != 0) {
            RDX_RAISE_ERROR("RDK backend rejected task_timeout_ms");
        }
        if (inner_params->set_string(rdk_config::TensorFormat, options.tensor_format) != 0) {
            RDX_RAISE_ERROR("RDK backend rejected tensor_format");
        }
    }
    if (model->open(inner_params) != 0) {
        // reset the model pointer if the model failed to open
        RDX_RAISE_ERROR("Failed to open the model");
    }

    const auto input_ports = model->get_input_port_infos();
    if (input_ports.size() != 1) {
        RDX_RAISE_ERROR("Expecting exactly one input port, got {}", input_ports.size());
    }
    const auto input_info = input_ports.begin()->second;
    if (input_info->get_shape().size() != 4) {
        RDX_RAISE_ERROR("Invalid input tensor shape: expected 4 dimensions, got {}",
                        input_info->get_shape().size());
    }
    const auto output_ports = model->get_output_port_infos();
    validate_output_ports(input_info, output_ports);

    // Validation leaves the previous model usable if a new model is incompatible.
    const auto model_metadata = use_rdk ? model->get_model_metadata() : std::make_shared<const InitConfig_t>(*_params);
    const auto inference_metadata = use_rdk ? model->get_inference_metadata() : model_metadata;
    close();
    m_model = std::move(model);
    m_model_input_info = input_info;
    m_model_output_info = output_ports.size() == 1 ? output_ports.begin()->second : nullptr;
    m_model_metadata = model_metadata;
    m_inference_metadata = inference_metadata;
    RDX_INFO_DEV(nullptr, __func__, "Model opened with {} input and {} output ports",
                 input_ports.size(), output_ports.size());

    return 0;
}

void Yolo8ModelBase::validate_model_config(const InitConfig_t &) const
{
}

void Yolo8ModelBase::validate_output_ports(
    ModelPortInfo::ConstPtr,
    const ModelPortInfo::ConstPtrMap &output_ports) const
{
    if (output_ports.size() != 1) {
        RDX_RAISE_ERROR("Expecting exactly one output port, got {}", output_ports.size());
    }
    const auto output = output_ports.begin()->second;
    if (output->get_shape().size() != 3) {
        RDX_RAISE_ERROR("Invalid output tensor shape: expected 3 dimensions, got {}",
                        output->get_shape().size());
    }
    if (output->get_dtype_str() != "float32") {
        RDX_RAISE_ERROR("Invalid output tensor dtype: expected float32, got {}",
                        output->get_dtype_str());
    }
}

bool Yolo8ModelBase::is_open() const
{
    if (!m_model)
        return false;
    return m_model->is_open();
}

int Yolo8ModelBase::close()
{
    const int status = m_model ? m_model->close() : 0;
    m_model.reset();
    m_model_input_info.reset();
    m_model_output_info.reset();
    m_model_metadata.reset();
    m_inference_metadata.reset();
    if (m_impl) {
        std::lock_guard<std::mutex> lock(m_impl->preprocess_mutex);
        m_impl->configured_input_size = cv::Size(0, 0);
        m_impl->float_buffer_geometry.valid = false;
        m_impl->uint8_buffer_geometry.valid = false;
    }
    return status;
}

KeyValueStore::ConstPtr Yolo8ModelBase::get_model_metadata() const
{
    return m_model_metadata;
}

KeyValueStore::ConstPtr Yolo8ModelBase::get_inference_metadata() const
{
    return m_inference_metadata;
}

int Yolo8ModelBase::do_inference(InferenceInOutData::Ptr inout_data)
{
    // just dispatch to the inner model
    if (!m_model)
        return -1;
    return m_model->do_inference(inout_data);
}

int Yolo8ModelBase::set_input_images(InferenceInOutData::Ptr model_inout_data,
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
    if (expected_num_channels != yolo8::Yolo8Preprocessor::ModelInputNumChannels) {
        RDX_RAISE_ERROR("Unsupported model input channel count: expected {}, got {}",
                        yolo8::Yolo8Preprocessor::ModelInputNumChannels, expected_num_channels);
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
    yolo8::ImagePreprocessInfo::List preprocess_info(batch_size);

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
            yolo8::Yolo8PreprocessorConfig config;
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
    model_inout_data->set_any_data(Impl::PreprocessInfoKey, any_data);

    return 0;
}

std::tuple<std::array<int64_t, 4>, inference::TensorFormat> Yolo8ModelBase::get_model_input_shape() const
{
    std::array<int64_t, 4> shape{0, 0, 0, 0};
    auto shape_vec = m_model_input_info->get_shape();
    if (shape_vec.size() != 4) {
        RDX_RAISE_ERROR("[f={}()] Invalid input tensor shape: expected 4 dimensions, got {}", __func__, shape_vec.size());
    }
    std::copy(shape_vec.begin(), shape_vec.end(), shape.begin());
    return std::make_tuple(shape, m_model_input_info->get_tensor_format());
}

std::string Yolo8ModelBase::get_model_input_dtype() const
{
    return m_model_input_info->get_dtype_str();
}

std::array<int64_t, 3> Yolo8ModelBase::get_model_output_shape() const
{
    std::array<int64_t, 3> shape{0, 0, 0};
    if (!m_model_output_info) {
        RDX_RAISE_ERROR("Decoded output metadata is unavailable; model is closed or has raw outputs");
    }
    auto shape_vec = m_model_output_info->get_shape();
    std::copy(shape_vec.begin(), shape_vec.end(), shape.begin());
    return shape;
}

std::string Yolo8ModelBase::get_model_output_dtype() const
{
    if (!m_model_output_info) {
        RDX_RAISE_ERROR("Decoded output metadata is unavailable; model is closed or has raw outputs");
    }
    return m_model_output_info->get_dtype_str();
}

} // namespace redoxi_works::inference::yolo8
