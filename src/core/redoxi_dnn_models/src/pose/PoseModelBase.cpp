#include <redoxi_dnn_models/_pch.hpp>
#include <redoxi_dnn_models/pose/PoseModelBase.hpp>
#include <redoxi_common_cpp/ros_utils/common.hpp>
#include <pluginlib/class_loader.hpp>
#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <any>
#include <array>
#include <filesystem>

namespace fs = std::filesystem;
namespace redoxi_works::inference::pose
{

struct PoseModelBase::Loader {
    pluginlib::ClassLoader<RedoxiModelInference> plugins{
        "redoxi_inference", "redoxi_works::inference::RedoxiModelInference"};
};

PoseModelBase::PoseModelBase()
    : m_loader(std::make_shared<Loader>())
{
}

KeyValueStore::Ptr PoseModelBase::create_init_params()
{
    return std::make_shared<InitConfig_t>();
}

InferenceInOutData::Ptr PoseModelBase::create_inference_inout_data()
{
    if (m_model) {
        return m_model->create_inference_inout_data();
    }
    return nullptr;
}

ModelPortInfo::ConstPtrMap PoseModelBase::get_input_port_infos() const
{
    if (m_model) {
        return m_model->get_input_port_infos();
    }
    return {};
}

ModelPortInfo::ConstPtrMap PoseModelBase::get_output_port_infos() const
{
    if (m_model) {
        return m_model->get_output_port_infos();
    }
    return {};
}

std::shared_ptr<RedoxiModelInference> PoseModelBase::open_backend(const InitConfig_t &config)
{
    // Get model parameters
    std::string model_path, device_type;
    int64_t device_index;
    config.get_string(&model_path, common_config_keys::ModelPath);
    config.get_string(&device_type, common_config_keys::DeviceType);
    config.get_int(&device_index, common_config_keys::DeviceIndex);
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
    auto model = m_loader->plugins.createSharedInstance(plugin_name);

    if (!model) {
        RDX_RAISE_ERROR("Failed to create model instance");
    }

    // transfer the parameters to the inner model
    auto inner_params = model->create_init_params();
    inner_params->set_string(common_config_keys::ModelPath, model_path);
    inner_params->set_string(common_config_keys::DeviceType, device_type);
    inner_params->set_int(common_config_keys::DeviceIndex, device_index);
    if (use_rdk) {
        const auto options = config.rdk.value_or(RdkModelOptions{});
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
    return model;
}

int PoseModelBase::open(KeyValueStore::Ptr params)
{
    // Open the model with provided parameters
    auto _params = std::dynamic_pointer_cast<InitConfig_t>(params);
    if (!_params) {
        RDX_RAISE_ERROR("Invalid parameters, expected PoseModelConfig");
    }
    _params->validate();
    if (uses_external_decoder() == _params->decoder_path().empty()) {
        throw std::invalid_argument(uses_external_decoder() ? "decoder_path is required for split pose"
                                                            : "decoder_path requires a split pose model");
    }
    validate_model_config(*_params);

    const bool use_rdk = _params->device_type() == common_device_types::RDK;
    auto model = open_backend(*_params);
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

void PoseModelBase::validate_model_config(const InitConfig_t &) const
{
}

void PoseModelBase::validate_output_ports(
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

bool PoseModelBase::is_open() const
{
    if (!m_model)
        return false;
    return m_model->is_open();
}

int PoseModelBase::close()
{
    const int status = m_model ? m_model->close() : 0;
    m_model.reset();
    m_model_input_info.reset();
    m_model_output_info.reset();
    m_model_metadata.reset();
    m_inference_metadata.reset();
    return status;
}

KeyValueStore::ConstPtr PoseModelBase::get_model_metadata() const
{
    return m_model_metadata;
}

KeyValueStore::ConstPtr PoseModelBase::get_inference_metadata() const
{
    return m_inference_metadata;
}

int PoseModelBase::do_inference(InferenceInOutData::Ptr inout_data)
{
    // just dispatch to the inner model
    if (!m_model)
        return -1;
    const int status = m_model->do_inference(inout_data);
#ifdef RDX_ENABLE_PERF_PROFILE
    // Anchor backend timings at primary completion, before any companion graph.
    if (status == 0 && inout_data) {
        const auto data = inout_data->get_any_data("_rdx_perf_breakdown");
        if (const auto *times = std::any_cast<std::array<int64_t, 3>>(data.get())) {
            const int64_t unpack_start = ::redoxi_works::perf::PerfProfiler::now_ns() - (*times)[2];
            const int64_t bpu_start = unpack_start - (*times)[1];
            RDX_PERF_EVENT_EXPLICIT("det_rdk_pack_input", bpu_start - (*times)[0], (*times)[0]);
            RDX_PERF_EVENT_EXPLICIT("det_rdk_bpu_wait", bpu_start, (*times)[1]);
            RDX_PERF_EVENT_EXPLICIT("det_rdk_unpack_output", unpack_start, (*times)[2]);
        }
    }
#endif
    return status;
}

std::tuple<std::array<int64_t, 4>, inference::TensorFormat> PoseModelBase::get_model_input_shape() const
{
    std::array<int64_t, 4> shape{0, 0, 0, 0};
    auto shape_vec = m_model_input_info->get_shape();
    if (shape_vec.size() != 4) {
        RDX_RAISE_ERROR("[f={}()] Invalid input tensor shape: expected 4 dimensions, got {}", __func__, shape_vec.size());
    }
    std::copy(shape_vec.begin(), shape_vec.end(), shape.begin());
    return std::make_tuple(shape, m_model_input_info->get_tensor_format());
}

std::string PoseModelBase::get_model_input_dtype() const
{
    return m_model_input_info->get_dtype_str();
}

} // namespace redoxi_works::inference::pose
