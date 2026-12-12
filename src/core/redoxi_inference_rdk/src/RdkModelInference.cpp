#include <redoxi_inference_rdk/RdkModelInference.hpp>
#include <hobot/dnn/hb_dnn.h>
#include <pluginlib/class_list_macros.hpp>
#include <any>
#include <array>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>

namespace redoxi_works::inference::rdk
{
namespace
{
void check(int code, const char *operation)
{
    if (code) throw std::runtime_error(std::string("RDK ") + operation + " failed: " + std::to_string(code));
}

class RuntimeMetadata : public defaults::DefaultKeyValueStore
{
  public:
    RuntimeMetadata()
    {
        register_key({"runtime_version", "string", "DNN runtime version"}, &dnn);
        register_key({"ucp_version", "string", "UCP runtime version"}, &ucp);
        register_key({"soc", "string", "Runtime SoC name"}, &soc);
        register_key({"execution", "string", "Selected accelerator"}, &execution);
    }
    std::string dnn = hbDNNGetVersion(), ucp = hbUCPGetVersion(), soc = hbUCPGetSocName(), execution = "BPU";
};

struct ModelState
{
    hbDNNPackedHandle_t pack = nullptr;
    hbDNNHandle_t model = nullptr;
    std::vector<hbDNNTensorProperties> input_properties, output_properties;
    std::vector<std::shared_ptr<RdkModelPortInfo>> inputs, outputs;
    std::shared_ptr<RdkModelConfig> config;
    std::shared_ptr<RuntimeMetadata> runtime;
    int timeout_ms = rdk_config::DefaultTaskTimeoutMs;
    ~ModelState() { if (pack) hbDNNRelease(pack); }
};

struct NativeBuffers
{
    std::vector<hbDNNTensor> tensors;
    ~NativeBuffers()
    {
        for (auto &tensor : tensors) if (tensor.sysMem.virAddr) hbUCPFree(&tensor.sysMem);
    }
    void allocate(const std::vector<hbDNNTensorProperties> &properties)
    {
        tensors.resize(properties.size());
        for (size_t i = 0; i < properties.size(); ++i) {
            tensors[i].properties = properties[i];
            check(hbUCPMallocCached(&tensors[i].sysMem, properties[i].alignedByteSize, 0), "allocate tensor");
        }
    }
};

struct Task
{
    hbUCPTaskHandle_t handle = nullptr;
    bool submitted = false, completed = false;
    ~Task()
    {
        // SDK examples use zero for an unlimited wait. Drain before releasing request buffers.
        if (handle) {
            if (submitted && !completed) hbUCPWaitTaskDone(handle, 0);
            hbUCPReleaseTask(handle);
        }
    }
};

RdkTensorDescriptor describe(const hbDNNTensorProperties &p, std::string name, size_t index,
                             bool input, TensorFormat format)
{
    RdkTensorDescriptor result;
    if (p.validShape.numDimensions < 1 || p.validShape.numDimensions > HB_DNN_TENSOR_MAX_DIMENSIONS || p.alignedByteSize <= 0)
        throw std::invalid_argument("RDK requires nonempty static feature-map tensors");
    result.name = std::move(name);
    result.index = index;
    result.is_input = input;
    result.format = format;
    result.shape.assign(p.validShape.dimensionSize, p.validShape.dimensionSize + p.validShape.numDimensions);
    for (int i = 0; i < p.validShape.numDimensions; ++i) {
        if (p.stride[i] <= 0) throw std::invalid_argument("RDK requires positive byte strides");
        result.byte_strides.push_back(static_cast<size_t>(p.stride[i]));
    }
    result.byte_size = static_cast<size_t>(p.alignedByteSize);
    if (p.tensorType == HB_DNN_TENSOR_TYPE_F32) result.native_type = NativeType::Float32;
    else if (p.tensorType == HB_DNN_TENSOR_TYPE_S8) result.native_type = NativeType::Int8;
    else if (p.tensorType == HB_DNN_TENSOR_TYPE_U8) result.native_type = NativeType::UInt8;
    else throw std::invalid_argument("Unsupported RDK boundary tensor dtype: " + std::to_string(p.tensorType));
    if (p.quantiType == SCALE) {
        if (p.scale.scaleLen <= 0 || !p.scale.scaleData || p.scale.zeroPointLen < 0 ||
            (p.scale.zeroPointLen && !p.scale.zeroPointData))
            throw std::invalid_argument("Missing RDK quantization metadata");
        result.scales.assign(p.scale.scaleData, p.scale.scaleData + p.scale.scaleLen);
        if (p.scale.zeroPointLen)
            result.zero_points.assign(p.scale.zeroPointData, p.scale.zeroPointData + p.scale.zeroPointLen);
        result.quantize_axis = p.quantizeAxis;
    } else if (p.quantiType != NONE) throw std::invalid_argument("Unsupported RDK quantization scheme");
    return result;
}

template <typename Map>
auto find_port(const Map &ports, const std::string &name) -> typename Map::mapped_type
{
    auto it = ports.find(name);
    return it == ports.end() ? nullptr : it->second;
}
} // namespace

RdkModelConfig::RdkModelConfig()
{
    register_key({common_config_keys::ModelPath, "string", "Path to an S100 HBM pack"}, &m_path);
    register_key({common_config_keys::DeviceType, "string", "Must be rdk"}, &m_device);
    register_key({common_config_keys::DeviceIndex, "int64", "Physical device index; only zero is supported"}, &m_device_index);
    register_key({rdk_config::ModelName, "string", "Name within HBM pack; empty selects a single-model pack"}, &m_model_name);
    register_key({rdk_config::TaskTimeoutMs, "int64", "Positive inference wait timeout in milliseconds"}, &m_timeout_ms);
    register_key({rdk_config::TensorFormat, "string", "Logical feature-map interpretation: nchw or nhwc"}, &m_format);
}

struct RdkModelInference::Impl
{
    mutable std::mutex mutex;
    std::shared_ptr<ModelState> state;
};

struct RdkInferenceInOutData::Impl
{
    std::shared_ptr<ModelState> state;
    RedoxiModelInference *owner = nullptr;
    NativeBuffers inputs, outputs;
    std::map<std::string, std::shared_ptr<RdkPortData>> input_data, output_data;
    std::map<std::string, std::shared_ptr<std::any>> attachments;
};

RdkInferenceInOutData::RdkInferenceInOutData() : m_impl(std::make_unique<Impl>()) {}
RdkInferenceInOutData::~RdkInferenceInOutData() = default;
ModelPortInfo::ConstPtr RdkInferenceInOutData::get_input_port_info(const std::string &name) const
{ auto port = find_port(m_impl->input_data, name); return port ? port->get_port_info() : nullptr; }
ModelPortInfo::ConstPtr RdkInferenceInOutData::get_output_port_info(const std::string &name) const
{ auto port = find_port(m_impl->output_data, name); return port ? port->get_port_info() : nullptr; }
ModelPortData::Ptr RdkInferenceInOutData::get_input_port_data(const std::string &name)
{ return find_port(m_impl->input_data, name); }
ModelPortData::Ptr RdkInferenceInOutData::get_output_port_data(const std::string &name)
{ return find_port(m_impl->output_data, name); }
RedoxiModelInference *RdkInferenceInOutData::get_owner() { return m_impl->owner; }
const RedoxiModelInference *RdkInferenceInOutData::get_owner() const { return m_impl->owner; }
void RdkInferenceInOutData::set_any_data(const std::string &key, std::shared_ptr<std::any> value)
{ m_impl->attachments[key] = std::move(value); }
bool RdkInferenceInOutData::remove_any_data(const std::string &key) { return m_impl->attachments.erase(key) > 0; }
std::shared_ptr<std::any> RdkInferenceInOutData::get_any_data(const std::string &key) const
{ return find_port(m_impl->attachments, key); }
std::map<std::string, std::shared_ptr<std::any>> RdkInferenceInOutData::get_any_data() const { return m_impl->attachments; }

RdkModelInference::RdkModelInference() : m_impl(std::make_unique<Impl>()) {}
RdkModelInference::~RdkModelInference() = default;
KeyValueStore::Ptr RdkModelInference::create_init_params() { return std::make_shared<RdkModelConfig>(); }
bool RdkModelInference::is_open() const
{ std::lock_guard<std::mutex> lock(m_impl->mutex); return static_cast<bool>(m_impl->state); }
int RdkModelInference::close()
{ std::lock_guard<std::mutex> lock(m_impl->mutex); m_impl->state.reset(); return 0; }
KeyValueStore::ConstPtr RdkModelInference::get_model_metadata() const
{ std::lock_guard<std::mutex> lock(m_impl->mutex); return m_impl->state ? m_impl->state->config : nullptr; }
KeyValueStore::ConstPtr RdkModelInference::get_inference_metadata() const
{ std::lock_guard<std::mutex> lock(m_impl->mutex); return m_impl->state ? m_impl->state->runtime : nullptr; }
ModelPortInfo::ConstPtrMap RdkModelInference::get_input_port_infos() const
{
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    ModelPortInfo::ConstPtrMap result;
    if (m_impl->state) for (const auto &info : m_impl->state->inputs) result.emplace(info->get_name(), info);
    return result;
}
ModelPortInfo::ConstPtrMap RdkModelInference::get_output_port_infos() const
{
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    ModelPortInfo::ConstPtrMap result;
    if (m_impl->state) for (const auto &info : m_impl->state->outputs) result.emplace(info->get_name(), info);
    return result;
}

int RdkModelInference::open(KeyValueStore::Ptr parameters)
{
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    m_impl->state.reset();
    if (!parameters) throw std::invalid_argument("RDK configuration is null");
    auto state = std::make_shared<ModelState>();
    state->config = std::make_shared<RdkModelConfig>();
    // Copy values individually: DefaultKeyValueStore contains pointers to its own members.
    for (const auto &key : parameters->get_all_keys()) {
        if (!state->config->has_key(key.name)) {
            throw std::invalid_argument("Unknown RDK configuration field: " + key.name);
        }
        int status = -1;
        if (key.dtype == "string") {
            std::string value;
            if (parameters->get_string(&value, key.name) == 0) {
                status = state->config->set_string(key.name, value);
            }
        } else if (key.dtype == "int64") {
            int64_t value = 0;
            if (parameters->get_int(&value, key.name) == 0) {
                status = state->config->set_int(key.name, value);
            }
        }
        if (status != 0) {
            throw std::invalid_argument("Invalid type for RDK configuration field: " + key.name);
        }
    }
    std::string path, device, model_name, format;
    int64_t index = 0, timeout = 0;
    state->config->get_string(&path, common_config_keys::ModelPath);
    state->config->get_string(&device, common_config_keys::DeviceType);
    state->config->get_string(&model_name, rdk_config::ModelName);
    state->config->get_string(&format, rdk_config::TensorFormat);
    state->config->get_int(&index, common_config_keys::DeviceIndex);
    state->config->get_int(&timeout, rdk_config::TaskTimeoutMs);
    if (device != common_device_types::RDK) {
        throw std::invalid_argument("RDK device_type must be 'rdk'");
    }
    if (index != 0) {
        throw std::invalid_argument("RDK device_index must be 0");
    }
    if (timeout < 1 || timeout > std::numeric_limits<int32_t>::max()) {
        throw std::invalid_argument("RDK task_timeout_ms must be in [1, 2147483647]");
    }
    if (format != "nchw" && format != "nhwc") {
        throw std::invalid_argument("RDK tensor_format must be 'nchw' or 'nhwc'");
    }
    if (std::filesystem::path(path).extension() != ".hbm" || !std::filesystem::is_regular_file(path)) {
        throw std::invalid_argument("RDK model_path must identify an existing .hbm file");
    }
    state->timeout_ms = static_cast<int>(timeout);
    const char *filename = path.c_str();
    check(hbDNNInitializeFromFiles(&state->pack, &filename, 1), "load HBM");
    const char **names = nullptr;
    int count = 0;
    check(hbDNNGetModelNameList(&names, &count, state->pack), "list models");
    if (model_name.empty()) {
        if (count != 1) throw std::invalid_argument("Set model_name for a multi-model HBM pack");
        model_name = names[0];
    }
    bool found = false;
    for (int i = 0; i < count; ++i) found = found || model_name == names[i];
    if (!found) throw std::invalid_argument("RDK model_name is absent from HBM pack: " + model_name);
    check(hbDNNGetModelHandle(&state->model, state->pack, model_name.c_str()), "select model");
    state->config->set_string(rdk_config::ModelName, model_name);
    auto enumerate = [&](bool input) {
        int port_count = 0;
        check(input ? hbDNNGetInputCount(&port_count, state->model) : hbDNNGetOutputCount(&port_count, state->model), "count ports");
        if (port_count < 1) throw std::invalid_argument("RDK model has no input or output tensors");
        auto &properties = input ? state->input_properties : state->output_properties;
        auto &infos = input ? state->inputs : state->outputs;
        properties.resize(port_count);
        std::map<std::string, bool> seen;
        for (int i = 0; i < port_count; ++i) {
            const char *name = nullptr;
            check(input ? hbDNNGetInputName(&name, state->model, i) : hbDNNGetOutputName(&name, state->model, i), "get port name");
            check(input ? hbDNNGetInputTensorProperties(&properties[i], state->model, i) :
                          hbDNNGetOutputTensorProperties(&properties[i], state->model, i), "get port properties");
            if (!name || !seen.emplace(name, true).second) throw std::invalid_argument("RDK port names must be unique");
            infos.push_back(std::make_shared<RdkModelPortInfo>(describe(properties[i], name, i, input,
                format == "nchw" ? TensorFormat::NCHW : TensorFormat::NHWC)));
        }
    };
    enumerate(true);
    enumerate(false);
    state->runtime = std::make_shared<RuntimeMetadata>();
    std::cout << "RDK HBM backend: " << state->runtime->dnn << "; model=" << model_name
              << "; task_timeout_ms=" << state->timeout_ms << "; tensor_format=" << format
              << "; inputs=" << state->inputs.size() << "; outputs=" << state->outputs.size() << "; execution=BPU\n";
    m_impl->state = std::move(state);
    return 0;
}

InferenceInOutData::Ptr RdkModelInference::create_inference_inout_data()
{
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    if (!m_impl->state) throw std::logic_error("RDK model is closed");
    auto request = std::make_shared<RdkInferenceInOutData>();
    auto &data = *request->m_impl;
    data.state = m_impl->state;
    data.owner = this;
    data.inputs.allocate(data.state->input_properties);
    data.outputs.allocate(data.state->output_properties);
    for (const auto &info : data.state->inputs) data.input_data.emplace(info->get_name(), std::make_shared<RdkPortData>(info));
    for (const auto &info : data.state->outputs) data.output_data.emplace(info->get_name(), std::make_shared<RdkPortData>(info));
#ifdef RDX_ENABLE_PERF_PROFILE
    request->set_any_data("_rdx_perf_breakdown", std::make_shared<std::any>(std::array<int64_t, 3>{0, 0, 0}));
#endif
    return request;
}

int RdkModelInference::do_inference(InferenceInOutData::Ptr request)
{
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    auto data = std::dynamic_pointer_cast<RdkInferenceInOutData>(request);
    if (!m_impl->state || !data || data->m_impl->owner != this || data->m_impl->state != m_impl->state)
        throw std::invalid_argument("RDK request belongs to another model or a closed generation");
    auto &io = *data->m_impl;
    for (const auto &entry : io.output_data) entry.second->invalidate();
#ifdef RDX_ENABLE_PERF_PROFILE
    const auto _rdx_t0 = std::chrono::steady_clock::now();
#endif
    for (const auto &info : io.state->inputs) {
        auto &tensor = io.inputs.tensors[info->native_descriptor().index];
        io.input_data.at(info->get_name())->copy_to_native(tensor.sysMem.virAddr, tensor.properties.alignedByteSize);
        check(hbUCPMemFlush(&tensor.sysMem, HB_SYS_MEM_CACHE_CLEAN), "clean input cache");
    }
#ifdef RDX_ENABLE_PERF_PROFILE
    const auto _rdx_t1 = std::chrono::steady_clock::now();
#endif
    Task task;
    check(hbDNNInferV2(&task.handle, io.outputs.tensors.data(), io.inputs.tensors.data(), io.state->model), "create task");
    hbUCPSchedParam scheduling;
    HB_UCP_INITIALIZE_SCHED_PARAM(&scheduling);
    scheduling.backend = HB_UCP_BPU_CORE_ANY;
    check(hbUCPSubmitTask(task.handle, &scheduling), "submit task");
    task.submitted = true;
    check(hbUCPWaitTaskDone(task.handle, io.state->timeout_ms), "wait for task");
    task.completed = true;
    // Release before reading outputs, but retain RAII ownership if release reports failure.
    check(hbUCPReleaseTask(task.handle), "release task");
    task.handle = nullptr;
#ifdef RDX_ENABLE_PERF_PROFILE
    const auto _rdx_t2 = std::chrono::steady_clock::now();
#endif
    try {
        for (const auto &info : io.state->outputs) {
            auto &tensor = io.outputs.tensors[info->native_descriptor().index];
            check(hbUCPMemFlush(&tensor.sysMem, HB_SYS_MEM_CACHE_INVALIDATE), "invalidate output cache");
            io.output_data.at(info->get_name())->copy_from_native(tensor.sysMem.virAddr, tensor.properties.alignedByteSize);
        }
    } catch (...) {
        for (const auto &entry : io.output_data) entry.second->invalidate();
        throw;
    }
#ifdef RDX_ENABLE_PERF_PROFILE
    const auto _rdx_t3 = std::chrono::steady_clock::now();
    auto perf_any = data->get_any_data("_rdx_perf_breakdown");
    if (!perf_any) {
        perf_any = std::make_shared<std::any>(std::array<int64_t, 3>{0, 0, 0});
        data->set_any_data("_rdx_perf_breakdown", perf_any);
    }
    if (auto *arr = std::any_cast<std::array<int64_t, 3>>(perf_any.get())) {
        (*arr)[0] = std::chrono::duration_cast<std::chrono::nanoseconds>(_rdx_t1 - _rdx_t0).count();
        (*arr)[1] = std::chrono::duration_cast<std::chrono::nanoseconds>(_rdx_t2 - _rdx_t1).count();
        (*arr)[2] = std::chrono::duration_cast<std::chrono::nanoseconds>(_rdx_t3 - _rdx_t2).count();
    }
#endif
    return 0;
}
} // namespace redoxi_works::inference::rdk

PLUGINLIB_EXPORT_CLASS(redoxi_works::inference::rdk::RdkModelInference, redoxi_works::inference::RedoxiModelInference)
PLUGINLIB_EXPORT_CLASS(redoxi_works::inference::rdk::RdkModelConfig, redoxi_works::inference::KeyValueStore)
PLUGINLIB_EXPORT_CLASS(redoxi_works::inference::rdk::RdkModelPortInfo, redoxi_works::inference::ModelPortInfo)
PLUGINLIB_EXPORT_CLASS(redoxi_works::inference::rdk::RdkPortData, redoxi_works::inference::ModelPortData)
PLUGINLIB_EXPORT_CLASS(redoxi_works::inference::rdk::RdkInferenceInOutData, redoxi_works::inference::InferenceInOutData)
