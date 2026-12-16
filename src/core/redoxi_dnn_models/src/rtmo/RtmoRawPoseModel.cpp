#include <redoxi_dnn_models/_pch.hpp>
#include <redoxi_dnn_models/rtmo/RtmoRawPoseModel.hpp>
#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <algorithm>
#include <any>
#include <array>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <stdexcept>

namespace redoxi_works::inference::rtmo
{
namespace
{
using IO = InferenceInOutData::Ptr;
using Backend = std::shared_ptr<RedoxiModelInference>;
using Shape = std::vector<int64_t>;
using Shapes = std::map<std::string, Shape>;
constexpr int Side = 640;
constexpr int64_t Batch = 8, PoseWidth = 256, JointCount = 17, FeatureWidth = 128;
constexpr auto MixedStateKey = "rtmo_mixed_state";
constexpr std::array<const char *, 4> Artifacts{"lookup.onnx", "selector.onnx", "dcc.hbm", "finish.onnx"};
const Shapes Decoded{{"dets", {1, -1, 5}}, {"keypoints", {1, -1, JointCount, 3}}};
const Shapes Selected{{"dets", {1, -1, 5}}, {"pose", {1, -1, PoseWidth}}, {"vis", {1, -1, JointCount}},
                      {"prior", {1, -1, 2}}, {"bins_x", {1, -1, 192}}, {"bins_y", {1, -1, 256}}};
const Shapes FinishInputs{{"features", {1, -1, JointCount, FeatureWidth}}, {"boxes", {1, -1, 5}},
                          {"vis", {1, -1, JointCount}}, {"prior", {1, -1, 2}},
                          {"bins_x", {1, -1, 192}}, {"bins_y", {1, -1, 256}}};
const Shape DccInput{1, Batch, 1, PoseWidth};
const Shape DccOutput{1, Batch, JointCount, FeatureWidth};

std::string sha256(const std::string &path)
{
    std::ifstream input(path, std::ios::binary);
    if (!input) throw std::invalid_argument("Cannot read RTMO artifact " + path);
    std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> context(EVP_MD_CTX_new(), EVP_MD_CTX_free);
    if (!context || EVP_DigestInit_ex(context.get(), EVP_sha256(), nullptr) != 1)
        throw std::runtime_error("Cannot initialize SHA-256");
    std::array<char, 65536> buffer;
    while (input.read(buffer.data(), buffer.size()) || input.gcount()) {
        if (EVP_DigestUpdate(context.get(), buffer.data(), input.gcount()) != 1)
            throw std::runtime_error("SHA-256 update failed");
    }
    if (!input.eof()) throw std::runtime_error("Error reading RTMO artifact " + path);
    std::array<unsigned char, EVP_MAX_MD_SIZE> digest;
    unsigned int size = 0;
    if (EVP_DigestFinal_ex(context.get(), digest.data(), &size) != 1)
        throw std::runtime_error("SHA-256 finalization failed");
    std::ostringstream value;
    value << std::hex << std::setfill('0');
    for (size_t i = 0; i < size; ++i) value << std::setw(2) << static_cast<int>(digest[i]);
    return value.str();
}

void verify_manifest(const pose::PoseModelConfig &config)
{
    const auto path = config.model_path() + ".rtmo.json";
    std::ifstream stream(path);
    if (!stream) throw std::invalid_argument("Missing RTMO manifest " + path);
    const auto manifest = nlohmann::json::parse(stream);
    if (manifest.at("schema_version") != 2) throw std::invalid_argument("Unsupported RTMO schema_version");
    if (manifest.at("variant") != "s") throw std::invalid_argument("Expected RTMO-s variant");
    const nlohmann::json input{{"layout", "nchw"}, {"color", "rgb"}, {"scale", 1.0},
                               {"resize", "bilinear"}, {"shape", {1, 3, Side, Side}}};
    if (manifest.at("input") != input) throw std::invalid_argument("Incompatible RTMO manifest input");
    nlohmann::json heads;
    for (int stride : {16, 32}) {
        const auto grid = Side / stride;
        for (auto [role, width] : {std::pair{"person", 1}, {"box", 4}, {"visibility", 17}, {"pose", int(PoseWidth)}})
            heads[role + std::string("_") + std::to_string(stride)] = {1, width, grid, grid};
    }
    if (manifest.at("heads") != heads) throw std::invalid_argument("Incompatible RTMO manifest heads");
    const auto valid_digest = [](const std::string &s) {
        return s.size() == 64 && s.find_first_not_of("0123456789abcdef") == std::string::npos;
    };
    if (!valid_digest(manifest.at("source_sha256").get<std::string>()))
        throw std::invalid_argument("Invalid RTMO source_sha256");
    if (manifest.at("primary_sha256") != sha256(config.model_path()))
        throw std::invalid_argument("RTMO primary digest mismatch");

    const auto &artifacts = manifest.at("artifacts");
    const auto root = std::filesystem::path(config.model_path()).parent_path();
    for (const std::string name : Artifacts) {
        const auto expected = artifacts.at(name).get<std::string>();
        if (!valid_digest(expected)) throw std::invalid_argument("Invalid RTMO digest for " + name);
        const bool selected = config.rtmo_mode() == "bpu_lookup" ? name == "lookup.onnx" : name != "lookup.onnx";
        if (selected && sha256((root / name).string()) != expected)
            throw std::invalid_argument("RTMO digest mismatch for " + name);
    }
}

void check_ports(const ModelPortInfo::ConstPtrMap &ports, const Shapes &expected, const std::string &stage)
{
    if (ports.size() != expected.size()) throw std::invalid_argument(stage + " port count mismatch");
    for (const auto &[name, shape] : expected) {
        const auto it = ports.find(name);
        if (it == ports.end() || !it->second || it->second->get_dtype_str() != "float32" ||
            it->second->get_tensor_format() != TensorFormat::NCHW || it->second->get_shape() != shape)
            throw std::invalid_argument(stage + " invalid float32 port " + name);
    }
}

IO make_request(const Backend &model)
{
    auto request = model->create_inference_inout_data();
    if (!request) throw std::runtime_error("Cannot create RTMO stage request");
    return request;
}

const float *read_output(const IO &io, const std::string &name, const Shape &shape)
{
    const auto data = io->get_output_port_data(name);
    const float *values = nullptr;
    if (!data || data->get_shape() != shape || data->get_tensor_data(&values) || !values)
        throw std::runtime_error("Invalid RTMO output " + name);
    return values;
}

void set_input(const IO &io, const std::string &name, const float *values, const Shape &shape)
{
    const auto data = io->get_input_port_data(name);
    if (!data || data->set_tensor_data(values, shape))
        throw std::runtime_error("Cannot bind RTMO input " + name);
}

int64_t row_count(const IO &io)
{
    const auto data = io->get_output_port_data("dets");
    const auto shape = data ? data->get_shape() : Shape{};
    // Even an empty frame has the sentinel produced by the pinned TopK graph.
    if (shape.size() != 3 || shape[0] != 1 || shape[1] < 1 || shape[1] > 50 || shape[2] != 5)
        throw std::runtime_error("Invalid RTMO dets row count");
    return shape[1];
}

/** @brief Per-request mixed decoder storage owned by the finish request. */
struct MixedRequest {
    IO selector, dcc;
    std::vector<float> features;
};

void project_pose(const Backend &model, MixedRequest &state, int64_t count)
{
    RDX_PERF_SCOPE("rtmo_dcc");
    constexpr int64_t width = JointCount * FeatureWidth;
    state.features.resize(count * width);
    const auto *poses = read_output(state.selector, "pose", {1, count, PoseWidth});
    std::array<float, Batch * PoseWidth> padded;
    for (int64_t offset = 0; offset < count; offset += Batch) {
        const auto length = std::min(Batch, count - offset);
        const auto *input = poses + offset * PoseWidth;
        if (length < Batch) {
            // Repeat the last real row to fill the static BPU batch, then discard the extra outputs.
            for (int64_t i = 0; i < Batch; ++i)
                std::copy_n(input + std::min(i, length - 1) * PoseWidth, PoseWidth, padded.data() + i * PoseWidth);
            input = padded.data();
        }
        set_input(state.dcc, "pose", input, DccInput);
        if (model->do_inference(state.dcc)) throw std::runtime_error("DCC inference failed");
        const auto *features = read_output(state.dcc, "features", DccOutput);
        std::copy_n(features, length * width, state.features.data() + offset * width);
    }
}

void bind_finish(const MixedRequest &state, const IO &finish, int64_t count)
{
    for (const auto &[name, declared] : FinishInputs) {
        auto shape = declared;
        shape[1] = count;
        const auto *data = name == "features" ? state.features.data() :
            read_output(state.selector, name == "boxes" ? "dets" : name, shape);
        set_input(finish, name, data, shape);
    }
}
} // namespace

std::vector<ModelPortInfo::ConstPtr> ordered_heads(cv::Size size, const ModelPortInfo::ConstPtrMap &ports)
{
    if (ports.size() != 8 || size.width != size.height || (size.width != 416 && size.width != 640))
        throw std::invalid_argument("Expected RTMO square input and eight feature maps");
    std::vector<ModelPortInfo::ConstPtr> result(8);
    for (const auto &[name, port] : ports) {
        if (!port || port->get_dtype_str() != "float32" || port->get_tensor_format() != TensorFormat::NCHW)
            throw std::invalid_argument("RTMO requires float32 NCHW feature map " + name);
        const auto shape = port->get_shape();
        if (shape.size() != 4 || shape[0] != 1 || shape[2] != shape[3] ||
            (shape[2] != size.width / 16 && shape[2] != size.width / 32))
            throw std::invalid_argument("Invalid static RTMO feature map " + name);
        size_t role = 0;
        switch (shape[1]) {
        case 1: role = 0; break;
        case 4: role = 1; break;
        case 17: role = 2; break;
        default:
            if (size.width == 416 ? shape[1] != 192 :
                (shape[1] != PoseWidth && shape[1] != 384 && shape[1] != 512))
                throw std::invalid_argument("Unsupported RTMO channel count on " + name);
            role = 3;
        }
        auto &slot = result[(shape[2] == size.width / 16 ? 0 : 4) + role];
        if (slot) throw std::invalid_argument("Duplicate RTMO feature role on " + name);
        slot = port;
    }
    if (result[3]->get_shape()[1] != result[7]->get_shape()[1])
        throw std::invalid_argument("Mixed RTMO pose vector widths");
    return result;
}

void RtmoRawPoseModel::validate_model_config(const InitConfig_t &config) const
{
    if (config.rtmo_mode() != "bpu_lookup" && config.rtmo_mode() != "bpu_mixed")
        throw std::invalid_argument("Raw RTMO requires rtmo_mode=bpu_lookup or bpu_mixed");
    if (config.device_type() != common_device_types::RDK)
        throw std::invalid_argument("RTMO board rtmo_mode requires device_type=rdk");
    if (config.rdk && config.rdk->tensor_format != "nchw")
        throw std::invalid_argument("RTMO requires rdk.tensor_format=nchw");
}

void RtmoRawPoseModel::validate_output_ports(ModelPortInfo::ConstPtr input,
                                            const ModelPortInfo::ConstPtrMap &outputs) const
{
    if (input_side(input, false) != Side || ordered_heads({Side, Side}, outputs)[3]->get_shape()[1] != PoseWidth)
        throw std::invalid_argument("RTMO-s requires a 640-square primary and 256-channel pose heads");
}

RtmoRawPoseModel::InitConfig_t RtmoRawPoseModel::stage_config(const InitConfig_t &config,
                                                             const std::string &artifact)
{
    if (std::find(Artifacts.begin(), Artifacts.end(), artifact) == Artifacts.end())
        throw std::invalid_argument("Unknown RTMO artifact " + artifact);
    InitConfig_t stage;
    const auto path = std::filesystem::path(config.model_path()).parent_path() / artifact;
    stage.set_string(common_config_keys::ModelPath, path.string());
    if (artifact == "dcc.hbm") {
        stage.set_string(common_config_keys::DeviceType, common_device_types::RDK);
        if (config.rdk) {
            stage.rdk.emplace();
            stage.rdk->task_timeout_ms = config.rdk->task_timeout_ms;
        }
    }
    return stage;
}

int RtmoRawPoseModel::open(KeyValueStore::Ptr params)
{
    const auto config = std::dynamic_pointer_cast<InitConfig_t>(params);
    if (!config) throw std::invalid_argument("Expected RTMO PoseModelConfig");
    config->validate();
    validate_model_config(*config);
    verify_manifest(*config);

    Backend decoder, selector, dcc;
    std::vector<ModelPortInfo::ConstPtr> inputs;
    try {
        const auto load = [&](const std::string &name) { return open_backend(stage_config(*config, name)); };
        if (config->rtmo_mode() == "bpu_mixed") {
            // Keep the small selector on the calling thread. A second CPU
            // worker pool competes with the finish graph on the S100P.
            selector = open_backend(stage_config(*config, "selector.onnx"), 1);
            check_ports(selector->get_output_port_infos(), Selected, "selector");
            dcc = load("dcc.hbm");
            check_ports(dcc->get_input_port_infos(), {{"pose", DccInput}}, "DCC input");
            check_ports(dcc->get_output_port_infos(), {{"features", DccOutput}}, "DCC output");
            decoder = load("finish.onnx");
            check_ports(decoder->get_input_port_infos(), FinishInputs, "finish");
        } else {
            decoder = load("lookup.onnx");
        }
        inputs = ordered_heads({Side, Side}, (selector ? selector : decoder)->get_input_port_infos());
        if (inputs[3]->get_shape()[1] != PoseWidth)
            throw std::invalid_argument("RTMO-s decoder requires 256-channel pose heads");
        check_ports(decoder->get_output_port_infos(), Decoded, "decoder");
    } catch (const std::exception &error) {
        throw std::runtime_error(std::string("RTMO decoder open: ") + error.what());
    }

    // PoseModelBase::open closes the previous generation only once the primary validates.
    PoseModelBase::open(params);
    const auto outputs = ordered_heads({Side, Side}, get_output_port_infos());
    for (size_t i = 0; i < outputs.size(); ++i)
        m_bindings.push_back({outputs[i]->get_name(), inputs[i]->get_name(), inputs[i]->get_shape()});
    m_selector = std::move(selector);
    m_dcc = std::move(dcc);
    m_decoder = std::move(decoder);
    return 0;
}

bool RtmoRawPoseModel::is_open() const
{
    return PoseModelBase::is_open() && m_decoder && m_decoder->is_open() &&
        ((!m_selector && !m_dcc) || (m_selector && m_selector->is_open() && m_dcc && m_dcc->is_open()));
}

int RtmoRawPoseModel::close()
{
    m_bindings.clear();
    int status = 0;
    for (auto *stage : {&m_decoder, &m_dcc, &m_selector}) {
        if (*stage) {
            const auto result = (*stage)->close();
            if (!status) status = result;
            stage->reset();
        }
    }
    const auto primary = PoseModelBase::close();
    return primary ? primary : status;
}

void RtmoRawPoseModel::run_decoder(const IO &primary, IO &decoder) const
{
    MixedRequest *mixed = nullptr;
    {
        RDX_PERF_SCOPE("rtmo_transfer");
        if (!decoder) {
            auto request = make_request(m_decoder);
            if (m_selector) {
                MixedRequest state{make_request(m_selector), make_request(m_dcc), {}};
                request->set_any_data(MixedStateKey, std::make_shared<std::any>(std::move(state)));
            }
            decoder = std::move(request);
        }
        if (m_selector) {
            mixed = std::any_cast<MixedRequest>(decoder->get_any_data(MixedStateKey).get());
            if (!mixed) throw std::runtime_error("Missing mixed RTMO request");
        }
        const auto &target = mixed ? mixed->selector : decoder;
        for (const auto &[out, in, shape] : m_bindings) {
            set_input(target, in, read_output(primary, out, shape), shape);
        }
    }

    RDX_PERF_SCOPE("rtmo_decoder");
    int64_t count;
    if (mixed) {
        {
            RDX_PERF_SCOPE("rtmo_selector");
            if (m_selector->do_inference(mixed->selector)) throw std::runtime_error("selector inference failed");
        }
        count = row_count(mixed->selector);
        project_pose(m_dcc, *mixed, count);
        RDX_PERF_SCOPE("rtmo_finish");
        bind_finish(*mixed, decoder, count);
        if (m_decoder->do_inference(decoder)) throw std::runtime_error("finish inference failed");
    } else {
        if (m_decoder->do_inference(decoder)) throw std::runtime_error("lookup inference failed");
        count = row_count(decoder);
    }
    read_output(decoder, "dets", {1, count, 5});
    read_output(decoder, "keypoints", {1, count, JointCount, 3});
}
} // namespace redoxi_works::inference::rtmo
