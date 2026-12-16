#include <redoxi_dnn_models/_pch.hpp>
#include <redoxi_dnn_models/rtmo/RtmoRawPoseModel.hpp>
#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace redoxi_works::inference::rtmo
{
namespace
{
struct Variant {
    const char *name;
    int side;
    int width;
};

constexpr Variant variants[] = {{"t", 416, 192}, {"s", 640, 256}, {"m", 640, 384}, {"l", 640, 512}};
constexpr const char *roles[] = {"person", "box", "visibility", "pose"};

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

std::array<int, 4> channels(int pose_width)
{
    return {1, 4, 17, pose_width};
}

Variant verify_pair(const pose::PoseModelConfig &config)
{
    const auto path = config.model_path() + ".rtmo.json";
    std::ifstream stream(path);
    if (!stream) throw std::invalid_argument("Missing RTMO manifest " + path);
    const auto manifest = nlohmann::json::parse(stream);
    if (manifest.at("schema_version") != 1) throw std::invalid_argument("Unsupported RTMO schema_version");
    const auto source = manifest.at("source_sha256").get<std::string>();
    if (source.size() != 64 || source.find_first_not_of("0123456789abcdef") != std::string::npos)
        throw std::invalid_argument("Invalid RTMO source_sha256");
    const auto it = std::find_if(std::begin(variants), std::end(variants), [&](const Variant &v) {
        return manifest.at("variant") == v.name;
    });
    if (it == std::end(variants) || (config.device_type() == common_device_types::RDK && it->width != 256))
        throw std::invalid_argument("Unsupported RTMO variant");
    const auto &v = *it;
    const nlohmann::json input{{"layout", "nchw"}, {"color", "rgb"}, {"scale", 1.0},
                               {"resize", "bilinear"}, {"shape", {1, 3, v.side, v.side}}};
    if (manifest.at("input") != input) throw std::invalid_argument("Incompatible RTMO manifest input");
    nlohmann::json heads;
    for (int stride : {16, 32}) {
        const auto grid = v.side / stride;
        for (size_t i = 0; i < std::size(roles); ++i)
            heads[roles[i] + std::string("_") + std::to_string(stride)] = {1, channels(v.width)[i], grid, grid};
    }
    if (manifest.at("heads") != heads) throw std::invalid_argument("Incompatible RTMO manifest heads");
    if (manifest.at("primary_sha256") != sha256(config.model_path()))
        throw std::invalid_argument("RTMO primary digest mismatch");
    if (manifest.at("decoder_sha256") != sha256(config.decoder_path()))
        throw std::invalid_argument("RTMO decoder digest mismatch");
    return v;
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
            if (std::none_of(std::begin(variants), std::end(variants), [&](const Variant &v) {
                    return v.side == size.width && v.width == shape[1];
                }))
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
    if (config.device_type() != common_device_types::CPU && config.device_type() != common_device_types::RDK)
        throw std::invalid_argument("Raw RTMO requires CPU or RDK primary");
    if (config.rdk && config.rdk->tensor_format != "nchw")
        throw std::invalid_argument("RTMO requires rdk.tensor_format=nchw");
    if (std::filesystem::path(config.decoder_path()).extension() != ".onnx")
        throw std::invalid_argument("Raw RTMO requires an ONNX decoder_path");
}

void RtmoRawPoseModel::validate_output_ports(ModelPortInfo::ConstPtr input,
                                            const ModelPortInfo::ConstPtrMap &outputs) const
{
    const int side = input_side(input, false);
    ordered_heads({side, side}, outputs);
}

RtmoRawPoseModel::InitConfig_t RtmoRawPoseModel::decoder_config(const InitConfig_t &config)
{
    InitConfig_t companion;
    companion.set_string(common_config_keys::ModelPath, config.decoder_path());
    return companion;
}

int RtmoRawPoseModel::open(KeyValueStore::Ptr params)
{
    const auto config = std::dynamic_pointer_cast<InitConfig_t>(params);
    if (!config) throw std::invalid_argument("Expected RTMO PoseModelConfig");
    config->validate();
    validate_model_config(*config);
    const auto variant = verify_pair(*config);
    const cv::Size size(variant.side, variant.side);
    std::shared_ptr<RedoxiModelInference> decoder;
    std::vector<ModelPortInfo::ConstPtr> inputs;
    try {
        decoder = open_backend(decoder_config(*config));
        inputs = ordered_heads(size, decoder->get_input_port_infos());
        if (inputs[3]->get_shape()[1] != variant.width)
            throw std::invalid_argument("Decoder pose width disagrees with RTMO manifest");
        validate_decoded_ports(decoder->get_output_port_infos());
    } catch (const std::exception &error) {
        throw std::runtime_error(std::string("RTMO decoder open: ") + error.what());
    }
    try {
        PoseModelBase::open(params);
        const auto outputs = ordered_heads(size, get_output_port_infos());
        if (outputs[3]->get_shape()[1] != variant.width)
            throw std::invalid_argument("Primary pose width disagrees with RTMO manifest");
        for (size_t i = 0; i < outputs.size(); ++i)
            m_bindings.emplace_back(outputs[i]->get_name(), inputs[i]->get_name());
    } catch (const std::exception &error) {
        close();
        throw std::runtime_error(std::string("RTMO primary open: ") + error.what());
    }
    m_decoder = std::move(decoder);
    return 0;
}

bool RtmoRawPoseModel::is_open() const
{
    return PoseModelBase::is_open() && m_decoder && m_decoder->is_open();
}

int RtmoRawPoseModel::close()
{
    m_bindings.clear();
    const int decoder_status = m_decoder ? m_decoder->close() : 0;
    m_decoder.reset();
    const int primary_status = PoseModelBase::close();
    return primary_status ? primary_status : decoder_status;
}

void RtmoRawPoseModel::run_decoder(const InferenceInOutData::Ptr &primary, InferenceInOutData::Ptr &decoder) const
{
    {
        RDX_PERF_SCOPE("rtmo_transfer");
        if (!decoder) decoder = m_decoder->create_inference_inout_data();
        if (!decoder) throw std::runtime_error("Cannot create decoder request");
        for (const auto &[out, in] : m_bindings) {
            const auto source = primary->get_output_port_data(out);
            const auto target = decoder->get_input_port_data(in);
            const float *values = nullptr;
            if (!source || !target || source->get_tensor_data(&values) || !values ||
                source->get_shape() != target->get_shape() || target->set_tensor_data(values, source->get_shape()))
                throw std::runtime_error("Failed to bind RTMO feature " + out + " to " + in);
        }
    }
    RDX_PERF_SCOPE("rtmo_decoder");
    if (m_decoder->do_inference(decoder)) throw std::runtime_error("inference failed");
}
} // namespace redoxi_works::inference::rtmo
