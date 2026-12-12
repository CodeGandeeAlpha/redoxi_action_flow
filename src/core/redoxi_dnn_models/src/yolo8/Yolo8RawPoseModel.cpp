#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <redoxi_dnn_models/yolo8/Yolo8RawPoseModel.hpp>
#include <redoxi_dnn_models/yolo8/Yolo8ModelBaseImpl.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace redoxi_works::inference::yolo8
{
namespace
{
constexpr std::array<int64_t, 3> channels{64, 1, 51};

size_t anchor_count(const std::array<int64_t, 2> &input_hw)
{
    const auto height = input_hw[0];
    const auto width = input_hw[1];
    if (height <= 0 || width <= 0 || height % 32 || width % 32 ||
        height > std::numeric_limits<int32_t>::max() || width > std::numeric_limits<int32_t>::max()) {
        throw std::invalid_argument("Raw pose input height and width must be positive multiples of 32");
    }
    size_t anchors = 0;
    for (int64_t stride : {8, 16, 32}) {
        anchors += static_cast<size_t>(height / stride) * static_cast<size_t>(width / stride);
    }
    if (anchors > std::vector<float>().max_size() / 56) {
        throw std::invalid_argument("Raw pose image dimensions exceed addressable tensor storage");
    }
    return anchors;
}

std::array<int64_t, 2> image_geometry(const ModelPortInfo::ConstPtr &input)
{
    if (!input) throw std::logic_error("Raw pose model is closed");
    const auto shape = input->get_shape();
    if (input->get_tensor_format() != TensorFormat::NCHW || shape.size() != 4 ||
        shape[0] != 1 || shape[1] != 3) {
        throw std::invalid_argument("Raw pose model requires static NCHW input [1,3,height,width]");
    }
    if (input->get_dtype_str() != "float32" && input->get_dtype_str() != "uint8") {
        throw std::invalid_argument("Raw pose input must expose float32 or uint8 host data");
    }
    const std::array<int64_t, 2> geometry{shape[2], shape[3]};
    anchor_count(geometry);
    return geometry;
}

std::array<ModelPortInfo::ConstPtr, 9> ordered_heads(
    const std::array<int64_t, 2> &input_hw,
    const ModelPortInfo::ConstPtrMap &ports)
{
    if (ports.size() != 9) throw std::invalid_argument("Raw pose model requires exactly nine output heads");
    std::array<ModelPortInfo::ConstPtr, 9> result{};
    for (const auto &[name, port] : ports) {
        const auto shape = port->get_shape();
        if (port->get_dtype_str() != "float32" || port->get_tensor_format() != TensorFormat::NCHW ||
            shape.size() != 4 || shape[0] != 1) {
            throw std::invalid_argument("Raw pose output must be static float32 NCHW: " + name);
        }
        bool matched = false;
        for (size_t level = 0; level < 3; ++level) {
            const int64_t stride = 8 << level;
            if (shape[2] != input_hw[0] / stride || shape[3] != input_hw[1] / stride) continue;
            for (size_t branch = 0; branch < channels.size(); ++branch) {
                if (shape[1] != channels[branch]) continue;
                auto &slot = result[level * 3 + branch];
                if (slot) throw std::invalid_argument("Duplicate raw pose output role: " + name);
                slot = port;
                matched = true;
            }
        }
        if (!matched) throw std::invalid_argument("Unrecognized raw pose output shape: " + name);
    }
    for (const auto &port : result) {
        if (!port) throw std::invalid_argument("Missing raw pose output role");
    }
    return result;
}

float sigmoid(float value)
{
    if (value >= 0) return 1.0f / (1.0f + std::exp(-value));
    const float exponent = std::exp(value);
    return exponent / (1.0f + exponent);
}
} // namespace

std::vector<float> decode_pose_heads(const std::array<RawPoseHeadView, 9> &heads,
                                     const std::array<int64_t, 2> &input_hw)
{
    const size_t anchors = anchor_count(input_hw);
    for (size_t level = 0; level < 3; ++level) {
        const int64_t stride = 8 << level;
        for (size_t branch = 0; branch < channels.size(); ++branch) {
            const auto &head = heads[level * 3 + branch];
            if (!head.data || head.shape != std::array<int64_t, 4>{
                    1, channels[branch], input_hw[0] / stride, input_hw[1] / stride}) {
                throw std::invalid_argument("Unexpected raw pose tensor shape or missing data");
            }
        }
    }
    std::vector<float> output(56 * anchors);
    size_t anchor_offset = 0;
    for (size_t level = 0; level < 3; ++level) {
        const int stride = 8 << level;
        const size_t width = static_cast<size_t>(input_hw[1] / stride);
        const size_t pixels = static_cast<size_t>(input_hw[0] / stride) * width;
        const auto *box = heads[3 * level].data;
        const auto *score = heads[3 * level + 1].data;
        const auto *pose = heads[3 * level + 2].data;
        for (size_t pixel = 0; pixel < pixels; ++pixel) {
            std::array<float, 4> distances{};
            for (size_t side = 0; side < 4; ++side) {
                float maximum = box[(16 * side) * pixels + pixel];
                for (size_t bin = 1; bin < 16; ++bin)
                    maximum = std::max(maximum, box[(16 * side + bin) * pixels + pixel]);
                float denominator = 0, numerator = 0;
                for (size_t bin = 0; bin < 16; ++bin) {
                    const float weight = std::exp(box[(16 * side + bin) * pixels + pixel] - maximum);
                    denominator += weight;
                    numerator += static_cast<float>(bin) * weight;
                }
                distances[side] = numerator / denominator;
            }
            const float x = static_cast<float>(pixel % width);
            const float y = static_cast<float>(pixel / width);
            const size_t index = anchor_offset + pixel;
            output[index] = (x + 0.5f + (distances[2] - distances[0]) * 0.5f) * stride;
            output[anchors + index] = (y + 0.5f + (distances[3] - distances[1]) * 0.5f) * stride;
            output[2 * anchors + index] = (distances[0] + distances[2]) * stride;
            output[3 * anchors + index] = (distances[1] + distances[3]) * stride;
            output[4 * anchors + index] = sigmoid(score[pixel]);
            for (size_t keypoint = 0; keypoint < 17; ++keypoint) {
                const size_t channel = 3 * keypoint;
                output[(5 + channel) * anchors + index] = (2 * pose[channel * pixels + pixel] + x) * stride;
                output[(6 + channel) * anchors + index] = (2 * pose[(channel + 1) * pixels + pixel] + y) * stride;
                output[(7 + channel) * anchors + index] = sigmoid(pose[(channel + 2) * pixels + pixel]);
            }
        }
        anchor_offset += pixels;
    }
    return output;
}

void Yolo8RawPoseModel::validate_model_config(const InitConfig_t &config) const
{
    if (config.rdk && config.rdk->tensor_format != "nchw") {
        throw std::invalid_argument("rdk.tensor_format must be 'nchw' for a raw-pose model");
    }
}

void Yolo8RawPoseModel::validate_output_ports(
    ModelPortInfo::ConstPtr input_port,
    const ModelPortInfo::ConstPtrMap &output_ports) const
{
    ordered_heads(image_geometry(input_port), output_ports);
}

std::array<int64_t, 3> Yolo8RawPoseModel::get_model_output_shape() const
{
    return {1, 56, static_cast<int64_t>(anchor_count(image_geometry(m_model_input_info)))};
}

std::string Yolo8RawPoseModel::get_model_output_dtype() const
{
    return "float32";
}

det_types::SingleImageOutput::List Yolo8RawPoseModel::get_output_detections(
    InferenceInOutData::Ptr model_inout_data,
    const OutputConfig_t &config) const
{
    if (!is_open() || !model_inout_data || model_inout_data->get_owner() != m_model.get()) {
        throw std::invalid_argument("Raw pose outputs require a request belonging to the open backend");
    }
    const auto input_hw = image_geometry(m_model_input_info);
    std::vector<DetectedObject> detections;
    {
        RDX_PERF_SCOPE("det_postprocess_decode");
        const auto ports = ordered_heads(input_hw, m_model->get_output_port_infos());
        std::array<RawPoseHeadView, 9> heads{};
        for (size_t i = 0; i < heads.size(); ++i) {
            const auto data = model_inout_data->get_output_port_data(ports[i]->get_name());
            if (!data || data->get_dtype_str() != "float32" || data->get_shape() != ports[i]->get_shape()) {
                throw std::invalid_argument("Raw pose output tensor is unavailable or incompatible");
            }
            if (data->get_tensor_data(&heads[i].data) != 0 || !heads[i].data) {
                throw std::invalid_argument("Raw pose output tensor is unavailable or incompatible");
            }
            const auto shape = data->get_shape();
            std::copy(shape.begin(), shape.end(), heads[i].shape.begin());
        }

        const float conf_threshold = config.conf_threshold;
        if (!(conf_threshold >= 1.0f)) {
            const bool pass_all = !(conf_threshold > 0.0f);
            float logit_pre_threshold = -std::numeric_limits<float>::infinity();
            if (!pass_all) {
                const double conf_d = static_cast<double>(conf_threshold);
                const float safety_margin = (conf_threshold < std::numeric_limits<float>::min()) ? 1.0f : 1e-3f;
                logit_pre_threshold = static_cast<float>(std::log(conf_d / (1.0 - conf_d))) - safety_margin;
            }
            detections.reserve(pass_all ? anchor_count(input_hw) : size_t{64});

            for (size_t level = 0; level < 3; ++level) {
                const int stride = 8 << level;
                const size_t width = static_cast<size_t>(input_hw[1] / stride);
                const size_t pixels = static_cast<size_t>(input_hw[0] / stride) * width;
                const auto *box = heads[3 * level].data;
                const auto *score = heads[3 * level + 1].data;
                const auto *pose = heads[3 * level + 2].data;
                for (size_t pixel = 0; pixel < pixels; ++pixel) {
                    const float raw_score = score[pixel];
                    if (!pass_all && raw_score < logit_pre_threshold) {
                        continue;
                    }
                    const float prob = sigmoid(raw_score);
                    if (!pass_all && !(prob >= conf_threshold)) {
                        continue;
                    }

                    std::array<float, 4> distances{};
                    for (size_t side = 0; side < 4; ++side) {
                        float maximum = box[(16 * side) * pixels + pixel];
                        for (size_t bin = 1; bin < 16; ++bin) {
                            maximum = std::max(maximum, box[(16 * side + bin) * pixels + pixel]);
                        }
                        float denominator = 0.0f;
                        float numerator = 0.0f;
                        for (size_t bin = 0; bin < 16; ++bin) {
                            const float weight = std::exp(box[(16 * side + bin) * pixels + pixel] - maximum);
                            denominator += weight;
                            numerator += static_cast<float>(bin) * weight;
                        }
                        distances[side] = numerator / denominator;
                    }

                    const float x = static_cast<float>(pixel % width);
                    const float y = static_cast<float>(pixel / width);
                    const float x_center = (x + 0.5f + (distances[2] - distances[0]) * 0.5f) * stride;
                    const float y_center = (y + 0.5f + (distances[3] - distances[1]) * 0.5f) * stride;
                    const float box_width = (distances[0] + distances[2]) * stride;
                    const float box_height = (distances[1] + distances[3]) * stride;

                    DetectedObject det;
                    det.xywh = {x_center - box_width / 2, y_center - box_height / 2, box_width, box_height};
                    det.score = prob;
                    det.class_id = PoseModelPostprocessor::HumanClassId;
                    det.keypoints.resize(17);
                    for (size_t keypoint = 0; keypoint < 17; ++keypoint) {
                        const size_t channel = 3 * keypoint;
                        det.keypoints[keypoint].xy = {
                            (2 * pose[channel * pixels + pixel] + x) * stride,
                            (2 * pose[(channel + 1) * pixels + pixel] + y) * stride};
                        det.keypoints[keypoint].score = sigmoid(pose[(channel + 2) * pixels + pixel]);
                    }
                    detections.push_back(std::move(det));
                }
            }
        }
    }
    const auto any_data = model_inout_data->get_any_data(Impl::PreprocessInfoKey);
    if (!any_data) throw std::invalid_argument("Raw pose preprocess information is missing");
    const auto preprocess_info = std::any_cast<ImagePreprocessInfo::List>(*any_data);
    if (preprocess_info.empty()) {
        throw std::invalid_argument("Raw pose preprocess information is empty");
    }
    PoseModelPostprocessor postprocessor;
    postprocessor.init(config);
    SingleImageOutput::List result(1);
    postprocessor.postprocess_pose_detections(&result[0], std::move(detections), preprocess_info[0]);
    return result;
}
} // namespace redoxi_works::inference::yolo8
