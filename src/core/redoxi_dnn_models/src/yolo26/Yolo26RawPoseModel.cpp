#include <redoxi_dnn_models/_pch.hpp>
#include <redoxi_dnn_models/yolo26/Yolo26RawPoseModel.hpp>
#include <algorithm>
#include <cmath>
#include <queue>
#include <stdexcept>

namespace redoxi_works::inference::yolo26
{
namespace
{
struct Candidate {
    float score;
    size_t level;
    size_t cell;
};

bool better(const Candidate &a, const Candidate &b)
{
    if (a.score != b.score) return a.score > b.score;
    if (a.level != b.level) return a.level < b.level;
    return a.cell < b.cell;
}

float checked(float value)
{
    if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite YOLO26 raw prediction");
    return value;
}

float sigmoid(float value)
{
    const float z = std::exp(-std::abs(checked(value)));
    return value >= 0 ? 1.0f / (1.0f + z) : z / (1.0f + z);
}
} // namespace

std::vector<types::DetectedObject> decode_pose_heads(
    const std::array<yolo::RawPoseHeadView, 9> &heads, float threshold)
{
    if (!std::isfinite(threshold)) throw std::invalid_argument("Nonfinite YOLO26 threshold");
    // The worst retained score is at the top. A tie keeps the earlier stride and cell.
    std::priority_queue<Candidate, std::vector<Candidate>, decltype(&better)> best(&better);
    constexpr std::array<int64_t, 3> channels{4, 1, 51};
    for (size_t level = 0; level < 3; ++level) {
        const int64_t side = Side / (8 << level);
        for (size_t i = 0; i < 3; ++i) {
            const auto &head = heads[level * 3 + i];
            if (!head.data || head.shape != std::array<int64_t, 4>{1, channels[i], side, side})
                throw std::invalid_argument("Invalid YOLO26 raw head at stride " + std::to_string(8 << level));
        }
        const auto *scores = heads[level * 3 + 1].data;
        const size_t count = side * side;
        for (size_t cell = 0; cell < count; ++cell) {
            const Candidate candidate{sigmoid(scores[cell]), level, cell};
            if (candidate.score < threshold) continue;
            if (best.size() == MaxPeople) {
                if (!better(candidate, best.top())) continue;
                best.pop();
            }
            best.push(candidate);
        }
    }

    std::vector<types::DetectedObject> people(best.size());
    while (!best.empty()) {
        const auto [score, level, cell] = best.top();
        auto &person = people[best.size() - 1];
        best.pop();
        const size_t stride = 8 << level;
        const size_t side = Side / stride;
        const size_t count = side * side;
        const float x = (cell % side) + 0.5f;
        const float y = (cell / side) + 0.5f;
        const float *box = heads[level * 3].data + cell;
        const float *joint = heads[level * 3 + 2].data + cell;
        const float left = (x - box[0]) * stride;
        const float top = (y - box[count]) * stride;
        person.xywh = {checked(left), checked(top),
                       checked((x + box[2 * count]) * stride - left),
                       checked((y + box[3 * count]) * stride - top)};
        person.score = score;
        person.keypoints.reserve(Joints);
        for (size_t k = 0; k < Joints; ++k) {
            const size_t c = 3 * k;
            person.keypoints.push_back({{checked((x + joint[c * count]) * stride),
                                         checked((y + joint[(c + 1) * count]) * stride)},
                                        sigmoid(joint[(c + 2) * count])});
        }
    }
    return people;
}

void Yolo26RawPoseModel::validate_model_config(const InitConfig_t &config) const
{
    if (config.device_type() != common_device_types::CPU && config.device_type() != common_device_types::RDK)
        throw std::invalid_argument("YOLO26 raw pose requires cpu or rdk");
    if (config.rdk && config.rdk->tensor_format != "nchw")
        throw std::invalid_argument("YOLO26 raw pose requires rdk.tensor_format=nchw");
}

void Yolo26RawPoseModel::validate_output_ports(ModelPortInfo::ConstPtr input,
                                              const ModelPortInfo::ConstPtrMap &outputs) const
{
    const auto hw = yolo::image_geometry(input);
    if (hw != std::array<int64_t, 2>{Side, Side} || input->get_dtype_str() != "float32")
        throw std::invalid_argument("YOLO26 raw pose requires float32 input [1,3,640,640]");
    yolo::ordered_heads(hw, outputs, 4);
}

std::array<int64_t, 3> Yolo26RawPoseModel::get_model_output_shape() const
{
    return {1, MaxPeople, Fields};
}

std::string Yolo26RawPoseModel::get_model_output_dtype() const
{
    return "float32";
}

std::vector<types::DetectedObject> Yolo26RawPoseModel::decode(
    const InferenceInOutData::Ptr &request, float threshold) const
{
    const auto ports = yolo::ordered_heads({Side, Side}, m_model->get_output_port_infos(), 4);
    return decode_pose_heads(yolo::read_pose_heads(request, ports), threshold);
}
} // namespace redoxi_works::inference::yolo26
