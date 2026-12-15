#include <redoxi_dnn_models/_pch.hpp>
#include <redoxi_dnn_models/yolo/RawPoseHeads.hpp>
#include <algorithm>
#include <limits>

namespace redoxi_works::inference::yolo
{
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
    const ModelPortInfo::ConstPtrMap &ports, int64_t box_channels)
{
    const std::array<int64_t, 3> channels{box_channels, 1, 51};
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

std::array<RawPoseHeadView, 9> read_pose_heads(
    const InferenceInOutData::Ptr &request, const std::array<ModelPortInfo::ConstPtr, 9> &ports)
{
    std::array<RawPoseHeadView, 9> heads{};
    for (size_t i = 0; i < heads.size(); ++i) {
        const auto data = request->get_output_port_data(ports[i]->get_name());
        if (!data || data->get_dtype_str() != "float32" || data->get_shape() != ports[i]->get_shape()) {
            throw std::invalid_argument("Raw pose output tensor is unavailable or incompatible");
        }
        if (data->get_tensor_data(&heads[i].data) != 0 || !heads[i].data) {
            throw std::invalid_argument("Raw pose output tensor is unavailable or incompatible");
        }
        const auto shape = data->get_shape();
        std::copy(shape.begin(), shape.end(), heads[i].shape.begin());
    }
    return heads;
}
} // namespace redoxi_works::inference::yolo
