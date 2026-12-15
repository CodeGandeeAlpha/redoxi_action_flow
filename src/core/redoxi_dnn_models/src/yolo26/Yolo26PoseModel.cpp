#include <redoxi_dnn_models/_pch.hpp>
#include <redoxi_dnn_models/yolo26/Yolo26PoseModel.hpp>
#include <redoxi_dnn_models/yolo/YoloModelBaseImpl.hpp>
#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace redoxi_works::inference::yolo26
{
namespace
{
bool valid_batch(int64_t batch)
{
    return batch == 1 || batch == -1;
}

float probability(float value)
{
    if (!(value >= 0 && value <= 1))
        throw std::invalid_argument("Invalid YOLO26 probability");
    return value;
}

float unscale(float value)
{
    const float result = value * Side;
    if (!std::isfinite(result)) throw std::invalid_argument("Invalid YOLO26 prediction");
    return result;
}
} // namespace

std::vector<types::DetectedObject> decode_rows(const float *rows, size_t elements, float threshold)
{
    if (!rows || elements != MaxPeople * Fields || !std::isfinite(threshold))
        throw std::invalid_argument("Expected 300 YOLO26 pose rows of 57 values and a finite threshold");

    std::vector<types::DetectedObject> people;
    for (size_t index = 0; index < MaxPeople; ++index) {
        const float *row = rows + index * Fields;
        const float score = probability(row[4]);
        if (score < threshold) continue;
        if (row[5] != 0) throw std::invalid_argument("YOLO26 pose expects the person class (0)");
        types::DetectedObject person;
        const float left = unscale(row[0]), top = unscale(row[1]);
        person.xywh = {left, top, unscale(row[2]) - left, unscale(row[3]) - top};
        if (!std::isfinite(person.xywh[2]) || !std::isfinite(person.xywh[3]))
            throw std::invalid_argument("Invalid YOLO26 box extent");
        person.score = score;
        person.keypoints.reserve(Joints);
        for (size_t k = 0; k < Joints; ++k) {
            // These exports divide all 51 joint fields by 640, including visibility.
            const float *joint = row + 6 + 3 * k;
            person.keypoints.push_back({{unscale(joint[0]), unscale(joint[1])}, probability(unscale(joint[2]))});
        }
        people.push_back(std::move(person));
    }
    std::stable_sort(people.begin(), people.end(), [](const auto &a, const auto &b) { return a.score > b.score; });
    return people;
}

Yolo26PoseModel::OutputConfig_t Yolo26PoseModel::default_output_config()
{
    OutputConfig_t config;
    config.iou_threshold = 0;
    return config;
}

void Yolo26PoseModel::validate_output_config(const OutputConfig_t &config)
{
    if (!std::isfinite(config.conf_threshold)) throw std::invalid_argument("Nonfinite conf_threshold");
    if (!std::isfinite(config.iou_threshold) || config.iou_threshold > 0)
        throw std::invalid_argument("YOLO26 one-to-one pose requires iou_threshold <= 0");
}

int Yolo26PoseModel::set_input_images(InferenceInOutData::Ptr request, const std::vector<cv::Mat> &images,
                                      const std::string &encoding)
{
    if (images.size() != 1) throw std::invalid_argument("YOLO26 requires one submitted image");
    return YoloModelBase::set_input_images(request, images, encoding);
}

void Yolo26PoseModel::validate_model_config(const InitConfig_t &config) const
{
    if (config.device_type() != common_device_types::CPU)
        throw std::invalid_argument("YOLO26 decoded pose requires device_type=cpu");
}

void Yolo26PoseModel::validate_output_ports(ModelPortInfo::ConstPtr input,
                                           const ModelPortInfo::ConstPtrMap &outputs) const
{
    if (!input) throw std::invalid_argument("YOLO26 missing input");
    const auto in = input->get_shape();
    if (input->get_dtype_str() != "float32" || input->get_tensor_format() != TensorFormat::NCHW ||
        in.size() != 4 || !valid_batch(in[0]) || in[1] != 3 || in[2] != Side || in[3] != Side) {
        throw std::invalid_argument("YOLO26 expects float32 NCHW [1,3,640,640], got " +
                                    input->get_dtype_str() + " " + input->get_name());
    }
    yolo::YoloModelBase::validate_output_ports(input, outputs);
    const auto out = outputs.begin()->second->get_shape();
    if (!valid_batch(out[0]) || out[1] != MaxPeople || out[2] != Fields)
        throw std::invalid_argument("YOLO26 expects [batch,300,57], got [" + std::to_string(out[0]) +
                                    "," + std::to_string(out[1]) + "," + std::to_string(out[2]) + "]");
}

std::vector<types::DetectedObject> Yolo26PoseModel::decode(
    const InferenceInOutData::Ptr &request, float threshold) const
{
    auto data = request->get_output_port_data(m_model_output_info->get_name());
    const float *rows = nullptr;
    if (!data || data->get_dtype_str() != "float32" ||
        data->get_shape() != std::vector<int64_t>{1, MaxPeople, Fields} ||
        data->get_tensor_data(&rows) != 0)
        throw std::invalid_argument("Expected one YOLO26 float32 result [1,300,57]");
    return decode_rows(rows, MaxPeople * Fields, threshold);
}

types::SingleImageOutput::List Yolo26PoseModel::get_output_detections(
    InferenceInOutData::Ptr request, const OutputConfig_t &config) const
{
    RDX_PERF_SCOPE("det_postprocess_decode");
    validate_output_config(config);
    if (!is_open() || !request || request->get_owner() != m_model.get())
        throw std::invalid_argument("Expected a YOLO26 request from the current backend");
    const auto info = request->get_any_data(Impl::PreprocessInfoKey);
    if (!info) throw std::invalid_argument("Missing YOLO26 preprocessing geometry");
    const auto &geometry = std::any_cast<const types::ImagePreprocessInfo::List &>(*info);
    if (geometry.size() != 1) throw std::invalid_argument("YOLO26 requires one submitted image");
    auto people = decode(request, config.conf_threshold);
    types::SingleImageOutput::List result;
    result.emplace_back(yolo::restore_pose_coordinates(std::move(people), geometry.front()));
    return result;
}
} // namespace redoxi_works::inference::yolo26
