#include <redoxi_dnn_models/_pch.hpp>
#include <redoxi_dnn_models/rtmo/RtmoPoseModel.hpp>
#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace redoxi_works::inference::rtmo
{
namespace
{
using Shape = std::vector<int64_t>;
constexpr int64_t MaxRows = 50;
constexpr auto StateKey = "rtmo_state";

struct RequestState {
    enum class Phase { Empty, Prepared, Complete };
    std::weak_ptr<RedoxiModelInference> owner;
    RtmoPreprocessor preprocessor;
    InferenceInOutData::Ptr decoder;
    Phase phase = Phase::Empty;
};

RequestState &state(const InferenceInOutData::Ptr &request, const std::shared_ptr<RedoxiModelInference> &model)
{
    const auto data = request ? request->get_any_data(StateKey) : nullptr;
    auto *result = std::any_cast<RequestState>(data.get());
    if (!result || !model || result->owner.lock() != model || request->get_owner() != model.get()) {
        throw std::invalid_argument("RTMO requires a request from the current primary");
    }
    return *result;
}

float probability(float value)
{
    // The ARM ONNX sigmoid can undershoot zero by a float rounding error on
    // saturated negative logits, including the last NMS padding cell.
    constexpr float epsilon = std::numeric_limits<float>::epsilon();
    if (!(value >= -epsilon && value <= 1.f + epsilon))
        throw std::invalid_argument("Invalid RTMO probability " + std::to_string(value));
    return std::clamp(value, 0.f, 1.f);
}

bool has_padding_row(const float *boxes, int64_t count, float score_floor)
{
    // The pinned graphs append a -1 index before TopK(50). Gathering it
    // returns the last feature cell, including its real score and box.
    if (count < MaxRows) return true;
    const auto *last = boxes + (MaxRows - 1) * 5;
    if (probability(last[4]) <= score_floor) return true;

    // All 845 or 2000 cells reach single-class NMS (cap 200). If exactly
    // 49 survive, an above-floor last cell must duplicate a survivor or
    // overlap the box that suppressed it. Check only this ambiguous slot,
    // in the original FP32 coordinates, before applying the user threshold.
    const float area = (last[2] - last[0]) * (last[3] - last[1]);
    for (auto *prior = boxes; prior < last; prior += 5) {
        const float w = std::min(last[2], prior[2]) - std::max(last[0], prior[0]);
        const float h = std::min(last[3], prior[3]) - std::max(last[1], prior[1]);
        if (w <= 0 || h <= 0) continue;
        const float intersection = w * h;
        const float other_area = (prior[2] - prior[0]) * (prior[3] - prior[1]);
        const float united = area + other_area - intersection;
        if (united > 0 && intersection / united > 0.65f) return true;
    }
    return false;
}

void check_predictions(const Shape &boxes, const Shape &points, bool symbolic)
{
    const auto matches = [symbolic](int64_t actual, int64_t expected) {
        return actual == expected || (symbolic && actual == -1);
    };
    const auto valid_count = [symbolic](int64_t n) { return (symbolic && n == -1) || (n >= 0 && n <= MaxRows); };
    if (boxes.size() != 3 || !matches(boxes[0], 1) || !valid_count(boxes[1]) || !matches(boxes[2], 5))
        throw std::invalid_argument("RTMO expects dets [1,N,5]");
    if (points.size() != 4 || !matches(points[0], 1) || !valid_count(points[1]) ||
        !matches(points[2], 17) || !matches(points[3], 3))
        throw std::invalid_argument("RTMO expects keypoints [1,N,17,3]");
    if (boxes[1] >= 0 && points[1] >= 0 && boxes[1] != points[1])
        throw std::invalid_argument("RTMO dets and keypoints person counts disagree");
}
} // namespace

types::ImagePreprocessInfo RtmoPreprocessor::prepare(const cv::Mat &image, const std::string &encoding, int side)
{
    const bool mono = encoding == "mono8";
    if ((side != 416 && side != 640) || image.empty() ||
        (!mono && encoding != "rgb8" && encoding != "bgr8") ||
        image.type() != (mono ? CV_8UC1 : CV_8UC3)) {
        throw std::invalid_argument("RTMO requires an RGB8, BGR8 or MONO8 image and side 416 or 640");
    }
    cv::resize(image, resized, {side, side}, 0, 0, cv::INTER_LINEAR);
    const int plane = side * side;
    tensor.resize(3 * plane);
    const int red = encoding == "bgr8" ? 2 : 0;
    const int blue = encoding == "rgb8" ? 2 : 0;
    for (int row = 0; row < side; ++row) {
        auto *src = resized.ptr<uint8_t>(row);
        for (int i = row * side; i < (row + 1) * side; ++i, src += mono ? 1 : 3) {
            tensor[i] = src[red];
            tensor[plane + i] = src[mono ? 0 : 1];
            tensor[2 * plane + i] = src[blue];
        }
    }
    return {image.size(), cv::Rect({0, 0}, image.size()), resized.size(), {0, 0, side, side}};
}

std::vector<types::DetectedObject> decode_rows(const float *boxes, const float *points,
                                               size_t count, float threshold)
{
    if (!std::isfinite(threshold) || count > MaxRows || (count && (!boxes || !points)))
        throw std::invalid_argument("Invalid RTMO person rows or threshold");
    std::vector<types::DetectedObject> people;
    people.reserve(count);
    for (size_t i = 0; i < count; ++i) {
        const auto *box = boxes + i * 5;
        const float score = probability(box[4]);
        if (score == 0 || score < threshold) continue;

        auto &person = people.emplace_back();
        person.xywh = {box[0], box[1], box[2] - box[0], box[3] - box[1]};
        if (!std::all_of(person.xywh.begin(), person.xywh.end(), [](float x) { return std::isfinite(x); }) ||
            person.xywh[2] <= 0 || person.xywh[3] <= 0)
            throw std::invalid_argument("Invalid RTMO box in dets");
        person.score = score;
        person.keypoints.reserve(17);
        for (size_t j = 0; j < 17; ++j) {
            const auto *point = points + (i * 17 + j) * 3;
            if (!std::isfinite(point[0]) || !std::isfinite(point[1]))
                throw std::invalid_argument("Invalid RTMO keypoint coordinate");
            person.keypoints.push_back({{point[0], point[1]}, probability(point[2])});
        }
    }
    return people;
}

std::vector<types::DetectedObject> decode_predictions(
    const ModelPortData::Ptr &boxes, const ModelPortData::Ptr &points, int side, float threshold)
{
    if (!boxes || !points || boxes->get_dtype_str() != "float32" || points->get_dtype_str() != "float32")
        throw std::invalid_argument("RTMO requires float32 dets and keypoints");
    const auto shape = boxes->get_shape();
    check_predictions(shape, points->get_shape(), false);
    auto count = shape[1];
    if (count == 0) return {};
    const float *rows = nullptr, *joints = nullptr;
    if (boxes->get_tensor_data(&rows) || points->get_tensor_data(&joints) || !rows || !joints)
        throw std::invalid_argument("Missing RTMO dets or keypoints tensor data");

    const float floor = side == 416 ? 0.10f : 0.15f;
    if (has_padding_row(rows, count, floor)) --count;
    return decode_rows(rows, joints, count, std::max(threshold, floor));
}

RtmoPoseModel::OutputConfig_t RtmoPoseModel::default_output_config()
{
    OutputConfig_t config;
    config.conf_threshold = 0.2f;
    config.iou_threshold = 0;
    return config;
}

void RtmoPoseModel::validate_output_config(const OutputConfig_t &config)
{
    if (!std::isfinite(config.conf_threshold)) throw std::invalid_argument("Nonfinite RTMO conf_threshold");
    if (!std::isfinite(config.iou_threshold) || config.iou_threshold > 0)
        throw std::invalid_argument("RTMO performs suppression internally, iou_threshold must be <= 0");
}

void RtmoPoseModel::validate_model_config(const InitConfig_t &config) const
{
    if (config.device_type() != common_device_types::CPU ||
        (!config.rtmo_mode().empty() && config.rtmo_mode() != "full_cpu"))
        throw std::invalid_argument("Decoded RTMO requires rtmo_mode=full_cpu and device_type=cpu");
}

int RtmoPoseModel::input_side(const ModelPortInfo::ConstPtr &input, bool dynamic_batch)
{
    if (!input || input->get_dtype_str() != "float32" || input->get_tensor_format() != TensorFormat::NCHW)
        throw std::invalid_argument("RTMO requires a float32 NCHW input");
    const auto shape = input->get_shape();
    if (shape.size() != 4 || (shape[0] != 1 && !(dynamic_batch && shape[0] == -1)) ||
        shape[1] != 3 || shape[2] != shape[3] || (shape[2] != 416 && shape[2] != 640))
        throw std::invalid_argument("RTMO expects input [1,3,416,416] or [1,3,640,640]");
    return static_cast<int>(shape[2]);
}

void RtmoPoseModel::validate_decoded_ports(const ModelPortInfo::ConstPtrMap &outputs)
{
    const auto boxes = outputs.find("dets"), points = outputs.find("keypoints");
    if (outputs.size() != 2 || boxes == outputs.end() || points == outputs.end() ||
        !boxes->second || !points->second || boxes->second->get_dtype_str() != "float32" ||
        points->second->get_dtype_str() != "float32")
        throw std::invalid_argument("RTMO expects two float32 outputs named dets and keypoints");
    check_predictions(boxes->second->get_shape(), points->second->get_shape(), true);
}

void RtmoPoseModel::validate_output_ports(ModelPortInfo::ConstPtr input,
                                         const ModelPortInfo::ConstPtrMap &outputs) const
{
    input_side(input, true);
    validate_decoded_ports(outputs);
}

InferenceInOutData::Ptr RtmoPoseModel::create_inference_inout_data()
{
    auto request = PoseModelBase::create_inference_inout_data();
    if (!request) throw std::runtime_error("RTMO primary is closed");
    auto data = std::make_shared<std::any>(std::in_place_type<RequestState>);
    std::any_cast<RequestState &>(*data).owner = m_model;
    request->set_any_data(StateKey, std::move(data));
    return request;
}

int RtmoPoseModel::set_input_images(InferenceInOutData::Ptr request, const std::vector<cv::Mat> &images,
                                    const std::string &encoding)
{
    RDX_PERF_SCOPE("det_preprocess");
    auto &s = state(request, m_model);
    // A failed conversion must leave no runnable frame, even if the
    // backend still has storage containing the previous image.
    s.phase = RequestState::Phase::Empty;
    request->remove_any_data(PreprocessInfoKey);
    if (images.size() != 1) throw std::invalid_argument("RTMO requires one submitted image");
    const int side = input_side(m_model_input_info, true);
    const auto geometry = s.preprocessor.prepare(images.front(), encoding, side);
    auto input = request->get_input_port_data(m_model_input_info->get_name());
    if (!input || input->set_tensor_data(s.preprocessor.tensor.data(), {1, 3, side, side}) != 0)
        throw std::runtime_error("Failed to prepare RTMO primary input");
    request->set_any_data(PreprocessInfoKey, std::make_shared<std::any>(types::ImagePreprocessInfo::List{geometry}));
    s.phase = RequestState::Phase::Prepared;
    return 0;
}

int RtmoPoseModel::do_inference(InferenceInOutData::Ptr request)
{
    auto &s = state(request, m_model);
    if (s.phase == RequestState::Phase::Empty)
        throw std::invalid_argument("RTMO inference requires a successfully prepared image");
    s.phase = RequestState::Phase::Prepared;
    try {
        RDX_PERF_SCOPE("rtmo_primary");
        if (PoseModelBase::do_inference(request)) throw std::runtime_error("inference failed");
    } catch (const std::exception &error) {
        throw std::runtime_error(std::string("RTMO primary: ") + error.what());
    }
    try {
        run_decoder(request, s.decoder);
    } catch (const std::exception &error) {
        throw std::runtime_error(std::string("RTMO decoder: ") + error.what());
    }
    s.phase = RequestState::Phase::Complete;
    return 0;
}

InferenceInOutData::Ptr RtmoPoseModel::get_decoded_data(const InferenceInOutData::Ptr &request) const
{
    const auto &s = state(request, m_model);
    if (s.phase != RequestState::Phase::Complete)
        throw std::invalid_argument("RTMO request has no successful inference");
    return s.decoder ? s.decoder : request;
}

types::SingleImageOutput::List RtmoPoseModel::get_output_detections(
    InferenceInOutData::Ptr request, const OutputConfig_t &config) const
{
    RDX_PERF_SCOPE("det_postprocess");
    validate_output_config(config);
    const auto decoded = get_decoded_data(request);
    const auto info = request->get_any_data(PreprocessInfoKey);
    const auto *geometry = std::any_cast<types::ImagePreprocessInfo::List>(info.get());
    if (!geometry || geometry->size() != 1) throw std::invalid_argument("Missing RTMO input geometry");
    auto people = decode_predictions(decoded->get_output_port_data("dets"), decoded->get_output_port_data("keypoints"),
                                     input_side(m_model_input_info, true), config.conf_threshold);
    types::SingleImageOutput::List result;
    result.emplace_back(pose::restore_pose_coordinates(std::move(people), geometry->front()));
    return result;
}
} // namespace redoxi_works::inference::rtmo
