#include <redoxi_dnn_models/_pch.hpp>
#include <pluginlib/class_loader.hpp>

#include <redoxi_basic_cpp/perf/perf_profiler.hpp>
#include <redoxi_dnn_models/yolo8/Yolo8PoseModel.hpp>
#include <redoxi_dnn_models/yolo/PoseGeometry.hpp>
#include <redoxi_common_cpp/ros_utils/common.hpp>
#include <redoxi_common_cpp/image_proc/utils.hpp>
#include <redoxi_dnn_models/yolo/YoloPreprocessor.hpp>
#include <redoxi_dnn_models/yolo8/Yolo8Postprocessor.hpp>
#include <redoxi_dnn_models/yolo/YoloModelBaseImpl.hpp>

namespace redoxi_works::inference::yolo8
{

det_types::SingleImageOutput::List
    Yolo8PoseModel::get_output_detections(
        InferenceInOutData::Ptr model_inout_data,
        const OutputConfig_t &config) const
{
    // get the output port data
    auto output_port_name = m_model_output_info->get_name();
    auto port_data = model_inout_data->get_output_port_data(output_port_name);
    if (!port_data) {
        RDX_RAISE_ERROR("Output port data not found for port: {}", output_port_name);
    }
    if (port_data->get_dtype_str() != "float32") {
        RDX_RAISE_ERROR("Unsupported model output dtype: {}, required float32", port_data->get_dtype_str());
    }

    // expected output tensor (batch_size, 5+num_keypoints*3, num_objects)
    auto tensor_shape = port_data->get_shape();
    const float *tensor_data = nullptr;
    port_data->get_tensor_data(&tensor_data);

    // check tensor shape
    if (tensor_shape.size() != 3) {
        RDX_RAISE_ERROR("Invalid output tensor shape: expected 3 dimensions, got {}", tensor_shape.size());
    }
    RDX_INFO_DEV(nullptr, __func__, "Output tensor shape: ({},{},{})", tensor_shape[0], tensor_shape[1], tensor_shape[2]);

    // get preprocess info
    auto any_data = model_inout_data->get_any_data(Impl::PreprocessInfoKey);
    if (!any_data) {
        RDX_RAISE_ERROR("Preprocess info not found");
    }
    auto preprocess_info = std::any_cast<ImagePreprocessInfo::List>(*any_data);

    PoseModelPostprocessor postprocessor;
    postprocessor.init(config);

    SingleImageOutput::List outputs;
    postprocessor.postprocess(&outputs, tensor_data,
                              std::array<int64_t, 3>{tensor_shape[0], tensor_shape[1], tensor_shape[2]},
                              preprocess_info);
    return outputs;
}

const std::vector<std::pair<int, int>> &Yolo8PoseModel::get_keypoint_connections()
{
    return yolo::coco_pose_connections();
}

void Yolo8PoseModel::validate_output_ports(ModelPortInfo::ConstPtr input,
                                           const ModelPortInfo::ConstPtrMap &outputs) const
{
    YoloModelBase::validate_output_ports(input, outputs);
    const auto shape = outputs.begin()->second->get_shape();
    if (shape[1] < 8 || (shape[1] - 5) % 3 != 0 || shape[2] == 0) {
        throw std::invalid_argument("YOLOv8 pose expects [batch, 5+3K, boxes], got [" +
                                    std::to_string(shape[0]) + ", " + std::to_string(shape[1]) +
                                    ", " + std::to_string(shape[2]) + "]");
    }
}

namespace
{
void apply_pose_nms_and_restore(
    det_types::SingleImageOutput *output_result,
    std::vector<det_types::DetectedObject> detections,
    const PostprocessorConfig &config,
    const det_types::ImagePreprocessInfo &preprocess_info)
{
    const float nms_threshold = config.iou_threshold;
    float conf_threshold = config.conf_threshold;
    if (conf_threshold < 0.0f) {
        conf_threshold = 0.0f;
    }

    if (nms_threshold > 0.0f && !detections.empty()) {
        //! Convert detections to format needed for NMS
        std::vector<cv::Rect2d> boxes;
        std::vector<float> scores;
        std::vector<int> indices;
        boxes.reserve(detections.size());
        scores.reserve(detections.size());

        for (const auto &det : detections) {
            boxes.emplace_back(det.xywh[0], det.xywh[1], det.xywh[2], det.xywh[3]);
            scores.push_back(det.score);
        }

        //! Apply NMS
        cv::dnn::NMSBoxes(boxes, scores, conf_threshold, nms_threshold, indices);

        //! Keep only detections that passed NMS
        std::vector<det_types::DetectedObject> filtered_detections;
        filtered_detections.reserve(indices.size());
        for (int idx : indices) {
            filtered_detections.push_back(std::move(detections[idx]));
        }
        detections = std::move(filtered_detections);
    }

    *output_result = yolo::restore_pose_coordinates(std::move(detections), preprocess_info);
}
} // namespace

void Postprocessor::postprocess_pose_detections(
    SingleImageOutput *output_result,
    std::vector<DetectedObject> detections,
    const ImagePreprocessInfo &preprocess_info) const
{
    if (!output_result) {
        return;
    }

    if (!m_config) {
        throw std::runtime_error("PoseModelPostprocessor config is not set");
    }

    RDX_PERF_SCOPE("det_postprocess_nms");
    apply_pose_nms_and_restore(output_result, std::move(detections), *m_config, preprocess_info);
}

// for a single image
void PoseModelPostprocessor::postprocess(
    det_types::SingleImageOutput *output_result,
    const float *model_output_values_numboxes,
    const std::array<int64_t, 2> &model_output_shape,
    const det_types::ImagePreprocessInfo &preprocess_info) const
{
    // model_output_batch_values_numboxes is a pointer to the tensor data,
    // the shape is (num_values, num_boxes), given by model_output_shape
    // where the first dimension is (x,y,w,h,score, kp1_x, kp1_y, kp1_score, kp2_x, kp2_y, kp2_score, ...)
    // and the second dimension is the boxes

    // nothing to do if output_result is not provided
    if (!output_result) {
        return;
    }

    // config is not set?
    if (!m_config) {
        throw std::runtime_error("PoseModelPostprocessor config is not set");
    }

    RDX_PERF_SCOPE("det_postprocess_nms");

    // get dimensions
    int64_t num_values = model_output_shape[0];
    int64_t num_objects = model_output_shape[1];

    // each object has 4 bbox values (x_center,y_center,width,height) + score + keypoints (x,y,score)
    int64_t num_keypoints = (num_values - 5) / 3;

    //! Process each potential object, convert to the format to (num_boxes, num_values), easier to iterate over boxes
    cv::Mat _object_data(num_values, num_objects, CV_32FC1, const_cast<float *>(model_output_values_numboxes));
    cv::Mat object_data;
    cv::transpose(_object_data, object_data);

    std::vector<DetectedObject> detections;

    for (int64_t obj = 0; obj < num_objects; obj++) {
        //! Get row data for this object
        const float *obj_data = object_data.ptr<float>(obj);

        //! Get confidence score
        float score = obj_data[4];

        //! Skip if below confidence threshold
        if (m_config->conf_threshold >= 0.0f && score < m_config->conf_threshold) {
            continue;
        }

        //! Extract bounding box
        float x_center = obj_data[0];
        float y_center = obj_data[1];
        float width = obj_data[2];
        float height = obj_data[3];

        //! Create detection object
        DetectedObject det;
        det.xywh = {x_center - width / 2, y_center - height / 2, width, height};
        det.score = score;

        // this model only detects human
        det.class_id = HumanClassId;

        //! Extract keypoints
        det.keypoints.resize(num_keypoints);
        for (int64_t k = 0; k < num_keypoints; k++) {
            int64_t kp_offset = 5 + k * 3;
            det.keypoints[k].xy = {obj_data[kp_offset], obj_data[kp_offset + 1]};
            det.keypoints[k].score = obj_data[kp_offset + 2];
        }

        detections.push_back(std::move(det));
    }

    apply_pose_nms_and_restore(output_result, std::move(detections), *m_config, preprocess_info);
}

} // namespace redoxi_works::inference::yolo8
