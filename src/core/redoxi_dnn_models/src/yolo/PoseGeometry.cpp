#include <redoxi_dnn_models/_pch.hpp>
#include <redoxi_dnn_models/yolo/PoseGeometry.hpp>

namespace redoxi_works::inference::yolo
{
const std::vector<std::pair<int, int>> &
    coco_pose_connections()
{
    static const std::vector<std::pair<int, int>> connections = {
        {15, 13}, {13, 11}, {16, 14}, {14, 12}, {11, 12}, {5, 11}, {6, 12}, {5, 6}, {5, 7}, {6, 8}, {7, 9}, {8, 10}, {1, 2}, {0, 1}, {0, 2}, {1, 3}, {2, 4}, {3, 5}, {4, 6}};
    return connections;
}

detection::types::SingleImageOutput restore_pose_coordinates(
    std::vector<detection::types::DetectedObject> detections,
    const detection::types::ImagePreprocessInfo &preprocess_info)
{
    detection::types::SingleImageOutput result;
    result.source_image_size = preprocess_info.source_image_size;
    if (!detections.empty()) {
        // transform all coordinates from model input space to source image space
        const auto dx_model = -preprocess_info.roi_in_model_input_image.x;
        const auto dy_model = -preprocess_info.roi_in_model_input_image.y;
        const auto scale_x = preprocess_info.roi_in_source_image.width /
                             static_cast<float>(preprocess_info.roi_in_model_input_image.width);
        const auto scale_y = preprocess_info.roi_in_source_image.height /
                             static_cast<float>(preprocess_info.roi_in_model_input_image.height);
        const auto dx_source = preprocess_info.roi_in_source_image.x;
        const auto dy_source = preprocess_info.roi_in_source_image.y;

        for (auto &det : detections) {
            det.xywh[0] = (det.xywh[0] + dx_model) * scale_x + dx_source;
            det.xywh[1] = (det.xywh[1] + dy_model) * scale_y + dy_source;
            det.xywh[2] *= scale_x;
            det.xywh[3] *= scale_y;

            // transform keypoints
            for (auto &kp : det.keypoints) {
                kp.xy[0] = (kp.xy[0] + dx_model) * scale_x + dx_source;
                kp.xy[1] = (kp.xy[1] + dy_model) * scale_y + dy_source;
            }
        }
    }

    result.objects = std::move(detections);
    return result;
}
} // namespace redoxi_works::inference::yolo
