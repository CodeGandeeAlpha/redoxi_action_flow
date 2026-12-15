#pragma once

#include <redoxi_dnn_models/detection_types.hpp>
#include <utility>
#include <vector>

namespace redoxi_works::inference::yolo
{
/** @brief Edges of the 17-joint COCO skeleton, in ROS publication order. */
const std::vector<std::pair<int, int>> &coco_pose_connections();

/** @brief Reverse the model crop and scale exactly once for boxes and keypoints. */
detection::types::SingleImageOutput restore_pose_coordinates(
    std::vector<detection::types::DetectedObject> detections,
    const detection::types::ImagePreprocessInfo &preprocess_info);
} // namespace redoxi_works::inference::yolo
