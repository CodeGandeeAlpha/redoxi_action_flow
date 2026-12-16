#pragma once

#include <yolo8_series/detection/Yolo8ObjectDetTypes.hpp>
#include <pose_common/DetectorNode.hpp>

namespace redoxi_works::model_nodes::yolo8
{
using Yolo8ObjectDetNode = pose::DetectorNode<detection::InferenceModel>;
} // namespace redoxi_works::model_nodes::yolo8
