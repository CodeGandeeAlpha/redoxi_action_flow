#pragma once

#include <yolo8_series/detection/Yolo8ObjectDetTypes.hpp>
#include <yolo_common/YoloBaseNode.hpp>

namespace redoxi_works::model_nodes::yolo8
{
using Yolo8ObjectDetNode = yolo::YoloBaseNode<detection::InferenceModel>;
} // namespace redoxi_works::model_nodes::yolo8
