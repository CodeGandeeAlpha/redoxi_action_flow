#pragma once

#include <yolo_common/YoloBaseTypes.hpp>
#include <redoxi_dnn_models/yolo8/Yolo8DetectionModel.hpp>

namespace redoxi_works::model_nodes::yolo8::detection
{
using InferenceModel = redoxi_works::inference::yolo8::Yolo8DetectionModel;
using InferenceResource = yolo::InferenceResource<InferenceModel>;
using InitConfig = yolo::InitConfig<InferenceModel>;
using RuntimeConfig = yolo::RuntimeConfig<InferenceModel>;
} // namespace redoxi_works::model_nodes::yolo8::detection
