#pragma once

#include <pose_common/DetectorTypes.hpp>
#include <redoxi_dnn_models/yolo8/Yolo8DetectionModel.hpp>

namespace redoxi_works::model_nodes::yolo8::detection
{
using InferenceModel = redoxi_works::inference::yolo8::Yolo8DetectionModel;
using InferenceResource = pose::InferenceResource<InferenceModel>;
using InitConfig = pose::InitConfig<InferenceModel>;
using RuntimeConfig = pose::RuntimeConfig<InferenceModel>;
} // namespace redoxi_works::model_nodes::yolo8::detection
