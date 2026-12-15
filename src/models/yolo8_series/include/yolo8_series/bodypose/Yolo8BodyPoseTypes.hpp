#pragma once

#include <yolo_common/YoloBaseTypes.hpp>
#include <redoxi_dnn_models/yolo8/Yolo8PoseModel.hpp>

namespace redoxi_works::model_nodes::yolo8::bodypose
{
using InferenceModel = redoxi_works::inference::yolo8::Yolo8PoseModel;
using InferenceResource = redoxi_works::model_nodes::yolo::InferenceResource<InferenceModel>;
using InitConfig = redoxi_works::model_nodes::yolo::InitConfig<InferenceModel>;
using RuntimeConfig = redoxi_works::model_nodes::yolo::RuntimeConfig<InferenceModel>;

} // namespace redoxi_works::model_nodes::yolo8::bodypose
