#include <redoxi_dnn_models/_pch.hpp>

#include <redoxi_dnn_models/yolo/YoloPreprocessor.hpp>
#include <redoxi_common_cpp/image_proc/utils.hpp>
#include <sensor_msgs/image_encodings.hpp>

namespace redoxi_works::inference::yolo
{
void YoloPreprocessor::init(const YoloPreprocessorConfig &config)
{
    m_config = config;
}
} // namespace redoxi_works::inference::yolo
