#include <redoxi_video_reader_rdk/RdkMediaCodecDecoder.hpp>
#include <redoxi_video_reader_rdk/RdkPymFrameScaler.hpp>

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    redoxi_works::video_readers::rdk::RdkMediaCodecDecoder,
    redoxi_works::video_readers::IVideoDecoder)

PLUGINLIB_EXPORT_CLASS(
    redoxi_works::video_readers::rdk::RdkPymFrameScaler,
    redoxi_works::video_readers::IFrameScaler)
