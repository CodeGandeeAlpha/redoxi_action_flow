#pragma once

#include <json_struct/json_struct.h>
#include <nlohmann/json_fwd.hpp>

#include <redoxi_video_reader/backends/VideoCodecTypes.hpp>
#include <redoxi_video_reader/visibility_control.h>

namespace JS
{

/** @brief Serialize decoder options and reject unknown, mistyped, and invalid fields on input. */
template <>
struct REDOXI_VIDEO_READER_PUBLIC TypeHandler<redoxi_works::video_readers::DecoderOptions> {
    using Options = redoxi_works::video_readers::DecoderOptions;

    /** @brief Parse one JSON object with optional decoder tuning fields. */
    static Error to(Options &options, ParseContext &context);

    /** @brief Serialize the decoder tuning as a JSON object. */
    static void from(const Options &options, Token &token, Serializer &serializer);
};

/** @brief Serialize scaler options and reject unknown, mistyped, and invalid fields on input. */
template <>
struct REDOXI_VIDEO_READER_PUBLIC TypeHandler<redoxi_works::video_readers::ScalerOptions> {
    using Options = redoxi_works::video_readers::ScalerOptions;

    /** @brief Parse one JSON object with optional scaler tuning fields. */
    static Error to(Options &options, ParseContext &context);

    /** @brief Serialize the scaler tuning as a JSON object. */
    static void from(const Options &options, Token &token, Serializer &serializer);
};

} // namespace JS

namespace redoxi_works::video_readers
{

/** @brief Identify which reader JSON source fields require validation. */
enum class VideoReaderSource { File, Rtsp, Usb };

/** @brief Reject source-specific JSON types that json_struct would otherwise coerce. */
REDOXI_VIDEO_READER_PUBLIC
void validate_video_reader_node_json(const nlohmann::json &params, VideoReaderSource source);

} // namespace redoxi_works::video_readers
