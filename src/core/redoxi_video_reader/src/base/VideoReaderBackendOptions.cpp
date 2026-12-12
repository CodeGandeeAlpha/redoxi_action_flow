#include <redoxi_video_reader/base/VideoReaderBackendOptions.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <initializer_list>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <type_traits>
#include <variant>

#include <nlohmann/json.hpp>

namespace
{

using redoxi_works::video_readers::DecoderOptions;
using redoxi_works::video_readers::ScalerOptions;

template <typename Options>
struct Field {
    std::string_view name;
    std::variant<int Options::*, bool Options::*> member;
};

constexpr std::array<Field<DecoderOptions>, 4> kDecoderFields{{
    {"input_buffer_count", &DecoderOptions::input_buffer_count},
    {"output_buffer_count", &DecoderOptions::output_buffer_count},
    {"dequeue_timeout_ms", &DecoderOptions::dequeue_timeout_ms},
    {"thread_count", &DecoderOptions::thread_count},
}};

constexpr std::array<Field<ScalerOptions>, 3> kScalerFields{{
    {"output_buffer_count", &ScalerOptions::output_buffer_count},
    {"timeout_ms", &ScalerOptions::timeout_ms},
    {"output_cached", &ScalerOptions::output_cached},
}};

bool read_value(int &value, JS::ParseContext &context)
{
    if (context.token.value_type != JS::Type::Number) {
        return false;
    }
    const auto &data = context.token.value;
    const char *end = data.data + data.size;
    const auto parsed = std::from_chars(data.data, end, value);
    return parsed.ec == std::errc{} && parsed.ptr == end;
}

bool read_value(bool &value, JS::ParseContext &context)
{
    return context.token.value_type == JS::Type::Bool &&
           JS::TypeHandler<bool>::to(value, context) == JS::Error::NoError;
}

template <typename Options, std::size_t N>
JS::Error read_options(Options &options, JS::ParseContext &context,
                       std::string_view group, const std::array<Field<Options>, N> &fields)
{
    if (context.token.value_type != JS::Type::ObjectStart) {
        return context.tokenizer.updateErrorContext(
            JS::Error::ExpectedObjectStart, std::string(group) + " must be an object");
    }
    std::array<bool, N> assigned{};
    Options parsed = options;
    for (;;) {
        const auto error = context.nextToken();
        if (error != JS::Error::NoError) {
            return error;
        }
        if (context.token.value_type == JS::Type::ObjectEnd) {
            break;
        }
        const std::string_view name(context.token.name.data, context.token.name.size);
        const auto field = std::find_if(fields.begin(), fields.end(),
                                        [name](const auto &entry) { return entry.name == name; });
        const std::string path = std::string(group) + "." + std::string(name);
        if (field == fields.end()) {
            return context.tokenizer.updateErrorContext(
                JS::Error::IllegalDataValue, path + " is unknown");
        }
        const auto index = static_cast<std::size_t>(field - fields.begin());
        if (assigned[index]) {
            return context.tokenizer.updateErrorContext(
                JS::Error::IllegalDataValue, path + " is duplicated");
        }
        if (!std::visit([&](auto member) { return read_value(parsed.*member, context); },
                        field->member)) {
            return context.tokenizer.updateErrorContext(
                JS::Error::IllegalDataValue, path + " has an invalid type or integer range");
        }
        assigned[index] = true;
    }
    if (const char *error = parsed.validation_error()) {
        return context.tokenizer.updateErrorContext(JS::Error::IllegalDataValue, error);
    }
    options = parsed;
    return JS::Error::NoError;
}

template <typename Options, std::size_t N>
void write_options(const Options &options, JS::Token &token, JS::Serializer &serializer,
                   const std::array<Field<Options>, N> &fields)
{
    token.value_type = JS::Type::ObjectStart;
    token.value = JS::DataRef("{");
    serializer.write(token);
    for (const auto &field : fields) {
        token.name = JS::DataRef(field.name.data(), field.name.size());
        token.name_type = JS::Type::String;
        std::visit([&](auto member) {
            using Value = std::decay_t<decltype(options.*member)>;
            JS::TypeHandler<Value>::from(options.*member, token, serializer);
        }, field.member);
    }
    token.name = JS::DataRef("");
    token.value_type = JS::Type::ObjectEnd;
    token.value = JS::DataRef("}");
    serializer.write(token);
}

} // namespace

namespace JS
{

Error TypeHandler<DecoderOptions>::to(Options &options, ParseContext &context)
{
    return read_options(options, context, "decoder_options", kDecoderFields);
}

void TypeHandler<DecoderOptions>::from(const Options &options, Token &token, Serializer &serializer)
{
    write_options(options, token, serializer, kDecoderFields);
}

Error TypeHandler<ScalerOptions>::to(Options &options, ParseContext &context)
{
    return read_options(options, context, "scaler_options", kScalerFields);
}

void TypeHandler<ScalerOptions>::from(const Options &options, Token &token, Serializer &serializer)
{
    write_options(options, token, serializer, kScalerFields);
}

} // namespace JS

namespace redoxi_works::video_readers
{
namespace
{

using Json = nlohmann::json;

template <typename Predicate>
void require_fields(const Json &object, const std::string &path,
                    std::initializer_list<const char *> fields, Predicate predicate,
                    const char *expected)
{
    for (const auto *field : fields) {
        const auto value = object.find(field);
        if (value != object.end() && !predicate(*value)) {
            throw std::invalid_argument(path + "." + field + " must be " + expected);
        }
    }
}

template <typename Int>
bool is_int(const Json &value)
{
    if (value.is_number_unsigned()) {
        return value.get<uint64_t>() <= static_cast<uint64_t>(std::numeric_limits<Int>::max());
    }
    if (!value.is_number_integer()) {
        return false;
    }
    const auto number = value.get<int64_t>();
    return number >= std::numeric_limits<Int>::min() && number <= std::numeric_limits<Int>::max();
}

void validate_source_fields(const Json &init, VideoReaderSource source)
{
    const auto is_string = [](const Json &value) { return value.is_string(); };
    const auto is_bool = [](const Json &value) { return value.is_boolean(); };
    require_fields(init, "init_config", {"decoder_backend", "scaler_backend"}, is_string, "a string");
    switch (source) {
        case VideoReaderSource::File:
            require_fields(init, "init_config", {"video_url"}, is_string, "a string");
            require_fields(init, "init_config", {"auto_replay"}, is_bool, "a boolean");
            break;
        case VideoReaderSource::Rtsp:
            require_fields(init, "init_config", {"stream_url", "protocol", "rtsp_transport"},
                           is_string, "a string");
            require_fields(init, "init_config", {"reconnect_enabled", "drop_stale_frames"},
                           is_bool, "a boolean");
            require_fields(init, "init_config",
                           {"connect_timeout_ms", "read_timeout_ms", "reconnect_initial_delay_ms",
                            "reconnect_max_delay_ms", "max_reconnect_attempts", "live_queue_capacity"},
                           is_int<int>, "a signed 32-bit integer");
            break;
        case VideoReaderSource::Usb:
            require_fields(init, "init_config", {"device_path", "pixel_format"}, is_string, "a string");
            require_fields(init, "init_config", {"reconnect_enabled"}, is_bool, "a boolean");
            require_fields(init, "init_config",
                           {"capture_width", "capture_height", "capture_fps", "v4l2_buffer_count",
                            "read_timeout_ms", "reconnect_delay_ms"},
                           is_int<int>, "a signed 32-bit integer");
            break;
    }
}

} // namespace

void validate_video_reader_node_json(const Json &params, VideoReaderSource source)
{
    require_fields(params, "node", {"init_config", "runtime_config"},
                   [](const Json &value) { return value.is_object(); }, "an object");
    if (params.contains("init_config")) {
        validate_source_fields(params.at("init_config"), source);
    }
    if (!params.contains("runtime_config")) {
        return;
    }
    const auto &runtime = params.at("runtime_config");
    require_fields(runtime, "runtime_config", {"output_image_encoding"},
                   [](const Json &value) { return value.is_string(); }, "a string");
    require_fields(runtime, "runtime_config", {"output_image_size"},
                   [](const Json &value) { return value.is_object(); }, "an object");
    if (runtime.contains("output_image_size")) {
        require_fields(runtime.at("output_image_size"), "runtime_config.output_image_size",
                       {"width", "height"}, is_int<int>, "a signed 32-bit integer");
    }
    if (source == VideoReaderSource::File) {
        require_fields(runtime, "runtime_config", {"video_start_time", "video_end_time"},
                       is_int<int64_t>, "a signed 64-bit integer");
    }
}

} // namespace redoxi_works::video_readers
