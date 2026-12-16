#pragma once

#include <redoxi_dnn_models/redoxi_dnn_models.hpp>
#include <redoxi_inference/default_impl.hpp>
#include <json_struct/json_struct.h>
#include <charconv>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace redoxi_works::inference::pose
{

/** @brief Backend-specific settings forwarded to the RDK runtime. */
struct RdkModelOptions {
    std::string model_name;
    int64_t task_timeout_ms = rdk_config::DefaultTaskTimeoutMs;
    std::string tensor_format = "nchw";

    /** @brief Check the SDK wait range and feature-map interpretations. */
    void validate() const
    {
        if (task_timeout_ms < 1 || task_timeout_ms > std::numeric_limits<int32_t>::max()) {
            throw std::invalid_argument("rdk.task_timeout_ms must be in [1, 2147483647]");
        }
        if (tensor_format != "nchw" && tensor_format != "nhwc") {
            throw std::invalid_argument("rdk.tensor_format must be 'nchw' or 'nhwc'");
        }
    }

    /** @brief Compare all RDK settings. */
    bool operator==(const RdkModelOptions &other) const
    {
        return values() == other.values();
    }

    /** @brief Order configurations by model name, timeout, then tensor format. */
    bool operator<(const RdkModelOptions &other) const
    {
        return values() < other.values();
    }

    JS_OBJECT(JS_MEMBER(model_name), JS_MEMBER(task_timeout_ms), JS_MEMBER(tensor_format));

  private:
    std::tuple<const std::string &, const int64_t &, const std::string &> values() const
    {
        return std::tie(model_name, task_timeout_ms, tensor_format);
    }
};

/** @brief Initialization configuration for a pose model wrapper. */
class PoseModelConfig : public defaults::DefaultKeyValueStore
{
  public:
    using Ptr = std::shared_ptr<PoseModelConfig>;
    using ConstPtr = std::shared_ptr<const PoseModelConfig>;

    /** @brief Scalar settings available through the model key store. */
    struct AcceptableKeys {
        inline static constexpr auto RtmoMode = "rtmo_mode";
        inline static constexpr auto ModelPath = common_config_keys::ModelPath;
        inline static constexpr auto DeviceType = common_config_keys::DeviceType;
        inline static constexpr auto DeviceIndex = common_config_keys::DeviceIndex;
    };

  public:
    /** @brief Register the wrapper's scalar keys with their default values. */
    PoseModelConfig()
    {
        register_key(KeyInfo{AcceptableKeys::RtmoMode,
                             "string", "RTMO execution mode"},
                     &m_rtmo_mode);
        register_key(KeyInfo{AcceptableKeys::ModelPath,
                             "string", "The path to the model file"},
                     &m_model_path);
        register_key(KeyInfo{AcceptableKeys::DeviceType,
                             "string", "The type of the device"},
                     &m_device_type);
        register_key(KeyInfo{AcceptableKeys::DeviceIndex,
                             "int64", "The index of the device"},
                     &m_device_index);
    }

    /** @brief Copy options while binding key lookups to this object's own storage. */
    PoseModelConfig(const PoseModelConfig &other)
        : PoseModelConfig()
    {
        *this = other;
    }

    /** @brief Replace configuration values without copying the key-store pointers. */
    PoseModelConfig &operator=(const PoseModelConfig &other)
    {
        m_model_path = other.m_model_path;
        m_rtmo_mode = other.m_rtmo_mode;
        m_device_type = other.m_device_type;
        m_device_index = other.m_device_index;
        rdk = other.rdk;
        return *this;
    }

    /** @brief Compare the complete wrapper and backend configuration. */
    bool operator==(const PoseModelConfig &other) const
    {
        return std::tie(m_model_path, m_rtmo_mode, m_device_type, m_device_index, rdk) ==
               std::tie(other.m_model_path, other.m_rtmo_mode, other.m_device_type, other.m_device_index, other.rdk);
    }

    /** @brief Order complete configurations for associative containers. */
    bool operator<(const PoseModelConfig &other) const
    {
        return std::tie(m_model_path, m_rtmo_mode, m_device_type, m_device_index, rdk) <
               std::tie(other.m_model_path, other.m_rtmo_mode, other.m_device_type, other.m_device_index, other.rdk);
    }

    /** @brief Reject unsupported device routes, indices, and option combinations. */
    void validate() const
    {
        using namespace common_device_types;
        if (m_device_type != RDK && m_device_type != CPU && m_device_type != CUDA &&
            m_device_type != RKNPU && m_device_type != MPS) {
            throw std::invalid_argument("Unsupported device_type: " + m_device_type);
        }
        if (!m_rtmo_mode.empty()) {
            if (m_rtmo_mode == "full_cpu") {
                if (m_device_type != CPU) throw std::invalid_argument("rtmo_mode=full_cpu requires device_type=cpu");
            } else if (m_rtmo_mode == "bpu_mixed" || m_rtmo_mode == "bpu_lookup") {
                if (m_device_type != RDK) throw std::invalid_argument("BPU rtmo_mode requires device_type=rdk");
            } else {
                throw std::invalid_argument("rtmo_mode must be full_cpu, bpu_mixed or bpu_lookup");
            }
        }
        if (rdk && m_device_type != RDK) {
            throw std::invalid_argument("rdk options require device_type='rdk'");
        }
        if (m_device_type == RKNPU) {
            if (m_device_index < -2 || m_device_index > 2) {
                throw std::invalid_argument("device_index must be in [-2, 2] for device_type='rknpu'");
            }
        } else if (m_device_type == CUDA) {
            if (m_device_index < 0 || m_device_index > std::numeric_limits<int32_t>::max()) {
                throw std::invalid_argument("device_index must be in [0, 2147483647] for device_type='cuda'");
            }
        } else if (m_device_index != 0) {
            throw std::invalid_argument("device_index must be 0 for device_type='" + m_device_type + "'");
        }
        if (rdk) {
            rdk->validate();
        }
    }

    /** @brief Path to the primary runtime artifact. */
    const std::string &model_path() const noexcept { return m_model_path; }

    /** @brief RTMO execution mode, empty for other model families. */
    const std::string &rtmo_mode() const noexcept { return m_rtmo_mode; }

    /** @brief Configured backend identifier. */
    const std::string &device_type() const noexcept { return m_device_type; }

    /** @brief Options explicitly supplied for RDK, if any. */
    std::optional<RdkModelOptions> rdk;

  protected:
    std::string m_model_path;
    std::string m_rtmo_mode;
    std::string m_device_type = common_device_types::CPU;
    int64_t m_device_index = 0;

  public:
    JS_OBJECT(JS_MEMBER_WITH_NAME(m_model_path, "model_path"),
              JS_MEMBER_WITH_NAME(m_rtmo_mode, "rtmo_mode"),
              JS_MEMBER_WITH_NAME(m_device_type, "device_type"),
              JS_MEMBER_WITH_NAME(m_device_index, "device_index"),
              JS_MEMBER(rdk));
};

/** @brief Filtering policy for a detector response. */
class PostprocessorConfig
{
  public:
    // negative value to mean no threshold
    float conf_threshold = 0.25;
    float iou_threshold = 0.45;

    // output class selections, if not set, all classes are selected
    // the key is the class id, the value is the class name
    // std::optional<std::unordered_map<int64_t, std::string>> selected_classes;

    // output class selections, specified by id, if not set, all classes are selected
    std::optional<std::unordered_set<int>> selected_class_ids;

    // output class selections, specified by id (string representation) to name mapping,
    // if not set, all classes are selected
    // for example, if id_name_map is {"0": "person", "1": "dog", "2": "cat"},
    // then the output class selections will be "person", "dog", "cat", whose class ids are 0, 1, 2
    // this is not very efficient, but required by json_struct to use std data types
    // for any id that has no name mapping, the id is used as the class name
    std::optional<std::unordered_map<std::string, std::string>> id_name_map;

    JS_OBJECT(JS_MEMBER(conf_threshold),
              JS_MEMBER(iou_threshold),
              JS_MEMBER(selected_class_ids),
              JS_MEMBER(id_name_map));
};

} // namespace redoxi_works::inference::pose

namespace JS
{
namespace detail
{
struct ModelConfigSerializerTag;

// json_struct's scalar handlers can coerce numeric strings and fractions.
inline Error read_model_field(ParseContext &context, std::string &value)
{
    if (context.token.value_type != Type::String) {
        return Error::IllegalPropertyType;
    }
    return TypeHandler<std::string>::to(value, context);
}

inline Error read_model_field(ParseContext &context, int64_t &value)
{
    if (context.token.value_type != Type::Number) {
        return Error::IllegalPropertyType;
    }
    const char *begin = context.token.value.data;
    const char *end = begin + context.token.value.size;
    const auto [parsed_end, error] = std::from_chars(begin, end, value);
    return error == std::errc{} && parsed_end == end ? Error::NoError : Error::FailedToParseInt;
}

template <typename Config, typename ReadField>
Error read_model_object(Config &config, ParseContext &context,
                        std::string_view prefix, ReadField read_field)
{
    if (context.token.value_type != Type::ObjectStart) {
        return context.tokenizer.updateErrorContext(Error::ExpectedObjectStart, std::string(prefix));
    }
    for (auto error = context.nextToken(); error == Error::NoError; error = context.nextToken()) {
        if (context.token.value_type == Type::ObjectEnd) {
            try {
                config.validate();
            } catch (const std::invalid_argument &failure) {
                return context.tokenizer.updateErrorContext(Error::IllegalDataValue, failure.what());
            }
            return Error::NoError;
        }
        const std::string_view name(context.token.name.data, context.token.name.size);
        const auto field_error = read_field(name);
        if (field_error != Error::NoError) {
            if (context.tokenizer.errorContext().error != Error::NoError) {
                return field_error;
            }
            return context.tokenizer.updateErrorContext(field_error, std::string(prefix) + std::string(name));
        }
    }
    return context.error;
}
} // namespace detail

/** @brief Strict parser for the nested RDK backend option group. */
template <>
struct TypeHandler<redoxi_works::inference::pose::RdkModelOptions>
    : TypeHandler<redoxi_works::inference::pose::RdkModelOptions, detail::ModelConfigSerializerTag> {
    using Config = redoxi_works::inference::pose::RdkModelOptions;

    /** @brief Parse and validate known option fields without scalar coercion. */
    static Error to(Config &config, ParseContext &context)
    {
        using namespace redoxi_works::inference::rdk_config;
        return detail::read_model_object(config, context, "rdk.", [&](std::string_view name) {
            if (name == ModelName) {
                return detail::read_model_field(context, config.model_name);
            }
            if (name == TaskTimeoutMs) {
                return detail::read_model_field(context, config.task_timeout_ms);
            }
            if (name == TensorFormat) {
                return detail::read_model_field(context, config.tensor_format);
            }
            return Error::IllegalPropertyName;
        });
    }
};

/** @brief Strict parser for a pose model initialization object. */
template <>
struct TypeHandler<redoxi_works::inference::pose::PoseModelConfig>
    : TypeHandler<redoxi_works::inference::pose::PoseModelConfig, detail::ModelConfigSerializerTag> {
    using Config = redoxi_works::inference::pose::PoseModelConfig;

    /** @brief Parse and validate model routing and backend options transactionally. */
    static Error to(Config &config, ParseContext &context)
    {
        using Keys = Config::AcceptableKeys;
        Config parsed;
        const auto result = detail::read_model_object(parsed, context, "model_configs.", [&](std::string_view name) {
            if (name == Keys::RtmoMode && context.token.value_type == Type::Null) {
                // Python serializes an omitted optional mode as JSON null.
                parsed.set_string(Keys::RtmoMode, "");
                return Error::NoError;
            }
            if (name == Keys::ModelPath || name == Keys::RtmoMode || name == Keys::DeviceType) {
                std::string value;
                const auto error = detail::read_model_field(context, value);
                if (error == Error::NoError) {
                    parsed.set_string(std::string(name), value);
                }
                return error;
            }
            if (name == Keys::DeviceIndex) {
                int64_t value = 0;
                const auto error = detail::read_model_field(context, value);
                if (error == Error::NoError) {
                    parsed.set_int(Keys::DeviceIndex, value);
                }
                return error;
            }
            if (name == "rdk") {
                if (context.token.value_type == Type::Null) {
                    parsed.rdk.reset();
                    return Error::NoError;
                }
                return TypeHandler<redoxi_works::inference::pose::RdkModelOptions>::to(parsed.rdk.emplace(), context);
            }
            return Error::IllegalPropertyName;
        });
        if (result == Error::NoError) {
            config = parsed;
        }
        return result;
    }
};
} // namespace JS
