#include <redoxi_inference_rdk/RdkModelInference.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace redoxi_works::inference::rdk
{
namespace
{
size_t multiply(size_t a, size_t b)
{
    if (b && a > std::numeric_limits<size_t>::max() / b)
        throw std::invalid_argument("RDK tensor size overflow");
    return a * b;
}

size_t offset_of(const RdkTensorDescriptor &d, size_t linear, size_t &scale_index)
{
    size_t offset = 0;
    scale_index = 0;
    for (size_t axis = d.shape.size(); axis-- > 0;) {
        const size_t coordinate = linear % static_cast<size_t>(d.shape[axis]);
        linear /= static_cast<size_t>(d.shape[axis]);
        offset += coordinate * d.byte_strides[axis];
        if (d.scales.size() > 1 && axis == static_cast<size_t>(d.quantize_axis)) scale_index = coordinate;
    }
    return offset;
}

float zero_at(const RdkTensorDescriptor &d, size_t index)
{
    return d.zero_points.empty() ? 0.0f : static_cast<float>(d.zero_points[d.zero_points.size() == 1 ? 0 : index]);
}
} // namespace

RdkModelPortInfo::RdkModelPortInfo(RdkTensorDescriptor descriptor) : m_native(std::move(descriptor))
{
    const auto &d = m_native;
    if (d.name.empty() || d.shape.empty() || d.shape.size() != d.byte_strides.size() || d.byte_size == 0)
        throw std::invalid_argument("RDK tensor has missing name, shape, strides, or storage");
    const size_t element_bytes = d.native_type == NativeType::Float32 ? sizeof(float) : 1;
    size_t dense_stride = element_bytes;
    m_count = 1;
    m_dense = true;
    for (size_t axis = d.shape.size(); axis-- > 0;) {
        if (d.shape[axis] <= 0 || d.byte_strides[axis] == 0)
            throw std::invalid_argument("RDK supports positive static tensor dimensions and strides only");
        const size_t dimension = static_cast<size_t>(d.shape[axis]);
        m_dense = m_dense && (dimension == 1 || d.byte_strides[axis] == dense_stride);
        dense_stride = multiply(dense_stride, dimension);
        m_count = multiply(m_count, dimension);
    }
    // Check physical storage order independently of logical axis order.
    std::vector<size_t> axes;
    for (size_t axis = 0; axis < d.shape.size(); ++axis) if (d.shape[axis] > 1) axes.push_back(axis);
    std::sort(axes.begin(), axes.end(), [&](size_t a, size_t b) { return d.byte_strides[a] < d.byte_strides[b]; });
    size_t span = element_bytes;
    for (size_t axis : axes) {
        if (d.byte_strides[axis] < span) throw std::invalid_argument("RDK tensor has overlapping strides");
        const size_t extension = multiply(static_cast<size_t>(d.shape[axis] - 1), d.byte_strides[axis]);
        if (extension > std::numeric_limits<size_t>::max() - span)
            throw std::invalid_argument("RDK tensor stride overflow");
        span += extension;
    }
    if (span > d.byte_size) throw std::invalid_argument("RDK tensor strides exceed native storage");
    if (d.native_type == NativeType::Int8 && d.scales.empty())
        throw std::invalid_argument("Unscaled int8 has no supported host tensor representation");
    if (!d.scales.empty()) {
        if (d.native_type == NativeType::Float32 ||
            (d.scales.size() != 1 && (d.quantize_axis < 0 ||
             static_cast<size_t>(d.quantize_axis) >= d.shape.size() ||
             d.scales.size() != static_cast<size_t>(d.shape[d.quantize_axis]))) ||
            (!d.zero_points.empty() && d.zero_points.size() != 1 && d.zero_points.size() != d.scales.size()))
            throw std::invalid_argument("Invalid RDK quantization dimensions");
        for (float scale : d.scales)
            if (!std::isfinite(scale) || scale <= 0) throw std::invalid_argument("Invalid RDK quantization scale");
        for (int32_t zero : d.zero_points)
            if (d.native_type == NativeType::Int8 ? (zero < -128 || zero > 127) : (zero < 0 || zero > 255))
                throw std::invalid_argument("Invalid RDK quantization zero point");
    } else if (!d.zero_points.empty()) {
        throw std::invalid_argument("RDK zero points require quantization scales");
    }
    m_name = d.name;
    m_shape = d.shape;
    m_is_input = d.is_input;
    m_tensor_format = d.format;
    m_dtype_str = d.native_type == NativeType::UInt8 && d.scales.empty() ? "uint8" : "float32";
}

RdkPortData::RdkPortData(std::shared_ptr<const RdkModelPortInfo> info) : m_info(std::move(info))
{
    if (!m_info || !m_info->element_count()) throw std::invalid_argument("Unconfigured RDK port");
    if (get_dtype_str() == "float32") m_float.resize(m_info->element_count());
    else m_byte.resize(m_info->element_count());
}
std::vector<int64_t> RdkPortData::get_shape() const { return m_info ? m_info->get_shape() : std::vector<int64_t>{}; }
std::string RdkPortData::get_dtype_str() const { return m_info ? m_info->get_dtype_str() : ""; }

int RdkPortData::set_tensor_data(const float *data, std::vector<int64_t> shape, std::optional<TensorFormat> format)
{
    if (!data || !m_info || get_dtype_str() != "float32" || shape != get_shape() ||
        (format && *format != m_info->get_tensor_format())) return -1;
    std::copy_n(data, m_float.size(), m_float.data());
    m_valid = true;
    return 0;
}
int RdkPortData::set_tensor_data(const uint8_t *data, std::vector<int64_t> shape, std::optional<TensorFormat> format)
{
    if (!data || !m_info || get_dtype_str() != "uint8" || shape != get_shape() ||
        (format && *format != m_info->get_tensor_format())) return -1;
    std::copy_n(data, m_byte.size(), m_byte.data());
    m_valid = true;
    return 0;
}

int RdkPortData::get_tensor_data(const float **out) const
{
    if (!out) return -1;
    *out = nullptr;
    if (!m_valid || get_dtype_str() != "float32") return -1;
    *out = m_float.data();
    return 0;
}
int RdkPortData::get_tensor_data(float **out)
{
    if (!out) return -1;
    *out = nullptr;
    if (!m_valid || get_dtype_str() != "float32") return -1;
    *out = m_float.data();
    return 0;
}
int RdkPortData::get_tensor_data(const uint8_t **out) const
{
    if (!out) return -1;
    *out = nullptr;
    if (!m_valid || get_dtype_str() != "uint8") return -1;
    *out = m_byte.data();
    return 0;
}
int RdkPortData::get_tensor_data(uint8_t **out)
{
    if (!out) return -1;
    *out = nullptr;
    if (!m_valid || get_dtype_str() != "uint8") return -1;
    *out = m_byte.data();
    return 0;
}

void RdkPortData::copy_to_native(void *destination, size_t bytes) const
{
    if (!m_valid || !m_info || !destination || bytes < m_info->native_descriptor().byte_size)
        throw std::invalid_argument("Missing RDK input or insufficient native storage");
    const auto &d = m_info->native_descriptor();
    auto *target = static_cast<uint8_t *>(destination);
    std::memset(target, 0, d.byte_size);
    if (m_info->is_dense() && d.scales.empty()) {
        if (get_dtype_str() == "float32") std::memcpy(target, m_float.data(), m_float.size() * sizeof(float));
        else std::memcpy(target, m_byte.data(), m_byte.size());
        return;
    }
    for (size_t i = 0; i < m_info->element_count(); ++i) {
        size_t q;
        const size_t offset = offset_of(d, i, q);
        if (d.native_type == NativeType::Float32) std::memcpy(target + offset, &m_float[i], sizeof(float));
        else if (d.scales.empty()) target[offset] = m_byte[i];
        else {
            if (!std::isfinite(m_float[i])) throw std::invalid_argument("Non-finite quantized RDK input");
            const float value = std::nearbyint(m_float[i] / d.scales[q] + zero_at(d, q));
            if (d.native_type == NativeType::Int8) {
                const auto raw = static_cast<int8_t>(std::clamp(value, -128.0f, 127.0f));
                std::memcpy(target + offset, &raw, 1);
            } else target[offset] = static_cast<uint8_t>(std::clamp(value, 0.0f, 255.0f));
        }
    }
}

void RdkPortData::copy_from_native(const void *source, size_t bytes)
{
    m_valid = false;
    if (!m_info || !source || bytes < m_info->native_descriptor().byte_size)
        throw std::invalid_argument("Missing RDK output or insufficient native storage");
    const auto &d = m_info->native_descriptor();
    const auto *origin = static_cast<const uint8_t *>(source);
    if (m_info->is_dense() && d.scales.empty()) {
        if (get_dtype_str() == "float32") std::memcpy(m_float.data(), origin, m_float.size() * sizeof(float));
        else std::memcpy(m_byte.data(), origin, m_byte.size());
    } else {
        for (size_t i = 0; i < m_info->element_count(); ++i) {
            size_t q;
            const size_t offset = offset_of(d, i, q);
            if (d.native_type == NativeType::Float32) std::memcpy(&m_float[i], origin + offset, sizeof(float));
            else if (d.scales.empty()) m_byte[i] = origin[offset];
            else {
                float raw = origin[offset];
                if (d.native_type == NativeType::Int8) {
                    int8_t signed_value;
                    std::memcpy(&signed_value, origin + offset, 1);
                    raw = signed_value;
                }
                m_float[i] = (raw - zero_at(d, q)) * d.scales[q];
            }
        }
    }
    m_valid = true;
}
} // namespace redoxi_works::inference::rdk
