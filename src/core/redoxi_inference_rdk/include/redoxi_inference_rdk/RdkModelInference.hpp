#pragma once

#include <redoxi_inference/default_impl.hpp>
#include <redoxi_inference_rdk/visibility_control.h>
#include <cstddef>
#include <cstdint>

namespace redoxi_works::inference::rdk
{
/** @brief Configuration for one static S100 HBM model. */
class REDOXI_INFERENCE_RDK_PUBLIC RdkModelConfig : public defaults::DefaultKeyValueStore
{
  public:
    /** @brief Register configuration keys with safe defaults. */
    RdkModelConfig();
    RdkModelConfig(const RdkModelConfig &) = delete;
    RdkModelConfig &operator=(const RdkModelConfig &) = delete;
  private:
    std::string m_path, m_device = "rdk", m_model_name, m_format = "nchw";
    int64_t m_device_index = 0, m_timeout_ms = rdk_config::DefaultTaskTimeoutMs;
};

/** @brief Native boundary types supported by this backend. */
enum class NativeType { Float32, Int8, UInt8 };

/** @brief SDK-independent, owned description of native tensor storage. */
struct RdkTensorDescriptor
{
    std::string name;
    std::vector<int64_t> shape;
    std::vector<size_t> byte_strides;
    size_t byte_size = 0;
    size_t index = 0;
    NativeType native_type = NativeType::Float32;
    std::vector<float> scales;
    std::vector<int32_t> zero_points;
    int quantize_axis = 0;
    bool is_input = false;
    TensorFormat format = TensorFormat::NCHW;
};

/** @brief Port metadata including the native layout and exposed host dtype. */
class REDOXI_INFERENCE_RDK_PUBLIC RdkModelPortInfo : public ModelPortInfo
{
  public:
    /** @brief Construct an unconfigured plugin instance. */
    RdkModelPortInfo() = default;
    /** @brief Validate and retain an owned native tensor description. */
    explicit RdkModelPortInfo(RdkTensorDescriptor descriptor);
    /** @brief Return native storage metadata; host dtype is get_dtype_str(). */
    const RdkTensorDescriptor &native_descriptor() const { return m_native; }
    /** @brief Return the number of host elements. */
    size_t element_count() const { return m_count; }
    /** @brief Whether the valid native tensor is densely packed. */
    bool is_dense() const { return m_dense; }
  private:
    RdkTensorDescriptor m_native;
    size_t m_count = 0;
    bool m_dense = false;
};

/** @brief Owning host tensor with checked native packing and unpacking. */
class REDOXI_INFERENCE_RDK_PUBLIC RdkPortData : public ModelPortData
{
  public:
    /** @brief Construct an unconfigured plugin instance. */
    RdkPortData() = default;
    /** @brief Create persistent host storage for a validated port. */
    explicit RdkPortData(std::shared_ptr<const RdkModelPortInfo> info);
    /** @brief Return this tensor's port metadata. */
    ModelPortInfo::ConstPtr get_port_info() const override { return m_info; }
    /** @brief Return the static logical shape. */
    std::vector<int64_t> get_shape() const override;
    /** @brief Return float32 or uint8, the actual host representation. */
    std::string get_dtype_str() const override;
    /** @brief True after setting inputs or successfully reading native outputs. */
    bool has_tensor_data() const override { return m_valid; }
    /** @brief Set a float32 tensor after checking shape and optional layout. */
    int set_tensor_data(const float *, std::vector<int64_t>, std::optional<TensorFormat> = {}) override;
    /** @brief Set an unquantized uint8 tensor after checking shape and layout. */
    int set_tensor_data(const uint8_t *, std::vector<int64_t>, std::optional<TensorFormat> = {}) override;
    /** @brief Obtain valid float32 host storage; return -1 on dtype/state mismatch. */
    int get_tensor_data(const float **) const override;
    /** @brief Obtain mutable valid float32 host storage. */
    int get_tensor_data(float **) override;
    /** @brief Obtain valid uint8 host storage; return -1 on dtype/state mismatch. */
    int get_tensor_data(const uint8_t **) const override;
    /** @brief Obtain mutable valid uint8 host storage. */
    int get_tensor_data(uint8_t **) override;
    /** @brief Pack host values into validated native storage, including padding. */
    void copy_to_native(void *destination, size_t bytes) const;
    /** @brief Unpack native storage into persistent host values. */
    void copy_from_native(const void *source, size_t bytes);
    /** @brief Discard an output's validity without reallocating its storage. */
    void invalidate() { m_valid = false; }
  private:
    std::shared_ptr<const RdkModelPortInfo> m_info;
    std::vector<float> m_float;
    std::vector<uint8_t> m_byte;
    bool m_valid = false;
};

/** @brief Per-request native buffers. Use a separate instance per caller. */
class REDOXI_INFERENCE_RDK_PUBLIC RdkInferenceInOutData : public InferenceInOutData
{
  public:
    /** @brief Construct an empty plugin instance; models create configured requests. */
    RdkInferenceInOutData();
    ~RdkInferenceInOutData() override;
    /** @brief Look up an input port by its native name. */
    ModelPortInfo::ConstPtr get_input_port_info(const std::string &) const override;
    /** @brief Look up an output port by its native name. */
    ModelPortInfo::ConstPtr get_output_port_info(const std::string &) const override;
    /** @brief Look up persistent input host storage. */
    ModelPortData::Ptr get_input_port_data(const std::string &) override;
    /** @brief Look up persistent output host storage. */
    ModelPortData::Ptr get_output_port_data(const std::string &) override;
    /** @brief Return the creating model identity; never dereference after its destruction. */
    RedoxiModelInference *get_owner() override;
    /** @brief Return the creating model identity. */
    const RedoxiModelInference *get_owner() const override;
    /** @brief Attach caller-owned metadata. */
    void set_any_data(const std::string &, std::shared_ptr<std::any>) override;
    /** @brief Remove caller-owned metadata by key. */
    bool remove_any_data(const std::string &) override;
    /** @brief Return attached metadata, or nullptr for a missing key. */
    std::shared_ptr<std::any> get_any_data(const std::string &) const override;
    /** @brief Return a copy of the attachment map. */
    std::map<std::string, std::shared_ptr<std::any>> get_any_data() const override;
  private:
    friend class RdkModelInference;
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

/** @brief Generic static feature-map inference using the S100 HBM/UCP runtime. */
class REDOXI_INFERENCE_RDK_PUBLIC RdkModelInference : public RedoxiModelInference
{
  public:
    /** @brief Create a closed model. */
    RdkModelInference();
    ~RdkModelInference() override;
    /** @brief Create independently owned default configuration. */
    KeyValueStore::Ptr create_init_params() override;
    /** @brief Allocate a request for the current open generation. */
    InferenceInOutData::Ptr create_inference_inout_data() override;
    /** @brief Enumerate native input ports. */
    ModelPortInfo::ConstPtrMap get_input_port_infos() const override;
    /** @brief Enumerate native output ports. */
    ModelPortInfo::ConstPtrMap get_output_port_infos() const override;
    /** @brief Open transactionally, throwing on unsupported configuration or SDK failure. */
    int open(KeyValueStore::Ptr) override;
    /** @brief Report whether a model is open. */
    bool is_open() const override;
    /** @brief Close this generation; retained requests remain safely destructible. */
    int close() override;
    /** @brief Return the selected model name, path, and configuration. */
    ModelMetadata_t::ConstPtr get_model_metadata() const override;
    /** @brief Return runtime metadata including execution=BPU. */
    InferenceMetadata_t::ConstPtr get_inference_metadata() const override;
    /** @brief Run one request synchronously; calls on this model are serialized. */
    int do_inference(InferenceInOutData::Ptr) override;
  private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};
} // namespace redoxi_works::inference::rdk
