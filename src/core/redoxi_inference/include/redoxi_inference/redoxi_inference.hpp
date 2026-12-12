#ifndef REDOXI_INFERENCE__REDOXI_INFERENCE_HPP_
#define REDOXI_INFERENCE__REDOXI_INFERENCE_HPP_

#include "redoxi_inference/visibility_control.h"
// #include "redoxi_inference/redoxi_tensor_def.hpp"
#include <vector>
#include <memory>
#include <map>
#include <sstream>
#include <any>
#include <optional>


namespace redoxi_works::inference
{

namespace common_device_types
{
constexpr const char *CUDA = "cuda";   // nvidia cuda
constexpr const char *CPU = "cpu";     // cpu
constexpr const char *RKNPU = "rknpu"; // rockchip npu
constexpr const char *RDK = "rdk";     // RDK S100 BPU
constexpr const char *MPS = "mps";     // apple metal
} // namespace common_device_types

// represent the keys in the initialization parameters
namespace common_config_keys
{
// represent the path to the model file
constexpr const char *ModelPath = "model_path";

// represent the device type
constexpr const char *DeviceType = "device_type";

// represent the device serial number
constexpr const char *DeviceSerialNumber = "device_serial_number";

// represent the device index
constexpr const char *DeviceIndex = "device_index";
} // namespace common_config_keys

/** @brief Key-value interface between model wrappers and the RDK plugin. */
namespace rdk_config
{
constexpr const char *ModelName = "model_name";
constexpr const char *TaskTimeoutMs = "task_timeout_ms";
constexpr const char *TensorFormat = "tensor_format";
constexpr int64_t DefaultTaskTimeoutMs = 10000;
} // namespace rdk_config

struct DeviceInfo {
    // the type of the device, such as "cuda", "cpu", "rknpu", "mps", ...
    std::string device_type;

    // if the device has serial number, it will be saved here
    std::string serial_number;

    // if you have multiple devices of the same type, you can specify which one to use
    int device_index = 0;
};

enum class TensorFormat {
    NCHW = 0, // nchw for 4d, chw for 3d, hw for 2d
    NHWC = 1, // nhwc for 4d, hwc for 3d, hw for 2d
    UNKNOWN = 1000
};

inline constexpr const char *tensor_format_to_string(TensorFormat format)
{
    switch (format) {
        case TensorFormat::NCHW:
            return "nchw";
        case TensorFormat::NHWC:
            return "nhwc";
        default:
            return "unknown";
    }
}

//! Check if a specific shape is compatible with a general shape.
//! Specific shape set fixed dimensions for dynamic dimensions in the general shape, but not the other way around
//! - if general_shape[k]>0, then specific_shape[k]==general_shape[k]
//! - if general_shape[k]==-1, then specific_shape[k] can be -1 or positive
//! - in any case, specific_shape[k]!=0
//! @param specific_shape The shape to check
//! @param general_shape The general shape to compare against, where -1 means dynamic dimension
//! @return True if the specific shape is compatible with the general shape, false otherwise
inline bool is_shape_compatible(const std::vector<int64_t> &specific_shape,
                                const std::vector<int64_t> &general_shape)
{
    if (specific_shape.size() != general_shape.size()) {
        return false;
    }

    // check each dimension
    for (size_t i = 0; i < specific_shape.size(); ++i) {
        if (general_shape[i] > 0) {
            // specific shape must match general shape, if general shape is fixed
            bool ok = specific_shape[i] == general_shape[i];
            if (!ok) {
                return false;
            }
        } else if (general_shape[i] == -1) {
            // specific shape can be dynamic or match general shape, if general shape is dynamic
            bool ok = specific_shape[i] == -1 || specific_shape[i] > 0;
            if (!ok) {
                return false;
            }
        } else {
            return false; // general_shape[i] should not be 0 or negative other than -1
        }
    }

    // all dimensions are compatible
    return true;
}

struct KeyValueStore {
    using Ptr = std::shared_ptr<KeyValueStore>;
    using ConstPtr = std::shared_ptr<const KeyValueStore>;

    virtual ~KeyValueStore() = default;
    using RawPtr = KeyValueStore *;

    struct KeyInfo {
        std::string name;        // key name
        std::string dtype;       // data type, such as "string", "int64", "float64", ...
        std::string description; // description of the key
    };

    //! Get all keys and their information
    virtual const std::vector<KeyInfo> &get_all_keys() const = 0;

    //! Get a string value from the connect params
    virtual int get_string(std::string *output, const std::string &key) const = 0;

    //! Set a string value in the connect params
    //! @return 0 if success, -1 if failed
    virtual int set_string(const std::string &key, const std::string &value) = 0;

    //! Get a int64_t value from the connect params
    virtual int get_int(int64_t *output, const std::string &key) const = 0;

    //! Set a int64_t value in the connect params
    //! @return 0 if success, -1 if failed
    virtual int set_int(const std::string &key, int64_t value) = 0;

    //! Get a double value from the connect params
    virtual int get_double(double *output, const std::string &key) const = 0;

    //! Set a double value in the connect params
    //! @return 0 if success, -1 if failed
    virtual int set_double(const std::string &key, double value) = 0;

    //! Check if the connect params has a key
    virtual bool has_key(const std::string &key) const = 0;
};

class ModelPortInfo
{
  public:
    using Ptr = std::shared_ptr<ModelPortInfo>;
    using PtrMap = std::map<std::string, Ptr>;
    using ConstPtr = std::shared_ptr<const ModelPortInfo>;
    using ConstPtrMap = std::map<std::string, ConstPtr>;

    virtual ~ModelPortInfo() = default;

    //! Get the name of the port
    virtual std::string get_name() const
    {
        return m_name;
    }

    //! Get the data type of the port
    //! @return The data type of the port, the format is "<type><number of bits>", such as "float32", "uint8", ...
    //! @note do not accept dtype without bit information, such as "float", "int", "double", ...
    virtual std::string get_dtype_str() const
    {
        return m_dtype_str;
    }

    //! Get the expected shape of the tensor
    //! @return The expected shape of the tensor, -1 for dynamic dimension
    virtual std::vector<int64_t> get_shape() const
    {
        return m_shape;
    }

    //! Get the expected tensor format
    //! @return The expected tensor format
    virtual TensorFormat get_tensor_format() const
    {
        return m_tensor_format;
    }

    //! Get if the port is an input port
    //! @return True if the port is an input port, false if it is an output port
    virtual bool is_input() const
    {
        return m_is_input;
    }

    //! Get the description of the port, for printing
    virtual std::string to_description() const
    {
        std::stringstream ss;
        ss << (m_is_input ? "Input: " : "Output: ");
        ss << "name=" << m_name << ", shape=(";
        for (size_t i = 0; i < m_shape.size(); ++i) {
            ss << m_shape[i];
            if (i < m_shape.size() - 1) {
                ss << ",";
            }
        }
        ss << "), dtype=" << m_dtype_str;
        ss << ", format=" << (m_tensor_format == TensorFormat::NCHW ? "NCHW" : "NHWC");
        return ss.str();
    }

  protected:
    // this class is intended to be subclassed
    // do not create it directly
    ModelPortInfo() = default;

    std::string m_name;

    //! The data type of the port, following numpy dtype string convention, "<type><number of bits>"
    //! such as "float32", "uint8", ...
    //! @note do not accept dtype without bit information, such as "float", "int", ...
    std::string m_dtype_str;
    std::vector<int64_t> m_shape;
    bool m_is_input{false};

    // expected tensor format
    TensorFormat m_tensor_format{TensorFormat::NCHW};
};

class ModelPortData
{
  public:
    using Ptr = std::shared_ptr<ModelPortData>;
    using ConstPtr = std::shared_ptr<const ModelPortData>;

    ModelPortData() = default;
    virtual ~ModelPortData() = default;

    /**
     * @brief Get information of the port
     * @note There may be dynamic shape for the data so you need to use get_shape() to get the actual shape
     * @note This is the same as what you get from the inout data
     * @return Port information
     */
    virtual ModelPortInfo::ConstPtr get_port_info() const = 0;

    /**
     * @brief Set data by tensor, for float type. Data will be copied into the tensor
     * @param data Input data pointer
     * @param shape Shape of the input tensor
     * @param fmt Optional tensor format. If not specified, assumes same as port's preferred format.
     *           If specified, will be converted to port's preferred format
     * @return 0 if success, -1 if failed
     */
    virtual int set_tensor_data(const float *data, std::vector<int64_t> shape,
                                std::optional<TensorFormat> fmt = std::nullopt) = 0;

    /**
     * @brief Set data by tensor, for uint8_t type. Data will be copied into the tensor
     * @param data Input data pointer
     * @param shape Shape of the input tensor
     * @param fmt Optional tensor format. If not specified, assumes same as port's preferred format.
     *           If specified, will be converted to port's preferred format
     * @return 0 if success, -1 if failed
     */
    virtual int set_tensor_data(const uint8_t *data, std::vector<int64_t> shape,
                                std::optional<TensorFormat> fmt = std::nullopt) = 0;

    /**
     * @brief Get the shape of the actual tensor data, may be different from the port shape,
     *        when the port accepts dynamic shape.
     * @return The shape of the tensor
     */
    virtual std::vector<int64_t> get_shape() const = 0;

    /**
     * @brief Get the data type of the actual tensor data, it may be different from the port data type,
     *        when the port expects something that has no c++ native corresponding type.
     * @return The data type of the tensor
     */
    virtual std::string get_dtype_str() const = 0;

    /**
     * @brief Get the raw data pointer of the tensor
     * @param output_tensor Output pointer to receive the tensor data
     * @return 0 if success, -1 if failed
     */
    virtual int get_tensor_data(const float **output_tensor) const = 0;

    /**
     * @brief Get the raw data pointer of the tensor that can be modified
     * @param output_tensor Output pointer to receive the tensor data
     * @return 0 if success, -1 if failed
     */
    virtual int get_tensor_data(float **output_tensor) = 0;

    /**
     * @brief Get the raw data pointer of the tensor
     * @param output_tensor Output pointer to receive the tensor data
     * @return 0 if success, -1 if failed
     */
    virtual int get_tensor_data(const uint8_t **output_tensor) const = 0;

    /**
     * @brief Get the raw data pointer of the tensor that can be modified
     * @param output_tensor Output pointer to receive the tensor data
     * @return 0 if success, -1 if failed
     */
    virtual int get_tensor_data(uint8_t **output_tensor) = 0;

    /**
     * @brief Check if the tensor data is set
     * @return True if tensor data is set, false otherwise
     */
    virtual bool has_tensor_data() const = 0;
};

//! A class to hold the input and output data of a model inference, like onnx io_binding
//! for those input ports that support dynamic size, you can configure a fixed size for them
//! in this class, so that input data memory can be reused
class RedoxiModelInference;
class InferenceInOutData
{
  public:
    using Ptr = std::shared_ptr<InferenceInOutData>;
    using ConstPtr = std::shared_ptr<const InferenceInOutData>;

    InferenceInOutData() = default;
    virtual ~InferenceInOutData() = default;

    // get the information of a configured input port
    virtual ModelPortInfo::ConstPtr get_input_port_info(const std::string &port_name) const = 0;

    // get the information of a configured output port
    virtual ModelPortInfo::ConstPtr get_output_port_info(const std::string &port_name) const = 0;

    // get the data of a configured input port, where the data must be filled before inference
    // the object will be invalidated after configure_input_port() is called,
    // in which case you need to call get_input_port_data() again
    virtual ModelPortData::Ptr get_input_port_data(const std::string &port_name) = 0;

    // get the data of a configured output port, the data is filled by the model after inference
    virtual ModelPortData::Ptr get_output_port_data(const std::string &port_name) = 0;

    // get the inferencer that this inout data belongs to
    virtual RedoxiModelInference *get_owner() = 0;

    // get the inferencer that this inout data belongs to, const version
    virtual const RedoxiModelInference *get_owner() const = 0;

    // attach any data to the inference inout data, for custom usage without inheritance
    virtual void set_any_data(const std::string &key, std::shared_ptr<std::any> value) = 0;

    // remove any data attached to the inference inout data, for custom usage without inheritance
    //! @return true if success, false if failed (key not found)
    virtual bool remove_any_data(const std::string &key) = 0;

    // get any data attached to the inference inout data, for custom usage without inheritance
    virtual std::shared_ptr<std::any> get_any_data(const std::string &key) const = 0;

    // get all any data attached to the inference inout data, for custom usage without inheritance
    virtual std::map<std::string, std::shared_ptr<std::any>> get_any_data() const = 0;
};

class RedoxiModelInference
{
  public:
    using KeyValueStore_t = KeyValueStore;
    using InitConfig_t = KeyValueStore;        // used in open()
    using ModelMetadata_t = KeyValueStore;     // used in get_model_metadata()
    using InferenceMetadata_t = KeyValueStore; // used in get_inference_metadata()
    using InOutData_t = InferenceInOutData;    // used in do_inference()
    using ModelPortInfo_t = ModelPortInfo;

    RedoxiModelInference() = default;
    virtual ~RedoxiModelInference() = default;

    // create a key value store for initialization parameters
    virtual KeyValueStore::Ptr create_init_params() = 0;

    // create an inference inout data object
    virtual InOutData_t::Ptr create_inference_inout_data() = 0;

    // get the information of all input ports, in original model definition
    virtual ModelPortInfo_t::ConstPtrMap get_input_port_infos() const = 0;

    // get the information of all output ports, in original model definition
    virtual ModelPortInfo_t::ConstPtrMap get_output_port_infos() const = 0;

    // initialize the model inference, load model and other resources
    virtual int open(KeyValueStore::Ptr params) = 0;

    // check if the model inference is open, ready for inference
    virtual bool is_open() const = 0;

    // close the model inference, release inference resources
    virtual int close() = 0;

    // get model metadata, related to the model itself
    virtual ModelMetadata_t::ConstPtr get_model_metadata() const = 0;

    // get inference metadata, related to the runtime environment
    virtual InferenceMetadata_t::ConstPtr get_inference_metadata() const = 0;

    // inference
    virtual int do_inference(InOutData_t::Ptr inout_data) = 0;
};

} // namespace redoxi_works::inference

#endif // REDOXI_INFERENCE__REDOXI_INFERENCE_HPP_
