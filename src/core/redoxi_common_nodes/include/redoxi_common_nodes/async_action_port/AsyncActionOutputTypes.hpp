#pragma once

#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <chrono>
#include <string>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rosidl_runtime_cpp/traits.hpp>
#include <json_struct/json_struct.h>
#include <nlohmann/json.hpp>

#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#include <redoxi_basic_cpp/interops/json_struct_conversion.hpp>
#include <redoxi_basic_cpp/interops/strict_json_int.hpp>
#include <redoxi_basic_cpp/logging/utils.hpp>
#include <redoxi_common_nodes/async_action_port/output_port_concepts.hpp>
#include <redoxi_public_msgs/action/process_frame.hpp>
#include <redoxi_common_cpp/ros_utils/common.hpp>
// #include <redoxi_common_cpp/ros_utils/StampedImagePub.hpp>

namespace JS
{

/**
 * @brief String mapper for InterProcessPayloadPolicy enum JSON serialization.
 */
struct InterProcessPayloadPolicyMapper {
    using EnumType_t = redoxi_works::InterProcessPayloadPolicy;
    using Mapper_t = InterProcessPayloadPolicyMapper;

    static inline void validate()
    {
        static_assert(EnumStringMapperConcept<InterProcessPayloadPolicyMapper>,
                      "InterProcessPayloadPolicyMapper must satisfy EnumStringMapperConcept");
    }

    static inline const std::map<std::string, EnumType_t> str_to_enum = {
        {"auto", EnumType_t::Auto},
        {"shared_memory", EnumType_t::SharedMemory},
        {"ros_serialized", EnumType_t::RosSerialized},
    };

    static inline const std::map<EnumType_t, std::string> enum_to_str = {
        {EnumType_t::Auto, "auto"},
        {EnumType_t::SharedMemory, "shared_memory"},
        {EnumType_t::RosSerialized, "ros_serialized"},
    };

    static inline const std::map<std::string, EnumType_t> &get_str_to_enum()
    {
        return str_to_enum;
    }

    static inline const std::map<EnumType_t, std::string> &get_enum_to_str()
    {
        return enum_to_str;
    }
};

template <>
struct TypeHandler<redoxi_works::InterProcessPayloadPolicy> : public TypeHandlerWithMapper<InterProcessPayloadPolicyMapper> {
};

} // namespace JS

// default types for the async action output port
namespace redoxi_works
{

/**
 * @brief Convert an InterProcessPayloadPolicy enum value to its canonical lowercase string name.
 * @param policy Inter-process payload policy value.
 * @return Reference to the canonical string representation ("auto", "shared_memory", or "ros_serialized").
 */
inline const std::string &inter_process_payload_policy_to_string(InterProcessPayloadPolicy policy)
{
    return JS::InterProcessPayloadPolicyMapper::get_enum_to_str().at(policy);
}

namespace output_port_types
{

//! Sample action type, used to test whether the concepts are working
using _SampleAction = redoxi_public_msgs::action::ProcessFrame;
//! Sample image type, used to test whether the concepts are working
using _SampleVisMsgType = sensor_msgs::msg::Image;
//! Sample data message type, used to test whether the concepts are working
using _SampleDataMsgType = std_msgs::msg::String;
//! Sample probe message type, used to test whether the concepts are working
using _SampleProbeMsgType = std_msgs::msg::String;
//! Sample time unit type, used to test whether the concepts are working
using _TimeUnit = std::chrono::milliseconds;

using _SampleSourceVisPublisher = NoneRosPublisher<_SampleVisMsgType>;
static_assert(RosPublisherConcept<_SampleSourceVisPublisher>,
              "_SampleSourceVisPublisher must satisfy RosPublisherConcept");

//! Sample target publisher type, used to test whether the concepts ar
using _SampleTargetVisPublisher = NoneRosPublisher<_SampleVisMsgType>;
static_assert(RosPublisherConcept<_SampleTargetVisPublisher>,
              "_SampleTargetVisPublisher must satisfy RosPublisherConcept");

using _SampleSourceProbePublisher = NoneRosPublisher<_SampleProbeMsgType>;
static_assert(RosPublisherConcept<_SampleSourceProbePublisher>,
              "_SampleSourceProbePublisher must satisfy RosPublisherConcept");

using _SampleTargetProbePublisher = NoneRosPublisher<_SampleProbeMsgType>;
static_assert(RosPublisherConcept<_SampleTargetProbePublisher>,
              "_SampleTargetProbePublisher must satisfy RosPublisherConcept");

/*!
 * @brief Base class for delivery source data that provides default implementations
 *
 * This class provides a default implementation for delivery source data with:
 * - Automatic UUID generation on construction
 * - Virtual methods for converting to visualization, data and probe messages
 * - Default probe message implementation that includes UUID, context and timestamp
 *
 * @tparam VisualizationMsgType ROS message type for visualization messages
 * @tparam DataMsgType ROS message type for data messages
 * @tparam ProbeMsgType ROS message type for probe messages, defaults to std_msgs::msg::String
 */
template <RosMessageConcept VisualizationMsgType,
          RosMessageConcept DataMsgType,
          RosMessageConcept ProbeMsgType = std_msgs::msg::String>
class DefaultDeliverySourceData
{
  public:
    using PubVisualizationMsgType_t = VisualizationMsgType;
    using PubDataMsgType_t = DataMsgType;
    using PubProbeMsgType_t = ProbeMsgType;

    using VisualizationPublisher_t = SimpleRosPublisher<PubVisualizationMsgType_t>;
    using DataPublisher_t = SimpleRosPublisher<PubDataMsgType_t>;
    using ProbePublisher_t = SimpleRosPublisher<PubProbeMsgType_t>;

    virtual ~DefaultDeliverySourceData() = default;
    DefaultDeliverySourceData()
    {
        m_uuid = UUIDTrait::generate();
    }

    //! Convert to visualization message
    virtual int to_publish_visualization(PubVisualizationMsgType_t &) const
    {
        static_assert(RosPublisherConcept<VisualizationPublisher_t>,
                      "VisualizationPublisher_t must satisfy RosPublisherConcept");
        return 0;
    }

    //! Convert to data message for unreliable data transmission
    virtual int to_publish_data(PubDataMsgType_t &) const
    {
        static_assert(RosPublisherConcept<DataPublisher_t>,
                      "DataPublisher_t must satisfy RosPublisherConcept");
        return 0;
    }

    //! Convert to probe message for reliable state probing. If the probe message is string, default implementation is to
    //! publish the current time, the context, and the UUID of the source data
    //! @param msg the probe message to be published
    //! @param context the context of the probe message, such as the task name, the action name, etc.
    //! @return 0 if success, -1 if failed
    virtual int to_publish_probe(PubProbeMsgType_t &msg, const std::string &context) const
    {
        if constexpr (std::is_same_v<PubProbeMsgType_t, std_msgs::msg::String>) {
            nlohmann::json jsdata = _get_default_probe_json(context);
            msg.data = jsdata.dump();
        }

        return 0;
    }

    //! Get UUID
    virtual UUIDType get_uuid() const
    {
        return m_uuid;
    }

    //! Set UUID
    virtual void set_uuid(UUIDType uuid)
    {
        m_uuid = uuid;
    }

  protected:
    nlohmann::json _get_default_probe_json(const std::string &context) const
    {
        nlohmann::json jsdata;
        jsdata["uuid"] = UUIDTrait::to_string(get_uuid());
        jsdata["context"] = context;
        jsdata["timestamp"] = logging::get_timestamp();
        return jsdata;
    }

  protected:
    UUIDType m_uuid{0};
};

using _SampleSourceData = DefaultDeliverySourceData<_SampleVisMsgType, _SampleDataMsgType>;
static_assert(DeliverySourceDataConcept<_SampleSourceData>,
              "_SampleSourceData must satisfy DeliverySourceDataConcept");

//! Simple image source data, which always publishes the image as a visualization and data
class SimpleImageSourceData : public DefaultDeliverySourceData<sensor_msgs::msg::Image, sensor_msgs::msg::Image>
{
  public:
    using BaseType_t = DefaultDeliverySourceData<sensor_msgs::msg::Image, sensor_msgs::msg::Image>;
    using BaseType_t::BaseType_t;
};
static_assert(DeliverySourceDataConcept<SimpleImageSourceData>,
              "SimpleImageSourceData must satisfy DeliverySourceDataConcept");

//! Simple string source data, which always publishes the string as a visualization and data
class SimpleStringSourceData : public DefaultDeliverySourceData<std_msgs::msg::String, std_msgs::msg::String>
{
  public:
    using BaseType_t = DefaultDeliverySourceData<std_msgs::msg::String, std_msgs::msg::String>;
    using BaseType_t::BaseType_t;
};
static_assert(DeliverySourceDataConcept<SimpleStringSourceData>,
              "SimpleStringSourceData must satisfy DeliverySourceDataConcept");

//! Sample data publisher type, used to test whether the concepts are working
using _SampleSourceDataPublisher = NoneRosPublisher<_SampleSourceData::PubDataMsgType_t>;
static_assert(RosPublisherConcept<_SampleSourceDataPublisher>,
              "_SampleSourceDataPublisher must satisfy RosPublisherConcept");

//! Sample action data trait
using _SampleActionDataTrait = NoneActionDataTrait<_SampleAction>;
static_assert(ActionDataTraitConcept<_SampleActionDataTrait>,
              "_SampleActionDataTrait must satisfy ActionDataTraitConcept");

/*!
 * @brief Interface class defining retry policy for async actions
 *
 * This interface defines methods to get and set retry parameters including:
 * - Number of retries allowed
 * - Wait time between retry attempts
 * - Wait time for retry responses
 *
 * Each parameter has three associated methods:
 * - Get the current value (returns optional)
 * - Set the current value
 * - Get the fallback value (used when current value is not set)
 */
template <TimeDurationConcept TimeUnitType>
class DefaultRetryPolicy
{
  public:
    using DurationType_t = TimeUnitType;

  private: // default fallback values, not visible to the outside
    inline static constexpr int64_t DefaultNumberOfRetry = 3;
    inline static constexpr DurationType_t DefaultWaitTimeBetweenRetry = std::chrono::milliseconds(5);
    inline static constexpr DurationType_t DefaultWaitTimeRetryResponse = std::chrono::milliseconds(100);

  public:
    virtual ~DefaultRetryPolicy() = default;

    //! Get the current number of retry
    virtual std::optional<int64_t> get_number_of_retry(bool use_fallback_if_not_set = false) const
    {
        if (use_fallback_if_not_set && !this->number_of_retry.has_value()) {
            return this->fallback_number_of_retry;
        }
        return this->number_of_retry;
    }

    //! Set the current number of retr
    virtual void set_number_of_retry(std::optional<int64_t> number_of_retry)
    {
        this->number_of_retry = number_of_retry;
    }

    //! Get the fallback number of retry
    virtual int64_t get_fallback_number_of_retry() const
    {
        return fallback_number_of_retry;
    }

    //! Get the current wait time between retries
    virtual std::optional<DurationType_t> get_wait_time_between_retry(bool use_fallback_if_not_set = false) const
    {
        if (use_fallback_if_not_set && !wait_time_between_retry.has_value()) {
            return fallback_wait_time_between_retry;
        }
        return wait_time_between_retry;
    }

    //! Set the current wait time between retries
    virtual void set_wait_time_between_retry(std::optional<DurationType_t> wait_time)
    {
        wait_time_between_retry = wait_time;
    }

    //! Get the fallback wait time between retries
    virtual DurationType_t get_fallback_wait_time_between_retry() const
    {
        return fallback_wait_time_between_retry;
    }

    //! Get the current wait time for retry response
    virtual std::optional<DurationType_t> get_wait_time_retry_response(bool use_fallback_if_not_set = false) const
    {
        if (use_fallback_if_not_set && !wait_time_retry_response.has_value()) {
            return fallback_wait_time_retry_response;
        }
        return wait_time_retry_response;
    }

    //! Set the current wait time for retry response
    virtual void set_wait_time_retry_response(std::optional<DurationType_t> wait_time)
    {
        wait_time_retry_response = wait_time;
    }

    //! Get the fallback wait time for retry response
    virtual DurationType_t get_fallback_wait_time_retry_response() const
    {
        return fallback_wait_time_retry_response;
    }

  protected: // no m_ prefix so that you can use json serialization easier
    //! Current number of retry
    std::optional<int64_t> number_of_retry;
    //! Fallback number of retry
    int64_t fallback_number_of_retry = DefaultNumberOfRetry;
    //! Current wait time between retries
    std::optional<DurationType_t> wait_time_between_retry;
    //! Fallback wait time between retries
    DurationType_t fallback_wait_time_between_retry = DefaultWaitTimeBetweenRetry;
    //! Current wait time for retry response
    std::optional<DurationType_t> wait_time_retry_response;
    //! Fallback wait time for retry response
    DurationType_t fallback_wait_time_retry_response = DefaultWaitTimeRetryResponse;

  public:
    JS_OBJECT(JS_MEMBER(number_of_retry),
              JS_MEMBER(fallback_number_of_retry),
              JS_MEMBER(wait_time_between_retry),
              JS_MEMBER(fallback_wait_time_between_retry),
              JS_MEMBER(wait_time_retry_response),
              JS_MEMBER(fallback_wait_time_retry_response));
};
using _SampleRetryPolicy = DefaultRetryPolicy<_TimeUnit>;
static_assert(RetryPolicyConcept<_SampleRetryPolicy>,
              "_SampleRetryPolicy must satisfy RetryPolicyConcept");


template <RosActionConcept ActionType,
          ActionDataTraitConcept ActionDataTrait,
          RosMessageConcept PubVisualizationMsgType,
          RosMessageConcept PubDataMsgType = typename ActionType::Goal,
          RosMessageConcept PubProbeMsgType = std_msgs::msg::String>
class DefaultDeliveryTargetData
{
  public:
    //! The ROS message type that this target data wraps
    using ActionType_t = ActionType;
    using Goal_t = typename ActionType_t::Goal;
    using ActionDataTrait_t = ActionDataTrait;

    using PubVisualizationMsgType_t = PubVisualizationMsgType;
    using PubDataMsgType_t = PubDataMsgType;
    using PubProbeMsgType_t = PubProbeMsgType;
    //! Visualization publisher type, you can override this in derived class with "using" clause
    using VisualizationPublisher_t = SimpleRosPublisher<PubVisualizationMsgType>;

    //! Data publisher type, you can override this in derived class with "using" clause
    using DataPublisher_t = SimpleRosPublisher<PubDataMsgType>;

    //! Probe publisher type, you can override this in derived class with "using" clause
    using ProbePublisher_t = SimpleRosPublisher<PubProbeMsgType>;

    virtual ~DefaultDeliveryTargetData() = default;
    DefaultDeliveryTargetData(const Goal_t &goal = Goal_t())
    {
        m_goal = goal;
    }

    //! Get the underlying ROS message
    const Goal_t &get_goal() const
    {
        return m_goal;
    }

    //! Get the underlying ROS message
    Goal_t &get_goal()
    {
        return m_goal;
    }

    //! Get the source data UUID
    virtual UUIDType get_source_data_uuid() const
    {
        return ActionDataTrait_t::get_uuid(m_goal);
    }

    //! Set the source data UUID
    virtual void set_source_data_uuid(UUIDType uuid)
    {
        // mark the goal with the source data UUID
        ActionDataTrait_t::set_uuid(m_goal, uuid);
    }

    //! Get the control signal code
    virtual ControlSignalCode get_control_signal_code() const
    {
        return ActionDataTrait_t::get_control_signal_code(m_goal);
    }

    //! Set the control signal code
    virtual void set_control_signal_code(ControlSignalCode code)
    {
        ActionDataTrait_t::mark_with_control_signal(m_goal, code);
    }

    //! Convert to visualization publish message
    virtual int to_publish_visualization(PubVisualizationMsgType_t &) const
    {
        return 0;
    }

    //! Convert to data publish message
    virtual int to_publish_data(PubDataMsgType_t &msg) const
    {
        if constexpr (std::is_same_v<PubDataMsgType_t, Goal_t>) {
            msg = m_goal;
        }
        return 0;
    }

    //! Convert to probe message for reliable state probing. If the probe message is string, default implementation is to
    //! publish the current time, the context, and the UUID of the source data
    //! @param msg the probe message to be published
    //! @param context the context of the probe message, such as the task name, the action name, etc.
    //! @return 0 if success, -1 if failed
    virtual int to_publish_probe(PubProbeMsgType_t &msg, const std::string &context) const
    {
        if constexpr (std::is_same_v<PubProbeMsgType_t, std_msgs::msg::String>) {
            nlohmann::json jsdata = _get_default_probe_json(context);
            msg.data = jsdata.dump();
        }
        return 0;
    }

    //! Get/set source task metadata
    virtual RosActionTaskMetadata get_source_task_metadata() const
    {
        return ActionDataTrait_t::get_source_task_metadata(m_goal);
    }

    virtual void set_source_task_metadata(const RosActionTaskMetadata &metadata)
    {
        ActionDataTrait_t::set_source_task_metadata(m_goal, metadata);
    }

  protected:
    nlohmann::json _get_default_probe_json(const std::string &context) const
    {
        nlohmann::json jsdata;
        jsdata["uuid"] = UUIDTrait::to_string(get_source_data_uuid());
        jsdata["context"] = context;
        jsdata["timestamp"] = logging::get_timestamp();
        jsdata["signal_code"] = control_signal_code_to_string(get_control_signal_code());
        return jsdata;
    }

  protected:
    Goal_t m_goal;
};
using _SampleTargetData = DefaultDeliveryTargetData<_SampleAction, _SampleActionDataTrait, _SampleVisMsgType>;
static_assert(DeliveryTargetDataConcept<_SampleTargetData>,
              "_SampleTargetData must satisfy DeliveryTargetDataConcept");

//! Default implementation of target data publisher, using action goal as the message type
//! Note that you will not be able to see this kind of message in rviz because it does not have a .msg file
template <RosActionConcept TargetActionType>
using DefaultDeliveryTargetDataPublisher = SimpleRosPublisher<typename TargetActionType::Goal>;
using _SampleTargetDataPublisher = DefaultDeliveryTargetDataPublisher<_SampleAction>;
static_assert(RosPublisherConcept<_SampleTargetDataPublisher>,
              "_SampleTargetDataPublisher must satisfy RosPublisherConcept");

struct DefaultStampData {
};
static_assert(DeliveryStampConcept<DefaultStampData>,
              "DefaultStampData must satisfy DeliveryStampConcept");

//! Default implementation of delivery policy
template <RetryPolicyConcept RetryPolicyType>
class DefaultDeliveryPolicy
{
  public:
    using RetryPolicyType_t = RetryPolicyType;
    virtual ~DefaultDeliveryPolicy() = default;

    //! Get the retry policy
    virtual const RetryPolicyType_t &get_retry_policy() const
    {
        return this->retry_policy;
    }

    //! Get the retry policy
    virtual RetryPolicyType_t &get_retry_policy()
    {
        return this->retry_policy;
    }

    //! Get the precondition
    virtual DeliveryPrecondition get_precondition() const
    {
        return this->precondition;
    }

    //! Get the drop strategy
    virtual DropStrategy get_drop_strategy() const
    {
        return this->drop_strategy;
    }

    //! Set the retry policy
    virtual void set_retry_policy(RetryPolicyType_t policy)
    {
        this->retry_policy = policy;
    }

    //! Set the precondition
    virtual void set_precondition(DeliveryPrecondition precond)
    {
        this->precondition = precond;
    }

    //! Set the drop strategy
    virtual void set_drop_strategy(DropStrategy strategy)
    {
        this->drop_strategy = strategy;
    }

  protected:
    RetryPolicyType_t retry_policy;
    DeliveryPrecondition precondition{DeliveryPrecondition::DontCare}; // default is let system decide
    DropStrategy drop_strategy{DropStrategy::NoDrop};                  // default to no drop

  public:
    JS_OBJECT(JS_MEMBER(retry_policy),
              JS_MEMBER(precondition),
              JS_MEMBER(drop_strategy));
};
using _SampleDeliveryPolicy = DefaultDeliveryPolicy<_SampleRetryPolicy>;
static_assert(DeliveryPolicyConcept<_SampleDeliveryPolicy>,
              "_SampleDeliveryPolicy must satisfy DeliveryPolicyConcept");

//! Default implementation of DeliveryRequestConcept
template <DeliverySourceDataConcept SourceDataType,
          DeliveryTargetDataConcept TargetDataType,
          DeliveryPolicyConcept DeliveryPolicyType,
          DeliveryStampConcept StampType>
class DefaultDeliveryRequest
{
  public:
    virtual ~DefaultDeliveryRequest() = default;
    DefaultDeliveryRequest()
    {
        // TODO:generate a random task id
        m_source_task_metadata.source_task_id = UUIDTrait::generate();
    }

    using SourceDataType_t = SourceDataType;
    using TargetDataType_t = TargetDataType;
    using DeliveryPolicy_t = DeliveryPolicyType;
    using StampType_t = StampType;
    using TimeUnit_t = typename DeliveryPolicy_t::RetryPolicyType_t::DurationType_t;
    using SendGoalOptions_t = typename rclcpp_action::Client<typename TargetDataType_t::ActionType_t>::SendGoalOptions;

  private:
    inline static constexpr TimeUnit_t DefaultPingResponseWaitTime{std::chrono::milliseconds(50)};

  public:
    //! Get the source data
    virtual const SourceDataType_t &get_source_data() const
    {
        return m_source_data;
    }

    //! Get the source data
    SourceDataType_t &get_source_data()
    {
        return m_source_data;
    }

    //! Set the source data
    virtual void set_source_data(const SourceDataType_t &source_data)
    {
        m_source_data = source_data;
    }

    //! Get the stamp
    virtual const StampType_t &get_stamp() const
    {
        return m_stamp;
    }

    //! Get the stamp
    StampType_t &get_stamp()
    {
        return m_stamp;
    }

    //! Check if this is a ping request
    //! @deprecated Use get_control_signal_code() == ControlSignalCode::Ping instead
    [[deprecated("Use get_control_signal_code() == ControlSignalCode::Ping instead")]] virtual bool is_ping_request() const
    {
        return m_control_signal_code == ControlSignalCode::Ping;
    }

    //! Get the delivery policy, nullptr if not set
    virtual const DeliveryPolicy_t *get_delivery_policy() const
    {
        return m_delivery_policy.has_value() ? &m_delivery_policy.value() : nullptr;
    }
    //! Set the delivery policy, use nullptr to unset
    virtual void set_delivery_policy(const DeliveryPolicy_t &delivery_policy)
    {
        m_delivery_policy = delivery_policy;
    }

    //! Make this delivery request reliable
    //! IMPORTANT: Note that this only affects delivery stage, not enqueue stage, you need to handle enqueue reliability yourself
    virtual void make_reliable()
    {
        if (!m_delivery_policy.has_value()) {
            m_delivery_policy = DeliveryPolicy_t();
        }
        m_delivery_policy.value().set_precondition(DeliveryPrecondition::NoPrecondition);
        m_delivery_policy.value().set_drop_strategy(DropStrategy::NoDrop);
    }

    //! Get the delivery policy, nullptr if not set
    DeliveryPolicy_t *get_delivery_policy()
    {
        return m_delivery_policy.has_value() ? &m_delivery_policy.value() : nullptr;
    }
    /**
     * Convert this to a ping request, which is always a no-precondition and can always be dropped.
     * If not so, it will be set. If wait time retry response is not set, it will be set to the default value.
     */
    //! @deprecated Use set_control_signal_code(ControlSignalCode::Ping) instead
    [[deprecated("Use set_control_signal_code(ControlSignalCode::Ping) instead")]] virtual void as_ping()
    {
        set_control_signal_code(ControlSignalCode::Ping);
    }

    //! Convert to target data
    //! This function is final, to customize, override _to_target_data() instead
    int to_target_data(TargetDataType_t &target_data) const
    {
        // mark signal code
        target_data.set_source_data_uuid(m_source_data.get_uuid());
        target_data.set_control_signal_code(m_control_signal_code);
        target_data.set_source_task_metadata(m_source_task_metadata);

        // pass to derived class to implement custom conversion
        return _to_target_data(target_data);
    }

    //! Get the control signal code
    virtual ControlSignalCode get_control_signal_code() const
    {
        return m_control_signal_code;
    }

    //! Set the control signal code. Note that if the code is ping, it will be converted to a ping request,
    //! removing all data in the request.
    virtual void set_control_signal_code(ControlSignalCode code)
    {
        // if ping, convert to ping request
        if (code == ControlSignalCode::Ping) {
            _as_ping();
        } else {
            m_control_signal_code = code;
        }
    }

    //! Get the source task metadata
    virtual const RosActionTaskMetadata &get_source_task_metadata() const
    {
        return m_source_task_metadata;
    }

    //! Get the source task metadata
    RosActionTaskMetadata &get_source_task_metadata()
    {
        return m_source_task_metadata;
    }

    //! Set the source task metadata
    virtual void set_source_task_metadata(const RosActionTaskMetadata &metadata)
    {
        m_source_task_metadata = metadata;
    }

    //! copy meta info from another request, including control signal code, source task metadata, stamp, etc
    template <DeliveryRequestConcept OtherRequestType>
    void copy_meta_info_from(const OtherRequestType &other)
    {
        m_control_signal_code = other.get_control_signal_code();
        m_source_task_metadata = other.get_source_task_metadata();

        // FIXME: shall we copy stamp?
        // copy stamp if compatible
        if constexpr (std::is_same_v<StampType_t, typename OtherRequestType::StampType_t>) {
            m_stamp = other.get_stamp();
        }
    }

    //! Send goal options
    SendGoalOptions_t send_goal_options;

  protected:
    // convert source data to target data
    // the target data is first converted using default implementation,
    // then passed here to the derived class to implement custom conversion
    virtual int _to_target_data(TargetDataType_t &) const
    {
        throw std::runtime_error("to_target_data() not implemented");
        return 0;
    }

  protected:
    //! Source data for the delivery request
    SourceDataType_t m_source_data;

    //! Source task metadata, which is the task that triggers this source data request
    RosActionTaskMetadata m_source_task_metadata;

    //! Stamp data for getting delivery in-progress status
    StampType_t m_stamp;

    //! The delivery policy
    std::optional<DeliveryPolicy_t> m_delivery_policy;

    //! Flag indicating if this is a ping request
    ControlSignalCode m_control_signal_code{ControlSignalCode::Normal};

  private:
    //! Convert to a ping request, which is always a no-precondition and can always be dropped.
    //! If not so, it will be set. If wait time retry response is not set, it will be set to the default value.
    void _as_ping()
    {
        // already a ping request
        if (m_control_signal_code == ControlSignalCode::Ping) {
            return;
        }

        // create a new delivery policy if not already set
        if (!m_delivery_policy.has_value()) {
            m_delivery_policy = DeliveryPolicy_t();
        }

        // set the ping response wait time if not already set
        auto &retry_policy = m_delivery_policy.value().get_retry_policy();
        if (!retry_policy.get_wait_time_retry_response().has_value()) {
            retry_policy.set_wait_time_retry_response(DefaultPingResponseWaitTime);
        }

        // ping request has no precondition
        m_delivery_policy.value().set_precondition(DeliveryPrecondition::NoPrecondition);
        m_delivery_policy.value().set_drop_strategy(DropStrategy::DropAsNeeded);

        // set the ping flag
        m_control_signal_code = ControlSignalCode::Ping;
    }
};
using _SampleDeliveryRequest = DefaultDeliveryRequest<_SampleSourceData, _SampleTargetData, _SampleDeliveryPolicy, DefaultStampData>;
static_assert(DeliveryRequestConcept<_SampleDeliveryRequest>,
              "_SampleDeliveryRequest must satisfy DeliveryRequestConcept");

//! Implementation of DeliveryTaskConcept
template <DeliveryRequestConcept RequestType,
          DeliveryTargetDataConcept TargetDataType,
          RetryPolicyConcept RetryPolicyType>
class DefaultDeliveryTask
{
  public:
    using RequestType_t = RequestType;
    using TargetDataType_t = TargetDataType;
    virtual ~DefaultDeliveryTask() = default;

    //! Get the request
    virtual RequestType_t &get_request()
    {
        return m_request;
    }

    //! Get the request (const)
    virtual const RequestType_t &get_request() const
    {
        return m_request;
    }

    //! Set the request
    virtual void set_request(const RequestType_t &request)
    {
        m_request = request;
    }

    //! Get the target data
    virtual TargetDataType_t &get_target_data()
    {
        return m_target_data;
    }

    //! Get the target data (const)
    virtual const TargetDataType_t &get_target_data() const
    {
        return m_target_data;
    }

    //! Set the target data
    virtual void set_target_data(const TargetDataType_t &target_data)
    {
        m_target_data = target_data;
    }

  protected:
    RequestType_t m_request;
    TargetDataType_t m_target_data;
};
using _SampleDeliveryTask = DefaultDeliveryTask<_SampleDeliveryRequest, _SampleTargetData, _SampleRetryPolicy>;
static_assert(DeliveryTaskConcept<_SampleDeliveryTask>,
              "_SampleDeliveryTask must satisfy DeliveryTaskConcept");

//! Default implementation of downstream specification
template <RosActionConcept ActionType,
          DeliveryPolicyConcept DeliveryPolicyType,
          RosPublisherConcept SourceVisualizationPublisherType,
          RosPublisherConcept TargetVisualizationPublisherType>
class DefaultDownstreamSpec
{
  public:
    using ActionType_t = ActionType;
    using DeliveryPolicy_t = DeliveryPolicyType;
    using TimeUnit_t = typename DeliveryPolicy_t::RetryPolicyType_t::DurationType_t;

    //! Default maximum concurrent in-flight goals permitted per downstream channel.
    inline static constexpr int64_t DefaultMaxInFlight = 4;

    //! Default in-flight watchdog timeout for reclaiming stale goals from dead/wedged peers.
    inline static constexpr TimeUnit_t DefaultInFlightWatchdogTimeout =
        std::chrono::duration_cast<TimeUnit_t>(std::chrono::seconds(10));

    using SourceVisualizationPublisher_t = SourceVisualizationPublisherType;
    using TargetVisualizationPublisher_t = TargetVisualizationPublisherType;
    using SourcePubVisualizationMsgType_t = typename SourceVisualizationPublisher_t::MessageType_t;
    using TargetPubVisualizationMsgType_t = typename TargetVisualizationPublisher_t::MessageType_t;

    virtual ~DefaultDownstreamSpec() = default;

    //! Get the name
    virtual const std::string &get_name() const
    {
        return this->name;
    }

    //! Set the name
    virtual void set_name(const std::string &name)
    {
        this->name = name;
    }

    //! Get the action name
    virtual const std::string &get_action_name() const
    {
        return this->action_name;
    }

    //! Set the action name
    virtual void set_action_name(const std::string &action_name)
    {
        this->action_name = action_name;
    }

    //! Get the delivery policy
    virtual DeliveryPolicy_t &get_delivery_policy()
    {
        return this->delivery_policy;
    }

    //! Get the delivery policy (const)
    virtual const DeliveryPolicy_t &get_delivery_policy() const
    {
        return this->delivery_policy;
    }

    //! Set the delivery policy
    virtual void set_delivery_policy(const DeliveryPolicy_t &policy)
    {
        this->delivery_policy = policy;
    }

    /**
     * @brief Get the frame payload policy for this downstream edge.
     * @return Configured FramePayloadPolicy (defaults to FramePayloadPolicy::Keep).
     */
    virtual FramePayloadPolicy get_frame_payload_policy() const
    {
        return this->frame_payload_policy;
    }

    /**
     * @brief Set the frame payload policy for this downstream edge.
     * @param policy Frame payload policy governing pixel retention or detachment.
     */
    virtual void set_frame_payload_policy(FramePayloadPolicy policy)
    {
        this->frame_payload_policy = policy;
    }

    /**
     * @brief Get the inter-process payload policy for this downstream edge.
     * @return Configured InterProcessPayloadPolicy (defaults to InterProcessPayloadPolicy::Auto).
     */
    virtual InterProcessPayloadPolicy get_inter_process_payload_policy() const
    {
        return this->inter_process_payload_policy;
    }

    /**
     * @brief Set the inter-process payload policy for this downstream edge.
     * @param policy Inter-process payload policy governing POSIX SHM vs. inline DDS serialization.
     */
    virtual void set_inter_process_payload_policy(InterProcessPayloadPolicy policy)
    {
        this->inter_process_payload_policy = policy;
    }

    /**
     * @brief Get the sliding-window maximum number of concurrent in-flight goals for this downstream.
     * @return Maximum in-flight goal count (positive integer, defaults to 4).
     */
    virtual int64_t get_max_in_flight() const
    {
        return this->max_in_flight;
    }

    /**
     * @brief Set the sliding-window maximum number of concurrent in-flight goals for this downstream.
     * @param limit Positive maximum in-flight goal count; values <= 0 are rejected.
     */
    virtual void set_max_in_flight(int64_t limit)
    {
        if (limit <= 0) {
            RDX_RAISE_ERROR("[{}] max_in_flight must be positive (> 0), got {}", __func__, limit);
        }
        this->max_in_flight = limit;
    }

    /**
     * @brief Get the in-flight watchdog timeout for reclaiming stale goals on this downstream.
     * @return Watchdog duration in TimeUnit_t (defaults to 10 seconds; <= 0 disables watchdog).
     */
    virtual TimeUnit_t get_in_flight_watchdog_timeout() const
    {
        return this->in_flight_watchdog_timeout;
    }

    /**
     * @brief Set the in-flight watchdog timeout for reclaiming stale goals on this downstream.
     * @param timeout Watchdog timeout duration; values <= TimeUnit_t::zero() disable watchdog reclamation.
     */
    virtual void set_in_flight_watchdog_timeout(TimeUnit_t timeout)
    {
        this->in_flight_watchdog_timeout = timeout;
    }

    /**
     * @brief Query whether this downstream is an isolated best-effort passive observer.
     * @details When true, the output port never escalates this downstream to NoDrop, excludes it
     *          from required precondition waits, drops frames in O(1) before materialization when
     *          absent or busy, and dispatches non-blockingly so slow or crashed observers never
     *          stall required sibling downstreams or terminal Flush barriers.
     * @return True if passive-observer isolation is enabled, false for required/active downstreams.
     */
    virtual bool get_passive_observer() const
    {
        return this->passive_observer;
    }

    /**
     * @brief Configure whether this downstream is an isolated best-effort passive observer.
     * @param passive True to isolate this downstream as a non-blocking best-effort observer,
     *                false to preserve standard required/active delivery semantics.
     */
    virtual void set_passive_observer(bool passive)
    {
        this->passive_observer = passive;
    }

    /**
     * @brief Validate sliding-window configuration invariants for this downstream specification.
     * @return True if configuration is valid (max_in_flight > 0), false otherwise.
     */
    virtual bool validate() const
    {
        return this->max_in_flight > 0;
    }

    //! Get whether to use debug publish
    virtual bool get_use_debug_publish() const
    {
        return this->create_debug_pub;
    }
    //! Get the debug topic for source data sending
    virtual std::optional<std::string> get_vis_topic_source_data_sending() const
    {
        if (this->debug_topic_source_data_sending.has_value()) {
            return this->debug_topic_source_data_sending;
        }
        return make_vis_topic_name(this->name, "source", "sending");
    }

    //! Set the debug topic for source data sending
    virtual void set_vis_topic_source_data_sending(const std::optional<std::string> &topic)
    {
        this->debug_topic_source_data_sending = topic;
    }

    //! Get the debug topic for source data succeeded
    virtual std::optional<std::string> get_vis_topic_source_data_succeeded() const
    {
        if (this->debug_topic_source_data_succeeded.has_value()) {
            return this->debug_topic_source_data_succeeded;
        }
        return make_vis_topic_name(this->name, "source", "succeeded");
    }

    //! Set the debug topic for source data succeeded
    virtual void set_vis_topic_source_data_succeeded(const std::optional<std::string> &topic)
    {
        this->debug_topic_source_data_succeeded = topic;
    }

    //! Get the debug topic for source data failed
    virtual std::optional<std::string> get_vis_topic_source_data_failed() const
    {
        if (this->debug_topic_source_data_failed.has_value()) {
            return this->debug_topic_source_data_failed;
        }
        return make_vis_topic_name(this->name, "source", "failed");
    }

    //! Set the debug topic for source data failed
    virtual void set_vis_topic_source_data_failed(const std::optional<std::string> &topic)
    {
        this->debug_topic_source_data_failed = topic;
    }

    //! Get the debug topic for target data sending
    virtual std::optional<std::string> get_vis_topic_target_data_sending() const
    {
        if (this->debug_topic_target_data_sending.has_value()) {
            return this->debug_topic_target_data_sending;
        }
        return make_vis_topic_name(this->name, "target", "sending");
    }

    //! Set the debug topic for target data sending
    virtual void set_vis_topic_target_data_sending(const std::optional<std::string> &topic)
    {
        this->debug_topic_target_data_sending = topic;
    }

    //! Get the debug topic for target data succeeded
    virtual std::optional<std::string> get_vis_topic_target_data_succeeded() const
    {
        if (this->debug_topic_target_data_succeeded.has_value()) {
            return this->debug_topic_target_data_succeeded;
        }
        return make_vis_topic_name(this->name, "target", "succeeded");
    }

    //! Set the debug topic for target data succeeded
    virtual void set_vis_topic_target_data_succeeded(const std::optional<std::string> &topic)
    {
        this->debug_topic_target_data_succeeded = topic;
    }

    //! Get the debug topic for target data failed
    virtual std::optional<std::string> get_vis_topic_target_data_failed() const
    {
        if (this->debug_topic_target_data_failed.has_value()) {
            return this->debug_topic_target_data_failed;
        }
        return make_vis_topic_name(this->name, "target", "failed");
    }

    //! Set the debug topic for target data failed
    virtual void set_vis_topic_target_data_failed(const std::optional<std::string> &topic)
    {
        this->debug_topic_target_data_failed = topic;
    }

  protected: // no m_ prefix so that you can use json serialization easier
    static std::string make_vis_topic_name(const std::string &name,
                                           const std::string &data_type,
                                           const std::string &event)
    {
        std::string output = fmt::format("downstream_debug/{}/{}/{}", name, data_type, event);
        // Remove consecutive forward slashes using std::unique
        output.erase(std::unique(output.begin(), output.end(),
                                 [](char a, char b) { return a == '/' && b == '/'; }),
                     output.end());
        return output;
    }

    //! The name of this output port
    std::string name;

    //! The action name
    std::string action_name;

    //! The delivery policy
    DeliveryPolicy_t delivery_policy;

    //! Policy governing whether outgoing frame pixel payloads are kept or detached
    FramePayloadPolicy frame_payload_policy{FramePayloadPolicy::Keep};

    //! Policy governing how outgoing frame payloads are transported to out-of-process downstreams
    InterProcessPayloadPolicy inter_process_payload_policy{InterProcessPayloadPolicy::Auto};

    //! Maximum number of concurrent in-flight goals permitted on this downstream channel
    int64_t max_in_flight{DefaultMaxInFlight};

    //! Watchdog timeout for reclaiming stale in-flight slots (<= 0 disables watchdog)
    TimeUnit_t in_flight_watchdog_timeout{DefaultInFlightWatchdogTimeout};

    //! Whether this downstream is an isolated best-effort passive observer
    bool passive_observer{false};

    //! Whether to use debug publish
    bool create_debug_pub{false};

    //! Debug topics for publishing source data events
    std::optional<std::string> debug_topic_source_data_sending;
    std::optional<std::string> debug_topic_source_data_succeeded;
    std::optional<std::string> debug_topic_source_data_failed;

    //! Debug topics for publishing target data events
    std::optional<std::string> debug_topic_target_data_sending;
    std::optional<std::string> debug_topic_target_data_succeeded;
    std::optional<std::string> debug_topic_target_data_failed;

  public:
    JS_OBJECT(JS_MEMBER(name),
              JS_MEMBER(action_name),
              JS_MEMBER(delivery_policy),
              JS_MEMBER(frame_payload_policy),
              JS_MEMBER(inter_process_payload_policy),
              JS_MEMBER(max_in_flight),
              JS_MEMBER(in_flight_watchdog_timeout),
              JS_MEMBER(passive_observer),
              JS_MEMBER(create_debug_pub),
              JS_MEMBER(debug_topic_source_data_sending),
              JS_MEMBER(debug_topic_source_data_succeeded),
              JS_MEMBER(debug_topic_source_data_failed),
              JS_MEMBER(debug_topic_target_data_sending),
              JS_MEMBER(debug_topic_target_data_succeeded),
              JS_MEMBER(debug_topic_target_data_failed));
};
using _SampleDownstreamSpec = DefaultDownstreamSpec<_SampleAction, _SampleDeliveryPolicy,
                                                    _SampleSourceVisPublisher, _SampleTargetVisPublisher>;
static_assert(DownstreamSpecConcept<_SampleDownstreamSpec>,
              "_SampleDownstreamSpec must satisfy DownstreamSpecConcept");

//! Implementation of InitConfigConcept
template <DownstreamSpecConcept TDownstreamSpec,
          DeliverySourceDataConcept TSourceData,
          DeliveryTargetDataConcept TTargetData>
requires requires
{
    // source data should have publishers defined
    typename TSourceData::VisualizationPublisher_t;
    requires RosPublisherConcept<typename TSourceData::VisualizationPublisher_t>;

    typename TSourceData::DataPublisher_t;
    requires RosPublisherConcept<typename TSourceData::DataPublisher_t>;

    typename TSourceData::ProbePublisher_t;
    requires RosPublisherConcept<typename TSourceData::ProbePublisher_t>;

    // target data should have publishers defined
    typename TTargetData::VisualizationPublisher_t;
    requires RosPublisherConcept<typename TTargetData::VisualizationPublisher_t>;

    typename TTargetData::DataPublisher_t;
    requires RosPublisherConcept<typename TTargetData::DataPublisher_t>;

    typename TTargetData::ProbePublisher_t;
    requires RosPublisherConcept<typename TTargetData::ProbePublisher_t>;
}
class DefaultInitConfig
{
  public:
    //! Type aliases
    using DownstreamSpec_t = TDownstreamSpec;
    using SourceDataPublisher_t = typename TSourceData::DataPublisher_t;
    using TargetDataPublisher_t = typename TTargetData::DataPublisher_t;
    using SourcePubDataMsgType_t = typename SourceDataPublisher_t::MessageType_t;
    using TargetPubDataMsgType_t = typename TargetDataPublisher_t::MessageType_t;

    using SourceProbePublisher_t = typename TSourceData::ProbePublisher_t;
    using TargetProbePublisher_t = typename TTargetData::ProbePublisher_t;
    using SourcePubProbeMsgType_t = typename SourceProbePublisher_t::MessageType_t;
    using TargetPubProbeMsgType_t = typename TargetProbePublisher_t::MessageType_t;

    virtual ~DefaultInitConfig() = default;

    //! Get downstream specs (const)
    virtual const std::vector<DownstreamSpec_t> &get_downstream_specs() const
    {
        return this->downstream_specs;
    }

    //! Get downstream specs (non-const)
    virtual std::vector<DownstreamSpec_t> &get_downstream_specs()
    {
        return this->downstream_specs;
    }

    //! Get number of buffer requests
    virtual int get_num_buffer_requests() const
    {
        return this->num_buffer_requests;
    }

    //! Get preserve request order flag
    virtual bool get_preserve_request_order() const
    {
        return this->preserve_request_order;
    }

    /** @brief Return the required-delivery slab wait budget in milliseconds. */
    virtual int get_posix_shm_backpressure_timeout_ms() const
    {
        return posix_shm_backpressure_timeout_ms.value;
    }

    /** @brief Set the required-delivery slab wait budget in milliseconds. */
    virtual void set_posix_shm_backpressure_timeout_ms(int timeout_ms)
    {
        posix_shm_backpressure_timeout_ms.value = timeout_ms;
    }

    //! Set downstream specs
    virtual void set_downstream_specs(const std::vector<DownstreamSpec_t> &specs)
    {
        this->downstream_specs = specs;
    }

    //! Set number of buffer requests
    virtual void set_num_buffer_requests(int num)
    {
        this->num_buffer_requests = num;
    }

    //! Set preserve request order flag
    virtual void set_preserve_request_order(bool preserve)
    {
        this->preserve_request_order = preserve;
    }

    //! Get fallback delivery precondition
    virtual DeliveryPrecondition get_fallback_delivery_precondition() const
    {
        return this->fallback_delivery_precondition;
    }

    //! Set fallback delivery precondition
    virtual void set_fallback_delivery_precondition(DeliveryPrecondition precondition)
    {
        this->fallback_delivery_precondition = precondition;
    }

    //! Get data topic for source data
    virtual std::optional<std::string> get_data_topic_for_source_data() const
    {
        return this->data_topic_for_source_data;
    }

    //! Set data topic for source data
    virtual void set_data_topic_for_source_data(const std::optional<std::string> &topic)
    {
        this->data_topic_for_source_data = topic;
    }

    //! Get visualization topic for source data
    virtual std::optional<std::string> get_visualization_topic_for_source_data() const
    {
        return this->visualization_topic_for_source_data;
    }

    //! Set visualization topic for source data
    virtual void set_visualization_topic_for_source_data(const std::optional<std::string> &topic)
    {
        this->visualization_topic_for_source_data = topic;
    }

    //! Get data topic for target data
    virtual std::optional<std::string> get_data_topic_for_target_data() const
    {
        return this->data_topic_for_target_data;
    }

    //! Set data topic for target data
    virtual void set_data_topic_for_target_data(const std::optional<std::string> &topic)
    {
        this->data_topic_for_target_data = topic;
    }

    //! Get visualization topic for target data
    virtual std::optional<std::string> get_visualization_topic_for_target_data() const
    {
        return this->visualization_topic_for_target_data;
    }

    //! Set visualization topic for target data
    virtual void set_visualization_topic_for_target_data(const std::optional<std::string> &topic)
    {
        this->visualization_topic_for_target_data = topic;
    }

    //! Get probe topic for source data
    virtual std::optional<std::string> get_probe_topic_for_source_data() const
    {
        return this->probe_topic_for_source_data;
    }

    //! Set probe topic for source data
    virtual void set_probe_topic_for_source_data(const std::optional<std::string> &topic)
    {
        this->probe_topic_for_source_data = topic;
    }

    //! Get probe topic for target data
    virtual std::optional<std::string> get_probe_topic_for_target_data() const
    {
        return this->probe_topic_for_target_data;
    }

    //! Set probe topic for target data
    virtual void set_probe_topic_for_target_data(const std::optional<std::string> &topic)
    {
        this->probe_topic_for_target_data = topic;
    }

  protected: // no m_ prefix so that you can use json serialization easier
    std::vector<DownstreamSpec_t> downstream_specs;
    std::optional<std::string> data_topic_for_source_data;
    std::optional<std::string> data_topic_for_target_data;
    std::optional<std::string> visualization_topic_for_source_data;
    std::optional<std::string> visualization_topic_for_target_data;
    std::optional<std::string> probe_topic_for_source_data;
    std::optional<std::string> probe_topic_for_target_data;

    int num_buffer_requests{1};
    bool preserve_request_order{true};
    StrictJsonInt<0, std::numeric_limits<int>::max()> posix_shm_backpressure_timeout_ms{2000};
    DeliveryPrecondition fallback_delivery_precondition{DeliveryPrecondition::DontCare};
    std::string _action_goal_type = rosidl_generator_traits::name<typename DownstreamSpec_t::ActionType_t::Goal>();

  public:
    JS_OBJECT(JS_MEMBER(_action_goal_type),
              JS_MEMBER(downstream_specs),
              JS_MEMBER(num_buffer_requests),
              JS_MEMBER(preserve_request_order),
              JS_MEMBER(posix_shm_backpressure_timeout_ms),
              JS_MEMBER(fallback_delivery_precondition),
              JS_MEMBER(data_topic_for_source_data),
              JS_MEMBER(data_topic_for_target_data),
              JS_MEMBER(visualization_topic_for_source_data),
              JS_MEMBER(visualization_topic_for_target_data),
              JS_MEMBER(probe_topic_for_source_data),
              JS_MEMBER(probe_topic_for_target_data));
};
using _SampleInitConfig = DefaultInitConfig<_SampleDownstreamSpec,
                                            _SampleSourceData, _SampleTargetData>;
static_assert(InitConfigConcept<_SampleInitConfig>,
              "_SampleInitConfig must satisfy InitConfigConcept");

//! Implementation of DownstreamConcept
template <DownstreamSpecConcept TDownstreamSpec>
class DefaultDownstream
{
  public:
    //! Type aliases
    using DownstreamSpec_t = TDownstreamSpec;
    using ActionType_t = typename DownstreamSpec_t::ActionType_t;
    using ActionClient_t = rclcpp_action::Client<ActionType_t>;
    using GoalHandle_t = typename ActionClient_t::GoalHandle;
    using SendGoalOptions_t = typename ActionClient_t::SendGoalOptions;

    using SourcePubVisualizationMsgType_t = typename DownstreamSpec_t::SourcePubVisualizationMsgType_t;
    using TargetPubVisualizationMsgType_t = typename DownstreamSpec_t::TargetPubVisualizationMsgType_t;
    using SourceVisualizationPublisher_t = typename DownstreamSpec_t::SourceVisualizationPublisher_t;
    using TargetVisualizationPublisher_t = typename DownstreamSpec_t::TargetVisualizationPublisher_t;

    //! Virtual destructor
    virtual ~DefaultDownstream() = default;

    DefaultDownstream()
    {
        static_assert(DownstreamConcept<DefaultDownstream>, "DefaultDownstream must satisfy DownstreamConcept");
    }

    //! Get downstream spec
    virtual const DownstreamSpec_t &get_downstream_spec() const
    {
        return m_downstream_spec;
    }
    DownstreamSpec_t &get_downstream_spec()
    {
        return m_downstream_spec;
    }

    //! Get action client
    virtual typename ActionClient_t::SharedPtr get_action_client() const
    {
        return m_action_client;
    }

    //! Set action client
    virtual void set_action_client(typename ActionClient_t::SharedPtr client)
    {
        m_action_client = client;
    }

    //! Get debug publisher for source data sending
    virtual std::shared_ptr<SourceVisualizationPublisher_t> get_debug_pub_source_data_sending() const
    {
        return m_debug_pub_source_data_sending;
    }

    //! Get debug publisher for source data succeeded
    virtual std::shared_ptr<SourceVisualizationPublisher_t> get_debug_pub_source_data_succeeded() const
    {
        return m_debug_pub_source_data_succeeded;
    }

    //! Get debug publisher for source data failed
    virtual std::shared_ptr<SourceVisualizationPublisher_t> get_debug_pub_source_data_failed() const
    {
        return m_debug_pub_source_data_failed;
    }

    //! Get debug publisher for target data sending
    virtual std::shared_ptr<TargetVisualizationPublisher_t> get_debug_pub_target_data_sending() const
    {
        return m_debug_pub_target_data_sending;
    }

    //! Get debug publisher for target data succeeded
    virtual std::shared_ptr<TargetVisualizationPublisher_t> get_debug_pub_target_data_succeeded() const
    {
        return m_debug_pub_target_data_succeeded;
    }

    //! Get debug publisher for target data failed
    virtual std::shared_ptr<TargetVisualizationPublisher_t> get_debug_pub_target_data_failed() const
    {
        return m_debug_pub_target_data_failed;
    }

    //! Initialize downstream from spec
    virtual int init_by_spec(const DownstreamSpec_t &spec, rclcpp::Node *node)
    {
        return _init_by_spec(spec, node);
    }

    virtual int init_by_spec(const DownstreamSpec_t &spec, rclcpp_lifecycle::LifecycleNode *node)
    {
        return _init_by_spec(spec, node);
    }

  protected:
    DownstreamSpec_t m_downstream_spec;
    typename ActionClient_t::SharedPtr m_action_client;

    std::shared_ptr<SourceVisualizationPublisher_t> m_debug_pub_source_data_sending;
    std::shared_ptr<SourceVisualizationPublisher_t> m_debug_pub_source_data_succeeded;
    std::shared_ptr<SourceVisualizationPublisher_t> m_debug_pub_source_data_failed;
    std::shared_ptr<TargetVisualizationPublisher_t> m_debug_pub_target_data_sending;
    std::shared_ptr<TargetVisualizationPublisher_t> m_debug_pub_target_data_succeeded;
    std::shared_ptr<TargetVisualizationPublisher_t> m_debug_pub_target_data_failed;

    rclcpp::Node *m_node{nullptr};
    rclcpp_lifecycle::LifecycleNode *m_lifecycle_node{nullptr};

  private:
    template <RosNodeConcept NodeType>
    int _init_by_spec(const DownstreamSpec_t &spec, NodeType *node)
    {
        if (node == nullptr) {
            RDX_RAISE_ERROR("[{}()]: Node is nullptr when initializing downstream with spec '{}'", __func__, spec.get_name());
        }
        if (spec.get_max_in_flight() <= 0) {
            RDX_RAISE_ERROR("[{}()]: Invalid max_in_flight={} for downstream '{}' (must be > 0)",
                            __func__, spec.get_max_in_flight(), spec.get_name());
        }

        m_downstream_spec = spec;
        if constexpr (std::is_base_of_v<rclcpp_lifecycle::LifecycleNode, NodeType>) {
            m_lifecycle_node = node;
        } else {
            m_node = node;
        }

#if RDX_ENABLE_INTER_PROCESS
        // create action client
        RDX_INFO_DEV(node, __func__, "Creating action client for action '{}'", spec.get_action_name());
        m_action_client = rclcpp_action::create_client<ActionType_t>(node, spec.get_action_name());
        if (m_action_client == nullptr) {
            RDX_RAISE_ERROR("[{}()]: Failed to create action client for action '{}'", __func__, spec.get_action_name());
        }

        // FIXME:do not wait, move this check on first send
        // bool ret = m_action_client->wait_for_action_server();
        // if (!ret) {
        //     RDX_RAISE_ERROR("[{}()]: Failed to wait for action server for action '{}'", __func__, spec.get_action_name());
        // }

        RDX_INFO_DEV(node, __func__, "Action client for action '{}' created", spec.get_action_name());
#else
        m_action_client.reset();
        RDX_INFO_DEV(node, __func__, "Skipping DDS action client creation for action '{}' (RDX_ENABLE_INTER_PROCESS=0)",
                     spec.get_action_name());
#endif

        return 0;
    }
};
using _SampleDownstream = DefaultDownstream<_SampleDownstreamSpec>;
static_assert(DownstreamConcept<_SampleDownstream>,
              "_SampleDownstream must satisfy DownstreamConcept");

//! Concept for AsyncActionOutputPortSpec, which is used to define the async action output port
//! @note this is a concept for downstream spec, not the port itself, but the port has to use it
template <typename T>
concept AsyncActionOutputPortSpecConcept = requires(T t)
{
    //! Action type and related types
    typename T::ActionType_t;
    requires RosActionConcept<typename T::ActionType_t>;

    typename T::ActionGoal_t;
    requires std::same_as<typename T::ActionGoal_t, typename T::ActionType_t::Goal>;

    typename T::ActionResult_t;
    requires std::same_as<typename T::ActionResult_t, typename T::ActionType_t::Result>;

    typename T::ActionFeedback_t;
    requires std::same_as<typename T::ActionFeedback_t, typename T::ActionType_t::Feedback>;

    typename T::ActionDataTrait_t;
    requires ActionDataTraitConcept<typename T::ActionDataTrait_t>;
    requires std::same_as<typename T::ActionDataTrait_t::ActionType_t, typename T::ActionType_t>;

    //! Time unit type
    typename T::TimeUnit_t;
    requires TimeDurationConcept<typename T::TimeUnit_t>;

    //! Retry policy type
    typename T::RetryPolicy_t;
    requires RetryPolicyConcept<typename T::RetryPolicy_t>;
    requires std::same_as<typename T::RetryPolicy_t::DurationType_t, typename T::TimeUnit_t>;

    //! Source data type
    typename T::DeliverySourceData_t;
    requires DeliverySourceDataConcept<typename T::DeliverySourceData_t>;

    //! Source data publish message type
    typename T::SourcePubVisualizationMsgType_t;
    requires std::same_as<typename T::SourcePubVisualizationMsgType_t, typename T::DeliverySourceData_t::PubVisualizationMsgType_t>;

    //! Publisher types for downstream debug publishing
    typename T::SourceVisualizationPublisher_t;
    requires RosPublisherConcept<typename T::SourceVisualizationPublisher_t>;
    requires std::same_as<typename T::SourceVisualizationPublisher_t::MessageType_t, typename T::SourcePubVisualizationMsgType_t>;

    //! Source data publish message type
    typename T::SourcePubDataMsgType_t;
    requires std::same_as<typename T::SourcePubDataMsgType_t, typename T::DeliverySourceData_t::PubDataMsgType_t>;

    //! Publisher types for downstream data publishing
    typename T::SourceDataPublisher_t;
    requires RosPublisherConcept<typename T::SourceDataPublisher_t>;
    requires std::same_as<typename T::SourceDataPublisher_t::MessageType_t, typename T::SourcePubDataMsgType_t>;

    //! Source probe message type
    typename T::SourcePubProbeMsgType_t;
    requires RosMessageConcept<typename T::SourcePubProbeMsgType_t>;

    //! Source probe publisher type
    typename T::SourceProbePublisher_t;
    requires RosPublisherConcept<typename T::SourceProbePublisher_t>;
    requires std::same_as<typename T::SourceProbePublisher_t::MessageType_t, typename T::SourcePubProbeMsgType_t>;

    //! Target data type
    typename T::DeliveryTargetData_t;
    requires DeliveryTargetDataConcept<typename T::DeliveryTargetData_t>;
    requires std::same_as<typename T::DeliveryTargetData_t::ActionType_t, typename T::ActionType_t>;
    requires std::same_as<typename T::DeliveryTargetData_t::Goal_t, typename T::ActionGoal_t>;

    //! Target data publish message type
    typename T::TargetPubVisualizationMsgType_t;
    requires std::same_as<typename T::TargetPubVisualizationMsgType_t, typename T::DeliveryTargetData_t::PubVisualizationMsgType_t>;

    typename T::TargetVisualizationPublisher_t;
    requires RosPublisherConcept<typename T::TargetVisualizationPublisher_t>;
    requires std::same_as<typename T::TargetVisualizationPublisher_t::MessageType_t, typename T::TargetPubVisualizationMsgType_t>;

    //! Target data publish message type
    typename T::TargetPubDataMsgType_t;
    requires std::same_as<typename T::TargetPubDataMsgType_t, typename T::DeliveryTargetData_t::PubDataMsgType_t>;

    //! Publisher types for downstream data publishing
    typename T::TargetDataPublisher_t;
    requires RosPublisherConcept<typename T::TargetDataPublisher_t>;
    requires std::same_as<typename T::TargetDataPublisher_t::MessageType_t, typename T::TargetPubDataMsgType_t>;

    //! Target probe message type
    typename T::TargetPubProbeMsgType_t;
    requires RosMessageConcept<typename T::TargetPubProbeMsgType_t>;

    //! Target probe publisher type
    typename T::TargetProbePublisher_t;
    requires RosPublisherConcept<typename T::TargetProbePublisher_t>;
    requires std::same_as<typename T::TargetProbePublisher_t::MessageType_t, typename T::TargetPubProbeMsgType_t>;

    //! Stamp type
    typename T::DeliveryStamp_t;
    requires DeliveryStampConcept<typename T::DeliveryStamp_t>;

    //! Delivery policy type
    typename T::DeliveryPolicy_t;
    requires DeliveryPolicyConcept<typename T::DeliveryPolicy_t>;
    requires std::same_as<typename T::DeliveryPolicy_t::RetryPolicyType_t, typename T::RetryPolicy_t>;

    //! Request type
    typename T::DeliveryRequest_t;
    requires DeliveryRequestConcept<typename T::DeliveryRequest_t>;
    requires std::same_as<typename T::DeliveryRequest_t::SourceDataType_t, typename T::DeliverySourceData_t>;
    requires std::same_as<typename T::DeliveryRequest_t::DeliveryPolicy_t, typename T::DeliveryPolicy_t>;
    requires std::same_as<typename T::DeliveryRequest_t::StampType_t, typename T::DeliveryStamp_t>;

    //! Task type
    typename T::DeliveryTask_t;
    requires DeliveryTaskConcept<typename T::DeliveryTask_t>;
    requires std::same_as<typename T::DeliveryTask_t::RequestType_t, typename T::DeliveryRequest_t>;
    requires std::same_as<typename T::DeliveryTask_t::TargetDataType_t, typename T::DeliveryTargetData_t>;

    //! Downstream spec type
    typename T::DownstreamSpec_t;
    requires DownstreamSpecConcept<typename T::DownstreamSpec_t>;
    requires std::same_as<typename T::DownstreamSpec_t::ActionType_t, typename T::ActionType_t>;
    requires std::same_as<typename T::DownstreamSpec_t::DeliveryPolicy_t, typename T::DeliveryPolicy_t>;
    requires std::same_as<typename T::DownstreamSpec_t::SourceVisualizationPublisher_t, typename T::SourceVisualizationPublisher_t>;
    requires std::same_as<typename T::DownstreamSpec_t::TargetVisualizationPublisher_t, typename T::TargetVisualizationPublisher_t>;

    //! Config types
    typename T::InitConfig_t;
    requires InitConfigConcept<typename T::InitConfig_t>;
    requires std::same_as<typename T::InitConfig_t::DownstreamSpec_t, typename T::DownstreamSpec_t>;

    typename T::Downstream_t;
    requires DownstreamConcept<typename T::Downstream_t>;
    requires std::same_as<typename T::Downstream_t::DownstreamSpec_t, typename T::DownstreamSpec_t>;
};

//! Implementation of AsyncActionOutputPortSpecConcept
struct _SampleAsyncActionOutputPortSpec {
    //! Action type
    using ActionType_t = _SampleAction;
    using ActionGoal_t = _SampleAction::Goal;
    using ActionResult_t = _SampleAction::Result;
    using ActionFeedback_t = _SampleAction::Feedback;

    //! Time unit type
    using TimeUnit_t = _TimeUnit;

    //! Retry policy type
    using RetryPolicy_t = _SampleRetryPolicy;

    //! Action data trait type
    using ActionDataTrait_t = _SampleActionDataTrait;

    //! Source data type
    using DeliverySourceData_t = _SampleSourceData;
    //! Target data type
    using DeliveryTargetData_t = _SampleTargetData;

    //! Source publisher type
    using SourceVisualizationPublisher_t = _SampleSourceVisPublisher;
    //! Target publisher type
    using TargetVisualizationPublisher_t = _SampleTargetVisPublisher;

    //! Source data publisher type
    using SourceDataPublisher_t = _SampleSourceDataPublisher;
    //! Target data publisher type
    using TargetDataPublisher_t = _SampleTargetDataPublisher;

    //! Source publish message type
    using SourcePubVisualizationMsgType_t = typename SourceVisualizationPublisher_t::MessageType_t;
    //! Target publish message type
    using TargetPubVisualizationMsgType_t = typename TargetVisualizationPublisher_t::MessageType_t;
    //! Source publish data message type
    using SourcePubDataMsgType_t = typename SourceDataPublisher_t::MessageType_t;
    //! Target publish data message type
    using TargetPubDataMsgType_t = typename TargetDataPublisher_t::MessageType_t;


    //! Source probe message type
    using SourcePubProbeMsgType_t = _SampleProbeMsgType;
    //! Target probe message type
    using TargetPubProbeMsgType_t = _SampleProbeMsgType;

    //! Source probe publisher type
    using SourceProbePublisher_t = _SampleSourceProbePublisher;
    //! Target probe publisher type
    using TargetProbePublisher_t = _SampleTargetProbePublisher;

    //! Delivery policy type
    using DeliveryPolicy_t = _SampleDeliveryPolicy;
    //! Stamp type
    using DeliveryStamp_t = DefaultStampData;
    //! Request type
    using DeliveryRequest_t = _SampleDeliveryRequest;
    //! Task type
    using DeliveryTask_t = _SampleDeliveryTask;
    //! Downstream spec type
    using DownstreamSpec_t = _SampleDownstreamSpec;
    //! Init config type
    using InitConfig_t = _SampleInitConfig;
    //! Downstream type
    using Downstream_t = _SampleDownstream;
};
static_assert(AsyncActionOutputPortSpecConcept<_SampleAsyncActionOutputPortSpec>,
              "_SampleAsyncActionOutputPortSpec must satisfy AsyncActionOutputPortSpecConcept");


} // namespace output_port_types

} // namespace redoxi_works
