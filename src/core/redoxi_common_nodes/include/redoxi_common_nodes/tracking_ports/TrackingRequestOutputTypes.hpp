#pragma once

#include <any>
#include <variant>
#include <redoxi_common_cpp/image_proc/utils.hpp>
#include <redoxi_common_nodes/image_ports/ImageOutputPortSpec.hpp>
// #include <redoxi_common_nodes/detection_ports/DetectionResponseCommon.hpp>
// #include <redoxi_common_nodes/detection_ports/DetectionResponseOutputTypes.hpp>
#include <redoxi_common_nodes/tracking_ports/TrackingRequestCommon.hpp>
#include <redoxi_common_nodes/async_action_port/AsyncActionOutputTypes.hpp>
#include <redoxi_common_cpp/redoxi_concepts.hpp>

namespace redoxi_works::tracking_ports::request_response::types
{

//! Retry policy type implementing the RetryPolicyConcept
using RetryPolicy = redoxi_works::output_port_types::DefaultRetryPolicy<TimeUnit>;

// TODO: use the preferred way to define the source data type, that is, inherit from the base class
// otherwise, empty image published may crash rosboard
//! Source data type for tracking request output port
//! It encapsulates the frame image and detections which will be sent to tracking nodes to perform tracking
class DeliverySourceData : public output_port_types::SimpleImageSourceData
{
  public:
    using Detection_t = redoxi_public_msgs::msg::Detection;
    using FrameData_t = image_ports::types::FrameWithMetadata;
    using VisualizationPublisher_t = image_ports::types::DeliverySourceData::VisualizationPublisher_t;

  public:
    int to_publish_data(PubDataMsgType_t &msg) const override
    {
        return to_publish_visualization(msg);
    }

    // to publish message
    int to_publish_visualization(PubVisualizationMsgType_t &msg) const override
    {
        if (frame_data.is_empty()) {
            return -1;
        }

        // get cv mat from frame data, draw detections on it, and convert to ros message
        auto fm_input = frame_data.to_frame_mediator();
        cv::Mat output_image = fm_input.to_cv_image_copy();
        image_utils::draw_detections(&output_image, detections);

        image_utils::FrameMediator fm_output(output_image, frame_data.get_encoding());
        fm_output.to_image_msg(msg);
        return 0;
    }


    //! Get the frame image
    virtual const FrameData_t &get_primary_frame() const
    {
        return frame_data;
    }

    //! Get the frame image, mutable version
    virtual FrameData_t &get_primary_frame()
    {
        return frame_data;
    }

    //! Set the frame image
    virtual void set_primary_frame(const FrameData_t &frame_data)
    {
        this->frame_data = frame_data;
    }

    //! Get the detections
    virtual const std::vector<Detection_t> &get_detections() const
    {
        return detections;
    }

    //! Get the detections, mutable version
    virtual std::vector<Detection_t> &get_detections()
    {
        return detections;
    }

    //! Set the detections
    virtual void set_detections(const std::vector<Detection_t> &detections)
    {
        this->detections = detections;
    }

  protected:
    FrameData_t frame_data;              // the frame data
    std::vector<Detection_t> detections; // the detections
    std::any auxiliary_data;             // any auxiliary data
};
static_assert(output_port_types::DeliverySourceDataConcept<DeliverySourceData>,
              "DeliverySourceData must satisfy DeliverySourceDataConcept");

//! Delivery target data type for detection request output port
using DeliveryTargetDataBase = output_port_types::DefaultDeliveryTargetData<TrackingRequestActionType,
                                                                            TrackingRequestActionDataTrait,
                                                                            sensor_msgs::msg::Image>;

class DeliveryTargetData : public DeliveryTargetDataBase
{
  public:
    using FrameData_t = DeliverySourceData::FrameData_t;
    using Detection_t = DeliverySourceData::Detection_t;
    using VisualizationPublisher_t = image_ports::types::DeliveryTargetData::VisualizationPublisher_t;

    DeliveryTargetData()
    {
        static_assert(output_port_types::DeliveryTargetDataConcept<DeliveryTargetData>,
                      "DeliveryTargetData must satisfy DeliveryTargetDataConcept");
    }

    DeliveryTargetData(const Goal_t &goal)
        : DeliveryTargetDataBase(goal)
    {
    }

    int to_publish_visualization(PubVisualizationMsgType_t &msg) const override
    {
        DeliverySourceData tmp;
        tmp.set_primary_frame(frame_data);
        tmp.set_detections(m_goal.detections);
        tmp.to_publish_visualization(msg);
        return 0;
    }

    int to_publish_probe(PubProbeMsgType_t &msg, const std::string &context) const override
    {
        nlohmann::json jsdata = _get_default_probe_json(context);
        jsdata["frame_number"] = image_utils::FrameMediator(&m_goal.frame_bundle.primary_frame).get_frame_number();
        msg.data = jsdata.dump();
        return 0;
    }

    // auxiliary data for easy extension without inheritance
    std::any auxiliary_data;

    // the frame image used for visualization, if not set, will use the raw image in the goal
    FrameData_t frame_data;
};

//! Stamp data type for detection request output port
using DeliveryStampData = output_port_types::DefaultStampData;

//! Delivery policy type for detection request output port
using DeliveryPolicy = output_port_types::DefaultDeliveryPolicy<RetryPolicy>;
static_assert(output_port_types::DeliveryPolicyConcept<DeliveryPolicy>,
              "DeliveryPolicy must satisfy DeliveryPolicyConcept");

//! Request type for detection request output port
using DeliveryRequestBase = output_port_types::DefaultDeliveryRequest<DeliverySourceData,
                                                                      DeliveryTargetData,
                                                                      DeliveryPolicy,
                                                                      DeliveryStampData>;

class DeliveryRequest : public DeliveryRequestBase
{
  protected:
    virtual int _to_target_data(DeliveryTargetData &target_data) const override
    {
        // apply custom function if set
        if (custom_to_target_data) {
            custom_to_target_data(target_data, *this);
            return 0;
        }

        auto &goal = target_data.get_goal();
        const auto &source_data = this->m_source_data;

        goal.detections = source_data.get_detections();
        const int ret = source_data.get_primary_frame().to_frame_mediator().to_frame_msg(goal.frame_bundle.primary_frame);
        if (ret != 0) {
            return ret;
        }
        // standard properties will be set by the base class

        return 0;
    }

  public:
    // auxiliary data for easy extension without inheritance
    std::any auxiliary_data;

    // custom function to transform the request to target data
    std::function<void(DeliveryTargetData &, const DeliveryRequest &)> custom_to_target_data;
};

static_assert(output_port_types::DeliveryRequestConcept<DeliveryRequest>,
              "DeliveryRequest must satisfy DeliveryRequestConcept");

using DeliveryTask = output_port_types::DefaultDeliveryTask<DeliveryRequest,
                                                            DeliveryTargetData,
                                                            RetryPolicy>;
static_assert(output_port_types::DeliveryTaskConcept<DeliveryTask>,
              "DeliveryTask must satisfy DeliveryTaskConcept");

using Downstream = image_ports::types::DownstreamBaseWithImagePub<TrackingRequestActionType, DeliveryPolicy>;
using DownstreamSpec = Downstream::DownstreamSpec_t;

//! Init config type for detection request output port
using InitConfig = output_port_types::DefaultInitConfig<DownstreamSpec,
                                                        DeliverySourceData,
                                                        DeliveryTargetData>;

//! Detection request output port spec
struct TrackingRequestOutputPortSpec {
    TrackingRequestOutputPortSpec()
    {
        static_assert(output_port_types::AsyncActionOutputPortSpecConcept<TrackingRequestOutputPortSpec>,
                      "TrackingRequestOutputPortSpec must satisfy AsyncActionOutputPortSpecConcept");
    }

    //! Action type and related types
    using ActionType_t = TrackingRequestActionType;
    using ActionGoal_t = ActionType_t::Goal;
    using ActionResult_t = ActionType_t::Result;
    using ActionFeedback_t = ActionType_t::Feedback;
    using ActionDataTrait_t = TrackingRequestActionDataTrait;

    //! Time unit type
    using TimeUnit_t = TimeUnit;

    //! Retry policy type
    using RetryPolicy_t = RetryPolicy;

    //! Source data type
    using DeliverySourceData_t = DeliverySourceData;

    //! Source data publish message type
    using SourcePubVisualizationMsgType_t = DeliverySourceData::PubVisualizationMsgType_t;

    //! Source data publisher type
    using SourceVisualizationPublisher_t = DownstreamSpec::SourceVisualizationPublisher_t;

    //! Source publish data message type
    using SourcePubDataMsgType_t = DeliverySourceData::PubDataMsgType_t;

    //! Source data publisher type
    using SourceDataPublisher_t = DeliverySourceData::DataPublisher_t;

    //! Source data probe message type
    using SourcePubProbeMsgType_t = DeliverySourceData::PubProbeMsgType_t;

    //! Source data probe publisher type
    using SourceProbePublisher_t = DeliverySourceData::ProbePublisher_t;

    //! Target data type
    using DeliveryTargetData_t = DeliveryTargetData;

    //! Target data publish message type
    using TargetPubVisualizationMsgType_t = DeliveryTargetData::PubVisualizationMsgType_t;

    //! Target data publisher type
    using TargetVisualizationPublisher_t = DeliveryTargetData::VisualizationPublisher_t;

    //! Target publish data message type
    using TargetPubDataMsgType_t = DeliveryTargetData::PubDataMsgType_t;

    //! Target data publisher type
    using TargetDataPublisher_t = DeliveryTargetData::DataPublisher_t;

    //! Target data probe message type
    using TargetPubProbeMsgType_t = DeliveryTargetData::PubProbeMsgType_t;

    //! Target data probe publisher type
    using TargetProbePublisher_t = DeliveryTargetData::ProbePublisher_t;

    //! Stamp type
    using DeliveryStamp_t = DeliveryStampData;

    //! Request type
    using DeliveryRequest_t = DeliveryRequest;

    //! Task type
    using DeliveryTask_t = DeliveryTask;

    //! Delivery policy type
    using DeliveryPolicy_t = DeliveryPolicy;

    //! Downstream spec type
    using DownstreamSpec_t = DownstreamSpec;

    //! Init config type
    using InitConfig_t = InitConfig;

    //! Downstream type
    using Downstream_t = Downstream;
};

} // namespace redoxi_works::tracking_ports::request_response::types