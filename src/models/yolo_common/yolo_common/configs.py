"""Typed initialization, port and runtime options for YOLO ROS components."""

from attrs import define, field
from redoxi_common_py.common_types import JsonConvertible
from redoxi_common_py.configs.async_ports import (
    DeliveryPolicy,
    InputPortConfig,
    OutputPortConfig,
)
from redoxi_common_py.configs.base_node import (
    BaseRosNodeConfig,
    BaseRosNodeInitConfig,
    BaseRosNodeRuntimeConfig,
    ModelConfig,
)


@define(kw_only=True)
class ModelPostprocessConfig(JsonConvertible):
    """Select detections by confidence, overlap and class."""

    conf_threshold: float = field(default=0.25)
    iou_threshold: float = field(default=0.45)
    selected_class_ids: list[int] | None = field(default=None)


@define(kw_only=True)
class ImageRequestConfig(JsonConvertible):
    """
    ImageRequestConfig is used to configure the image request configuration.

    input_port_config:
        action type:  redoxi_public_msgs/action/ProcessFrame_Goal
    output_port_config:
        action type:  redoxi_public_msgs/action/ProcessDetections_Goal
    """

    input_port_config: InputPortConfig | None = field(default=None)
    output_port_config: OutputPortConfig | None = field(default=None)
    output_enqueue_policy: DeliveryPolicy | None = field(default=None)


@define(kw_only=True)
class DetectionRequestConfig(JsonConvertible):
    """Configure the frame detection action input."""

    input_port_config: InputPortConfig | None = field(default=None)


@define(kw_only=True)
class YoloModelInitConfig(BaseRosNodeInitConfig):
    """
    YoloModelInitConfig is used to configure the YOLO model initialization.

    detection request port:
        action type:  redoxi_public_msgs/action/ProcessDetectionsByFrame_Goal
    image request port:
        input_port_config:
            action type:  redoxi_public_msgs/action/ProcessFrame_Goal
        output_port_config:
            action type:  redoxi_public_msgs/action/ProcessDetections_Goal
    """

    model_configs: list[ModelConfig] = field(factory=list)
    detection_request_config: DetectionRequestConfig | None = field(default=None)
    image_request_config: ImageRequestConfig | None = field(default=None)
    publish_visualization_topic: str | None = field(default=None)
    publish_probe_detection_done_topic: str | None = field(default=None)


@define(kw_only=True)
class YoloModelRuntimeConfig(BaseRosNodeRuntimeConfig):
    """Configure execution mode, postprocessing and diagnostic publishers."""

    enable_blocking_mode: bool = field(default=False)
    model_output_config: ModelPostprocessConfig = field(factory=ModelPostprocessConfig)
    enable_visualization: bool = field(default=False)
    enable_performance_probe: bool = field(default=False)


@define(kw_only=True)
class YoloModelNodeConfig(BaseRosNodeConfig):
    """Bundle initialization and runtime settings for a YOLO component."""

    init_config: YoloModelInitConfig = field(factory=YoloModelInitConfig)
    runtime_config: YoloModelRuntimeConfig = field(factory=YoloModelRuntimeConfig)
