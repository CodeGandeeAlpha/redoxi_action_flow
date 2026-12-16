"""Typed initialization, port and runtime options for detector ROS components."""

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
    """Select detections by confidence, overlap and class.

    Attributes
    ----------
    conf_threshold : float
        Minimum accepted detection score.
    iou_threshold : float
        Overlap threshold for detectors with external suppression.
    selected_class_ids : list of int or None
        Class identifiers retained by models with class filtering.
    """

    conf_threshold: float = field(default=0.25)
    iou_threshold: float = field(default=0.45)
    selected_class_ids: list[int] | None = field(default=None)


@define(kw_only=True)
class ImageRequestConfig(JsonConvertible):
    """Configure detection requests that forward results to another node.

    Attributes
    ----------
    input_port_config : InputPortConfig or None
        ProcessFrame input port.
    output_port_config : OutputPortConfig or None
        ProcessDetections output port.
    output_enqueue_policy : DeliveryPolicy or None
        Delivery policy for forwarding detections.
    """

    input_port_config: InputPortConfig | None = field(default=None)
    output_port_config: OutputPortConfig | None = field(default=None)
    output_enqueue_policy: DeliveryPolicy | None = field(default=None)


@define(kw_only=True)
class DetectionRequestConfig(JsonConvertible):
    """Configure the detection request and reply action.

    Attributes
    ----------
    input_port_config : InputPortConfig or None
        ProcessDetectionsByFrame input port.
    """

    input_port_config: InputPortConfig | None = field(default=None)


@define(kw_only=True)
class PoseModelInitConfig(BaseRosNodeInitConfig):
    """Configure detector models and request ports.

    Attributes
    ----------
    model_configs : list of ModelConfig
        One model configuration per inference replica.
    detection_request_config : DetectionRequestConfig or None
        Request and reply action settings.
    image_request_config : ImageRequestConfig or None
        Frame input and detection forwarding settings.
    publish_visualization_topic : str or None
        Optional annotated image topic.
    publish_probe_detection_done_topic : str or None
        Optional notification topic for finished detections.
    """

    model_configs: list[ModelConfig] = field(factory=list)
    detection_request_config: DetectionRequestConfig | None = field(default=None)
    image_request_config: ImageRequestConfig | None = field(default=None)
    publish_visualization_topic: str | None = field(default=None)
    publish_probe_detection_done_topic: str | None = field(default=None)


@define(kw_only=True)
class PoseModelRuntimeConfig(BaseRosNodeRuntimeConfig):
    """Configure execution mode, postprocessing and diagnostic publishers.

    Attributes
    ----------
    enable_blocking_mode : bool
        Wait for available requests and resources.
    model_output_config : ModelPostprocessConfig
        Detection filters applied by the active family.
    enable_visualization : bool
        Publish annotated images.
    enable_performance_probe : bool
        Publish detection completion notifications.
    """

    enable_blocking_mode: bool = field(default=False)
    model_output_config: ModelPostprocessConfig = field(factory=ModelPostprocessConfig)
    enable_visualization: bool = field(default=False)
    enable_performance_probe: bool = field(default=False)


@define(kw_only=True)
class PoseModelNodeConfig(BaseRosNodeConfig):
    """Bundle initialization and runtime settings for a detector component.

    Attributes
    ----------
    init_config : PoseModelInitConfig
        Model and port settings.
    runtime_config : PoseModelRuntimeConfig
        Execution and output settings.
    """

    init_config: PoseModelInitConfig = field(factory=PoseModelInitConfig)
    runtime_config: PoseModelRuntimeConfig = field(factory=PoseModelRuntimeConfig)
