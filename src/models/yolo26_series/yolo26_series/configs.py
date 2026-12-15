"""Typed options for both one-to-one pose components."""

from attrs import define, field
from yolo_common.configs import (
    ModelPostprocessConfig,
    YoloModelNodeConfig,
    YoloModelRuntimeConfig,
)
from yolo_common.configs import (
    YoloModelInitConfig as Yolo26ModelInitConfig,
)


@define(kw_only=True)
class Yolo26ModelRuntimeConfig(YoloModelRuntimeConfig):
    """Keep overlapping people in one-to-one predictions."""

    model_output_config: ModelPostprocessConfig = field(
        factory=lambda: ModelPostprocessConfig(iou_threshold=0.0)
    )


@define(kw_only=True)
class Yolo26ModelNodeConfig(YoloModelNodeConfig):
    """Bundle the YOLO26 initialization and execution options."""

    init_config: Yolo26ModelInitConfig = field(factory=Yolo26ModelInitConfig)
    runtime_config: Yolo26ModelRuntimeConfig = field(factory=Yolo26ModelRuntimeConfig)
