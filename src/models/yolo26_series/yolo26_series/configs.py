"""Typed options for both one-to-one pose components."""

from attrs import define, field
from pose_common.configs import (
    ModelPostprocessConfig,
    PoseModelNodeConfig,
    PoseModelRuntimeConfig,
)
from pose_common.configs import (
    PoseModelInitConfig as Yolo26ModelInitConfig,
)


@define(kw_only=True)
class Yolo26ModelRuntimeConfig(PoseModelRuntimeConfig):
    """Keep overlapping people in one-to-one predictions."""

    model_output_config: ModelPostprocessConfig = field(
        factory=lambda: ModelPostprocessConfig(iou_threshold=0.0)
    )


@define(kw_only=True)
class Yolo26ModelNodeConfig(PoseModelNodeConfig):
    """Bundle the YOLO26 initialization and execution options."""

    init_config: Yolo26ModelInitConfig = field(factory=Yolo26ModelInitConfig)
    runtime_config: Yolo26ModelRuntimeConfig = field(factory=Yolo26ModelRuntimeConfig)
