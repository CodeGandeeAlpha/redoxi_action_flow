"""Typed options for decoded and split RTMO pose components."""

from attrs import define, field
from pose_common.configs import (
    ModelPostprocessConfig,
    PoseModelNodeConfig,
    PoseModelRuntimeConfig,
)
from pose_common.configs import (
    PoseModelInitConfig as RtmoModelInitConfig,
)


@define(kw_only=True)
class RtmoModelRuntimeConfig(PoseModelRuntimeConfig):
    """Filter RTMO scores after graph selection.

    Attributes
    ----------
    model_output_config : ModelPostprocessConfig
        Keep graph suppression and use an inclusive person threshold.
    """

    model_output_config: ModelPostprocessConfig = field(
        factory=lambda: ModelPostprocessConfig(conf_threshold=0.2, iou_threshold=0.0)
    )


@define(kw_only=True)
class RtmoModelNodeConfig(PoseModelNodeConfig):
    """Bundle the RTMO initialization and execution options.

    Attributes
    ----------
    init_config : RtmoModelInitConfig
        Model replicas and request ports.
    runtime_config : RtmoModelRuntimeConfig
        Execution and confidence settings.
    """

    init_config: RtmoModelInitConfig = field(factory=RtmoModelInitConfig)
    runtime_config: RtmoModelRuntimeConfig = field(factory=RtmoModelRuntimeConfig)
