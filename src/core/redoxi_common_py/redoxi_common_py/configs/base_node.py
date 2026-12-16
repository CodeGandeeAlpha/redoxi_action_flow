from __future__ import annotations

from typing import Any, Literal

from attrs import Attribute, define, field
from attrs import validators as av

import redoxi_common_py.common_types as commonTypes
from redoxi_common_py.common_types import *
from redoxi_common_py.configs.process_resources import ProcessResourceConfig

ModelDevice = Literal["cpu", "cuda", "mps", "rknpu", "rdk"]
RtmoMode = Literal["full_cpu", "bpu_mixed", "bpu_lookup"]
RdkTensorFormat = Literal["nchw", "nhwc"]
_MAX_INT32 = 2_147_483_647

__all__ = [
    "BaseRosNodeInitConfig",
    "BaseRosNodeRuntimeConfig",
    "BaseRosNodeConfig",
    "ModelConfig",
    "ModelDevice",
    "RtmoMode",
    "RdkModelOptions",
    "RdkTensorFormat",
] + commonTypes.__all__


@define(kw_only=True)
class BaseRosNodeInitConfig(commonTypes.JsonConvertible):
    """Initialization settings shared by all lifecycle node configurations.

    Attributes
    ----------
    process_resources : ProcessResourceConfig | None
        Overrides for resources shared by every node in this process.
    """

    _time_unit: RedoxiTimeUnit = field(default=DefaultSettings.time_unit)
    process_resources: ProcessResourceConfig | None = field(
        default=None, validator=av.optional(av.instance_of(ProcessResourceConfig))
    )


@define(kw_only=True)
class BaseRosNodeRuntimeConfig(commonTypes.JsonConvertible):
    """Timing settings shared by lifecycle node runtime configurations.

    Attributes
    ----------
    step_interval : int
        Interval between steps in the node's configured time unit.
    """

    _time_unit: RedoxiTimeUnit = field(default=DefaultSettings.time_unit)
    step_interval: int = field(default=DefaultSettings.step_interval)


@define(kw_only=True)
class BaseRosNodeConfig(commonTypes.JsonConvertible):
    """Parameters declared independently from initialization and runtime JSON.

    Attributes
    ----------
    declare_params : dict[str, Any]
        Independent ROS node parameter names and values.
    """

    declare_params: dict[str, Any] = field(factory=dict)


@define(kw_only=True)
class RdkModelOptions(commonTypes.JsonConvertible):
    """RDK-specific model selection, task wait budget, and tensor layout.

    Attributes
    ----------
    model_name : str
        Name in the HBM pack. The empty default selects a single-model pack.
    task_timeout_ms : int
        Positive SDK task-wait timeout in milliseconds, at most 2147483647.
    tensor_format : {'nchw', 'nhwc'}
        Feature-map interpretation. Raw pose models require ``nchw``.
    """

    model_name: str = field(default="", validator=av.instance_of(str))
    task_timeout_ms: int = field(default=10000)
    tensor_format: RdkTensorFormat = field(
        default="nchw", validator=av.in_(("nchw", "nhwc"))
    )

    @task_timeout_ms.validator
    def _validate_task_timeout_ms(self, _attribute: Attribute[int], value: int) -> None:
        if type(value) is not int:
            raise TypeError("rdk.task_timeout_ms must be an integer")
        if not 1 <= value <= _MAX_INT32:
            raise ValueError(f"rdk.task_timeout_ms must be in [1, {_MAX_INT32}]")


@define(kw_only=True)
class ModelConfig(commonTypes.JsonConvertible):
    """Model path, device routing, and optional RDK backend configuration.

    Attributes
    ----------
    model_path : str
        Path to an ONNX model, RKNN model, or HBM pack for the selected device.
    device_type : {'cpu', 'cuda', 'mps', 'rknpu', 'rdk'}
        Device route for the primary model.
    device_index : int
        Device index. RDK, CPU, and MPS accept zero, CUDA accepts a
        non-negative 32-bit integer, and RKNN accepts -2 through 2.
    rdk : RdkModelOptions or None
        Options for the RDK device. Omitting them selects backend defaults.
    rtmo_mode : {'full_cpu', 'bpu_mixed', 'bpu_lookup'} or None
        RTMO execution mode. Selects the primary device and the companion
        artifacts next to the HBM. Omit for other model families.
    """

    model_path: str = field(validator=av.instance_of(str))
    rtmo_mode: RtmoMode | None = field(
        default=None, validator=av.optional(av.in_(("full_cpu", "bpu_mixed", "bpu_lookup")))
    )
    device_type: ModelDevice = field(validator=av.in_(("cpu", "cuda", "mps", "rknpu", "rdk")))
    device_index: int = field(default=0)
    rdk: RdkModelOptions | None = field(default=None, validator=av.optional(av.instance_of(RdkModelOptions)))

    @device_type.default
    def _rtmo_device(self) -> ModelDevice:
        if self.rtmo_mode is None:
            raise ValueError("device_type is required without rtmo_mode")
        return "cpu" if self.rtmo_mode == "full_cpu" else "rdk"

    @device_index.validator
    def _validate_device_index(self, _attribute: Attribute[int], value: int) -> None:
        if type(value) is not int:
            raise TypeError("device_index must be an integer")
        if not -2 <= value <= _MAX_INT32:
            raise ValueError(f"device_index must be in [-2, {_MAX_INT32}]")

    def __attrs_post_init__(self) -> None:
        if self.rtmo_mode is not None and self.device_type != self._rtmo_device():
            raise ValueError(f"device_type must be {self._rtmo_device()!r} for rtmo_mode={self.rtmo_mode!r}")
        if self.rdk is not None and self.device_type != "rdk":
            raise ValueError("rdk options require device_type='rdk'")
        if self.device_type in ("rdk", "cpu", "mps") and self.device_index != 0:
            raise ValueError(f"device_index must be 0 for device_type={self.device_type!r}")
        if self.device_type == "cuda" and self.device_index < 0:
            raise ValueError("device_index must be non-negative for device_type='cuda'")
        if self.device_type == "rknpu" and self.device_index > 2:
            raise ValueError("device_index must be in [-2, 2] for device_type='rknpu'")
