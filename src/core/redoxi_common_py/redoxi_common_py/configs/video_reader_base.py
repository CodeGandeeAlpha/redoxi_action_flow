from __future__ import annotations

from enum import Enum
from typing import Any, ClassVar

import attrs.validators as av
from attrs import Attribute, define, field

import redoxi_common_py.configs.async_ports as portCfg
import redoxi_common_py.configs.base_node as baseNodeCfg
from redoxi_common_py.common_types import (
    DefaultSettings,
    DeliveryPrecondition,
    DropStrategy,
    FramePayloadPolicy,
    ImageSize,
    InterProcessPayloadPolicy,
    JsonConvertible,
    RedoxiTimeUnit,
)
from redoxi_common_py.configs.async_ports import (
    DeliveryPolicy,
    DownstreamSpec,
    InputPortConfig,
    OutputPortConfig,
    RetryPolicy,
)
from redoxi_common_py.configs.base_node import (
    BaseRosNodeConfig,
    BaseRosNodeInitConfig,
    BaseRosNodeRuntimeConfig,
    ModelConfig,
)

ExampleConfig: dict[str, Any] = {
    "declare_params": {},
    "init_config": {
        "primary_output_spec": {
            "_action_goal_type": "redoxi_public_msgs/action/ProcessFrame_Goal",
            "downstream_specs": [
                {
                    "name": "",
                    "action_name": "",
                    "delivery_policy": {
                        "retry_policy": {
                            "fallback_number_of_retry": 3,
                            "fallback_wait_time_between_retry": 5000,
                            "fallback_wait_time_retry_response": 1000000,
                        },
                        "precondition": "dont_care",
                        "drop_strategy": "dont_care",
                    },
                    "create_debug_pub": False,
                }
            ],
            "num_buffer_requests": 1,
            "preserve_request_order": True,
            "fallback_delivery_precondition": "dont_care",
        },
        "create_debug_pub": True,
        "debug_pub_queue_size": 10,
        "debug_pub_task_enqueue_name": "debug_port/task_enqueue",
        "debug_pub_task_drop_name": "debug_port/task_drop",
        "_time_unit": "us(1e-6)",
    },
    "runtime_config": {
        "frame_interval": 0,
        "output_image_size": {"width": -1, "height": -1},
        "output_image_encoding": "rgb8",
        "publish_to_debug_topic": False,
        "sync_after_each_frame": False,
        "frame_enqueue_policy": {
            "retry_policy": {
                "number_of_retry": 5,
                "fallback_number_of_retry": 3,
                "wait_time_between_retry": 5000,
                "fallback_wait_time_between_retry": 5000,
                "wait_time_retry_response": 5000,
                "fallback_wait_time_retry_response": 1000000,
            },
            "precondition": "any_downstream_ready",
            "drop_strategy": "drop_as_needed",
        },
        "_time_unit": "us(1e-6)",
        "step_interval": 5000,
    },
}

__all__ = (
    [
        "VideoBackendMode",
        "VideoReaderBaseInitConfig",
        "VideoReaderBaseRuntimeConfig",
    ]
    + baseNodeCfg.__all__
    + portCfg.__all__
)


class VideoBackendMode(str, Enum):
    """Selection policy for video decoder and frame scaler backends.

    Attributes
    ----------
    Auto : str
        Prefer a hardware acceleration plugin (such as RDK) when available and
        supporting the codec or scaling geometry, falling back to CPU otherwise.
    Rdk : str
        Require the S100P RDK hardware plugin backend; fail explicitly when
        unavailable rather than silently falling back to CPU.
    Cpu : str
        Force the built-in portable CPU backend without loading hardware plugins.
    """

    Auto = "auto"
    Rdk = "rdk"
    Cpu = "cpu"


def _validate_strict_int(
    _instance: object,
    attribute: Attribute[Any],
    value: object,
) -> None:
    """Validate that an attribute value is an ``int`` and not a ``bool``."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(
            f"'{attribute.name}' must be an int (not bool), got {type(value).__name__}"
        )


def _validate_positive_int(
    _instance: object,
    attribute: Attribute[Any],
    value: object,
) -> None:
    """Validate that an attribute value is a strictly positive ``int``."""
    _validate_strict_int(_instance, attribute, value)
    assert isinstance(value, int)
    if value <= 0:
        raise ValueError(f"'{attribute.name}' must be > 0, got {value}")


def _validate_non_negative_int(
    _instance: object,
    attribute: Attribute[Any],
    value: object,
) -> None:
    """Validate that an attribute value is a non-negative ``int``."""
    _validate_strict_int(_instance, attribute, value)
    assert isinstance(value, int)
    if value < 0:
        raise ValueError(f"'{attribute.name}' must be >= 0, got {value}")


def _validate_non_empty_str(
    _instance: object,
    attribute: Attribute[Any],
    value: object,
) -> None:
    """Validate that an attribute value is a non-empty string."""
    if not isinstance(value, str):
        raise TypeError(
            f"'{attribute.name}' must be a str, got {type(value).__name__}"
        )
    if not value.strip():
        raise ValueError(f"'{attribute.name}' must be a non-empty string")


@define(kw_only=True)
class VideoReaderBaseInitConfig(baseNodeCfg.BaseRosNodeInitConfig):
    """Static initialization configuration for ``RedoxiVideoReaderBase`` nodes.

    Attributes
    ----------
    primary_output_spec : OutputPortConfig | None
        Output port specification for emitted video frame requests.
    create_debug_pub : bool
        Whether to create task enqueue/drop debug publishers.
    debug_pub_task_enqueue_name : str | None
        Optional debug topic name for enqueued frame notifications.
    debug_pub_task_drop_name : str | None
        Optional debug topic name for dropped frame notifications.
    crop_cfg_path : str | None
        Optional path to a JSON ROI crop configuration file. When provided,
        ``RedoxiVideoReaderBase`` lazily resolves and scales the crop region
        against the first emitted frame's dimensions and attaches it to
        outgoing frame metadata if not already populated.
    """

    # action of the primary output port
    PrimaryOutputGoalType: ClassVar[str] = "redoxi_public_msgs/action/ProcessFrame_Goal"

    primary_output_spec: OutputPortConfig | None = field(default=None)
    create_debug_pub: bool = field(default=True)
    debug_pub_task_enqueue_name: str | None = field(default=None)
    debug_pub_task_drop_name: str | None = field(default=None)
    crop_cfg_path: str | None = field(
        default=None,
        validator=av.optional(av.instance_of(str)),
    )


@define(kw_only=True)
class VideoReaderBaseRuntimeConfig(baseNodeCfg.BaseRosNodeRuntimeConfig):
    """Runtime configuration for ``RedoxiVideoReaderBase`` nodes.

    Attributes
    ----------
    output_image_size : ImageSize
        Target output image dimensions (``-1`` preserves source dimension).
    output_image_encoding : str
        Output image color encoding string (for example ``rgb8`` or ``bgr8``).
    publish_to_debug_topic : bool
        Whether to publish frame debug messages during normal stepping.
    sync_after_each_frame : bool
        Opt-in debug flag restoring synchronous ``wait_for_all_requests()``
        draining after every normal frame (defaults to ``False`` for pipelined
        frame admission; ``Flush`` and ``Terminate`` always drain).
    frame_enqueue_policy : DeliveryPolicy | None
        Delivery policy controlling enqueueing into the primary output port.
    frame_request_policy : DeliveryPolicy | None
        Optional delivery policy overriding individual downstream policies.
    """

    output_image_size: ImageSize = field(factory=ImageSize)
    output_image_encoding: str = field(
        default=baseNodeCfg.DefaultSettings.image_encoding
    )
    publish_to_debug_topic: bool = field(default=False)
    sync_after_each_frame: bool = field(
        default=False,
        validator=av.instance_of(bool),
    )

    # this will affect how the frame is enqueued to the primary output port
    frame_enqueue_policy: portCfg.DeliveryPolicy | None = field(default=None)

    # this will override all downstream policies
    frame_request_policy: portCfg.DeliveryPolicy | None = field(default=None)


_REEXPORTS = (
    BaseRosNodeConfig,
    BaseRosNodeInitConfig,
    BaseRosNodeRuntimeConfig,
    DefaultSettings,
    DeliveryPolicy,
    DeliveryPrecondition,
    DownstreamSpec,
    DropStrategy,
    FramePayloadPolicy,
    ImageSize,
    InputPortConfig,
    InterProcessPayloadPolicy,
    JsonConvertible,
    ModelConfig,
    OutputPortConfig,
    RedoxiTimeUnit,
    RetryPolicy,
)
