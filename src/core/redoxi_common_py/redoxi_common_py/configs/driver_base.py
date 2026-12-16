from __future__ import annotations

from typing import Any

from attrs import Attribute, define, field

import redoxi_common_py.common_types as commonTypes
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
    ModelDevice,
    RdkModelOptions,
    RdkTensorFormat,
    RtmoMode,
)

# this is detection driver
ExampleConfig: dict[str, Any] = {
    "declare_params": {},
    "init_config": {
        "input_port_config": {
            "_action_goal_type": "redoxi_public_msgs/action/ProcessFrame_Goal",
            "buffer_capacity": 8,
            "action_name": "",
            "goal_result_expire_time": 1000000,
        },
        "output_port_config": {
            "_action_goal_type": "redoxi_public_msgs/action/ProcessDetections_Goal",
            "downstream_specs": [],
            "num_buffer_requests": 1,
            "preserve_request_order": True,
            "fallback_delivery_precondition": "dont_care",
        },
        "callee_request_port_config": {
            "_action_goal_type": "redoxi_public_msgs/action/ProcessDetectionsByFrame_Goal",
            "downstream_specs": [],
            "num_buffer_requests": 1,
            "preserve_request_order": True,
            "fallback_delivery_precondition": "dont_care",
        },
        "_time_unit": "us(1e-6)",
    },
    "runtime_config": {
        "callee_request_enqueue_policy": {
            "retry_policy": {
                "fallback_number_of_retry": 3,
                "fallback_wait_time_between_retry": 5000,
                "fallback_wait_time_retry_response": 100000,
            },
            "precondition": "dont_care",
            "drop_strategy": "dont_care",
        },
        "driver_output_enqueue_policy": {
            "retry_policy": {
                "fallback_number_of_retry": 3,
                "fallback_wait_time_between_retry": 5000,
                "fallback_wait_time_retry_response": 100000,
            },
            "precondition": "dont_care",
            "drop_strategy": "dont_care",
        },
        "enable_blocking_mode": False,
        "max_concurrent_calls": 1,
        "_time_unit": "us(1e-6)",
        "step_interval": 5000,
    },
}

__all__ = (
    [
        "DriverBaseInitConfig",
        "DriverBaseRuntimeConfig",
    ]
    + commonTypes.__all__
    + portCfg.__all__
    + baseNodeCfg.__all__
)


def _validate_positive_int(
    _instance: object,
    attribute: Attribute[Any],
    value: object,
) -> None:
    """Validate that an attribute value is a strictly positive ``int`` (not ``bool``)."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(
            f"'{attribute.name}' must be an int (not bool), got {type(value).__name__}"
        )
    if value <= 0:
        raise ValueError(f"'{attribute.name}' must be > 0, got {value}")


@define(kw_only=True)
class DriverBaseInitConfig(baseNodeCfg.BaseRosNodeInitConfig):
    """Static initialization configuration for ``CallActionDriverBase`` nodes.

    Attributes
    ----------
    input_port_config : InputPortConfig | None
        Input action port accepting upstream requests.
    output_port_config : OutputPortConfig | None
        Output action port forwarding processed results downstream.
    callee_request_port_config : OutputPortConfig | None
        Output action port calling the worker/callee action server.
    """

    input_port_config: portCfg.InputPortConfig | None = field(default=None)
    output_port_config: portCfg.OutputPortConfig | None = field(default=None)
    callee_request_port_config: portCfg.OutputPortConfig | None = field(default=None)


@define(kw_only=True)
class DriverBaseRuntimeConfig(baseNodeCfg.BaseRosNodeRuntimeConfig):
    """Runtime configuration for ``CallActionDriverBase`` nodes.

    Attributes
    ----------
    callee_request_enqueue_policy : DeliveryPolicy | None
        Optional enqueue policy when submitting requests to the callee port.
    driver_output_enqueue_policy : DeliveryPolicy | None
        Optional enqueue policy when forwarding results to the output port.
    enable_blocking_mode : bool
        Whether the driver step loop blocks waiting for incoming goals instead
        of polling at ``step_interval``.
    max_concurrent_calls : int
        Maximum number of concurrent in-flight callee RPCs. Defaults to ``1``
        (strict single-in-flight FIFO with zero reordering overhead). Values
        ``> 1`` enable the driver-local ``OrderedCompletionBuffer`` for
        stateless RPC stages. Must be a positive integer.
    """

    callee_request_enqueue_policy: portCfg.DeliveryPolicy | None = field(default=None)
    driver_output_enqueue_policy: portCfg.DeliveryPolicy | None = field(default=None)
    enable_blocking_mode: bool = field(default=False)
    max_concurrent_calls: int = field(default=1, validator=_validate_positive_int)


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
    ModelDevice,
    OutputPortConfig,
    RdkModelOptions,
    RdkTensorFormat,
    RtmoMode,
    RedoxiTimeUnit,
    RetryPolicy,
)
