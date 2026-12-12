from __future__ import annotations

from typing import Any

import attrs.validators as av
from attrs import Attribute, define, field

import redoxi_common_py.common_types as commonTypes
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

__all__ = [
    "DeliveryPolicy",
    "DownstreamSpec",
    "InputPortConfig",
    "OutputPortConfig",
    "RetryPolicy",
] + commonTypes.__all__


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
    """Validate that an attribute value is a strictly positive ``int`` (not ``bool``)."""
    _validate_strict_int(_instance, attribute, value)
    assert isinstance(value, int)
    if value <= 0:
        raise ValueError(f"'{attribute.name}' must be > 0, got {value}")


def _validate_optional_strict_int(
    _instance: object,
    attribute: Attribute[Any],
    value: object,
) -> None:
    """Validate that an optional attribute is ``None`` or a non-bool ``int``."""
    if value is None:
        return
    _validate_strict_int(_instance, attribute, value)


def _validate_shm_backpressure_timeout(
    instance: object, attribute: Attribute[int], value: int
) -> None:
    _validate_strict_int(instance, attribute, value)
    if not 0 <= value <= 2**31 - 1:
        raise ValueError(f"'{attribute.name}' must be from 0 through {2**31 - 1}, got {value}")


@define(kw_only=True)
class InputPortConfig(commonTypes.JsonConvertible):
    """Configuration for an asynchronous ROS 2 action input port.

    Attributes
    ----------
    _action_goal_type : str | None
        Optional ROS 2 action goal type annotation for documentation/tools.
    _time_unit : RedoxiTimeUnit
        Time unit for numeric duration fields on this configuration.
    buffer_capacity : int | None
        Maximum number of queued incoming goals (defaults to ``8``). Values
        ``<= 0`` opt into an unbounded queue.
    action_name : str
        ROS 2 action name served by this input port.
    goal_result_expire_time : int | None
        Optional action server result retention time in ``_time_unit``.
    """

    _action_goal_type: str | None = field(default=None)
    _time_unit: commonTypes.RedoxiTimeUnit = field(
        default=commonTypes.DefaultSettings.time_unit
    )
    buffer_capacity: int | None = field(
        default=commonTypes.DefaultSettings.input_buffer_capacity,
        validator=_validate_optional_strict_int,
    )
    action_name: str = field()
    goal_result_expire_time: int | None = field(default=None)


@define(kw_only=True)
class RetryPolicy(commonTypes.JsonConvertible):
    """Retry count and timeout parameters for asynchronous action delivery."""

    _time_unit: commonTypes.RedoxiTimeUnit = field(
        default=commonTypes.DefaultSettings.time_unit
    )
    number_of_retry: int | None = field(
        default=commonTypes.DefaultSettings.number_of_retry
    )
    wait_time_between_retry: int | None = field(
        default=commonTypes.DefaultSettings.wait_time_between_retry
    )
    wait_time_retry_response: int | None = field(
        default=commonTypes.DefaultSettings.wait_time_retry_response
    )
    fallback_number_of_retry: int | None = field(default=None)
    fallback_wait_time_between_retry: int | None = field(default=None)
    fallback_wait_time_retry_response: int | None = field(default=None)


@define(kw_only=True)
class DeliveryPolicy(commonTypes.JsonConvertible):
    """Retry, delivery precondition, and drop policy for outgoing action requests."""

    retry_policy: RetryPolicy = field(factory=RetryPolicy)
    precondition: commonTypes.DeliveryPrecondition | None = field(default=None)
    drop_strategy: commonTypes.DropStrategy | None = field(default=None)


@define(kw_only=True)
class DownstreamSpec(commonTypes.JsonConvertible):
    """Configuration for a single downstream action target on an output port.

    Attributes
    ----------
    name : str
        Logical name identifying this downstream target.
    action_name : str
        ROS 2 action name served by the downstream node.
    delivery_policy : DeliveryPolicy
        Retry, precondition, and drop policy applied to this downstream.
    frame_payload_policy : FramePayloadPolicy
        Policy governing whether outgoing frame pixel payloads are kept
        (``FramePayloadPolicy.Keep``) or detached (``FramePayloadPolicy.Detach``).
    inter_process_payload_policy : InterProcessPayloadPolicy
        Policy governing how outgoing ``Keep`` frame pixel payloads cross
        inter-process ROS 2 Action edges (``Auto``, ``SharedMemory``, or
        ``RosSerialized``, defaulting to ``InterProcessPayloadPolicy.Auto``).
    max_in_flight : int
        Maximum number of concurrently active goals allowed on this downstream
        sliding window. Must be a positive integer (defaults to ``4``).
    in_flight_watchdog_timeout : int
        Liveness watchdog timeout in microseconds for reclaiming stale in-flight
        window slots when a peer stalls or crashes (defaults to ``10_000_000``,
        i.e., 10 seconds). Values ``<= 0`` disable watchdog reclamation.
    passive_observer : bool
        Whether this downstream is an isolated best-effort passive observer
        (defaults to ``False``). When ``True``, the output port never escalates
        this downstream to ``NoDrop`` (even on ``Flush``/``Terminate``), excludes
        it from required precondition waits, drops frames in O(1) before SHM or
        DDS materialization when absent or busy, and dispatches asynchronously
        without blocking sibling required downstreams.
    create_debug_pub : bool
        Whether to create per-downstream debug visualization publishers.
    debug_topic_source_data_sending : str | None
        Optional debug topic for source data before sending.
    debug_topic_source_data_succeeded : str | None
        Optional debug topic for source data after accepted delivery.
    debug_topic_source_data_failed : str | None
        Optional debug topic for source data after failed delivery.
    debug_topic_target_data_sending : str | None
        Optional debug topic for target data before sending.
    debug_topic_target_data_succeeded : str | None
        Optional debug topic for target data after accepted delivery.
    debug_topic_target_data_failed : str | None
        Optional debug topic for target data after failed delivery.
    """

    name: str = field()
    action_name: str = field()
    delivery_policy: DeliveryPolicy = field(factory=DeliveryPolicy)
    frame_payload_policy: commonTypes.FramePayloadPolicy = field(
        default=commonTypes.FramePayloadPolicy.Keep,
        validator=av.instance_of(commonTypes.FramePayloadPolicy),
    )
    inter_process_payload_policy: commonTypes.InterProcessPayloadPolicy = field(
        default=commonTypes.DefaultSettings.inter_process_payload_policy,
        validator=av.instance_of(commonTypes.InterProcessPayloadPolicy),
    )
    max_in_flight: int = field(
        default=commonTypes.DefaultSettings.max_in_flight,
        validator=_validate_positive_int,
    )
    in_flight_watchdog_timeout: int = field(
        default=commonTypes.DefaultSettings.in_flight_watchdog_timeout,
        validator=_validate_strict_int,
    )
    passive_observer: bool = field(
        default=False,
        validator=av.instance_of(bool),
    )
    create_debug_pub: bool = field(default=False)
    debug_topic_source_data_sending: str | None = field(default=None)
    debug_topic_source_data_succeeded: str | None = field(default=None)
    debug_topic_source_data_failed: str | None = field(default=None)
    debug_topic_target_data_sending: str | None = field(default=None)
    debug_topic_target_data_succeeded: str | None = field(default=None)
    debug_topic_target_data_failed: str | None = field(default=None)


@define(kw_only=True)
class OutputPortConfig(commonTypes.JsonConvertible):
    """Configuration for an asynchronous ROS 2 action output port.

    Attributes
    ----------
    posix_shm_backpressure_timeout_ms : int
        Maximum interruptible wait on a full POSIX SHM producer slab for
        required NoDrop delivery, in milliseconds (default 2000). Zero skips
        the wait and immediately allows inline fallback on saturation.
    """

    _action_goal_type: str | None = field(default=None)
    downstream_specs: list[DownstreamSpec] = field(factory=list)
    num_buffer_requests: int = field(default=1)
    preserve_request_order: bool = field(default=True)
    posix_shm_backpressure_timeout_ms: int = field(
        default=2000, validator=_validate_shm_backpressure_timeout
    )
    fallback_delivery_precondition: commonTypes.DeliveryPrecondition = field(
        default=commonTypes.DefaultSettings.delivery_precondition
    )
    data_topic_for_source_data: str | None = field(default=None)
    data_topic_for_target_data: str | None = field(default=None)
    visualization_topic_for_source_data: str | None = field(default=None)
    visualization_topic_for_target_data: str | None = field(default=None)
    probe_topic_for_source_data: str | None = field(default=None)
    probe_topic_for_target_data: str | None = field(default=None)


# Keep explicit re-export references visible to static analyzers.
_REEXPORTS = (
    DefaultSettings,
    DeliveryPrecondition,
    DropStrategy,
    FramePayloadPolicy,
    ImageSize,
    InterProcessPayloadPolicy,
    JsonConvertible,
    RedoxiTimeUnit,
)
