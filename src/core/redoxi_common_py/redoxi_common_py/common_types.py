from __future__ import annotations

import json
from enum import Enum

from attrs import asdict, define, field

__all__ = [
    "DefaultSettings",
    "DeliveryPrecondition",
    "DropStrategy",
    "FramePayloadPolicy",
    "ImageSize",
    "InterProcessPayloadPolicy",
    "JsonConvertible",
    "RedoxiTimeUnit",
]


@define(kw_only=True)
class JsonConvertible:
    """Mixin for attrs configuration classes convertible to JSON strings."""

    def to_json(self, ignore_none: bool = False, compact: bool = False) -> str:
        """Convert the configuration object to a JSON string.

        Parameters
        ----------
        ignore_none : bool, default=False
            If ``True``, omit fields whose value is ``None`` from the JSON output.
        compact : bool, default=False
            If ``True``, emit compact single-line JSON without extra whitespace.

        Returns
        -------
        str
            JSON string representation of this configuration object.
        """
        if ignore_none:
            data = asdict(self, filter=lambda attr, value: value is not None)
        else:
            data = asdict(self)
        separators = (",", ":") if compact else None
        indent = 2 if not compact else None
        return json.dumps(data, separators=separators, indent=indent)


# default to microseconds
class RedoxiTimeUnit(str, Enum):
    Hours = "hours"
    Minutes = "minutes"
    Seconds = "seconds"
    Milliseconds = "ms(1e-3)"
    Microseconds = "us(1e-6)"
    Nanoseconds = "ns(1e-9)"


class DropStrategy(str, Enum):
    DontCare = "dont_care"
    NoDrop = "no_drop"
    DropAsNeeded = "drop_as_needed"


class DeliveryPrecondition(str, Enum):
    DontCare = "dont_care"
    NoPrecondition = "no_precondition"
    AnyDownstreamReady = "any_downstream_ready"
    AllDownstreamsReady = "all_downstreams_ready"


class FramePayloadPolicy(str, Enum):
    """Policy governing whether outgoing frame pixel payloads are kept or detached.

    Attributes
    ----------
    Keep : str
        Preserve full frame pixel payloads on the downstream edge (default).
    Detach : str
        Detach bulk frame pixel payloads while retaining frame metadata.
    """

    Keep = "keep"
    Detach = "detach"


class InterProcessPayloadPolicy(str, Enum):
    """Policy controlling how outgoing frame payloads cross inter-process edges.

    Attributes
    ----------
    Auto : str
        Use daemonless POSIX shared memory on local inter-process edges when
        enabled at runtime, falling back to inline ROS serialization when
        disabled or unavailable (default).
    SharedMemory : str
        Prefer POSIX shared-memory token transport on inter-process edges.
    RosSerialized : str
        Force inline ROS-serialized ``raw_image`` payloads with cleared
        shared-memory tokens (for remote hosts, debugging, or non-SHM peers).
    """

    Auto = "auto"
    SharedMemory = "shared_memory"
    RosSerialized = "ros_serialized"


@define(kw_only=True)
class ImageSize(JsonConvertible):
    """Image dimensions corresponding to ``cv::Size`` in OpenCV.

    Attributes
    ----------
    width : int
        Image width in pixels, or ``-1`` to keep the input width.
    height : int
        Image height in pixels, or ``-1`` to keep the input height.
    """

    width: int = field(default=-1)
    height: int = field(default=-1)

    def is_empty(self) -> bool:
        """Return ``True`` when either width or height is unspecified (``-1``)."""
        return self.width == -1 or self.height == -1


class DefaultSettings:
    """Default timing, retry, queue-capacity, and flow-control settings.

    Attributes
    ----------
    time_unit : RedoxiTimeUnit
        Canonical duration unit for numeric timeouts and intervals (microseconds).
    step_interval : int
        Default step loop interval in microseconds.
    wait_time_between_retry : int
        Default base retry backoff interval in microseconds.
    wait_time_retry_response : int
        Default goal-response timeout in microseconds.
    number_of_retry : int
        Default goal send retry count.
    delivery_precondition : DeliveryPrecondition
        Default output-port delivery precondition.
    drop_strategy : DropStrategy
        Default drop policy when downstream capacity is saturated.
    frame_payload_policy : FramePayloadPolicy
        Default policy for outgoing frame pixel payloads.
    inter_process_payload_policy : InterProcessPayloadPolicy
        Default policy for outgoing frame payloads on inter-process edges.
    image_encoding : str
        Default image color encoding string.
    max_in_flight : int
        Default per-downstream sliding-window capacity.
    in_flight_watchdog_timeout : int
        Default in-flight liveness watchdog timeout in microseconds (10 seconds);
        values ``<= 0`` disable watchdog slot reclamation.
    input_buffer_capacity : int
        Default input-port bounded queue capacity; values ``<= 0`` opt into an
        unbounded queue.
    """

    time_unit: RedoxiTimeUnit = RedoxiTimeUnit.Microseconds
    step_interval: int = 2500
    wait_time_between_retry: int = 2500
    wait_time_retry_response: int = 100000
    number_of_retry: int = 3
    delivery_precondition: DeliveryPrecondition = DeliveryPrecondition.DontCare
    drop_strategy: DropStrategy = DropStrategy.NoDrop
    frame_payload_policy: FramePayloadPolicy = FramePayloadPolicy.Keep
    inter_process_payload_policy: InterProcessPayloadPolicy = (
        InterProcessPayloadPolicy.Auto
    )
    image_encoding: str = "rgb8"
    max_in_flight: int = 4
    in_flight_watchdog_timeout: int = 10_000_000
    input_buffer_capacity: int = 8
