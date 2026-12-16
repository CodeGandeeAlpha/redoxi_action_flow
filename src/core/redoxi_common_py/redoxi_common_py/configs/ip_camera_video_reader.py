"""Strongly typed configuration models for ``IpCameraVideoReader`` nodes."""

from __future__ import annotations

from enum import Enum
from functools import partial

import attrs.validators as av
from attrs import define, field

import redoxi_common_py.configs.video_reader_base as videoReaderBaseCfg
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
from redoxi_common_py.configs.video_reader_base import (
    BackendVideoReaderInitConfig,
    BackendVideoReaderRuntimeConfig,
    DecoderOptions,
    ScalerOptions,
    VideoBackendMode,
    VideoReaderBaseInitConfig,
    VideoReaderBaseRuntimeConfig,
    _validate_bounded_int,
    _validate_non_empty_str,
    _validate_positive_int,
)

__all__ = [
    "IpCameraProtocol",
    "RtspTransport",
    "IpCameraVideoReaderInitConfig",
    "IpCameraVideoReaderRuntimeConfig",
    "IpCameraVideoReaderNodeConfig",
] + videoReaderBaseCfg.__all__


class IpCameraProtocol(str, Enum):
    """Supported IP-camera streaming protocols.

    Attributes
    ----------
    Rtsp : str
        Real Time Streaming Protocol (RFC 2326).
    """

    Rtsp = "rtsp"


class RtspTransport(str, Enum):
    """RTP transport protocol negotiated with an RTSP server.

    Attributes
    ----------
    Tcp : str
        Interleaved RTP-over-RTSP TCP transport (``RTP/AVP/TCP``).
    Udp : str
        Datagram RTP transport over UDP (``RTP/AVP``).
    """

    Tcp = "tcp"
    Udp = "udp"


@define(kw_only=True)
class IpCameraVideoReaderInitConfig(BackendVideoReaderInitConfig):
    """Static initialization configuration for ``IpCameraVideoReader`` nodes.

    Attributes
    ----------
    stream_url : str
        IP-camera stream URL (for example ``rtsp://127.0.0.1:8554/stream``).
    protocol : IpCameraProtocol
        Streaming protocol identifier. Defaults to ``IpCameraProtocol.Rtsp``.
    rtsp_transport : RtspTransport
        RTSP RTP transport mode (``Tcp`` or ``Udp``). Defaults to
        ``RtspTransport.Tcp``.
    connect_timeout_ms : int
        Connection establishment timeout in milliseconds (``> 0``, defaults to
        ``5000``).
    read_timeout_ms : int
        Per-packet read timeout in milliseconds before treating the stream as
        stalled (``> 0``, defaults to ``5000``).
    reconnect_enabled : bool
        When ``True``, automatically reconnect with exponential backoff after
        transient disconnects without emitting ``Flush``. Defaults to ``True``.
    reconnect_initial_delay_ms : int
        Initial reconnect backoff delay in milliseconds (``> 0``, defaults to
        ``500``).
    reconnect_max_delay_ms : int
        Maximum reconnect backoff delay in milliseconds (must be
        ``>= reconnect_initial_delay_ms``, defaults to ``5000``).
    max_reconnect_attempts : int
        Maximum consecutive reconnect attempts before emitting ``END_OF_VIDEO``,
        or ``0`` for unlimited retries (defaults to ``0``).
    live_queue_capacity : int
        Bounded decoded-frame queue depth between the capture worker and node
        stepping thread (``>= 1``, defaults to ``2``).
    drop_stale_frames : bool
        When ``True``, evict the oldest queued frame when the bounded live
        queue is full to bound end-to-end latency. Defaults to ``True``.
    decoder_backend : VideoBackendMode
        Video decoder backend policy (``Auto``, ``Rdk``, or ``Cpu``).
        Defaults to ``VideoBackendMode.Auto``.
    scaler_backend : VideoBackendMode
        NV12 frame scaler backend policy (``Auto``, ``Rdk``, or ``Cpu``).
        Defaults to ``VideoBackendMode.Auto``.
    """

    stream_url: str = field(validator=_validate_non_empty_str)
    protocol: IpCameraProtocol = field(
        default=IpCameraProtocol.Rtsp,
        validator=av.instance_of(IpCameraProtocol),
    )
    rtsp_transport: RtspTransport = field(
        default=RtspTransport.Tcp,
        validator=av.instance_of(RtspTransport),
    )
    connect_timeout_ms: int = field(default=5000, validator=_validate_positive_int)
    read_timeout_ms: int = field(default=5000, validator=_validate_positive_int)
    reconnect_enabled: bool = field(default=True, validator=av.instance_of(bool))
    reconnect_initial_delay_ms: int = field(
        default=500, validator=_validate_positive_int
    )
    reconnect_max_delay_ms: int = field(default=5000, validator=_validate_positive_int)
    max_reconnect_attempts: int = field(
        default=0, validator=partial(_validate_bounded_int, minimum=0, maximum=2**31 - 1)
    )
    live_queue_capacity: int = field(default=2, validator=_validate_positive_int)
    drop_stale_frames: bool = field(default=True, validator=av.instance_of(bool))
    decoder_backend: VideoBackendMode = field(
        default=VideoBackendMode.Auto,
        validator=av.instance_of(VideoBackendMode),
    )
    scaler_backend: VideoBackendMode = field(
        default=VideoBackendMode.Auto,
        validator=av.instance_of(VideoBackendMode),
    )

    def __attrs_post_init__(self) -> None:
        """Validate cross-field reconnect backoff delay ordering."""
        if self.reconnect_max_delay_ms < self.reconnect_initial_delay_ms:
            raise ValueError(
                f"'reconnect_max_delay_ms' ({self.reconnect_max_delay_ms}) must be >= "
                f"'reconnect_initial_delay_ms' ({self.reconnect_initial_delay_ms})"
            )


@define(kw_only=True)
class IpCameraVideoReaderRuntimeConfig(BackendVideoReaderRuntimeConfig):
    """Runtime configuration for ``IpCameraVideoReader`` nodes."""


@define(kw_only=True)
class IpCameraVideoReaderNodeConfig(BaseRosNodeConfig):
    """Top-level ROS node configuration for ``IpCameraVideoReader``.

    Attributes
    ----------
    init_config : IpCameraVideoReaderInitConfig
        Static RTSP connection, queue, reconnect, and backend parameters.
    runtime_config : IpCameraVideoReaderRuntimeConfig
        Runtime resizing, encoding, and delivery policy parameters.
    """

    init_config: IpCameraVideoReaderInitConfig = field(
        validator=av.instance_of(IpCameraVideoReaderInitConfig),
    )
    runtime_config: IpCameraVideoReaderRuntimeConfig = field(
        factory=IpCameraVideoReaderRuntimeConfig,
        validator=av.instance_of(IpCameraVideoReaderRuntimeConfig),
    )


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
    RdkModelOptions,
    RdkTensorFormat,
    RtmoMode,
    BackendVideoReaderInitConfig,
    BackendVideoReaderRuntimeConfig,
    DecoderOptions,
    ScalerOptions,
    OutputPortConfig,
    RedoxiTimeUnit,
    RetryPolicy,
    VideoBackendMode,
    VideoReaderBaseInitConfig,
    VideoReaderBaseRuntimeConfig,
)
