"""Strongly typed configuration models for Layer 1 ``FrameViewerNode`` and viewer sinks."""

from __future__ import annotations

import math
from typing import Any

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
    ModelDevice,
    RdkModelOptions,
    RdkTensorFormat,
    RtmoMode,
)

__all__ = (
    [
        "ViewerSinkConfig",
        "FrameViewerInitConfig",
        "FrameViewerRuntimeConfig",
        "FrameViewerNodeConfig",
    ]
    + baseNodeCfg.__all__
    + portCfg.__all__
)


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


def _validate_jpeg_quality(
    _instance: object,
    attribute: Attribute[Any],
    value: object,
) -> None:
    """Validate that JPEG quality is a strict ``int`` in ``[1, 100]``."""
    _validate_strict_int(_instance, attribute, value)
    assert isinstance(value, int)
    if not (1 <= value <= 100):
        raise ValueError(f"'{attribute.name}' must be in [1, 100], got {value}")


def _validate_port(
    _instance: object,
    attribute: Attribute[Any],
    value: object,
) -> None:
    """Validate that a TCP port is a strict ``int`` in ``[0, 65535]``."""
    _validate_strict_int(_instance, attribute, value)
    assert isinstance(value, int)
    if not (0 <= value <= 65535):
        raise ValueError(f"'{attribute.name}' must be in [0, 65535], got {value}")


def _validate_non_negative_number(
    _instance: object,
    attribute: Attribute[Any],
    value: object,
) -> None:
    """Validate that an attribute value is a finite non-negative ``float`` or ``int``."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(
            f"'{attribute.name}' must be a float or int (not bool), "
            f"got {type(value).__name__}"
        )
    if not math.isfinite(value) or value < 0.0:
        raise ValueError(f"'{attribute.name}' must be finite and >= 0.0, got {value}")


def _validate_positive_number(
    _instance: object,
    attribute: Attribute[Any],
    value: object,
) -> None:
    """Validate that an attribute value is a finite strictly positive number."""
    _validate_non_negative_number(_instance, attribute, value)
    assert isinstance(value, (int, float))
    if value <= 0.0:
        raise ValueError(f"'{attribute.name}' must be > 0.0, got {value}")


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


def _validate_fourcc(
    _instance: object,
    attribute: Attribute[Any],
    value: object,
) -> None:
    """Validate that ``video_fourcc`` is empty or a 4-character ASCII code."""
    if not isinstance(value, str):
        raise TypeError(
            f"'{attribute.name}' must be a str, got {type(value).__name__}"
        )
    if value and (len(value) != 4 or not value.isascii()):
        raise ValueError(
            f"'{attribute.name}' must be empty or a 4-character ASCII FourCC code, "
            f"got {value!r}"
        )


def _default_frame_viewer_input_port() -> InputPortConfig:
    """Return the default ``InputPortConfig`` matching ``FrameViewerInitConfig``."""
    return InputPortConfig(action_name="in/action", buffer_capacity=2)


@define(kw_only=True)
class ViewerSinkConfig(JsonConvertible):
    """Shared configuration for all release-compiled Layer 1 viewer sinks.

    Matches ``redoxi_works::video_viewer::ViewerSinkConfig`` in
    ``redoxi_video_viewer/ViewerTypes.hpp``. All sink toggles default to
    ``False`` so callers opt in explicitly to native GUI, ROS 2 image topic,
    built-in HTTP/WebSocket, and/or video file recording backends.

    Attributes
    ----------
    display_width : int
        Target display/export width in pixels; ``<= 0`` keeps original width
        (or preserves aspect ratio if ``display_height > 0``). Defaults to ``960``.
    display_height : int
        Target display/export height in pixels; ``<= 0`` keeps original height
        (or preserves aspect ratio if ``display_width > 0``). Defaults to ``540``.
    jpeg_quality : int
        Shared JPEG compression quality in ``[1, 100]`` for ``RosTopicSink`` and
        ``MjpegHttpSink``. Defaults to ``80``.
    max_fps : float
        Maximum presentation FPS for throttled sinks (``RosTopicSink`` and
        ``MjpegHttpSink``). ``0.0`` disables throttling. Defaults to ``15.0``.
    enable_gui : bool
        Enable ``NativeGuiSink`` (OpenCV ``cv::imshow`` window). Defaults to ``False``.
    window_name : str
        OpenCV HighGUI window title used by ``NativeGuiSink``. Defaults to
        ``"Redoxi Viewer"``.
    wait_key_ms : int
        ``cv::waitKey`` delay in milliseconds (must be ``>= 1``). Defaults to ``1``.
    fail_if_headless : bool
        When ``True``, ``NativeGuiSink::open()`` fails explicitly if both
        ``DISPLAY`` and ``WAYLAND_DISPLAY`` are unset. Defaults to ``False``.
    pause_on_space : bool
        When ``True`` (typically in Active mode), ``Space`` toggles pause and
        ``n`` single-steps one frame. Defaults to ``False``.
    enable_ros_topic : bool
        Enable ``RosTopicSink`` (``sensor_msgs/CompressedImage`` and optional
        ``sensor_msgs/Image``). Defaults to ``False``.
    topic_prefix : str
        Topic prefix used when ``compressed_topic`` or ``raw_topic`` is empty.
        Defaults to ``"viewer"``.
    compressed_topic : str
        Explicit ROS 2 ``CompressedImage`` topic override; empty defaults to
        ``"<topic_prefix>/image_raw/compressed"``.
    raw_topic : str
        Explicit ROS 2 raw ``Image`` topic override; empty defaults to
        ``"<topic_prefix>/image_raw"``.
    publish_compressed : bool
        Publish ``sensor_msgs/msg/CompressedImage`` (JPEG) when
        ``enable_ros_topic`` is ``True``. Defaults to ``True``.
    publish_raw : bool
        Publish raw ``sensor_msgs/msg/Image`` when ``enable_ros_topic`` is
        ``True``. Defaults to ``False``.
    reliable_qos : bool
        Use Reliable QoS (depth 10) instead of SensorData Best-Effort QoS
        (depth 1) on ``RosTopicSink``. Defaults to ``False``.
    enable_mjpeg_http : bool
        Enable ``MjpegHttpSink`` (zero-dependency POSIX TCP HTTP/1.1 and
        RFC 6455 WebSocket server). Defaults to ``False``.
    http_bind_address : str
        IPv4 bind address for ``MjpegHttpSink`` (for example ``"0.0.0.0"`` or
        ``"127.0.0.1"``). Defaults to ``"0.0.0.0"``.
    http_port : int
        TCP listen port for ``MjpegHttpSink`` in ``[0, 65535]`` (``0`` selects
        an OS-assigned ephemeral port). Defaults to ``8080``.
    http_max_clients : int
        Maximum concurrent ``/ws`` WebSocket clients permitted by
        ``MjpegHttpSink``. Defaults to ``8``.
    http_send_queue_size : int
        Bounded producer send cache capacity and per-client in-flight credit
        window in frames (must be ``>= 1``). Defaults to ``1``.
    http_send_timeout_ms : int
        Per-frame total send deadline and liveness timeout base in milliseconds
        for WebSocket/HTTP clients. Defaults to ``1000``.
    http_snapshot_wait_ms : int
        Maximum milliseconds ``GET /snapshot.jpg`` waits for a fresh frame when
        no cached JPEG exists. Defaults to ``500``.
    http_reconnect_interval_ms : int
        Positive browser WebSocket reconnect interval in milliseconds. Defaults
        to ``1000``.
    http_keep_latest_snapshot : bool
        When ``True``, ``MjpegHttpSink`` keeps the latest JPEG warm even when
        zero clients are connected. Defaults to ``False``.
    enable_video_file : bool
        Enable ``VideoFileSink`` (lazy ``cv::VideoWriter`` recording). Defaults
        to ``False``.
    video_output_path : str
        Output video file path for ``VideoFileSink``. Must be non-empty when
        ``enable_video_file`` is ``True``.
    video_fourcc : str
        Optional 4-character ASCII FourCC codec override; empty selects
        ``"MJPG"`` for ``.avi`` and ``"mp4v"`` for ``.mp4``/``.mov``/``.mkv``.
    video_fps : float
        Target output framerate for ``VideoFileSink`` (must be ``> 0.0``).
        Defaults to ``25.0``.
    """

    display_width: int = field(default=960, validator=_validate_strict_int)
    display_height: int = field(default=540, validator=_validate_strict_int)
    jpeg_quality: int = field(default=80, validator=_validate_jpeg_quality)
    max_fps: float = field(default=15.0, validator=_validate_non_negative_number)

    enable_gui: bool = field(default=False, validator=av.instance_of(bool))
    window_name: str = field(default="Redoxi Viewer", validator=av.instance_of(str))
    wait_key_ms: int = field(default=1, validator=_validate_positive_int)
    fail_if_headless: bool = field(default=False, validator=av.instance_of(bool))
    pause_on_space: bool = field(default=False, validator=av.instance_of(bool))

    enable_ros_topic: bool = field(default=False, validator=av.instance_of(bool))
    topic_prefix: str = field(default="viewer", validator=av.instance_of(str))
    compressed_topic: str = field(default="", validator=av.instance_of(str))
    raw_topic: str = field(default="", validator=av.instance_of(str))
    publish_compressed: bool = field(default=True, validator=av.instance_of(bool))
    publish_raw: bool = field(default=False, validator=av.instance_of(bool))
    reliable_qos: bool = field(default=False, validator=av.instance_of(bool))

    enable_mjpeg_http: bool = field(default=False, validator=av.instance_of(bool))
    http_bind_address: str = field(default="0.0.0.0", validator=_validate_non_empty_str)
    http_port: int = field(default=8080, validator=_validate_port)
    http_max_clients: int = field(default=8, validator=_validate_positive_int)
    http_send_queue_size: int = field(default=1, validator=_validate_positive_int)
    http_send_timeout_ms: int = field(default=1000, validator=_validate_positive_int)
    http_snapshot_wait_ms: int = field(default=500, validator=_validate_positive_int)
    http_reconnect_interval_ms: int = field(default=1000, validator=_validate_positive_int)
    http_keep_latest_snapshot: bool = field(
        default=False,
        validator=av.instance_of(bool),
    )

    enable_video_file: bool = field(default=False, validator=av.instance_of(bool))
    video_output_path: str = field(default="", validator=av.instance_of(str))
    video_fourcc: str = field(default="", validator=_validate_fourcc)
    video_fps: float = field(default=25.0, validator=_validate_positive_number)

    def __attrs_post_init__(self) -> None:
        """Validate cross-field sink configuration constraints."""
        if self.enable_video_file and not self.video_output_path.strip():
            raise ValueError(
                "'video_output_path' must be non-empty when 'enable_video_file' is True"
            )

    def resolve_compressed_topic(self) -> str:
        """Resolve the effective ``sensor_msgs/CompressedImage`` topic name.

        Returns
        -------
        str
            Explicit ``compressed_topic`` if non-empty, otherwise
            ``"<topic_prefix>/image_raw/compressed"`` (or ``"image_raw/compressed"``
            when ``topic_prefix`` is empty).
        """
        if self.compressed_topic:
            return self.compressed_topic
        prefix = self.topic_prefix.rstrip("/")
        if not prefix:
            return "image_raw/compressed"
        return f"{prefix}/image_raw/compressed"

    def resolve_raw_topic(self) -> str:
        """Resolve the effective raw ``sensor_msgs/Image`` topic name.

        Returns
        -------
        str
            Explicit ``raw_topic`` if non-empty, otherwise
            ``"<topic_prefix>/image_raw"`` (or ``"image_raw"`` when
            ``topic_prefix`` is empty).
        """
        if self.raw_topic:
            return self.raw_topic
        prefix = self.topic_prefix.rstrip("/")
        if not prefix:
            return "image_raw"
        return f"{prefix}/image_raw"


@define(kw_only=True)
class FrameViewerInitConfig(BaseRosNodeInitConfig):
    """Static initialization configuration for Layer 1 ``FrameViewerNode``.

    Matches ``redoxi_works::video_viewer::FrameViewerInitConfig`` in
    ``redoxi_video_viewer/FrameViewerNode.hpp``.

    Attributes
    ----------
    input_port_config : InputPortConfig
        Async ``ProcessFrame`` action input port configuration (defaults to
        ``action_name="in/action"``, ``buffer_capacity=2``).
    viewer_sinks : ViewerSinkConfig
        Shared sink configuration for GUI, ROS 2 topic, HTTP/WebSocket, and
        video file backends.
    mode_label : str
        Optional HUD mode badge (for example ``"PASSIVE"`` or ``"ACTIVE"``);
        empty hides the badge.
    draw_hud : bool
        Overlay top-left frame number, measured FPS, and mode badge HUD onto
        rendered frames. Defaults to ``True``.
    detached_canvas_width : int
        Fallback canvas width when incoming frames carry metadata only without
        dimensions. Must be ``> 0`` (defaults to ``1280``).
    detached_canvas_height : int
        Fallback canvas height when incoming frames carry metadata only without
        dimensions. Must be ``> 0`` (defaults to ``720``).
    """

    input_port_config: InputPortConfig = field(
        factory=_default_frame_viewer_input_port,
        validator=av.instance_of(InputPortConfig),
    )
    viewer_sinks: ViewerSinkConfig = field(
        factory=ViewerSinkConfig,
        validator=av.instance_of(ViewerSinkConfig),
    )
    mode_label: str = field(default="", validator=av.instance_of(str))
    draw_hud: bool = field(default=True, validator=av.instance_of(bool))
    detached_canvas_width: int = field(default=1280, validator=_validate_positive_int)
    detached_canvas_height: int = field(default=720, validator=_validate_positive_int)


@define(kw_only=True)
class FrameViewerRuntimeConfig(BaseRosNodeRuntimeConfig):
    """Runtime configuration for Layer 1 ``FrameViewerNode``.

    Matches ``redoxi_works::video_viewer::FrameViewerRuntimeConfig`` in
    ``redoxi_video_viewer/FrameViewerNode.hpp``.

    Attributes
    ----------
    step_interval : int
        Step loop interval in microseconds (defaults to ``0`` for immediate
        event-driven blocking reads).
    enable_blocking_mode : bool
        Block on input port ``pop_source_data()`` instead of polling with
        ``try_pop_source_data()``. Defaults to ``True``.
    """

    step_interval: int = field(default=0, validator=_validate_non_negative_int)
    enable_blocking_mode: bool = field(default=True, validator=av.instance_of(bool))


@define(kw_only=True)
class FrameViewerNodeConfig(BaseRosNodeConfig):
    """Top-level ROS node configuration for Layer 1 ``FrameViewerNode``.

    Attributes
    ----------
    init_config : FrameViewerInitConfig
        Static initialization parameters applied during node configure.
    runtime_config : FrameViewerRuntimeConfig
        Dynamic runtime parameters applied during node configure/update.
    """

    init_config: FrameViewerInitConfig = field(
        factory=FrameViewerInitConfig,
        validator=av.instance_of(FrameViewerInitConfig),
    )
    runtime_config: FrameViewerRuntimeConfig = field(
        factory=FrameViewerRuntimeConfig,
        validator=av.instance_of(FrameViewerRuntimeConfig),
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
    OutputPortConfig,
    RdkModelOptions,
    RdkTensorFormat,
    RtmoMode,
    RedoxiTimeUnit,
    RetryPolicy,
)
