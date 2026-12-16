"""Strongly typed configuration models for ``UsbCameraVideoReader`` nodes."""

from __future__ import annotations

from enum import Enum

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
    _validate_non_empty_str,
    _validate_positive_int,
)

__all__ = [
    "UsbPixelFormat",
    "UsbCameraVideoReaderInitConfig",
    "UsbCameraVideoReaderRuntimeConfig",
    "UsbCameraVideoReaderNodeConfig",
] + videoReaderBaseCfg.__all__


class UsbPixelFormat(str, Enum):
    """V4L2/UVC capture pixel format policy for ``UsbCameraVideoReader``.

    Attributes
    ----------
    Auto : str
        Negotiate automatically from device-advertised formats (preferring
        ``MJPG`` when hardware JPU is active, otherwise ``NV12`` -> ``YUYV`` ->
        ``MJPG``).
    Mjpg : str
        Motion-JPEG compressed stream (``V4L2_PIX_FMT_MJPEG``).
    H264 : str
        H.264 compressed stream (``V4L2_PIX_FMT_H264``).
    Yuyv : str
        Uncompressed packed YUV 4:2:2 stream (``V4L2_PIX_FMT_YUYV``).
    Nv12 : str
        Uncompressed semi-planar YUV 4:2:0 stream (``V4L2_PIX_FMT_NV12``).
    """

    Auto = "auto"
    Mjpg = "mjpg"
    H264 = "h264"
    Yuyv = "yuyv"
    Nv12 = "nv12"


@define(kw_only=True)
class UsbCameraVideoReaderInitConfig(BackendVideoReaderInitConfig):
    """Static initialization configuration for ``UsbCameraVideoReader`` nodes.

    Attributes
    ----------
    device_path : str
        V4L2 device node path (for example ``/dev/video0`` or a stable
        ``/dev/v4l/by-id/...`` symlink). Defaults to ``/dev/video0``.
    capture_width : int
        Requested V4L2 capture width in pixels (``> 0``, defaults to ``1280``).
    capture_height : int
        Requested V4L2 capture height in pixels (``> 0``, defaults to ``720``).
    capture_fps : int
        Requested V4L2 capture frame rate in frames per second (``> 0``,
        defaults to ``30``).
    pixel_format : UsbPixelFormat
        V4L2 pixel format preference (``Auto``, ``Mjpg``, ``H264``, ``Yuyv``,
        or ``Nv12``). Defaults to ``UsbPixelFormat.Auto``.
    v4l2_buffer_count : int
        Number of V4L2 ``MMAP`` ring buffers requested from the driver
        (``>= 2``, defaults to ``4``).
    read_timeout_ms : int
        ``poll()`` timeout in milliseconds waiting for a dequeuable V4L2 frame
        (``> 0``, defaults to ``2000``).
    reconnect_enabled : bool
        When ``True``, attempt to reopen the V4L2 device after a USB disconnect
        (``ENODEV``) instead of stopping permanently. Defaults to ``True``.
    reconnect_delay_ms : int
        Delay in milliseconds between USB reopen attempts (``> 0``, defaults to
        ``1000``).
    decoder_backend : VideoBackendMode
        Video decoder backend policy for compressed ``MJPG``/``H264`` modes
        (``Auto``, ``Rdk``, or ``Cpu``). Defaults to ``VideoBackendMode.Auto``.
    scaler_backend : VideoBackendMode
        NV12 frame scaler backend policy (``Auto``, ``Rdk``, or ``Cpu``).
        Defaults to ``VideoBackendMode.Auto``.
    """

    device_path: str = field(default="/dev/video0", validator=_validate_non_empty_str)
    capture_width: int = field(default=1280, validator=_validate_positive_int)
    capture_height: int = field(default=720, validator=_validate_positive_int)
    capture_fps: int = field(default=30, validator=_validate_positive_int)
    pixel_format: UsbPixelFormat = field(
        default=UsbPixelFormat.Auto,
        validator=av.instance_of(UsbPixelFormat),
    )
    v4l2_buffer_count: int = field(default=4, validator=_validate_positive_int)
    read_timeout_ms: int = field(default=2000, validator=_validate_positive_int)
    reconnect_enabled: bool = field(default=True, validator=av.instance_of(bool))
    reconnect_delay_ms: int = field(default=1000, validator=_validate_positive_int)
    decoder_backend: VideoBackendMode = field(
        default=VideoBackendMode.Auto,
        validator=av.instance_of(VideoBackendMode),
    )
    scaler_backend: VideoBackendMode = field(
        default=VideoBackendMode.Auto,
        validator=av.instance_of(VideoBackendMode),
    )

    def __attrs_post_init__(self) -> None:
        """Validate the V4L2 ring buffer count and known decoder constraints."""
        if self.v4l2_buffer_count < 2:
            raise ValueError(
                f"'v4l2_buffer_count' must be >= 2, got {self.v4l2_buffer_count}"
            )
        if (
            self.pixel_format is UsbPixelFormat.Mjpg
            and self.decoder_backend is VideoBackendMode.Cpu
            and self.decoder_options.thread_count > 1
        ):
            raise ValueError(
                "'decoder_options.thread_count' must be 0 or 1 for synchronous CPU MJPEG decoding"
            )


@define(kw_only=True)
class UsbCameraVideoReaderRuntimeConfig(BackendVideoReaderRuntimeConfig):
    """Runtime configuration for ``UsbCameraVideoReader`` nodes."""


@define(kw_only=True)
class UsbCameraVideoReaderNodeConfig(BaseRosNodeConfig):
    """Top-level ROS node configuration for ``UsbCameraVideoReader``.

    Attributes
    ----------
    init_config : UsbCameraVideoReaderInitConfig
        Static V4L2 device, format, buffer, reconnect, and backend parameters.
    runtime_config : UsbCameraVideoReaderRuntimeConfig
        Runtime resizing, encoding, and delivery policy parameters.
    """

    init_config: UsbCameraVideoReaderInitConfig = field(
        factory=UsbCameraVideoReaderInitConfig,
        validator=av.instance_of(UsbCameraVideoReaderInitConfig),
    )
    runtime_config: UsbCameraVideoReaderRuntimeConfig = field(
        factory=UsbCameraVideoReaderRuntimeConfig,
        validator=av.instance_of(UsbCameraVideoReaderRuntimeConfig),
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
