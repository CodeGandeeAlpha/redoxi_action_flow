"""Strongly typed configuration models for ``FileVideoReader`` nodes."""

from __future__ import annotations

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
    _validate_non_negative_int,
    _validate_strict_int,
)

__all__ = [
    "FileVideoReaderInitConfig",
    "FileVideoReaderRuntimeConfig",
    "FileVideoReaderNodeConfig",
] + videoReaderBaseCfg.__all__


@define(kw_only=True)
class FileVideoReaderInitConfig(BackendVideoReaderInitConfig):
    """Static initialization configuration for ``FileVideoReader`` nodes.

    Attributes
    ----------
    video_url : str
        Local filesystem path or media URL of the input video file.
    auto_replay : bool
        When ``True``, rewind and replay from the beginning on EOF instead of
        terminating with a ``Flush`` control signal. Defaults to ``False``.
    decoder_backend : VideoBackendMode
        Video decoder backend policy (``Auto``, ``Rdk``, or ``Cpu``).
        Defaults to ``VideoBackendMode.Auto``.
    scaler_backend : VideoBackendMode
        NV12 frame scaler backend policy (``Auto``, ``Rdk``, or ``Cpu``).
        Defaults to ``VideoBackendMode.Auto``.
    """

    video_url: str = field(validator=_validate_non_empty_str)
    auto_replay: bool = field(default=False, validator=av.instance_of(bool))
    decoder_backend: VideoBackendMode = field(
        default=VideoBackendMode.Auto,
        validator=av.instance_of(VideoBackendMode),
    )
    scaler_backend: VideoBackendMode = field(
        default=VideoBackendMode.Auto,
        validator=av.instance_of(VideoBackendMode),
    )


@define(kw_only=True)
class FileVideoReaderRuntimeConfig(BackendVideoReaderRuntimeConfig):
    """Runtime configuration for ``FileVideoReader`` nodes.

    Attributes
    ----------
    video_start_time : int
        Playback start timestamp in ``_time_unit`` (microseconds by default).
        Must be ``>= 0`` (defaults to ``0``).
    video_end_time : int
        Playback stop timestamp in ``_time_unit``, or ``-1`` to play until
        natural end-of-file (defaults to ``-1``). When non-negative, must be
        ``>= video_start_time``.
    """

    video_start_time: int = field(default=0, validator=_validate_non_negative_int)
    video_end_time: int = field(default=-1, validator=_validate_strict_int)

    def __attrs_post_init__(self) -> None:
        """Validate time-range bounds between start and end timestamps."""
        super().__attrs_post_init__()
        if self.video_start_time > 2**63 - 1 or self.video_end_time > 2**63 - 1:
            raise ValueError("'video_start_time' and 'video_end_time' must fit in signed 64-bit integers")
        if self.video_end_time < -1:
            raise ValueError(
                f"'video_end_time' must be >= -1, got {self.video_end_time}"
            )
        if self.video_end_time >= 0 and self.video_end_time < self.video_start_time:
            raise ValueError(
                f"'video_end_time' ({self.video_end_time}) must be >= "
                f"'video_start_time' ({self.video_start_time})"
            )


@define(kw_only=True)
class FileVideoReaderNodeConfig(BaseRosNodeConfig):
    """Top-level ROS node configuration for ``FileVideoReader``.

    Attributes
    ----------
    init_config : FileVideoReaderInitConfig
        Static node initialization parameters.
    runtime_config : FileVideoReaderRuntimeConfig
        Runtime playback, resizing, and delivery policy parameters.
    """

    init_config: FileVideoReaderInitConfig = field(
        validator=av.instance_of(FileVideoReaderInitConfig),
    )
    runtime_config: FileVideoReaderRuntimeConfig = field(
        factory=FileVideoReaderRuntimeConfig,
        validator=av.instance_of(FileVideoReaderRuntimeConfig),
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
