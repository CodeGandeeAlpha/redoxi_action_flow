"""Strongly typed ctypes/NumPy wrapper around ``libredoxi_shm_c.so``.

Provides daemonless single-writer POSIX shared-memory producer slabs,
split-permission read-only consumer mappings (``PROT_READ`` payload pages),
context-managed zero-copy read-only NumPy ``ndarray`` views
(``flags.writeable == False``), ``SharedMemoryToken`` conversions, and
lock-free generation-checked best-effort topic reads.

This module intentionally avoids hard ``rclpy`` or ``redoxi_public_msgs``
imports at module load time so local unit tests and tooling run cleanly
without ``/opt/ros``.
"""

from __future__ import annotations

import contextlib
import ctypes
import ctypes.util
import os
import threading
import time
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path
from types import TracebackType
from typing import Any, final

import numpy as np
import numpy.typing as npt

__all__ = [
    "DEFAULT_SLOT_COUNT",
    "DTYPE_MAX",
    "ENCODING_MAX",
    "EXPECTED_ABI_VERSION",
    "INVALID_ALIVE_DURATION_MICROSEC",
    "INVALID_OBJECT_ID",
    "INVALID_OBJECT_SIZE",
    "MAX_LEASES_PER_SLOT",
    "MAX_SLOT_COUNT",
    "MIN_SLOT_COUNT",
    "PAYLOAD_ALIGN",
    "POSIX_SHM_SERVICE_TYPE",
    "PRODUCER_FLAG_NO_ORPHAN_SWEEP",
    "REGION_KEY_MAX",
    "CShmToken",
    "LeaseView",
    "PosixShmAbiError",
    "PosixShmConsumer",
    "PosixShmError",
    "PosixShmExpiredError",
    "PosixShmLease",
    "PosixShmNoSpaceError",
    "PosixShmNotFoundError",
    "PosixShmProducer",
    "PosixShmSlabFullError",
    "PosixShmTokenRef",
    "PosixShmTornReadError",
    "ProducerConfig",
    "ProducerStats",
    "ProducerStatsSnapshot",
    "ShmStatus",
    "SlotMeta",
    "SlotMetaSnapshot",
    "cv_type_to_numpy_dtype",
    "is_posix_shm_ros_token",
    "is_valid_posix_shm_ros_token",
    "load_shm_c_library",
    "numpy_dtype_to_cv_type",
    "pack_object_id",
    "sweep_orphans",
    "unpack_object_id",
]

POSIX_SHM_SERVICE_TYPE: str = "posix_shm"
EXPECTED_ABI_VERSION: int = 1
REGION_KEY_MAX: int = 64
ENCODING_MAX: int = 32
DTYPE_MAX: int = 16
MAX_LEASES_PER_SLOT: int = 16
DEFAULT_SLOT_COUNT: int = 24
MIN_SLOT_COUNT: int = 2
MAX_SLOT_COUNT: int = 1024
PAYLOAD_ALIGN: int = 64
PRODUCER_FLAG_NO_ORPHAN_SWEEP: int = 1

INVALID_OBJECT_ID: int = 0
INVALID_OBJECT_SIZE: int = -1
INVALID_ALIVE_DURATION_MICROSEC: int = -1

_MAX_GENERATION: int = (1 << 47) - 1
_MAX_SLOT_IDX: int = 0xFFFF

# OpenCV depth constants matching <opencv2/core/hal/interface.h>.
_CV_DEPTH_TO_DTYPE: dict[int, str] = {
    0: "uint8",
    1: "int8",
    2: "uint16",
    3: "int16",
    4: "int32",
    5: "float32",
    6: "float64",
}
_DTYPE_TO_CV_DEPTH: dict[str, int] = {v: k for k, v in _CV_DEPTH_TO_DTYPE.items()}


class ShmStatus(IntEnum):
    """Status codes returned by ``libredoxi_shm_c.so`` functions."""

    OK = 0
    ERR_INVALID_ARG = -1
    ERR_NO_MEM = -2
    ERR_NO_SPACE = -3
    ERR_SLAB_FULL = -4
    ERR_NOT_FOUND = -5
    ERR_EXPIRED = -6
    ERR_TORN = -7
    ERR_LEASE_TABLE_FULL = -8
    ERR_BUF_TOO_SMALL = -9
    ERR_CORRUPT = -10
    ERR_SYS = -11


class PosixShmError(RuntimeError):
    """Base exception for POSIX shared-memory C ABI errors.

    Attributes
    ----------
    status : ShmStatus | None
        Underlying ``rdx_shm_status_t`` code when raised from a C ABI call.
    """

    def __init__(self, message: str, status: ShmStatus | None = None) -> None:
        super().__init__(message)
        self.status = status


class PosixShmAbiError(PosixShmError):
    """Raised when ``libredoxi_shm_c.so`` fails ABI version validation."""


class PosixShmNoSpaceError(PosixShmError):
    """Raised when ``/dev/shm`` lacks backing space (``RDX_SHM_ERR_NO_SPACE``)."""


class PosixShmSlabFullError(PosixShmError):
    """Raised when all producer slab slots are currently leased by live holders."""


class PosixShmExpiredError(PosixShmError):
    """Raised when acquiring an expired, recycled, or writing slot generation."""


class PosixShmNotFoundError(PosixShmError):
    """Raised when a requested POSIX SHM region key cannot be found."""


class PosixShmTornReadError(PosixShmError):
    """Raised when a best-effort topic read detects concurrent overwrite."""


class SlotMeta(ctypes.Structure):
    """C ABI layout of ``rdx_shm_slot_meta_t`` (88 bytes, zero internal padding)."""

    _fields_ = [
        ("payload_size", ctypes.c_uint64),
        ("timestamp_ns", ctypes.c_uint64),
        ("rows", ctypes.c_int32),
        ("cols", ctypes.c_int32),
        ("channels", ctypes.c_int32),
        ("cv_type", ctypes.c_int32),
        ("row_stride", ctypes.c_uint64),
        ("encoding", ctypes.c_char * ENCODING_MAX),
        ("dtype", ctypes.c_char * DTYPE_MAX),
    ]


class CShmToken(ctypes.Structure):
    """C ABI layout of ``rdx_shm_token_t`` (96 bytes, zero internal padding)."""

    _fields_ = [
        ("region_key", ctypes.c_char * REGION_KEY_MAX),
        ("object_id", ctypes.c_int64),
        ("generation", ctypes.c_uint64),
        ("slot_idx", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32),
        ("payload_size", ctypes.c_uint64),
    ]


class LeaseView(ctypes.Structure):
    """C ABI layout of ``rdx_shm_lease_view_t`` (192 bytes on 64-bit platforms)."""

    _fields_ = [
        ("lease", ctypes.c_void_p),
        ("payload", ctypes.c_void_p),
        ("payload_size", ctypes.c_uint64),
        ("generation", ctypes.c_uint64),
        ("slot_idx", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32),
        ("meta", SlotMeta),
        ("region_key", ctypes.c_char * REGION_KEY_MAX),
    ]


class ProducerConfig(ctypes.Structure):
    """C ABI layout of ``rdx_shm_producer_config_t``."""

    _fields_ = [
        ("node_name", ctypes.c_char_p),
        ("slot_count", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("initial_slot_capacity", ctypes.c_uint64),
    ]


class ProducerStats(ctypes.Structure):
    """C ABI layout of ``rdx_shm_producer_stats_t`` (120 bytes)."""

    _fields_ = [
        ("active_slab_gen", ctypes.c_uint32),
        ("slot_count", ctypes.c_uint32),
        ("slot_capacity_bytes", ctypes.c_uint64),
        ("active_leased_slots", ctypes.c_uint32),
        ("retired_slab_count", ctypes.c_uint32),
        ("total_puts", ctypes.c_uint64),
        ("total_growths", ctypes.c_uint64),
        ("total_reclaimed_leases", ctypes.c_uint64),
        ("total_swept_orphans", ctypes.c_uint64),
        ("active_region_key", ctypes.c_char * REGION_KEY_MAX),
    ]


@dataclass(frozen=True)
class SlotMetaSnapshot:
    """Immutable Python snapshot of ``rdx_shm_slot_meta_t``.

    Attributes
    ----------
    payload_size : int
        Valid payload byte size stored in the slot.
    timestamp_ns : int
        Producer wall-clock publish timestamp in nanoseconds since Unix epoch.
    rows : int
        Image/tensor height in rows, or ``0`` for untyped byte payloads.
    cols : int
        Image/tensor width in columns, or ``0`` for untyped byte payloads.
    channels : int
        Channel count (for example ``1``, ``3``, or ``4``), or ``0`` if untyped.
    cv_type : int
        OpenCV matrix type (for example ``CV_8UC3 = 16``), or ``-1`` if unset.
    row_stride : int
        Row stride in bytes, or ``0`` for contiguous default.
    encoding : str
        ROS image encoding string (for example ``"bgr8"`` or ``"rgb8"``).
    dtype : str
        NumPy dtype name (for example ``"uint8"`` or ``"float32"``).
    """

    payload_size: int
    timestamp_ns: int
    rows: int
    cols: int
    channels: int
    cv_type: int
    row_stride: int
    encoding: str
    dtype: str

    @classmethod
    def from_c_struct(cls, c_meta: SlotMeta) -> SlotMetaSnapshot:
        """Construct a snapshot from a populated :class:`SlotMeta` struct."""
        return cls(
            payload_size=int(c_meta.payload_size),
            timestamp_ns=int(c_meta.timestamp_ns),
            rows=int(c_meta.rows),
            cols=int(c_meta.cols),
            channels=int(c_meta.channels),
            cv_type=int(c_meta.cv_type),
            row_stride=int(c_meta.row_stride),
            encoding=bytes(c_meta.encoding).split(b"\x00", 1)[0].decode("utf-8", errors="replace"),
            dtype=bytes(c_meta.dtype).split(b"\x00", 1)[0].decode("utf-8", errors="replace"),
        )


@dataclass(frozen=True)
class ProducerStatsSnapshot:
    """Immutable Python snapshot of ``rdx_shm_producer_stats_t``.

    Attributes
    ----------
    active_slab_gen : int
        Generation number of the active slab (``0`` if not yet allocated).
    slot_count : int
        Configured slot count per slab.
    slot_capacity_bytes : int
        Current per-slot payload capacity in bytes.
    active_leased_slots : int
        Number of slots in the active slab currently holding ``refcount > 0``.
    retired_slab_count : int
        Number of retired predecessor slabs awaiting lease drain.
    total_puts : int
        Cumulative successful publishes across this producer's lifetime.
    total_growths : int
        Cumulative dynamic slab replacements due to payload growth.
    total_reclaimed_leases : int
        Cumulative abandoned lease refcounts reclaimed from dead/zombie PIDs.
    total_swept_orphans : int
        Dead-PID ``/dev/shm/rdx_*`` orphan files unlinked by this producer.
    active_region_key : str
        Canonical region key of the active slab (empty if unallocated).
    """

    active_slab_gen: int
    slot_count: int
    slot_capacity_bytes: int
    active_leased_slots: int
    retired_slab_count: int
    total_puts: int
    total_growths: int
    total_reclaimed_leases: int
    total_swept_orphans: int
    active_region_key: str

    @classmethod
    def from_c_struct(cls, c_stats: ProducerStats) -> ProducerStatsSnapshot:
        """Construct a snapshot from a populated :class:`ProducerStats` struct."""
        return cls(
            active_slab_gen=int(c_stats.active_slab_gen),
            slot_count=int(c_stats.slot_count),
            slot_capacity_bytes=int(c_stats.slot_capacity_bytes),
            active_leased_slots=int(c_stats.active_leased_slots),
            retired_slab_count=int(c_stats.retired_slab_count),
            total_puts=int(c_stats.total_puts),
            total_growths=int(c_stats.total_growths),
            total_reclaimed_leases=int(c_stats.total_reclaimed_leases),
            total_swept_orphans=int(c_stats.total_swept_orphans),
            active_region_key=(
                bytes(c_stats.active_region_key)
                .split(b"\x00", 1)[0]
                .decode("utf-8", errors="replace")
            ),
        )


def pack_object_id(generation: int, slot_idx: int) -> int:
    """Pack a 47-bit slot generation and 16-bit slot index into a positive ``int64`` ID.

    Parameters
    ----------
    generation : int
        Monotonic slot generation in ``[1, (1 << 47) - 1]``.
    slot_idx : int
        Zero-based slot index in ``[0, 65535]``.

    Returns
    -------
    int
        Positive packed ``object_id`` matching ``rdx_shm_pack_object_id()``.

    Raises
    ------
    ValueError
        If ``generation`` or ``slot_idx`` is outside valid bit-field bounds.
    """
    if generation < 1 or generation > _MAX_GENERATION:
        raise ValueError(
            f"generation must be in [1, {_MAX_GENERATION}], got {generation}"
        )
    if slot_idx < 0 or slot_idx > _MAX_SLOT_IDX:
        raise ValueError(
            f"slot_idx must be in [0, {_MAX_SLOT_IDX}], got {slot_idx}"
        )
    return (generation << 16) | (slot_idx & 0xFFFF)


def unpack_object_id(object_id: int) -> tuple[int, int]:
    """Unpack a positive ``object_id`` into ``(generation, slot_idx)``.

    Parameters
    ----------
    object_id : int
        Positive packed identifier from ``SharedMemoryToken.object_id``.

    Returns
    -------
    tuple[int, int]
        ``(generation, slot_idx)`` tuple matching ``rdx_shm_unpack_object_id()``.

    Raises
    ------
    ValueError
        If ``object_id`` is non-positive or unpacks to an invalid generation.
    """
    if object_id <= 0:
        raise ValueError(f"object_id must be > 0, got {object_id}")
    generation = object_id >> 16
    slot_idx = object_id & 0xFFFF
    if generation < 1 or generation > _MAX_GENERATION:
        raise ValueError(
            f"object_id {object_id} unpacks to invalid generation {generation}"
        )
    return generation, slot_idx


def numpy_dtype_to_cv_type(dtype: npt.DTypeLike, channels: int) -> int:
    """Convert a NumPy dtype and channel count into an OpenCV ``CV_<depth>C<cn>`` type.

    Parameters
    ----------
    dtype : numpy.typing.DTypeLike
        NumPy data type (for example ``np.uint8`` or ``"float32"``).
    channels : int
        Positive channel count (typically ``1`` to ``4``, up to ``512``).

    Returns
    -------
    int
        OpenCV matrix type constant, or ``-1`` if the dtype/channel count has
        no standard OpenCV representation.
    """
    np_dtype = np.dtype(dtype)
    depth = _DTYPE_TO_CV_DEPTH.get(np_dtype.name)
    if depth is None or channels < 1 or channels > 512:
        return -1
    return depth + ((channels - 1) << 3)


def cv_type_to_numpy_dtype(cv_type: int) -> np.dtype[Any] | None:
    """Convert an OpenCV matrix type constant into its NumPy scalar ``dtype``.

    Parameters
    ----------
    cv_type : int
        OpenCV matrix type (for example ``CV_8UC3 == 16``).

    Returns
    -------
    numpy.dtype | None
        Matching NumPy scalar dtype, or ``None`` if ``cv_type`` is negative or
        unrecognized.
    """
    if cv_type < 0:
        return None
    dtype_name = _CV_DEPTH_TO_DTYPE.get(cv_type & 7)
    if dtype_name is None:
        return None
    return np.dtype(dtype_name)


def _infer_default_encoding(dtype_name: str, channels: int) -> str:
    """Infer a standard ROS image encoding from NumPy dtype name and channel count."""
    if dtype_name == "uint8":
        if channels == 3:
            return "bgr8"
        if channels == 1:
            return "mono8"
        if channels == 4:
            return "bgra8"
    elif dtype_name == "uint16" and channels == 1:
        return "16UC1"
    elif dtype_name == "float32" and channels == 1:
        return "32FC1"
    return ""


def is_posix_shm_ros_token(token_msg: Any) -> bool:
    """Return ``True`` if a ROS ``SharedMemoryToken``-like object declares ``"posix_shm"``.

    Parameters
    ----------
    token_msg : Any
        ROS ``SharedMemoryToken`` instance or duck-typed equivalent.

    Returns
    -------
    bool
        ``True`` when ``token_msg.service_type == "posix_shm"``.
    """
    return getattr(token_msg, "service_type", None) == POSIX_SHM_SERVICE_TYPE


def is_valid_posix_shm_ros_token(token_msg: Any) -> bool:
    """Return ``True`` if a ROS ``SharedMemoryToken`` is a well-formed ``"posix_shm"`` token.

    Matches C++ ``redoxi_works::posix_shm::is_valid_posix_shm_token()``:
    checks ``service_type == "posix_shm"``, non-empty canonical ``region_key``
    (``< 64`` chars and no ``'/'``), ``object_id > 0``, and ``object_size >= 0``.

    Parameters
    ----------
    token_msg : Any
        ROS ``SharedMemoryToken`` instance or duck-typed equivalent.

    Returns
    -------
    bool
        ``True`` if syntactically valid, ``False`` otherwise.
    """
    if not is_posix_shm_ros_token(token_msg):
        return False
    region_key = getattr(token_msg, "region_key", "")
    object_id = getattr(token_msg, "object_id", INVALID_OBJECT_ID)
    object_size = getattr(token_msg, "object_size", INVALID_OBJECT_SIZE)
    if (
        not isinstance(region_key, str)
        or not region_key
        or len(region_key) >= REGION_KEY_MAX
        or "/" in region_key
    ):
        return False
    if (
        isinstance(object_id, bool)
        or not isinstance(object_id, (int, np.integer))
        or int(object_id) <= 0
    ):
        return False
    if (
        isinstance(object_size, bool)
        or not isinstance(object_size, (int, np.integer))
        or int(object_size) < 0
    ):
        return False
    return (int(object_id) >> 16) >= 1


@dataclass(frozen=True)
class PosixShmTokenRef:
    """Immutable reference to one published POSIX shared-memory slot generation.

    Attributes
    ----------
    region_key : str
        Canonical POSIX SHM region key (without leading ``'/'``).
    object_id : int
        Positive packed ``(generation << 16) | (slot_idx & 0xFFFF)`` identifier.
    generation : int
        Monotonic 47-bit slot generation (``>= 1``).
    slot_idx : int
        Zero-based slot index within the producer slab.
    payload_size : int
        Valid payload size in bytes.
    service_type : str
        Shared-memory service type tag (always ``"posix_shm"``).
    shape : tuple[int, ...]
        Optional tensor/image shape (typically ``(rows, cols, channels)``).
    dtype : str
        Optional NumPy dtype string (for example ``"uint8"``).
    encoding : str
        Optional ROS image encoding string (for example ``"bgr8"``).
    timestamp_ns : int
        Producer wall-clock publish timestamp in nanoseconds since Unix epoch.
    """

    region_key: str
    object_id: int
    generation: int
    slot_idx: int
    payload_size: int
    service_type: str = POSIX_SHM_SERVICE_TYPE
    shape: tuple[int, ...] = ()
    dtype: str = ""
    encoding: str = ""
    timestamp_ns: int = 0

    @classmethod
    def from_c_token(
        cls,
        c_token: CShmToken,
        meta: SlotMetaSnapshot | None = None,
    ) -> PosixShmTokenRef:
        """Create a :class:`PosixShmTokenRef` from a C ABI token and optional metadata."""
        region_key = (
            bytes(c_token.region_key).split(b"\x00", 1)[0].decode("utf-8", errors="replace")
        )
        shape: tuple[int, ...] = ()
        dtype = ""
        encoding = ""
        timestamp_ns = 0
        if meta is not None:
            if meta.rows > 0 and meta.cols > 0 and meta.channels > 0:
                shape = (meta.rows, meta.cols, meta.channels)
            dtype = meta.dtype
            encoding = meta.encoding
            timestamp_ns = meta.timestamp_ns
        return cls(
            region_key=region_key,
            object_id=int(c_token.object_id),
            generation=int(c_token.generation),
            slot_idx=int(c_token.slot_idx),
            payload_size=int(c_token.payload_size),
            service_type=POSIX_SHM_SERVICE_TYPE,
            shape=shape,
            dtype=dtype,
            encoding=encoding,
            timestamp_ns=timestamp_ns,
        )

    @classmethod
    def from_ros_token(
        cls,
        token_msg: Any,
        *,
        encoding: str = "",
    ) -> PosixShmTokenRef:
        """Convert a ROS ``SharedMemoryToken`` (or duck-typed equivalent) to :class:`PosixShmTokenRef`.

        Parameters
        ----------
        token_msg : Any
            ROS ``redoxi_public_msgs.msg.SharedMemoryToken`` instance or
            compatible duck-typed object.
        encoding : str, default=""
            Optional ROS image encoding string (for example from
            ``frame.metadata.encoding``).

        Returns
        -------
        PosixShmTokenRef
            Validated immutable token reference.

        Raises
        ------
        ValueError
            If ``token_msg`` is not a valid ``"posix_shm"`` token.
        """
        if not is_valid_posix_shm_ros_token(token_msg):
            raise ValueError(
                "Invalid posix_shm SharedMemoryToken: "
                f"service_type={getattr(token_msg, 'service_type', None)!r}, "
                f"region_key={getattr(token_msg, 'region_key', None)!r}, "
                f"object_id={getattr(token_msg, 'object_id', None)!r}, "
                f"object_size={getattr(token_msg, 'object_size', None)!r}"
            )
        object_id = int(token_msg.object_id)
        generation, slot_idx = unpack_object_id(object_id)
        tensor_meta = getattr(token_msg, "tensor_metadata", None)
        raw_shape = getattr(tensor_meta, "shape", ()) if tensor_meta is not None else ()
        shape = tuple(int(dim) for dim in raw_shape)
        dtype = str(getattr(tensor_meta, "dtype", "")) if tensor_meta is not None else ""
        time_created = getattr(token_msg, "time_created", None)
        ts_ns = 0
        if time_created is not None:
            sec = int(getattr(time_created, "sec", 0))
            nanosec = int(getattr(time_created, "nanosec", 0))
            if sec >= 0 and nanosec >= 0:
                ts_ns = sec * 1_000_000_000 + nanosec
        return cls(
            region_key=str(token_msg.region_key),
            object_id=object_id,
            generation=generation,
            slot_idx=slot_idx,
            payload_size=int(token_msg.object_size),
            service_type=POSIX_SHM_SERVICE_TYPE,
            shape=shape,
            dtype=dtype,
            encoding=encoding,
            timestamp_ns=ts_ns,
        )

    def to_ros_token(self, token_msg: Any) -> Any:
        """Populate a ROS ``SharedMemoryToken`` (or duck-typed equivalent) in place.

        Parameters
        ----------
        token_msg : Any
            Mutable ``SharedMemoryToken`` message to overwrite.

        Returns
        -------
        Any
            The populated ``token_msg`` instance.
        """
        token_msg.service_type = self.service_type
        token_msg.region_key = self.region_key
        token_msg.object_id = int(self.object_id)
        token_msg.object_size = int(self.payload_size)
        if hasattr(token_msg, "object_key"):
            token_msg.object_key = ""
        if hasattr(token_msg, "alive_duration_microsec"):
            token_msg.alive_duration_microsec = INVALID_ALIVE_DURATION_MICROSEC
        time_created = getattr(token_msg, "time_created", None)
        if time_created is not None:
            time_created.sec = int(self.timestamp_ns // 1_000_000_000)
            time_created.nanosec = int(self.timestamp_ns % 1_000_000_000)
        tensor_meta = getattr(token_msg, "tensor_metadata", None)
        if tensor_meta is not None:
            tensor_meta.shape = [int(dim) for dim in self.shape]
            tensor_meta.dtype = self.dtype
        return token_msg


_LIB_CACHE_LOCK = threading.Lock()
_LIB_CACHE: dict[str, ctypes.CDLL] = {}


def _configure_c_signatures(lib: ctypes.CDLL) -> None:
    """Bind exact ``argtypes`` and ``restype`` signatures on ``libredoxi_shm_c.so``."""
    lib.rdx_shm_abi_version.argtypes = []
    lib.rdx_shm_abi_version.restype = ctypes.c_uint32

    lib.rdx_shm_status_str.argtypes = [ctypes.c_int32]
    lib.rdx_shm_status_str.restype = ctypes.c_char_p

    lib.rdx_shm_pack_object_id.argtypes = [ctypes.c_uint64, ctypes.c_uint32]
    lib.rdx_shm_pack_object_id.restype = ctypes.c_int64

    lib.rdx_shm_unpack_object_id.argtypes = [
        ctypes.c_int64,
        ctypes.POINTER(ctypes.c_uint64),
        ctypes.POINTER(ctypes.c_uint32),
    ]
    lib.rdx_shm_unpack_object_id.restype = ctypes.c_int32

    lib.rdx_shm_sweep_orphans.argtypes = []
    lib.rdx_shm_sweep_orphans.restype = ctypes.c_uint64

    lib.rdx_shm_producer_create.argtypes = [
        ctypes.POINTER(ProducerConfig),
        ctypes.POINTER(ctypes.c_void_p),
    ]
    lib.rdx_shm_producer_create.restype = ctypes.c_int32

    lib.rdx_shm_producer_destroy.argtypes = [ctypes.c_void_p]
    lib.rdx_shm_producer_destroy.restype = None

    lib.rdx_shm_producer_put.argtypes = [
        ctypes.c_void_p,
        ctypes.c_void_p,
        ctypes.c_uint64,
        ctypes.POINTER(SlotMeta),
        ctypes.POINTER(CShmToken),
    ]
    lib.rdx_shm_producer_put.restype = ctypes.c_int32

    lib.rdx_shm_producer_release.argtypes = [
        ctypes.c_void_p,
        ctypes.c_char_p,
        ctypes.c_int64,
    ]
    lib.rdx_shm_producer_release.restype = ctypes.c_int32

    lib.rdx_shm_producer_reclaim_dead_leases.argtypes = [ctypes.c_void_p]
    lib.rdx_shm_producer_reclaim_dead_leases.restype = ctypes.c_uint64

    lib.rdx_shm_producer_get_stats.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ProducerStats),
    ]
    lib.rdx_shm_producer_get_stats.restype = ctypes.c_int32

    lib.rdx_shm_producer_get_slot_refcount.argtypes = [
        ctypes.c_void_p,
        ctypes.c_char_p,
        ctypes.c_int64,
        ctypes.POINTER(ctypes.c_uint32),
    ]
    lib.rdx_shm_producer_get_slot_refcount.restype = ctypes.c_int32

    lib.rdx_shm_consumer_create.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
    lib.rdx_shm_consumer_create.restype = ctypes.c_int32

    lib.rdx_shm_consumer_destroy.argtypes = [ctypes.c_void_p]
    lib.rdx_shm_consumer_destroy.restype = None

    lib.rdx_shm_consumer_acquire.argtypes = [
        ctypes.c_void_p,
        ctypes.c_char_p,
        ctypes.c_int64,
        ctypes.POINTER(LeaseView),
    ]
    lib.rdx_shm_consumer_acquire.restype = ctypes.c_int32

    lib.rdx_shm_consumer_release.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
    lib.rdx_shm_consumer_release.restype = ctypes.c_int32

    lib.rdx_shm_consumer_is_live.argtypes = [
        ctypes.c_void_p,
        ctypes.c_char_p,
        ctypes.c_int64,
    ]
    lib.rdx_shm_consumer_is_live.restype = ctypes.c_int32

    lib.rdx_shm_consumer_topic_try_read.argtypes = [
        ctypes.c_void_p,
        ctypes.c_char_p,
        ctypes.c_int64,
        ctypes.c_void_p,
        ctypes.c_uint64,
        ctypes.POINTER(ctypes.c_uint64),
        ctypes.POINTER(SlotMeta),
    ]
    lib.rdx_shm_consumer_topic_try_read.restype = ctypes.c_int32

    lib.rdx_shm_consumer_prune_dead_regions.argtypes = [ctypes.c_void_p]
    lib.rdx_shm_consumer_prune_dead_regions.restype = ctypes.c_size_t

    lib.rdx_shm_consumer_cached_region_count.argtypes = [ctypes.c_void_p]
    lib.rdx_shm_consumer_cached_region_count.restype = ctypes.c_size_t


def _candidate_library_paths() -> list[str]:
    """Build ordered search candidates for locating ``libredoxi_shm_c.so``."""
    candidates: list[str] = []
    lib_name = "libredoxi_shm_c.so"

    for env_var in ("LD_LIBRARY_PATH", "AMENT_PREFIX_PATH"):
        raw = os.environ.get(env_var, "")
        for part in raw.split(os.pathsep):
            entry = part.strip()
            if not entry:
                continue
            p = Path(entry)
            if env_var == "LD_LIBRARY_PATH":
                cand = p / lib_name
                if cand.is_file():
                    candidates.append(str(cand))
            else:
                for sub in ("lib", "lib64"):
                    cand = p / sub / lib_name
                    if cand.is_file():
                        candidates.append(str(cand))

    # Relative ROS install tree fallback: .../install/redoxi_shared_memory/lib/libredoxi_shm_c.so.
    here = Path(__file__).resolve()
    for parent in here.parents:
        cand = parent / "redoxi_shared_memory" / "lib" / lib_name
        if cand.is_file():
            candidates.append(str(cand))
            break

    found = ctypes.util.find_library("redoxi_shm_c")
    if found:
        candidates.append(found)
    candidates.append(lib_name)

    deduped: list[str] = []
    seen: set[str] = set()
    for item in candidates:
        if item not in seen:
            seen.add(item)
            deduped.append(item)
    return deduped


def load_shm_c_library(lib_path: str | Path | None = None) -> ctypes.CDLL:
    """Load ``libredoxi_shm_c.so``, configure ctypes signatures, and verify ABI v1.

    Parameters
    ----------
    lib_path : str | Path | None, default=None
        Explicit path to ``libredoxi_shm_c.so``. When omitted, checks
        ``RDX_SHM_C_LIB_PATH``, ``LD_LIBRARY_PATH``, ``AMENT_PREFIX_PATH``,
        and standard dynamic linker search paths.

    Returns
    -------
    ctypes.CDLL
        Loaded shared library handle with validated ABI version ``1``.

    Raises
    ------
    PosixShmAbiError
        If the loaded library reports an ABI version other than ``1``.
    OSError
        If ``libredoxi_shm_c.so`` cannot be located or loaded.
    """
    explicit: str | None = None
    if lib_path is not None:
        explicit = str(Path(lib_path).resolve())
    else:
        env_path = os.environ.get("RDX_SHM_C_LIB_PATH", "").strip()
        if env_path:
            explicit = str(Path(env_path).resolve())

    cache_key = explicit if explicit is not None else "__default__"
    with _LIB_CACHE_LOCK:
        cached = _LIB_CACHE.get(cache_key)
        if cached is not None:
            return cached

        lib: ctypes.CDLL | None = None
        last_err: OSError | None = None
        if explicit is not None:
            lib = ctypes.CDLL(explicit)
        else:
            for candidate in _candidate_library_paths():
                try:
                    lib = ctypes.CDLL(candidate)
                    break
                except OSError as exc:
                    last_err = exc
            if lib is None:
                raise OSError(
                    "Unable to locate libredoxi_shm_c.so; set RDX_SHM_C_LIB_PATH "
                    "or source the ROS workspace setup.bash"
                ) from last_err

        lib.rdx_shm_abi_version.argtypes = []
        lib.rdx_shm_abi_version.restype = ctypes.c_uint32
        abi_version = int(lib.rdx_shm_abi_version())
        if abi_version != EXPECTED_ABI_VERSION:
            raise PosixShmAbiError(
                f"Incompatible libredoxi_shm_c ABI version: expected "
                f"{EXPECTED_ABI_VERSION}, got {abi_version}"
            )
        _configure_c_signatures(lib)
        _LIB_CACHE[cache_key] = lib
        return lib


def _status_to_enum(raw_status: int) -> ShmStatus | None:
    """Convert raw C integer status code to :class:`ShmStatus` when known."""
    try:
        return ShmStatus(raw_status)
    except ValueError:
        return None


def _raise_for_status(raw_status: int, lib: ctypes.CDLL, context: str) -> None:
    """Raise a typed :class:`PosixShmError` subclass when ``raw_status != 0``."""
    if raw_status == ShmStatus.OK:
        return
    status_enum = _status_to_enum(raw_status)
    raw_desc = lib.rdx_shm_status_str(raw_status)
    desc = raw_desc.decode("utf-8", errors="replace") if raw_desc else str(raw_status)
    msg = f"{context} failed with status {raw_status} ({desc})"
    if status_enum == ShmStatus.ERR_NO_SPACE:
        raise PosixShmNoSpaceError(msg, status=status_enum)
    if status_enum == ShmStatus.ERR_SLAB_FULL:
        raise PosixShmSlabFullError(msg, status=status_enum)
    if status_enum == ShmStatus.ERR_EXPIRED:
        raise PosixShmExpiredError(msg, status=status_enum)
    if status_enum == ShmStatus.ERR_NOT_FOUND:
        raise PosixShmNotFoundError(msg, status=status_enum)
    if status_enum == ShmStatus.ERR_TORN:
        raise PosixShmTornReadError(msg, status=status_enum)
    raise PosixShmError(msg, status=status_enum)


def sweep_orphans(*, lib_path: str | Path | None = None) -> int:
    """Sweep stale ``/dev/shm/rdx_*`` files owned by dead or zombie PIDs.

    Parameters
    ----------
    lib_path : str | Path | None, default=None
        Optional explicit path to ``libredoxi_shm_c.so``.

    Returns
    -------
    int
        Number of orphaned shared-memory files unlinked.
    """
    lib = load_shm_c_library(lib_path)
    return int(lib.rdx_shm_sweep_orphans())


def _resolve_array_layout(
    *,
    payload_size: int,
    meta: SlotMetaSnapshot,
    shape_override: tuple[int, ...] | None = None,
    dtype_override: npt.DTypeLike | None = None,
) -> tuple[np.dtype[Any], tuple[int, ...], tuple[int, ...] | None]:
    """Compute target NumPy ``dtype``, ``shape``, and optional custom ``strides``."""
    if dtype_override is not None:
        np_dtype: np.dtype[Any] = np.dtype(dtype_override)
    elif meta.dtype:
        np_dtype = np.dtype(meta.dtype)
    else:
        inferred = cv_type_to_numpy_dtype(meta.cv_type)
        np_dtype = inferred if inferred is not None else np.dtype(np.uint8)

    itemsize = int(np_dtype.itemsize)
    if shape_override is not None:
        return np_dtype, shape_override, None

    if meta.rows > 0 and meta.cols > 0:
        channels = meta.channels if meta.channels > 0 else 1
        target_shape: tuple[int, ...] = (
            (meta.rows, meta.cols, channels)
            if channels > 1
            else (meta.rows, meta.cols)
        )
        packed_row_bytes = meta.cols * channels * itemsize
        if meta.row_stride > packed_row_bytes:
            strides: tuple[int, ...] = (
                (meta.row_stride, channels * itemsize, itemsize)
                if channels > 1
                else (meta.row_stride, itemsize)
            )
            return np_dtype, target_shape, strides
        required_bytes = meta.rows * packed_row_bytes
        if required_bytes <= payload_size:
            return np_dtype, target_shape, None

    count = payload_size // itemsize if itemsize > 0 else 0
    return np_dtype, (count,), None


def _coerce_region_and_object_id(
    token: PosixShmTokenRef | tuple[str, int] | Any,
) -> tuple[str, int, int]:
    """Extract ``(region_key, object_id, payload_size_hint)`` from supported token types."""
    if isinstance(token, PosixShmTokenRef):
        return token.region_key, token.object_id, token.payload_size
    if isinstance(token, tuple) and len(token) == 2:
        region_key, object_id = token
        return str(region_key), int(object_id), 0
    ref = PosixShmTokenRef.from_ros_token(token)
    return ref.region_key, ref.object_id, ref.payload_size


@final
class PosixShmLease:
    """Context-managed consumer lease providing a zero-copy read-only NumPy view.

    The underlying shared-memory slot generation and consumer ``mmap`` stay
    pinned for the entire lifetime of this lease. Exiting the ``with`` block
    (or calling :meth:`release`) deterministically decrements the cross-process
    slot refcount, clears the caller PID entry, and invalidates further payload
    access on this lease object.

    Notes
    -----
    Any NumPy array returned by :meth:`as_numpy` directly aliases the
    ``PROT_READ`` shared-memory mapping with zero copies and MUST NOT be read
    after the lease is released. Copy with ``np.array(arr, copy=True)`` if data
    must outlive the ``with`` block.
    """

    def __init__(
        self,
        consumer: PosixShmConsumer,
        lib: ctypes.CDLL,
        view: LeaseView,
    ) -> None:
        self._consumer: PosixShmConsumer | None = consumer
        self._lib = lib
        self._lease_ptr: int | None = int(view.lease) if view.lease else None
        self._payload_addr: int = int(view.payload) if view.payload else 0
        self._payload_size: int = int(view.payload_size)
        self._generation: int = int(view.generation)
        self._slot_idx: int = int(view.slot_idx)
        self._region_key: str = (
            bytes(view.region_key).split(b"\x00", 1)[0].decode("utf-8", errors="replace")
        )
        self._object_id: int = pack_object_id(self._generation, self._slot_idx)
        self._meta: SlotMetaSnapshot = SlotMetaSnapshot.from_c_struct(view.meta)
        self._released: bool = False
        self._lock = threading.Lock()

    @property
    def region_key(self) -> str:
        """Canonical POSIX SHM region key owning this slot."""
        return self._region_key

    @property
    def object_id(self) -> int:
        """Packed positive ``object_id`` for this slot generation."""
        return self._object_id

    @property
    def generation(self) -> int:
        """Monotonic slot generation pinned by this lease."""
        return self._generation

    @property
    def slot_idx(self) -> int:
        """Zero-based slot index pinned by this lease."""
        return self._slot_idx

    @property
    def payload_size(self) -> int:
        """Valid payload byte count stored in this slot."""
        return self._payload_size

    @property
    def meta(self) -> SlotMetaSnapshot:
        """Immutable metadata snapshot captured when this lease was acquired."""
        return self._meta

    @property
    def token_ref(self) -> PosixShmTokenRef:
        """Immutable :class:`PosixShmTokenRef` addressing this leased slot."""
        shape: tuple[int, ...] = ()
        if self._meta.rows > 0 and self._meta.cols > 0 and self._meta.channels > 0:
            shape = (self._meta.rows, self._meta.cols, self._meta.channels)
        return PosixShmTokenRef(
            region_key=self._region_key,
            object_id=self._object_id,
            generation=self._generation,
            slot_idx=self._slot_idx,
            payload_size=self._payload_size,
            service_type=POSIX_SHM_SERVICE_TYPE,
            shape=shape,
            dtype=self._meta.dtype,
            encoding=self._meta.encoding,
            timestamp_ns=self._meta.timestamp_ns,
        )

    @property
    def is_released(self) -> bool:
        """Return ``True`` once this lease has been released."""
        return self._released

    @property
    def payload_address(self) -> int:
        """Return the ``PROT_READ`` virtual memory address of the payload bytes.

        Raises
        ------
        RuntimeError
            If this lease has already been released.
        """
        if self._released:
            raise RuntimeError("Cannot access payload_address on a released PosixShmLease")
        return self._payload_addr

    def as_numpy(
        self,
        *,
        shape: tuple[int, ...] | None = None,
        dtype: npt.DTypeLike | None = None,
    ) -> np.ndarray[Any, Any]:
        """Return a zero-copy, read-only NumPy view directly over the ``PROT_READ`` mapping.

        Parameters
        ----------
        shape : tuple[int, ...] | None, default=None
            Optional explicit array shape overriding slot metadata dimensions.
        dtype : numpy.typing.DTypeLike | None, default=None
            Optional explicit NumPy dtype overriding slot metadata dtype.

        Returns
        -------
        numpy.ndarray
            Zero-copy NumPy array view with ``array.flags.writeable == False``.

        Raises
        ------
        RuntimeError
            If this lease has already been released.
        ValueError
            If an explicit ``shape``/``dtype`` exceeds ``payload_size``.
        """
        if self._released:
            raise RuntimeError("Cannot call as_numpy() on a released PosixShmLease")

        np_dtype, target_shape, custom_strides = _resolve_array_layout(
            payload_size=self._payload_size,
            meta=self._meta,
            shape_override=shape,
            dtype_override=dtype,
        )
        if self._payload_size == 0:
            empty_arr: np.ndarray[Any, Any] = np.empty(target_shape, dtype=np_dtype)
            empty_arr.flags.writeable = False
            return empty_arr

        if self._payload_addr == 0:
            raise RuntimeError("PosixShmLease has null payload address for non-empty payload")

        buf_type = ctypes.c_uint8 * self._payload_size
        raw_buf = memoryview(buf_type.from_address(self._payload_addr))
        if custom_strides is not None:
            view_arr: np.ndarray[Any, Any] = np.ndarray(
                shape=target_shape,
                dtype=np_dtype,
                buffer=raw_buf,
                strides=custom_strides,
            )
        else:
            elem_count = 1
            for dim in target_shape:
                elem_count *= dim
            required_bytes = elem_count * int(np_dtype.itemsize)
            if required_bytes > self._payload_size:
                raise ValueError(
                    f"Requested array shape {target_shape} ({np_dtype}) requires "
                    f"{required_bytes} bytes, exceeding slot payload_size {self._payload_size}"
                )
            flat_arr: np.ndarray[Any, Any] = np.frombuffer(
                raw_buf, dtype=np_dtype, count=elem_count
            )
            view_arr = flat_arr.reshape(target_shape)
        view_arr.flags.writeable = False
        return view_arr

    def to_bytes(self) -> bytes:
        """Copy the leased payload into an owned immutable ``bytes`` object.

        Returns
        -------
        bytes
            Copied payload bytes safe to retain after lease release.

        Raises
        ------
        RuntimeError
            If this lease has already been released.
        """
        if self._released:
            raise RuntimeError("Cannot call to_bytes() on a released PosixShmLease")
        if self._payload_size == 0:
            return b""
        return ctypes.string_at(self._payload_addr, self._payload_size)

    def release(self) -> None:
        """Release the underlying consumer lease idempotently."""
        with self._lock:
            if self._released:
                return
            self._released = True
            lease_ptr = self._lease_ptr
            consumer = self._consumer
            self._lease_ptr = None
            self._consumer = None
            if lease_ptr and consumer is not None:
                consumer._release_raw_lease(lease_ptr)

    def __enter__(self) -> PosixShmLease:
        if self._released:
            raise RuntimeError("Cannot re-enter a released PosixShmLease")
        return self

    def __exit__(
        self,
        _exc_type: type[BaseException] | None,
        _exc_val: BaseException | None,
        _exc_tb: TracebackType | None,
    ) -> None:
        self.release()

    def __del__(self) -> None:
        with contextlib.suppress(RuntimeError, OSError, AttributeError):
            self.release()


@final
class PosixShmProducer:
    """Single-writer POSIX shared-memory producer managing ``/dev/shm/rdx_*`` slabs.

    Parameters
    ----------
    node_name : str, default="py_node"
        Logical node/process name sanitized into ``/dev/shm/rdx_<node>_<pid>_<gen>``.
    slot_count : int, default=0
        Slots per slab (``0`` uses ``RDX_SHM_SLOT_COUNT`` or default ``24``;
        explicit values must lie in ``[2, 1024]``).
    initial_slot_capacity : int, default=0
        Optional initial per-slot capacity in bytes (``0`` defers slab creation
        until the first publish).
    sweep_orphans_on_start : bool, default=True
        When ``True``, sweep stale dead-PID ``/dev/shm/rdx_*`` files at startup.
    lib_path : str | Path | None, default=None
        Optional explicit path to ``libredoxi_shm_c.so``.
    """

    def __init__(
        self,
        node_name: str = "py_node",
        *,
        slot_count: int = 0,
        initial_slot_capacity: int = 0,
        sweep_orphans_on_start: bool = True,
        lib_path: str | Path | None = None,
    ) -> None:
        if slot_count != 0 and not (MIN_SLOT_COUNT <= slot_count <= MAX_SLOT_COUNT):
            raise ValueError(
                f"slot_count must be 0 or in [{MIN_SLOT_COUNT}, {MAX_SLOT_COUNT}], got {slot_count}"
            )
        if initial_slot_capacity < 0:
            raise ValueError(
                f"initial_slot_capacity must be >= 0, got {initial_slot_capacity}"
            )
        self._lib = load_shm_c_library(lib_path)
        self._handle: int | None = None
        self._lock = threading.Lock()

        node_bytes = node_name.encode("utf-8") if node_name else b"py_node"
        cfg = ProducerConfig(
            node_name=node_bytes,
            slot_count=int(slot_count),
            flags=0 if sweep_orphans_on_start else PRODUCER_FLAG_NO_ORPHAN_SWEEP,
            initial_slot_capacity=int(initial_slot_capacity),
        )
        out_ptr = ctypes.c_void_p()
        rc = int(self._lib.rdx_shm_producer_create(ctypes.byref(cfg), ctypes.byref(out_ptr)))
        _raise_for_status(rc, self._lib, "rdx_shm_producer_create")
        self._handle = int(out_ptr.value) if out_ptr.value else None

    @property
    def is_closed(self) -> bool:
        """Return ``True`` if this producer has been closed and unlinked."""
        return self._handle is None

    def _require_handle(self) -> int:
        handle = self._handle
        if handle is None:
            raise RuntimeError("PosixShmProducer is closed")
        return handle

    def put_bytes(
        self,
        data: bytes | bytearray | memoryview,
        *,
        rows: int = 0,
        cols: int = 0,
        channels: int = 0,
        cv_type: int = -1,
        row_stride: int = 0,
        encoding: str = "",
        dtype: str = "",
    ) -> PosixShmTokenRef:
        """Publish raw bytes into an LRU free slab slot with initial ``refcount == 1``.

        Caller owns the initial producer lease and must release it via
        :meth:`release` once downstream handoff completes.

        Parameters
        ----------
        data : bytes | bytearray | memoryview
            Contiguous byte payload to write into shared memory.
        rows : int, default=0
            Optional image/tensor height in rows.
        cols : int, default=0
            Optional image/tensor width in columns.
        channels : int, default=0
            Optional channel count.
        cv_type : int, default=-1
            Optional OpenCV matrix type constant.
        row_stride : int, default=0
            Optional row stride in bytes.
        encoding : str, default=""
            Optional ROS image encoding string.
        dtype : str, default=""
            Optional NumPy dtype string.

        Returns
        -------
        PosixShmTokenRef
            Token reference addressing the newly published slot generation.
        """
        handle = self._require_handle()
        view = memoryview(data)
        if not view.c_contiguous:
            view = memoryview(bytes(data))
        nbytes = int(view.nbytes)
        if nbytes > 0:
            raw_bytes = bytes(view) if isinstance(data, memoryview) else data
            buf = (ctypes.c_uint8 * nbytes).from_buffer_copy(raw_bytes)
            src_ptr: ctypes.c_void_p = ctypes.cast(buf, ctypes.c_void_p)
        else:
            src_ptr = ctypes.c_void_p(0)

        meta = SlotMeta(
            payload_size=nbytes,
            timestamp_ns=time.time_ns(),
            rows=int(rows),
            cols=int(cols),
            channels=int(channels),
            cv_type=int(cv_type),
            row_stride=int(row_stride),
            encoding=encoding.encode("utf-8")[: ENCODING_MAX - 1],
            dtype=dtype.encode("utf-8")[: DTYPE_MAX - 1],
        )
        c_token = CShmToken()
        rc = int(
            self._lib.rdx_shm_producer_put(
                ctypes.c_void_p(handle),
                src_ptr,
                ctypes.c_uint64(nbytes),
                ctypes.byref(meta),
                ctypes.byref(c_token),
            )
        )
        _raise_for_status(rc, self._lib, "rdx_shm_producer_put")
        meta_snap = SlotMetaSnapshot.from_c_struct(meta)
        return PosixShmTokenRef.from_c_token(c_token, meta_snap)

    def put_array(
        self,
        array: npt.NDArray[Any],
        *,
        encoding: str = "",
    ) -> PosixShmTokenRef:
        """Publish a NumPy image or tensor array into the producer's POSIX SHM slab.

        Writes directly from the array's backing pointer when already
        C-contiguous (avoiding intermediate Python byte copies) and records
        dimensions, OpenCV ``cv_type``, ROS ``encoding``, and NumPy ``dtype``
        so C++ ``FrameMediator`` consumers can resolve the slot zero-copy.

        Parameters
        ----------
        array : numpy.ndarray
            NumPy array to publish (1D, 2D ``(H, W)``, or 3D ``(H, W, C)``).
        encoding : str, default=""
            Optional ROS image encoding string (inferred automatically for
            standard ``uint8``/``uint16``/``float32`` layouts when omitted).

        Returns
        -------
        PosixShmTokenRef
            Token reference addressing the published slot (initial ``refcount == 1``).
        """
        handle = self._require_handle()
        arr: np.ndarray[Any, Any] = np.ascontiguousarray(array)
        nbytes = int(arr.nbytes)
        dtype_name = str(arr.dtype.name)

        if arr.ndim == 3:
            rows, cols, channels = int(arr.shape[0]), int(arr.shape[1]), int(arr.shape[2])
        elif arr.ndim == 2:
            rows, cols, channels = int(arr.shape[0]), int(arr.shape[1]), 1
        else:
            rows, cols, channels = 0, 0, 0

        cv_type = numpy_dtype_to_cv_type(arr.dtype, channels) if channels > 0 else -1
        row_stride = (
            cols * channels * int(arr.dtype.itemsize)
            if rows > 0 and cols > 0 and channels > 0
            else 0
        )
        eff_encoding = encoding or _infer_default_encoding(dtype_name, channels)

        meta = SlotMeta(
            payload_size=nbytes,
            timestamp_ns=time.time_ns(),
            rows=rows,
            cols=cols,
            channels=channels,
            cv_type=cv_type,
            row_stride=row_stride,
            encoding=eff_encoding.encode("utf-8")[: ENCODING_MAX - 1],
            dtype=dtype_name.encode("utf-8")[: DTYPE_MAX - 1],
        )
        c_token = CShmToken()
        src_ptr = ctypes.c_void_p(int(arr.ctypes.data)) if nbytes > 0 else ctypes.c_void_p(0)
        rc = int(
            self._lib.rdx_shm_producer_put(
                ctypes.c_void_p(handle),
                src_ptr,
                ctypes.c_uint64(nbytes),
                ctypes.byref(meta),
                ctypes.byref(c_token),
            )
        )
        _raise_for_status(rc, self._lib, "rdx_shm_producer_put")
        meta_snap = SlotMetaSnapshot.from_c_struct(meta)
        return PosixShmTokenRef.from_c_token(c_token, meta_snap)

    def release(self, token: PosixShmTokenRef | tuple[str, int] | Any) -> None:
        """Release the producer-PID lease on a previously published slot generation.

        Parameters
        ----------
        token : PosixShmTokenRef | tuple[str, int] | Any
            Token reference, ``(region_key, object_id)`` pair, or ROS
            ``SharedMemoryToken`` identifying the published slot.
        """
        handle = self._handle
        if handle is None:
            return
        region_key, object_id, _ = _coerce_region_and_object_id(token)
        rc = int(
            self._lib.rdx_shm_producer_release(
                ctypes.c_void_p(handle),
                region_key.encode("utf-8"),
                ctypes.c_int64(object_id),
            )
        )
        _raise_for_status(rc, self._lib, "rdx_shm_producer_release")

    def reclaim_dead_leases(self) -> int:
        """Reclaim slot leases abandoned by dead or zombie consumer PIDs.

        Returns
        -------
        int
            Total abandoned lease refcounts reclaimed across active and retired slabs.
        """
        handle = self._require_handle()
        return int(self._lib.rdx_shm_producer_reclaim_dead_leases(ctypes.c_void_p(handle)))

    def get_stats(self) -> ProducerStatsSnapshot:
        """Capture current diagnostic statistics and active slab metadata.

        Returns
        -------
        ProducerStatsSnapshot
            Immutable snapshot of active slab properties and counters.
        """
        handle = self._require_handle()
        c_stats = ProducerStats()
        rc = int(
            self._lib.rdx_shm_producer_get_stats(
                ctypes.c_void_p(handle), ctypes.byref(c_stats)
            )
        )
        _raise_for_status(rc, self._lib, "rdx_shm_producer_get_stats")
        return ProducerStatsSnapshot.from_c_struct(c_stats)

    def get_slot_refcount(self, token: PosixShmTokenRef | tuple[str, int] | Any) -> int:
        """Inspect the current atomic reference count of a published slot generation.

        Parameters
        ----------
        token : PosixShmTokenRef | tuple[str, int] | Any
            Token reference, ``(region_key, object_id)`` pair, or ROS token.

        Returns
        -------
        int
            Current slot reference count (``0`` if released or recycled).
        """
        handle = self._require_handle()
        region_key, object_id, _ = _coerce_region_and_object_id(token)
        out_rc = ctypes.c_uint32(0)
        rc = int(
            self._lib.rdx_shm_producer_get_slot_refcount(
                ctypes.c_void_p(handle),
                region_key.encode("utf-8"),
                ctypes.c_int64(object_id),
                ctypes.byref(out_rc),
            )
        )
        _raise_for_status(rc, self._lib, "rdx_shm_producer_get_slot_refcount")
        return int(out_rc.value)

    def close(self) -> None:
        """Mark active/retired slabs retired, unlink them from ``/dev/shm``, and destroy the producer."""
        with self._lock:
            handle = self._handle
            if handle is None:
                return
            self._handle = None
            self._lib.rdx_shm_producer_destroy(ctypes.c_void_p(handle))

    def __enter__(self) -> PosixShmProducer:
        self._require_handle()
        return self

    def __exit__(
        self,
        _exc_type: type[BaseException] | None,
        _exc_val: BaseException | None,
        _exc_tb: TracebackType | None,
    ) -> None:
        self.close()

    def __del__(self) -> None:
        with contextlib.suppress(RuntimeError, OSError, AttributeError):
            self.close()


@final
class PosixShmConsumer:
    """Thread-safe multi-region POSIX SHM consumer with split-permission ``PROT_READ`` cache.

    Parameters
    ----------
    lib_path : str | Path | None, default=None
        Optional explicit path to ``libredoxi_shm_c.so``.
    """

    def __init__(self, *, lib_path: str | Path | None = None) -> None:
        self._lib = load_shm_c_library(lib_path)
        self._handle: int | None = None
        self._lock = threading.Lock()

        out_ptr = ctypes.c_void_p()
        rc = int(self._lib.rdx_shm_consumer_create(ctypes.byref(out_ptr)))
        _raise_for_status(rc, self._lib, "rdx_shm_consumer_create")
        self._handle = int(out_ptr.value) if out_ptr.value else None

    @property
    def is_closed(self) -> bool:
        """Return ``True`` if this consumer has been closed and unmapped."""
        return self._handle is None

    def _require_handle(self) -> int:
        handle = self._handle
        if handle is None:
            raise RuntimeError("PosixShmConsumer is closed")
        return handle

    def _release_raw_lease(self, lease_ptr: int) -> None:
        """Release a raw ``rdx_shm_lease_t*`` handle safely under lock."""
        with self._lock:
            handle = self._handle
            if handle is None or not lease_ptr:
                return
            self._lib.rdx_shm_consumer_release(
                ctypes.c_void_p(handle), ctypes.c_void_p(lease_ptr)
            )

    def acquire(self, token: PosixShmTokenRef | tuple[str, int] | Any) -> PosixShmLease:
        """Acquire a consumer-PID lease on a slot generation and return a :class:`PosixShmLease`.

        Parameters
        ----------
        token : PosixShmTokenRef | tuple[str, int] | Any
            Token reference, ``(region_key, object_id)`` pair, or ROS
            ``SharedMemoryToken``.

        Returns
        -------
        PosixShmLease
            Context-managed lease exposing a zero-copy read-only NumPy view.

        Raises
        ------
        PosixShmExpiredError
            If the slot generation has expired, been recycled, or is being written.
        PosixShmNotFoundError
            If the shared-memory region no longer exists.
        PosixShmError
            For any other C ABI error.
        """
        handle = self._require_handle()
        region_key, object_id, _ = _coerce_region_and_object_id(token)
        view = LeaseView()
        rc = int(
            self._lib.rdx_shm_consumer_acquire(
                ctypes.c_void_p(handle),
                region_key.encode("utf-8"),
                ctypes.c_int64(object_id),
                ctypes.byref(view),
            )
        )
        _raise_for_status(rc, self._lib, "rdx_shm_consumer_acquire")
        return PosixShmLease(self, self._lib, view)

    def is_live(self, token: PosixShmTokenRef | tuple[str, int] | Any) -> bool:
        """Non-mutating check of whether a slot generation is currently live.

        Parameters
        ----------
        token : PosixShmTokenRef | tuple[str, int] | Any
            Token reference, ``(region_key, object_id)`` pair, or ROS token.

        Returns
        -------
        bool
            ``True`` if the region exists and the exact generation is published
            with ``refcount > 0``, ``False`` otherwise.
        """
        handle = self._require_handle()
        region_key, object_id, _ = _coerce_region_and_object_id(token)
        live = int(
            self._lib.rdx_shm_consumer_is_live(
                ctypes.c_void_p(handle),
                region_key.encode("utf-8"),
                ctypes.c_int64(object_id),
            )
        )
        return live == 1

    def topic_try_read_with_status(
        self,
        token: PosixShmTokenRef | tuple[str, int] | Any,
    ) -> tuple[ShmStatus, np.ndarray[Any, Any] | None, SlotMetaSnapshot | None]:
        """Perform a lock-free generation-checked topic read returning explicit status.

        Never mutates slot reference counts or PID lease tables.

        Parameters
        ----------
        token : PosixShmTokenRef | tuple[str, int] | Any
            Token reference, ``(region_key, object_id)`` pair, or ROS token.

        Returns
        -------
        tuple[ShmStatus, numpy.ndarray | None, SlotMetaSnapshot | None]
            ``(status, array, metadata)`` tuple. ``array`` is a copied NumPy
            array when ``status == ShmStatus.OK`` and ``None`` on torn, expired,
            or missing reads.
        """
        handle = self._require_handle()
        region_key, object_id, size_hint = _coerce_region_and_object_id(token)
        region_bytes = region_key.encode("utf-8")
        out_size = ctypes.c_uint64(0)
        c_meta = SlotMeta()

        capacity = max(0, size_hint)
        if capacity == 0:
            probe_rc = int(
                self._lib.rdx_shm_consumer_topic_try_read(
                    ctypes.c_void_p(handle),
                    region_bytes,
                    ctypes.c_int64(object_id),
                    ctypes.c_void_p(0),
                    ctypes.c_uint64(0),
                    ctypes.byref(out_size),
                    ctypes.byref(c_meta),
                )
            )
            if probe_rc == ShmStatus.OK and int(out_size.value) == 0:
                meta_snap = SlotMetaSnapshot.from_c_struct(c_meta)
                np_dtype, shape, _ = _resolve_array_layout(payload_size=0, meta=meta_snap)
                return ShmStatus.OK, np.empty(shape, dtype=np_dtype), meta_snap
            if probe_rc != ShmStatus.ERR_BUF_TOO_SMALL:
                status = _status_to_enum(probe_rc) or ShmStatus.ERR_SYS
                return status, None, None
            capacity = int(out_size.value)

        for _attempt in range(2):
            buf: np.ndarray[Any, Any] = np.empty(max(capacity, 1), dtype=np.uint8)
            buf_ptr = ctypes.c_void_p(int(buf.ctypes.data)) if capacity > 0 else ctypes.c_void_p(0)
            rc = int(
                self._lib.rdx_shm_consumer_topic_try_read(
                    ctypes.c_void_p(handle),
                    region_bytes,
                    ctypes.c_int64(object_id),
                    buf_ptr,
                    ctypes.c_uint64(capacity),
                    ctypes.byref(out_size),
                    ctypes.byref(c_meta),
                )
            )
            if rc == ShmStatus.ERR_BUF_TOO_SMALL and int(out_size.value) > capacity:
                capacity = int(out_size.value)
                continue
            if rc != ShmStatus.OK:
                status = _status_to_enum(rc) or ShmStatus.ERR_SYS
                return status, None, None

            actual_size = int(out_size.value)
            meta_snap = SlotMetaSnapshot.from_c_struct(c_meta)
            np_dtype, shape, custom_strides = _resolve_array_layout(
                payload_size=actual_size,
                meta=meta_snap,
            )
            if actual_size == 0:
                return ShmStatus.OK, np.empty(shape, dtype=np_dtype), meta_snap
            raw_slice = buf[:actual_size]
            if custom_strides is not None:
                arr: np.ndarray[Any, Any] = np.ndarray(
                    shape=shape,
                    dtype=np_dtype,
                    buffer=raw_slice,
                    strides=custom_strides,
                ).copy()
            else:
                elem_count = 1
                for dim in shape:
                    elem_count *= dim
                arr = np.frombuffer(raw_slice, dtype=np_dtype, count=elem_count).reshape(shape)
            return ShmStatus.OK, arr, meta_snap

        return ShmStatus.ERR_BUF_TOO_SMALL, None, None

    def topic_try_read(
        self,
        token: PosixShmTokenRef | tuple[str, int] | Any,
    ) -> np.ndarray[Any, Any] | None:
        """Perform a lock-free generation-checked best-effort topic read.

        Parameters
        ----------
        token : PosixShmTokenRef | tuple[str, int] | Any
            Token reference, ``(region_key, object_id)`` pair, or ROS token.

        Returns
        -------
        numpy.ndarray | None
            Copied NumPy array on a clean un-torn read, or ``None`` if the slot
            was expired, torn by a concurrent write, or missing.
        """
        status, arr, _meta = self.topic_try_read_with_status(token)
        if status != ShmStatus.OK:
            return None
        return arr

    def prune_dead_regions(self) -> int:
        """Evict and ``munmap`` cached regions whose producer exited or retired the slab.

        Returns
        -------
        int
            Number of stale cached regions unmapped.
        """
        handle = self._require_handle()
        return int(self._lib.rdx_shm_consumer_prune_dead_regions(ctypes.c_void_p(handle)))

    def cached_region_count(self) -> int:
        """Return the number of shared-memory regions currently cached by this consumer.

        Returns
        -------
        int
            Count of currently mapped shared-memory regions.
        """
        handle = self._require_handle()
        return int(self._lib.rdx_shm_consumer_cached_region_count(ctypes.c_void_p(handle)))

    def close(self) -> None:
        """Unmap all cached regions and destroy the consumer handle."""
        with self._lock:
            handle = self._handle
            if handle is None:
                return
            self._handle = None
            self._lib.rdx_shm_consumer_destroy(ctypes.c_void_p(handle))

    def __enter__(self) -> PosixShmConsumer:
        self._require_handle()
        return self

    def __exit__(
        self,
        _exc_type: type[BaseException] | None,
        _exc_val: BaseException | None,
        _exc_tb: TracebackType | None,
    ) -> None:
        self.close()

    def __del__(self) -> None:
        with contextlib.suppress(RuntimeError, OSError, AttributeError):
            self.close()
