"""ROS 2 ``rclpy`` action-port and topic helpers for zero-copy POSIX SHM frames.

Provides deterministic lease-transfer helpers mirroring C++
``AsyncActionInputPort``, ``AsyncActionOutputPort``, and
``posix_shm_token_utils.hpp`` without hard import-time dependencies on
``rclpy`` or ``redoxi_public_msgs`` so local unit tests run cleanly without
``/opt/ros``.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from pathlib import Path
from types import TracebackType
from typing import Any, final

import numpy as np
import numpy.typing as npt

from redoxi_common_py.shm.posix_shm import (
    PosixShmConsumer,
    PosixShmError,
    PosixShmLease,
    PosixShmProducer,
    PosixShmTokenRef,
    ShmStatus,
    is_posix_shm_ros_token,
)

__all__ = [
    "AdoptedGoalLeases",
    "PinnedOutgoingGoal",
    "ShmActionInputHelper",
    "ShmActionOutputHelper",
    "ShmTopicReader",
    "decode_ros_image_to_numpy",
    "extract_frames_from_message",
    "frame_has_posix_shm_token",
    "goal_has_posix_shm_tokens",
    "populate_frame_from_token",
]

_ENCODING_TO_DTYPE_CHANNELS: dict[str, tuple[str, int]] = {
    "bgr8": ("uint8", 3),
    "rgb8": ("uint8", 3),
    "mono8": ("uint8", 1),
    "8uc1": ("uint8", 1),
    "8uc3": ("uint8", 3),
    "8uc4": ("uint8", 4),
    "bgra8": ("uint8", 4),
    "rgba8": ("uint8", 4),
    "mono16": ("uint16", 1),
    "16uc1": ("uint16", 1),
    "32fc1": ("float32", 1),
    "32fc3": ("float32", 3),
}


def extract_frames_from_message(msg: Any) -> list[Any]:
    """Extract all ROS ``Frame``-like sub-messages from a frame, bundle, or action goal.

    Supports ``Frame``, ``MultiDeviceFrame``, ``ProcessFrame.Goal``
    (``goal.frame_bundle``), ``ProcessPsgDocument.Goal``
    (``goal.document.frame_bundle``), and goals carrying ``goal.frame``.

    Parameters
    ----------
    msg : Any
        ROS message, action goal, or duck-typed equivalent.

    Returns
    -------
    list[Any]
        Ordered list of discovered ``Frame`` objects.
    """
    if msg is None:
        return []
    if hasattr(msg, "shm_token") and hasattr(msg, "raw_image"):
        return [msg]

    frames: list[Any] = []
    if hasattr(msg, "primary_frame"):
        primary = msg.primary_frame
        if primary is not None:
            frames.append(primary)
        secondary_frames = getattr(msg, "secondary_frames", ())
        if secondary_frames is not None:
            frames.extend(secondary_frames)
        return frames

    if hasattr(msg, "frame_bundle"):
        frames.extend(extract_frames_from_message(msg.frame_bundle))
    document = getattr(msg, "document", None)
    if document is not None and hasattr(document, "frame_bundle"):
        frames.extend(extract_frames_from_message(document.frame_bundle))
    single_frame = getattr(msg, "frame", None)
    if single_frame is not None and hasattr(single_frame, "shm_token"):
        frames.append(single_frame)
    return frames


def frame_has_posix_shm_token(frame: Any) -> bool:
    """Return ``True`` if ``frame.shm_token`` declares ``service_type == "posix_shm"``."""
    return is_posix_shm_ros_token(getattr(frame, "shm_token", None))


def goal_has_posix_shm_tokens(goal: Any) -> bool:
    """Return ``True`` if any frame carried by ``goal`` has a ``"posix_shm"`` token."""
    return any(frame_has_posix_shm_token(frame) for frame in extract_frames_from_message(goal))


def populate_frame_from_token(
    frame: Any,
    token_ref: PosixShmTokenRef,
    *,
    clear_inline: bool = True,
) -> None:
    """Populate ``frame.shm_token`` and compatible metadata from ``token_ref``.

    Parameters
    ----------
    frame : Any
        Mutable ROS ``redoxi_public_msgs.msg.Frame`` or duck-typed equivalent.
    token_ref : PosixShmTokenRef
        Published POSIX shared-memory token reference.
    clear_inline : bool, default=True
        When ``True``, clear ``frame.raw_image.data`` and
        ``frame.encoded_image.data`` so bulk pixels are never serialized over DDS.
    """
    token_ref.to_ros_token(frame.shm_token)
    meta = getattr(frame, "metadata", None)
    if meta is not None:
        if len(token_ref.shape) >= 2:
            if hasattr(meta, "height"):
                meta.height = int(token_ref.shape[0])
            if hasattr(meta, "width"):
                meta.width = int(token_ref.shape[1])
        if token_ref.encoding and hasattr(meta, "encoding"):
            meta.encoding = token_ref.encoding

    if clear_inline:
        raw_image = getattr(frame, "raw_image", None)
        if raw_image is not None:
            if hasattr(raw_image, "data"):
                raw_image.data = b"" if isinstance(raw_image.data, bytes) else []
            if hasattr(raw_image, "height"):
                raw_image.height = 0
            if hasattr(raw_image, "width"):
                raw_image.width = 0
            if hasattr(raw_image, "step"):
                raw_image.step = 0
            if hasattr(raw_image, "encoding"):
                raw_image.encoding = ""
        encoded_image = getattr(frame, "encoded_image", None)
        if encoded_image is not None and hasattr(encoded_image, "data"):
            encoded_image.data = (
                b"" if isinstance(encoded_image.data, bytes) else []
            )


def decode_ros_image_to_numpy(raw_image: Any) -> np.ndarray[Any, Any] | None:
    """Decode an inline ``sensor_msgs/Image``-like object into a read-only NumPy array.

    Parameters
    ----------
    raw_image : Any
        ROS ``sensor_msgs.msg.Image`` or duck-typed object with ``data``,
        ``height``, ``width``, ``encoding``, and optional ``step``.

    Returns
    -------
    numpy.ndarray | None
        Decoded read-only NumPy array, or ``None`` if ``raw_image.data`` is empty.
    """
    if raw_image is None:
        return None
    raw_data = getattr(raw_image, "data", None)
    if raw_data is None or len(raw_data) == 0:
        return None
    height = int(getattr(raw_image, "height", 0))
    width = int(getattr(raw_image, "width", 0))
    encoding = str(getattr(raw_image, "encoding", "")).strip().lower()
    dtype_name, channels = _ENCODING_TO_DTYPE_CHANNELS.get(encoding, ("uint8", 1))
    np_dtype = np.dtype(dtype_name)
    raw_bytes = bytes(raw_data) if not isinstance(raw_data, (bytes, bytearray, memoryview)) else raw_data
    flat: np.ndarray[Any, Any] = np.frombuffer(raw_bytes, dtype=np_dtype).copy()
    arr: np.ndarray[Any, Any]
    if height > 0 and width > 0:
        if channels > 1:
            arr = flat[: height * width * channels].reshape((height, width, channels))
        else:
            arr = flat[: height * width].reshape((height, width))
    else:
        arr = flat
    arr.flags.writeable = False
    return arr


@final
class AdoptedGoalLeases:
    """Context manager owning all consumer-PID leases adopted for one incoming action goal.

    Attributes
    ----------
    leases : tuple[PosixShmLease, ...]
        All unique consumer leases adopted for this goal.
    leases_by_frame_index : dict[int, PosixShmLease]
        Mapping from frame position in ``extract_frames_from_message(goal)``
        to its adopted :class:`PosixShmLease`.
    """

    def __init__(
        self,
        leases: Sequence[PosixShmLease],
        leases_by_frame_index: dict[int, PosixShmLease],
    ) -> None:
        self._leases: tuple[PosixShmLease, ...] = tuple(leases)
        self._leases_by_frame_index: dict[int, PosixShmLease] = dict(
            leases_by_frame_index
        )
        self._released: bool = False

    @property
    def leases(self) -> tuple[PosixShmLease, ...]:
        """Tuple of all adopted :class:`PosixShmLease` handles."""
        return self._leases

    @property
    def leases_by_frame_index(self) -> dict[int, PosixShmLease]:
        """Mapping from frame index to its adopted :class:`PosixShmLease`."""
        return dict(self._leases_by_frame_index)

    @property
    def primary_lease(self) -> PosixShmLease | None:
        """Primary frame's lease (index ``0``), or ``None`` if absent."""
        return self._leases_by_frame_index.get(0)

    @property
    def is_released(self) -> bool:
        """Return ``True`` once all adopted leases have been released."""
        return self._released

    def primary_array(self) -> np.ndarray[Any, Any] | None:
        """Return the zero-copy read-only NumPy view for the primary frame, if leased."""
        lease = self.primary_lease
        if lease is None:
            return None
        return lease.as_numpy()

    def arrays(self) -> list[np.ndarray[Any, Any]]:
        """Return zero-copy read-only NumPy views for all adopted leases in order."""
        return [lease.as_numpy() for lease in self._leases]

    def release(self) -> None:
        """Deterministically release every adopted lease in reverse order (idempotent)."""
        if self._released:
            return
        self._released = True
        for lease in reversed(self._leases):
            lease.release()

    def __len__(self) -> int:
        return len(self._leases)

    def __enter__(self) -> AdoptedGoalLeases:
        if self._released:
            raise RuntimeError("Cannot re-enter released AdoptedGoalLeases")
        return self

    def __exit__(
        self,
        _exc_type: type[BaseException] | None,
        _exc_val: BaseException | None,
        _exc_tb: TracebackType | None,
    ) -> None:
        self.release()


@final
class ShmActionInputHelper:
    """``rclpy`` action-server helper adopting and releasing ``"posix_shm"`` goal leases.

    Parameters
    ----------
    consumer : PosixShmConsumer | None, default=None
        Optional externally managed :class:`PosixShmConsumer`. When omitted,
        this helper creates and owns a dedicated consumer.
    lib_path : str | Path | None, default=None
        Optional explicit path to ``libredoxi_shm_c.so`` when creating a
        default consumer.
    """

    def __init__(
        self,
        *,
        consumer: PosixShmConsumer | None = None,
        lib_path: str | Path | None = None,
    ) -> None:
        self._owns_consumer = consumer is None
        self._consumer = (
            consumer if consumer is not None else PosixShmConsumer(lib_path=lib_path)
        )

    @property
    def consumer(self) -> PosixShmConsumer:
        """Underlying :class:`PosixShmConsumer` used for lease acquisition."""
        return self._consumer

    def adopt_goal(self, goal: Any) -> AdoptedGoalLeases:
        """Transactionally adopt independent consumer-PID leases for all ``"posix_shm"`` tokens in ``goal``.

        If any frame in ``goal`` carries a ``"posix_shm"`` token that fails
        acquisition (expired, missing, or corrupt), any leases acquired earlier
        in the same call are rolled back immediately before re-raising.

        Parameters
        ----------
        goal : Any
            Incoming ROS 2 action goal (or frame/bundle message).

        Returns
        -------
        AdoptedGoalLeases
            Context manager holding all adopted leases.

        Raises
        ------
        PosixShmError
            If any ``"posix_shm"`` token in ``goal`` cannot be leased.
        ValueError
            If any ``"posix_shm"`` token in ``goal`` is syntactically invalid.
        """
        frames = extract_frames_from_message(goal)
        acquired: list[PosixShmLease] = []
        by_key: dict[tuple[str, int], PosixShmLease] = {}
        by_index: dict[int, PosixShmLease] = {}

        try:
            for idx, frame in enumerate(frames):
                if not frame_has_posix_shm_token(frame):
                    continue
                encoding = str(
                    getattr(getattr(frame, "metadata", None), "encoding", "")
                )
                ref = PosixShmTokenRef.from_ros_token(
                    frame.shm_token, encoding=encoding
                )
                key = (ref.region_key, ref.object_id)
                existing = by_key.get(key)
                if existing is not None:
                    by_index[idx] = existing
                    continue
                lease = self._consumer.acquire(ref)
                acquired.append(lease)
                by_key[key] = lease
                by_index[idx] = lease
        except Exception:
            for lease in reversed(acquired):
                lease.release()
            raise

        return AdoptedGoalLeases(acquired, by_index)

    def try_adopt_goal(self, goal: Any) -> AdoptedGoalLeases | None:
        """Like :meth:`adopt_goal`, returning ``None`` on adoption failure.

        Convenient inside an ``rclpy`` action server's ``goal_callback`` to
        decide between ``GoalResponse.ACCEPT`` and ``GoalResponse.REJECT``.

        Parameters
        ----------
        goal : Any
            Incoming ROS 2 action goal.

        Returns
        -------
        AdoptedGoalLeases | None
            Adopted lease container on success, or ``None`` if any
            ``"posix_shm"`` token failed adoption.
        """
        try:
            return self.adopt_goal(goal)
        except (PosixShmError, ValueError):
            return None

    def decode_frame(
        self, frame: Any
    ) -> tuple[np.ndarray[Any, Any] | None, PosixShmLease | None]:
        """Resolve one frame to a read-only NumPy array from SHM or inline ``raw_image``.

        Parameters
        ----------
        frame : Any
            ROS ``Frame`` message or duck-typed equivalent.

        Returns
        -------
        tuple[numpy.ndarray | None, PosixShmLease | None]
            ``(array, lease)`` pair. When ``lease`` is not ``None``, the caller
            must release it (or use ``with lease:``) after consuming ``array``.
        """
        if frame_has_posix_shm_token(frame):
            encoding = str(getattr(getattr(frame, "metadata", None), "encoding", ""))
            ref = PosixShmTokenRef.from_ros_token(frame.shm_token, encoding=encoding)
            lease = self._consumer.acquire(ref)
            try:
                arr = lease.as_numpy()
            except Exception:
                lease.release()
                raise
            return arr, lease
        inline_arr = decode_ros_image_to_numpy(getattr(frame, "raw_image", None))
        return inline_arr, None

    def prune_dead_regions(self) -> int:
        """Evict and ``munmap`` stale cached regions from exited/retired producers."""
        return self._consumer.prune_dead_regions()

    def cached_region_count(self) -> int:
        """Return the number of currently mapped regions in the underlying consumer."""
        return self._consumer.cached_region_count()

    def close(self) -> None:
        """Close the owned consumer handle (no-op when using an injected consumer)."""
        if self._owns_consumer:
            self._consumer.close()

    def __enter__(self) -> ShmActionInputHelper:
        return self

    def __exit__(
        self,
        _exc_type: type[BaseException] | None,
        _exc_val: BaseException | None,
        _exc_tb: TracebackType | None,
    ) -> None:
        self.close()


@final
class PinnedOutgoingGoal:
    """Context manager pinning producer and forwarded leases across an outgoing ``send_goal``.

    Attributes
    ----------
    goal : Any
        Prepared action goal carrying ``"posix_shm"`` tokens.
    producer_tokens : tuple[PosixShmTokenRef, ...]
        Newly published producer slot tokens owned by this outgoing send.
    forwarded_leases : tuple[PosixShmLease, ...]
        Consumer leases pinning pre-existing forwarded ``"posix_shm"`` tokens
        across ``send_goal()``.
    """

    def __init__(
        self,
        goal: Any,
        *,
        producer: PosixShmProducer | None,
        producer_tokens: Sequence[PosixShmTokenRef],
        forwarded_leases: Sequence[PosixShmLease],
    ) -> None:
        self.goal = goal
        self._producer = producer
        self._producer_tokens: tuple[PosixShmTokenRef, ...] = tuple(producer_tokens)
        self._forwarded_leases: tuple[PosixShmLease, ...] = tuple(forwarded_leases)
        self._released: bool = False

    @property
    def producer_tokens(self) -> tuple[PosixShmTokenRef, ...]:
        """Tuple of newly published producer slot tokens pinned by this outgoing goal."""
        return self._producer_tokens

    @property
    def forwarded_leases(self) -> tuple[PosixShmLease, ...]:
        """Tuple of consumer leases pinning forwarded ``"posix_shm"`` tokens."""
        return self._forwarded_leases

    @property
    def is_released(self) -> bool:
        """Return ``True`` once all pinned leases/tokens have been released."""
        return self._released

    def release(self) -> None:
        """Release all pinned producer tokens and forwarded consumer leases idempotently."""
        if self._released:
            return
        self._released = True
        for lease in reversed(self._forwarded_leases):
            lease.release()
        if self._producer is not None and not self._producer.is_closed:
            for tok in reversed(self._producer_tokens):
                self._producer.release(tok)

    def __enter__(self) -> PinnedOutgoingGoal:
        if self._released:
            raise RuntimeError("Cannot re-enter released PinnedOutgoingGoal")
        return self

    def __exit__(
        self,
        _exc_type: type[BaseException] | None,
        _exc_val: BaseException | None,
        _exc_tb: TracebackType | None,
    ) -> None:
        self.release()


@final
class ShmActionOutputHelper:
    """``rclpy`` action-client helper publishing or forwarding ``"posix_shm"`` frames safely.

    Lazily initializes its :class:`PosixShmProducer` only when :meth:`put_frame`
    or :meth:`prepare_goal` writes new NumPy pixels, so pure forwarder Python
    nodes never create unnecessary ``/dev/shm/rdx_*`` slabs.

    Parameters
    ----------
    node_name : str, default="py_node"
        Logical node name used if a lazy producer slab is created.
    slot_count : int, default=0
        Slots per slab for the lazy producer (``0`` uses env/default ``24``).
    producer : PosixShmProducer | None, default=None
        Optional externally managed :class:`PosixShmProducer`.
    consumer : PosixShmConsumer | None, default=None
        Optional externally managed :class:`PosixShmConsumer` used to pin
        forwarded ``"posix_shm"`` tokens across ``send_goal()``.
    lib_path : str | Path | None, default=None
        Optional explicit path to ``libredoxi_shm_c.so``.
    """

    def __init__(
        self,
        node_name: str = "py_node",
        *,
        slot_count: int = 0,
        producer: PosixShmProducer | None = None,
        consumer: PosixShmConsumer | None = None,
        lib_path: str | Path | None = None,
    ) -> None:
        self._node_name = node_name
        self._slot_count = slot_count
        self._lib_path = lib_path
        self._owns_producer = producer is None
        self._producer: PosixShmProducer | None = producer
        self._owns_consumer = consumer is None
        self._consumer: PosixShmConsumer | None = consumer

    @property
    def has_producer(self) -> bool:
        """Return ``True`` if a producer slab handle has been initialized."""
        return self._producer is not None and not self._producer.is_closed

    def _ensure_producer(self) -> PosixShmProducer:
        if self._producer is None:
            self._producer = PosixShmProducer(
                node_name=self._node_name,
                slot_count=self._slot_count,
                lib_path=self._lib_path,
            )
        return self._producer

    def _ensure_consumer(self) -> PosixShmConsumer:
        if self._consumer is None:
            self._consumer = PosixShmConsumer(lib_path=self._lib_path)
        return self._consumer

    def put_frame(
        self,
        frame: Any,
        array: npt.NDArray[Any],
        *,
        encoding: str = "",
    ) -> PosixShmTokenRef:
        """Publish ``array`` into POSIX SHM, populate ``frame.shm_token``, and clear inline pixels.

        Parameters
        ----------
        frame : Any
            Mutable ROS ``Frame`` message or duck-typed equivalent.
        array : numpy.ndarray
            Image or tensor payload to publish into shared memory.
        encoding : str, default=""
            Optional ROS image encoding string.

        Returns
        -------
        PosixShmTokenRef
            Published token reference (caller owns producer lease until released).
        """
        producer = self._ensure_producer()
        token_ref = producer.put_array(array, encoding=encoding)
        populate_frame_from_token(frame, token_ref, clear_inline=True)
        return token_ref

    def prepare_goal(
        self,
        goal: Any,
        *,
        arrays_by_frame: Sequence[tuple[Any, npt.NDArray[Any], str]] = (),
    ) -> PinnedOutgoingGoal:
        """Materialize new frame arrays and pin all forwarded ``"posix_shm"`` tokens on ``goal``.

        Implements the pre-send pin invariant: every slot referenced by ``goal``
        (whether freshly written by this node or forwarded zero-copy from an
        upstream producer) stays pinned until the returned
        :class:`PinnedOutgoingGoal` exits or is released.

        Parameters
        ----------
        goal : Any
            Outgoing ROS 2 action goal.
        arrays_by_frame : Sequence[tuple[Any, numpy.ndarray, str]], default=()
            Optional sequence of ``(frame_msg, array, encoding)`` triples to
            publish into this helper's producer slab before sending.

        Returns
        -------
        PinnedOutgoingGoal
            Context manager holding all producer tokens and forwarded leases.
        """
        created_tokens: list[PosixShmTokenRef] = []
        created_keys: set[tuple[str, int]] = set()
        forwarded_leases: list[PosixShmLease] = []
        forwarded_keys: set[tuple[str, int]] = set()

        try:
            for frame_msg, array, encoding in arrays_by_frame:
                tok = self.put_frame(frame_msg, array, encoding=encoding)
                created_tokens.append(tok)
                created_keys.add((tok.region_key, tok.object_id))

            for frame_msg in extract_frames_from_message(goal):
                if not frame_has_posix_shm_token(frame_msg):
                    continue
                encoding = str(
                    getattr(getattr(frame_msg, "metadata", None), "encoding", "")
                )
                ref = PosixShmTokenRef.from_ros_token(
                    frame_msg.shm_token, encoding=encoding
                )
                key = (ref.region_key, ref.object_id)
                if key in created_keys or key in forwarded_keys:
                    continue
                consumer = self._ensure_consumer()
                lease = consumer.acquire(ref)
                forwarded_leases.append(lease)
                forwarded_keys.add(key)
        except Exception:
            for lease in reversed(forwarded_leases):
                lease.release()
            if self._producer is not None and not self._producer.is_closed:
                for tok in reversed(created_tokens):
                    self._producer.release(tok)
            raise

        return PinnedOutgoingGoal(
            goal,
            producer=self._producer,
            producer_tokens=created_tokens,
            forwarded_leases=forwarded_leases,
        )

    def send_goal_with_lease(
        self,
        send_goal_fn: Callable[[Any], Any],
        goal: Any,
        *,
        arrays_by_frame: Sequence[tuple[Any, npt.NDArray[Any], str]] = (),
        is_accepted_fn: Callable[[Any], bool] | None = None,
        get_result_fn: Callable[[Any], Any] | None = None,
    ) -> tuple[bool, Any]:
        """Pin leases before calling ``send_goal_fn``, releasing on ``REJECT`` or completion.

        Parameters
        ----------
        send_goal_fn : Callable[[Any], Any]
            Callable submitting ``goal`` and returning a goal handle (or result).
        goal : Any
            Outgoing ROS 2 action goal.
        arrays_by_frame : Sequence[tuple[Any, numpy.ndarray, str]], default=()
            Optional ``(frame_msg, array, encoding)`` triples to publish into
            POSIX SHM before sending.
        is_accepted_fn : Callable[[Any], bool] | None, default=None
            Optional predicate inspecting the returned goal handle; defaults to
            reading ``bool(getattr(handle, "accepted", True))``.
        get_result_fn : Callable[[Any], Any] | None, default=None
            Optional callable retrieving the terminal result from an accepted
            goal handle before releasing the sender's pre-send lease.

        Returns
        -------
        tuple[bool, Any]
            ``(accepted, result_or_handle)`` tuple. Leases are always released
            deterministically before returning (including on rejection or error).
        """
        with self.prepare_goal(goal, arrays_by_frame=arrays_by_frame) as pinned:
            handle = send_goal_fn(pinned.goal)
            accepted = (
                bool(is_accepted_fn(handle))
                if is_accepted_fn is not None
                else bool(getattr(handle, "accepted", True))
            )
            if not accepted:
                return False, handle
            if get_result_fn is not None:
                return True, get_result_fn(handle)
            return True, handle

    def close(self) -> None:
        """Close owned producer and consumer handles cleanly."""
        if self._owns_consumer and self._consumer is not None:
            self._consumer.close()
            self._consumer = None
        if self._owns_producer and self._producer is not None:
            self._producer.close()
            self._producer = None

    def __enter__(self) -> ShmActionOutputHelper:
        return self

    def __exit__(
        self,
        _exc_type: type[BaseException] | None,
        _exc_val: BaseException | None,
        _exc_tb: TracebackType | None,
    ) -> None:
        self.close()


@final
class ShmTopicReader:
    """Lock-free generation-checked best-effort topic reader for POSIX SHM frames.

    Never mutates slot reference counts or PID lease entries; torn or expired
    frames are dropped cleanly by returning ``None``.

    Parameters
    ----------
    consumer : PosixShmConsumer | None, default=None
        Optional externally managed :class:`PosixShmConsumer`.
    lib_path : str | Path | None, default=None
        Optional explicit path to ``libredoxi_shm_c.so``.
    """

    def __init__(
        self,
        *,
        consumer: PosixShmConsumer | None = None,
        lib_path: str | Path | None = None,
    ) -> None:
        self._owns_consumer = consumer is None
        self._consumer = (
            consumer if consumer is not None else PosixShmConsumer(lib_path=lib_path)
        )

    @property
    def consumer(self) -> PosixShmConsumer:
        """Underlying :class:`PosixShmConsumer` used for topic reads."""
        return self._consumer

    def try_read_frame_with_status(
        self, frame: Any
    ) -> tuple[ShmStatus, np.ndarray[Any, Any] | None]:
        """Read one frame message via lock-free generation check, returning status and array.

        Parameters
        ----------
        frame : Any
            ROS ``Frame`` message (or ``MultiDeviceFrame``/goal, in which case
            its primary frame is read).

        Returns
        -------
        tuple[ShmStatus, numpy.ndarray | None]
            ``(status, array)`` tuple. Returns ``(ShmStatus.ERR_TORN, None)`` or
            ``(ShmStatus.ERR_EXPIRED, None)`` when a concurrent overwrite or
            expiration is detected without touching slot refcounts.
        """
        frames = extract_frames_from_message(frame)
        if not frames:
            return ShmStatus.ERR_INVALID_ARG, None
        target = frames[0]
        if frame_has_posix_shm_token(target):
            try:
                encoding = str(
                    getattr(getattr(target, "metadata", None), "encoding", "")
                )
                ref = PosixShmTokenRef.from_ros_token(
                    target.shm_token, encoding=encoding
                )
            except ValueError:
                return ShmStatus.ERR_INVALID_ARG, None
            status, arr, _meta = self._consumer.topic_try_read_with_status(ref)
            return status, arr

        inline_arr = decode_ros_image_to_numpy(getattr(target, "raw_image", None))
        if inline_arr is None:
            return ShmStatus.ERR_NOT_FOUND, None
        return ShmStatus.OK, inline_arr

    def try_read_frame(self, frame: Any) -> np.ndarray[Any, Any] | None:
        """Read one frame message via lock-free generation check, returning ``None`` on torn/expired reads.

        Parameters
        ----------
        frame : Any
            ROS ``Frame`` message (or bundle/goal whose primary frame is read).

        Returns
        -------
        numpy.ndarray | None
            Copied NumPy array on a clean read, or ``None`` if torn, expired,
            or missing.
        """
        status, arr = self.try_read_frame_with_status(frame)
        if status != ShmStatus.OK:
            return None
        return arr

    def close(self) -> None:
        """Close owned consumer handle cleanly."""
        if self._owns_consumer:
            self._consumer.close()

    def __enter__(self) -> ShmTopicReader:
        return self

    def __exit__(
        self,
        _exc_type: type[BaseException] | None,
        _exc_val: BaseException | None,
        _exc_tb: TracebackType | None,
    ) -> None:
        self.close()
