from __future__ import annotations

from collections.abc import Collection, Mapping
from typing import Literal

import attrs.validators as av
from attrs import Attribute, define, field

from redoxi_common_py.common_types import JsonConvertible

PosixShmMode = Literal["auto", "enabled", "disabled"]
DEFAULT_SHM_SLOT_COUNT = 24
DEFAULT_INPROC_CACHE_CAP = 16
_ENV_WHITESPACE = " \t\n\v\f\r"


def _validate_integer_range(
    _instance: object, attribute: Attribute[int], value: int
) -> None:
    if type(value) is not int:
        raise TypeError(f"{attribute.name} must be an integer")
    low, high = (2, 1024) if attribute.name == "posix_shm_slot_count" else (0, 2**31 - 1)
    if not low <= value <= high:
        raise ValueError(f"{attribute.name} must be an integer from {low} through {high}")


@define(kw_only=True)
class ProcessResourceConfig(JsonConvertible):
    """Optional startup overrides for resources owned by one process.

    Attributes
    ----------
    posix_shm_mode : PosixShmMode | None
        POSIX SHM policy for automatic external payload delivery. The default
        is ``auto``, which follows compile-time transport availability.
    posix_shm_slot_count : int | None
        Slots per producer slab, from 2 through 1024 (defaults to 24).
    inproc_max_cached_per_bucket : int | None
        Maximum number of idle frame buffers per size bucket (defaults to 16).
        Zero disables idle caching.
    """

    posix_shm_mode: PosixShmMode | None = field(
        default=None, validator=av.optional(av.in_(("auto", "enabled", "disabled")))
    )
    posix_shm_slot_count: int | None = field(
        default=None, validator=av.optional(_validate_integer_range)
    )
    inproc_max_cached_per_bucket: int | None = field(
        default=None, validator=av.optional(_validate_integer_range)
    )


def process_resource_environment(
    environment: Mapping[str, str], *, skip: Collection[str] = ()
) -> ProcessResourceConfig:
    """Return resource overrides found in the supported environment variables.

    Parameters
    ----------
    environment : Mapping[str, str]
        Environment to use for the lookup.
    skip : Collection[str], optional
        Field names supplied explicitly by a higher-precedence layer.

    Returns
    -------
    ProcessResourceConfig
        Typed fallbacks. Fields without a corresponding environment value are unset.

    Raises
    ------
    ValueError
        The applicable ``RDX_SHM_SLOT_COUNT`` is invalid.
    """
    mode: PosixShmMode | None = None
    if "posix_shm_mode" not in skip:
        enable = environment.get("RDX_SHM_ENABLE", "").strip(_ENV_WHITESPACE).lower()
        service = environment.get("RDX_SHM_SERVICE_TYPE", "").strip(_ENV_WHITESPACE).lower()
        if enable in {"0", "false", "no", "off"} or service not in {"", "auto", "posix_shm"}:
            mode = "disabled"
        elif enable or service:
            mode = "auto"

    slot_count = None
    if "posix_shm_slot_count" not in skip:
        raw = environment.get("RDX_SHM_SLOT_COUNT", "").strip(_ENV_WHITESPACE)
        if raw:
            significant = raw.lstrip("0")
            if not raw.isascii() or not raw.isdecimal() or len(significant) > 4:
                raise ValueError("RDX_SHM_SLOT_COUNT must be an integer from 2 through 1024")
            slot_count = int(significant or "0")
            if not 2 <= slot_count <= 1024:
                raise ValueError("RDX_SHM_SLOT_COUNT must be an integer from 2 through 1024")
    return ProcessResourceConfig(posix_shm_mode=mode, posix_shm_slot_count=slot_count)
