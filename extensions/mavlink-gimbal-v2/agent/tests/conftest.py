"""Test setup: stub the agent SDK surfaces if the real package is not on
the import path.

The plugin imports ``ados.sdk.drivers.gimbal`` (the driver ABC) and the
tests construct ``ados.sdk.vision`` wire shapes (``BoundingBox`` /
``Detection`` / ``DetectionBatch``). When the extension is tested in
isolation (no ADOSDroneAgent on PYTHONPATH), we provide minimal
compatible namespaces so unit tests can run anywhere. When the real host
package is importable, both stubs step aside and the tests exercise the
real contract.
"""

from __future__ import annotations

import importlib
import sys
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from types import ModuleType
from typing import Any, AsyncIterator


def _ensure_sdk_stub() -> None:
    try:
        importlib.import_module("ados.sdk.drivers.gimbal")
        return
    except ModuleNotFoundError:
        pass

    pkg = ModuleType("ados")
    pkg.__path__ = []  # type: ignore[attr-defined]
    sdk = ModuleType("ados.sdk")
    sdk.__path__ = []  # type: ignore[attr-defined]
    drivers = ModuleType("ados.sdk.drivers")
    drivers.__path__ = []  # type: ignore[attr-defined]
    gimbal = ModuleType("ados.sdk.drivers.gimbal")

    @dataclass(frozen=True)
    class GimbalCandidate:
        driver_id: str
        device_id: str
        label: str
        bus: str
        vid_pid: tuple[int, int] | None = None
        metadata: dict[str, Any] | None = None

    @dataclass(frozen=True)
    class GimbalCapabilities:
        has_pitch: bool
        has_yaw: bool
        has_roll: bool
        pitch_min_deg: float
        pitch_max_deg: float
        yaw_min_deg: float
        yaw_max_deg: float
        roll_min_deg: float
        roll_max_deg: float
        max_rate_dps: float | None = None
        supports_follow_mode: bool = False
        supports_lock_mode: bool = False

    @dataclass(frozen=True)
    class GimbalState:
        timestamp_ns: int
        pitch_deg: float
        yaw_deg: float
        roll_deg: float
        pitch_rate_dps: float = 0.0
        yaw_rate_dps: float = 0.0
        roll_rate_dps: float = 0.0
        mode: str = "neutral"
        metadata: dict[str, Any] | None = None

    class GimbalSession:  # noqa: D401 - matches real surface
        """Opaque per-open state."""

    class GimbalDriver(ABC):
        @abstractmethod
        async def discover(self) -> list[GimbalCandidate]: ...
        @abstractmethod
        async def open(
            self, candidate: GimbalCandidate, config: dict[str, Any]
        ) -> GimbalSession: ...
        @abstractmethod
        async def close(self, session: GimbalSession) -> None: ...
        @abstractmethod
        def capabilities(self, session: GimbalSession) -> GimbalCapabilities: ...
        @abstractmethod
        async def command_attitude(
            self,
            session: GimbalSession,
            pitch_deg: float,
            yaw_deg: float,
            roll_deg: float = 0.0,
        ) -> None: ...
        @abstractmethod
        async def command_rate(
            self,
            session: GimbalSession,
            pitch_rate_dps: float,
            yaw_rate_dps: float,
            roll_rate_dps: float = 0.0,
        ) -> None: ...
        @abstractmethod
        def get_state(self, session: GimbalSession) -> GimbalState: ...
        @abstractmethod
        async def state_iterator(
            self, session: GimbalSession
        ) -> AsyncIterator[GimbalState]: ...

    gimbal.GimbalCandidate = GimbalCandidate
    gimbal.GimbalCapabilities = GimbalCapabilities
    gimbal.GimbalState = GimbalState
    gimbal.GimbalSession = GimbalSession
    gimbal.GimbalDriver = GimbalDriver

    sys.modules["ados"] = pkg
    sys.modules["ados.sdk"] = sdk
    sys.modules["ados.sdk.drivers"] = drivers
    sys.modules["ados.sdk.drivers.gimbal"] = gimbal


def _ensure_vision_stub() -> None:
    try:
        importlib.import_module("ados.sdk.vision")
        return
    except ModuleNotFoundError:
        pass

    # Reuse the ``ados`` / ``ados.sdk`` parents (created by
    # ``_ensure_sdk_stub`` above, or the real ones if the host is on the
    # path); only create a parent if it is genuinely absent.
    ados = sys.modules.get("ados")
    if ados is None:
        ados = ModuleType("ados")
        ados.__path__ = []  # type: ignore[attr-defined]
        sys.modules["ados"] = ados
    sdk = sys.modules.get("ados.sdk")
    if sdk is None:
        sdk = ModuleType("ados.sdk")
        sdk.__path__ = []  # type: ignore[attr-defined]
        sys.modules["ados.sdk"] = sdk

    vision = ModuleType("ados.sdk.vision")

    @dataclass(frozen=True)
    class BoundingBox:
        x: float
        y: float
        width: float
        height: float

    @dataclass(frozen=True)
    class Detection:
        bbox: BoundingBox
        class_label: str
        confidence: float
        track_id: int | None = None
        assoc_confidence: float | None = None
        lock_state: str | None = None

    @dataclass(frozen=True)
    class DetectionBatch:
        model_id: str
        camera_id: str
        frame_id: int
        ts_ms: int
        detections: list[Detection] = field(default_factory=list)
        frame_width: int | None = None
        frame_height: int | None = None
        camera_pose: object | None = None

    vision.BoundingBox = BoundingBox
    vision.Detection = Detection
    vision.DetectionBatch = DetectionBatch

    sdk.vision = vision  # type: ignore[attr-defined]
    sys.modules["ados.sdk.vision"] = vision


def _ensure_tracking_stub() -> None:
    """Provide ``ados.sdk.tracking`` (the shared locked-target safety gate the
    plugin imports) when the real host package is not on the path. A faithful
    minimal shim mirroring ``ados/sdk/tracking.py``; the authoritative
    implementation and its unit tests live in the agent repo, and when that
    checkout is importable this stub steps aside."""
    try:
        importlib.import_module("ados.sdk.tracking")
        return
    except ModuleNotFoundError:
        pass

    sdk = sys.modules.get("ados.sdk")
    tracking = ModuleType("ados.sdk.tracking")

    import enum as _enum

    lock_locked, lock_uncertain, lock_lost = "locked", "uncertain", "lost"
    default_coast = 1.5

    class EffectiveLock(str, _enum.Enum):
        NONE = "none"
        LOCKED = "locked"
        UNCERTAIN = "uncertain"
        LOST = "lost"

        @property
        def should_command(self) -> bool:
            return self is EffectiveLock.LOCKED

    @dataclass
    class LockedTarget:
        track_id: int
        bbox: Any
        lock_state: str

    class LockedTargetTracker:
        def __init__(self, coast_window_s: float = default_coast) -> None:
            self._coast_s = max(0.0, float(coast_window_s))
            self._track_id: int | None = None
            self._bbox: Any = None
            self._raw_state: str | None = None
            self._last_seen_s = 0.0

        @property
        def has_lock(self) -> bool:
            return self._track_id is not None

        @property
        def track_id(self) -> int | None:
            return self._track_id

        def record(self, batch: Any, now_monotonic_s: float) -> None:
            for det in getattr(batch, "detections", None) or ():
                tid = getattr(det, "track_id", None)
                raw = getattr(det, "lock_state", None)
                if tid is not None and raw is not None:
                    self._track_id = int(tid)
                    self._bbox = getattr(det, "bbox", None)
                    self._raw_state = str(raw)
                    self._last_seen_s = now_monotonic_s
                    return

        def effective_lock(self, now_monotonic_s: float) -> EffectiveLock:
            if self._track_id is None:
                return EffectiveLock.NONE
            if self._raw_state == lock_lost:
                return EffectiveLock.LOST
            if (now_monotonic_s - self._last_seen_s) > self._coast_s:
                return EffectiveLock.LOST
            if self._raw_state == lock_uncertain:
                return EffectiveLock.UNCERTAIN
            return EffectiveLock.LOCKED

        def locked_target(self, now_monotonic_s: float) -> LockedTarget | None:
            if (
                self.effective_lock(now_monotonic_s) is EffectiveLock.LOCKED
                and self._bbox is not None
                and self._track_id is not None
            ):
                return LockedTarget(self._track_id, self._bbox, self._raw_state or lock_locked)
            return None

        def drop(self) -> None:
            self._track_id = None
            self._bbox = None
            self._raw_state = None

    tracking.LOCK_LOCKED = lock_locked
    tracking.LOCK_UNCERTAIN = lock_uncertain
    tracking.LOCK_LOST = lock_lost
    tracking.DEFAULT_COAST_WINDOW_S = default_coast
    tracking.EffectiveLock = EffectiveLock
    tracking.LockedTarget = LockedTarget
    tracking.LockedTargetTracker = LockedTargetTracker
    if sdk is not None:
        sdk.tracking = tracking  # type: ignore[attr-defined]
    sys.modules["ados.sdk.tracking"] = tracking


def _ensure_cameras_stub() -> None:
    """Provide ``ados.sdk.cameras`` (the camera-selector vocabulary the plugin
    resolves the designate-camera config against). The host package owns the
    authoritative version; this mirrors the one constant the plugin reads.
    """
    try:
        importlib.import_module("ados.sdk.cameras")
        return
    except ModuleNotFoundError:
        pass

    sdk = sys.modules.get("ados.sdk")
    cameras = ModuleType("ados.sdk.cameras")
    cameras.CAMERA_SELECTOR_AUTO = "auto"
    if sdk is not None:
        sdk.cameras = cameras  # type: ignore[attr-defined]
    sys.modules["ados.sdk.cameras"] = cameras


_ensure_sdk_stub()
_ensure_vision_stub()
_ensure_tracking_stub()
_ensure_cameras_stub()
