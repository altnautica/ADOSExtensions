"""Shared fakes for the Follow-Me plugin tests: a fake plugin context that
records every MAVLink frame, setpoint and event the plugin emits, MAVLink
delivery builders, and a controllable clock.
"""

from __future__ import annotations

import time
from types import SimpleNamespace
from typing import Any

from pymavlink.dialects.v20 import common as mavlink2

from ados.sdk.vision import BoundingBox, CameraPose, Detection, DetectionBatch

import follow_me
from follow_me.camera import follow_camera
from follow_me.height import AGL_EKF, AGL_RANGEFINDER
from follow_me.state import (
    FOLLOW_STATE_TOPIC,
    LOCK_LOCKED,
)


def camera_pose(
    pitch_deg: float | None = -15.0,
    yaw_deg: float | None = 0.0,
    *,
    hfov_deg: float | None = 87.0,
    calibrated: bool = True,
    gimbal: bool = False,
    stabilised: bool = False,
    yaw_frame: str = "vehicle",
    zoom: float | None = 1.0,
) -> CameraPose:
    """A camera pose as the agent stamps it on a batch: by default a front
    camera fixed 15° below the nose, 87° wide."""
    return CameraPose(
        camera_id="uvc-0",
        stamp_ns=0,
        calibrated=calibrated,
        gimbal=gimbal,
        stabilised=stabilised,
        yaw_frame=yaw_frame,
        pitch_deg=pitch_deg,
        yaw_deg=yaw_deg,
        hfov_deg=hfov_deg,
        zoom=zoom,
    )


FRONT = camera_pose()


class _Log:
    """Records every log call as ``(level, event, fields)``."""

    def __init__(self) -> None:
        self.records: list[tuple[str, str, dict[str, Any]]] = []

    def info(self, event: str, *_a: Any, **k: Any) -> None:
        self.records.append(("info", event, k))

    def warning(self, event: str, *_a: Any, **k: Any) -> None:
        self.records.append(("warning", event, k))

    def debug(self, event: str, *_a: Any, **k: Any) -> None:
        self.records.append(("debug", event, k))


class _ConfigKv:
    def __init__(self, values: dict[str, Any]) -> None:
        self._values = values

    async def get(self, key: str, default: Any = None) -> Any:
        return self._values.get(key, default)

    async def set(self, key: str, value: Any, scope: str = "drone") -> dict:
        self._values[key] = value
        return {"ok": True}


class _Events:
    def __init__(self) -> None:
        self.published: list[tuple[str, dict[str, Any]]] = []
        self.subscriptions: dict[str, Any] = {}

    async def publish(self, topic: str, payload: dict[str, Any]) -> int:
        self.published.append((topic, payload))
        return 1

    async def subscribe(self, topic: str, cb: Any) -> None:
        self.subscriptions[topic] = cb


class _MAVLink:
    def __init__(self) -> None:
        self.sent: list[bytes] = []
        self.subscriptions: dict[str, Any] = {}

    async def send(self, frame: bytes, component_id: int | None = None) -> dict:
        self.sent.append(frame)
        return {"ok": True}

    async def subscribe(self, msg_name: str, cb: Any) -> None:
        self.subscriptions[msg_name] = cb


class _Flight:
    """The pilot's motion surface: a lease, goals under it, the stick feed.

    ``setpoints`` records every goal sent (the follow's only motion output);
    ``acquire_reply`` is what the next ``lease_acquire`` returns and
    ``goal_reply`` what every ``goal_send`` returns.
    """

    def __init__(self) -> None:
        self.setpoints: list[dict[str, Any]] = []
        self.goal_leases: list[str] = []
        self.acquire_reply: dict[str, Any] = {"ok": True, "lease_id": 7}
        self.goal_reply: dict[str, Any] = {"ok": True}
        self.acquires: list[dict[str, Any]] = []
        self.releases: list[str] = []
        self.sticks_subscribed = False

    async def lease_acquire(self, *, kind: str, skill_id: str) -> dict:
        self.acquires.append({"kind": kind, "skill_id": skill_id})
        return dict(self.acquire_reply)

    async def lease_release(self, lease_id: int) -> dict:
        self.releases.append(lease_id)
        return {"ok": True}

    async def goal_send(self, lease_id: int, goal: dict[str, Any]) -> dict:
        self.goal_leases.append(lease_id)
        self.setpoints.append(dict(goal))
        return dict(self.goal_reply)

    async def sticks_subscribe(self) -> dict:
        self.sticks_subscribed = True
        return {"ok": True}


class _Vision:
    def __init__(self, designate_result: dict[str, Any] | None = None) -> None:
        self._designate_result = designate_result or {
            "designated": True,
            "track_id": 7,
            "camera_id": "uvc-0",
        }
        self.detection_cb: Any = None
        self.designate_calls: list[dict[str, Any]] = []

    async def subscribe_detections(
        self, cb: Any, *, camera_id: str | None = None, embeddings: bool = False
    ) -> None:
        self.detection_cb = cb
        self.embeddings = embeddings

    async def designate_track(
        self,
        camera_id: str,
        bbox: BoundingBox,
        *,
        class_label: str = "",
        confidence: float = 1.0,
        continues: bool = False,
    ) -> dict:
        self.designate_calls.append(
            {
                "camera_id": camera_id,
                "bbox": bbox,
                "class_label": class_label,
                "confidence": confidence,
                "continues": continues,
            }
        )
        return dict(self._designate_result)


class _Ctx:
    """A fake plugin context covering the surface the plugin uses."""

    def __init__(
        self,
        config: dict[str, Any] | None = None,
        designate_result: dict[str, Any] | None = None,
    ) -> None:
        self.static_config = dict(config or {})
        self.config = _ConfigKv(dict(config or {}))
        self.events = _Events()
        self.mavlink = _MAVLink()
        self.flight = _Flight()
        self.vision = _Vision(designate_result)
        self.log = _Log()


# The host delivers each subscribed message as {msg_name, frame, timestamp_ms}
# with ``frame`` the raw wire bytes; these build exactly that from real packed
# frames, so the handlers are exercised through the decoder they run on.
_FC = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)


def _delivery(msg: Any) -> dict[str, Any]:
    return {
        "msg_name": msg.get_type(),
        "frame": bytes(msg.pack(_FC)),
        "timestamp_ms": 0,
    }


def _attitude(
    roll: float, pitch: float, yaw: float, time_boot_ms: int | None = None
) -> dict[str, Any]:
    """ATTITUDE stamped ``time_boot_ms`` on the FC clock; by default the
    plugin's own clock, so the FC clock reads the host clock."""
    if time_boot_ms is None:
        time_boot_ms = int(round(follow_me.fc_state.monotonic() * 1000.0)) % (1 << 32)
    return _delivery(
        mavlink2.MAVLink_attitude_message(time_boot_ms, roll, pitch, yaw, 0.0, 0.0, 0.0)
    )


def _heartbeat(
    *, base_mode: int, custom_mode: int, autopilot: int, mav_type: int = 2
) -> dict[str, Any]:
    return _delivery(
        mavlink2.MAVLink_heartbeat_message(
            mav_type, autopilot, base_mode, custom_mode, 4, 3
        )
    )


def _gps_raw(fix_type: int) -> dict[str, Any]:
    return _delivery(
        mavlink2.MAVLink_gps_raw_int_message(0, fix_type, 0, 0, 0, 100, 100, 0, 0, 12)
    )


def _local_position(
    n: float, e: float, d: float, vn: float = 0.0, ve: float = 0.0, *, t_ms: int = 0
) -> dict[str, Any]:
    return _delivery(
        mavlink2.MAVLink_local_position_ned_message(t_ms, n, e, d, vn, ve, 0.0)
    )


def _pilot_height(
    plugin: follow_me.FollowMePlugin, agl_m: float | None, source: str | None = AGL_RANGEFINDER
) -> None:
    """One height report from the pilot, as the host delivers it."""
    plugin._on_height({"agl_m": agl_m, "agl_source": source})


def _level_pose(plugin: follow_me.FollowMePlugin) -> None:
    """Give the plugin a usable, level vehicle pose at altitude."""
    plugin._on_attitude(_attitude(0.0, 0.0, 0.0))
    plugin._on_local_position(_local_position(0.0, 0.0, -20.0))
    _pilot_height(plugin, 20.0, AGL_EKF)


def _arm_guided(
    plugin: follow_me.FollowMePlugin,
    *,
    autopilot: int = 3,  # MAV_AUTOPILOT_ARDUPILOTMEGA
    custom_mode: int = 4,  # ArduCopter GUIDED
) -> None:
    """Feed a HEARTBEAT that reports the FC armed and in a guided mode, the
    precondition for the loop to actually command."""
    plugin._on_heartbeat(
        _heartbeat(base_mode=0x81, custom_mode=custom_mode, autopilot=autopilot)
    )


def _bbox_center_frame() -> BoundingBox:
    # A box near the frame centre so the projection has a downward ray when
    # a mount pitch is configured.
    return BoundingBox(x=315.0, y=235.0, width=10.0, height=10.0)


def _make_plugin(ctx: _Ctx) -> follow_me.FollowMePlugin:
    """A plugin on ``ctx`` that has seen a frame of the front camera."""
    plugin = follow_me.FollowMePlugin()
    plugin._ctx = ctx
    plugin._camera = follow_camera(SimpleNamespace(camera_pose=FRONT), None)
    return plugin


def _see_camera(plugin: follow_me.FollowMePlugin, pose: CameraPose | None) -> None:
    """A frame with nobody in it, taken through a camera at ``pose``."""
    plugin._on_batch(
        DetectionBatch(
            model_id="coco-person", camera_id="uvc-0", frame_id=1, ts_ms=0, camera_pose=pose
        )
    )


async def tick(plugin: follow_me.FollowMePlugin) -> None:
    """One loop iteration with every request it starts answered: the config
    is read before it decides, and what it posts is out when it returns."""
    plugin._refresh_config(follow_me.fc_state.monotonic())
    await plugin._background.settle()
    await plugin._tick()
    await plugin._background.settle()


class _Clock:
    """A controllable stand-in for the plugin's monotonic clock, so a test can
    let a telemetry stream go stale without sleeping through a real window.

    It starts at a fixed time, not the host's uptime: the flight sims are
    chaotic, and a start taken from ``time.monotonic()`` let float rounding
    at a span's edge differ from machine to machine, so a test passed on
    one host and failed on another."""

    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


def _install_clock(monkeypatch: Any) -> _Clock:
    """Point the plugin's clock seam at a controllable clock.

    Every module of the plugin reads ``follow_me.fc_state.monotonic`` at call
    time, so one patch drives the whole staleness surface.
    """
    clock = _Clock()
    monkeypatch.setattr(follow_me.fc_state, "monotonic", clock)
    return clock


def _seed_lock(
    plugin: follow_me.FollowMePlugin,
    *,
    track_id: int = 7,
    lock_state: str = LOCK_LOCKED,
    bbox: BoundingBox | None = None,
    aged: bool = False,
    at: float | None = None,
) -> None:
    """Seed the plugin's locked-target tracker as if a detection batch had
    just arrived carrying the engine's designated target. ``aged=True``
    records the sighting far in the past so the coast window treats it as
    lost on the next tick. ``at`` records it at a specific monotonic time,
    for tests running on a controllable clock."""
    base = time.monotonic() if at is None else at
    seen_at = base - 1e6 if aged else base
    batch = DetectionBatch(
        model_id="coco-person",
        camera_id="uvc-0",
        frame_id=1,
        ts_ms=0,
        detections=[
            Detection(
                bbox=bbox if bbox is not None else _bbox_center_frame(),
                class_label="person",
                confidence=0.9,
                track_id=track_id,
                lock_state=lock_state,
            )
        ],
    )
    plugin._tracker.record(batch, seen_at)


def _state_events(ctx: _Ctx) -> list[dict[str, Any]]:
    return [p for (t, p) in ctx.events.published if t == FOLLOW_STATE_TOPIC]


def _events(ctx: _Ctx, topic: str) -> list[dict[str, Any]]:
    return [p for (t, p) in ctx.events.published if t == topic]


def _telemetry_config() -> dict[str, Any]:
    return {
        "active": True,
        "gimbal_point": False,
        "designate_camera": "uvc-0",
        "follow_distance_m": 6.0,
        "follow_height_m": 4.0,
    }


def _spy_projection(monkeypatch: Any) -> dict[str, Any]:
    """Record what the follow loop passes to measure_target (the camera pose
    flattened into its angle fields), while still calling the real geometry."""
    captured: dict[str, Any] = {}
    real = follow_me.projection.measure_target

    def spy(**kwargs: Any) -> Any:
        captured.clear()
        captured.update(kwargs)
        cam = kwargs["cam"]
        captured["camera_pitch_deg"] = cam.camera_pitch_deg
        captured["camera_yaw_deg"] = cam.camera_yaw_deg
        return real(**kwargs)

    monkeypatch.setattr(follow_me.projection, "measure_target", spy)
    return captured


class _Tools:
    def __init__(self) -> None:
        self.handlers: dict[str, Any] = {}

    def register(self, name: str, handler: Any) -> None:
        self.handlers[name] = handler
