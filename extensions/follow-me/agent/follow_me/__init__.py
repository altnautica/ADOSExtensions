"""Follow-Me agent plugin.

The companion-side half of the Follow-Me behavior. It subscribes to the
vision engine's detection stream, the flight controller's local pose and
arm/mode state and the pilot's height above ground, locks onto an
operator-designated subject, estimates where the subject stands and how it
moves, and flies a follow (a distance and an angle from the subject's travel
heading) or an orbit by sending goals to the agent's pilot at 20 Hz under a
motion lease. The pilot owns obstacle avoidance and the speed limits; the
operator's sticks nudge the follow parameters while the lease is held.

Designation is operator-driven and owned by the vision engine: the operator
designates a subject through the engine (the GCS overlay calls the engine's
designate route), the engine's single-object tracker locks that subject and
stamps it with a track id + lock state on the detection stream, and this
plugin follows that one tracked subject. A lock-state safety gate stops
commanding the instant the tracker reports the subject uncertain or lost.

On a loss the operator-chosen ``reacquire_mode`` applies. ``strict`` stops
at a latched hover point and waits for the operator. ``smart`` predicts where
the subject went, asks the pilot for a vantage point that sees past the
obstacles, and searches from there within a budget; a person matching the
subject's appearance where the subject should be is designated through the
engine and announced on ``follow.reacquired``. When the budget runs out the
vehicle holds for the operator to resume, re-designate or stop. Neither the
engine nor this plugin ever re-locks silently.

The vision engine runs detection on a camera only while a consumer holds a
lease on it; while the behaviour is active this plugin holds one on its follow
camera (see ``follow_me.demand``).

The behavior is gated by a per-drone ``active`` config flag the GCS skill
toggles; the loop reads it live each cycle so arming/disarming the skill
takes effect without a restart. A restart itself switches it off: the vehicle
may have changed hands meanwhile. The plugin publishes a ``follow.state``
read-back the GCS skill bar and config tab render.
"""

from __future__ import annotations

import asyncio
import math
from collections import deque
from dataclasses import replace
from typing import Any

from ados.sdk.cameras import CAMERA_SELECTOR_AUTO
from ados.sdk.tracking import LockedTargetTracker
from ados.sdk.vision import DetectionBatch

from follow_me import fc_state
from follow_me.background import Background
from follow_me.camera import NO_CAMERA, FollowCamera, follow_camera, sensor_ts_ms
from follow_me.demand import DetectionLease
from follow_me.fc_state import (
    FcClock,
    FcState,
    FcStateMixin,
    FrameResetDetector,
    Pose,
)
from follow_me.canopy import OVERHEAD_TOPIC, CanopyHeight
from follow_me.height import HEIGHT_TOPIC, PilotHeight
from follow_me.loop import FollowLoopMixin
from follow_me.motion import (
    GOAL_STATUS_TOPIC,
    LEASE_REVOKED_TOPIC,
    STICKS_TOPIC,
    Nudges,
)
from follow_me.pilot_link import PilotLinkMixin
from follow_me.ranging import Scan
from follow_me.reacquire import Embedding, OthersSeen, embedding_of
from follow_me.readback import ReadbackMixin
from follow_me.recovery import Recovery, RecoveryMixin
from follow_me.range_tier import RangeTier
from follow_me.relock import RelockMixin
from follow_me.sighting import Sighting, SightingMixin
from follow_me.speed_limit import NAV_STATE_TOPIC, NavFeed, SubjectMotion
from follow_me.standoff import StandoffController, StillSubject
from follow_me.state import (
    FOLLOW_STOPPED_TOPIC,
    HOLD_INACTIVE,
    PHASE_IDLE,
    STOPPED_RESTARTED,
    FollowConfig,
    FollowState,
)
from follow_me.subject import SubjectFeed, SubjectMixin
from follow_me.target_filter import TargetFilter

PLUGIN_ID = "com.altnautica.follow-me"

# How long the shared lock gate coasts on the last good sighting before
# declaring the subject lost when its detection stops arriving.
_TRACK_GAP_S = 1.5

# How often the full per-drone config key set is re-read. The follow loop
# runs faster than this; between refreshes only the live ``active`` toggle
# is re-read each tick so arm/disarm stays responsive.
_CONFIG_REFRESH_S = 1.0

# The planar scan the Navigation extension shares. Optional: when that
# extension is absent the subscription is refused and retried on this period,
# and the lidar range cue is simply unavailable.
SCAN_TOPIC = "plugin.navigation.scan"
_SCAN_SUBSCRIBE_RETRY_S = 10.0

_CONFIG_KEYS = (
    "active",
    "follow_distance_m",
    "follow_height_m",
    "gimbal_point",
    "designate_camera",
    "camera_hfov_deg",
    "mount_pitch_deg",
    "reacquire_mode",
    "reacquire_min_similarity",
    "uncertain_mode",
    "predictive_search",
    "search_budget_s",
    "search_radius_m",
    "search_speed_mps",
    "operator_resume_seq",
    "max_speed_mps",
    "follow_mode",
    "follow_angle_deg",
    "follow_angle_auto",
    "orbit_radius_m",
    "orbit_rate_dps",
    "orbit_direction",
    "obstacle_margin_m",
)


def parse_scan(payload: dict[str, Any]) -> Scan | None:
    """A body-frame planar scan from a ``plugin.navigation.scan`` payload, or
    ``None`` when the payload is not one."""
    if payload.get("frame") != "body_frd":
        return None
    ranges = payload.get("ranges_m")
    try:
        start = float(payload["angle_start_rad"])
        inc = float(payload["angle_increment_rad"])
        values = tuple(float(r) for r in ranges)  # type: ignore[union-attr]
    except (KeyError, TypeError, ValueError):
        return None
    if not values or not (inc > 0.0) or not math.isfinite(start):
        return None
    return Scan(angle_start_rad=start, angle_increment_rad=inc, ranges_m=values)


class FollowMePlugin(
    FcStateMixin,
    SightingMixin,
    ReadbackMixin,
    RelockMixin,
    RecoveryMixin,
    SubjectMixin,
    PilotLinkMixin,
    FollowLoopMixin,
):
    """Lifecycle-hook plugin class the runner instantiates with no args."""

    def __init__(self) -> None:
        self._ctx: Any = None
        self._pose = Pose()
        self._frame_reset = FrameResetDetector()
        self._fc = FcState()
        self._height = PilotHeight()
        # The flight controller's clock on the plugin's, from the
        # ``time_boot_ms`` of its telemetry; frames are placed on it.
        self._fc_clock = FcClock()
        # The follow camera as its newest frame was taken, with the operator's
        # settings filling what the roster does not give.
        self._camera: FollowCamera = NO_CAMERA
        self._last_gimbal_s: float = -math.inf
        # Send times of the pilot goals, for the published send rate
        # (bounded: 20 Hz over a 2 s window is 40 entries).
        self._setpoint_times: deque[float] = deque(maxlen=256)
        # The kind of the last goal sent, for the read-back's `goal_kind`.
        self._goal_kind: str | None = None
        # The last refused goal's (kind, reason), so a refusal repeated at the
        # loop rate is logged once.
        self._goal_refusal: tuple[str | None, str] | None = None
        self._refusal: str | None = None
        # The requests the loop does not wait for (see follow_me.background).
        self._background = Background(self._on_background_error)
        # The real source-frame size from the most recent detection batch that
        # carried one; None until the first sized batch arrives.
        self._last_frame_wh: tuple[int, int] | None = None
        # The shared locked-target safety gate: adopt only the engine's
        # designated target, stop on uncertain/lost, never re-lock on its own.
        self._tracker = LockedTargetTracker(coast_window_s=_TRACK_GAP_S)
        # The subject track in the local NED frame, and which engine track it
        # belongs to.
        self._filter = TargetFilter()
        self._filter_track_id: int | None = None
        self._template: Embedding | None = None
        # The other people seen meanwhile, whom a search must not take for it.
        self._others = OthersSeen()
        self._sighting: Sighting | None = None
        self._measured_bbox: Any = None
        self._last_fix: Any = None
        self._last_fix_s: float = 0.0
        self._sighted_ne: tuple[float, float] | None = None
        self._recovery: Recovery | None = None
        self._uncertain_since_s: float | None = None
        self._outpaced_since_s: float | None = None
        # When the last fix was fused, on the loop's clock.
        self._fused_s: float = -math.inf
        # The standing-subject reference and the speed and bearing law the
        # goals fly (see follow_me.standoff), and where the current hold
        # began.
        self._still = StillSubject()
        self._standoff = StandoffController()
        self._restarts_seen = 0
        self._hold_point: tuple[float, float, float, float] | None = None
        # What says which speed limit is in force, and the subject's measured
        # motion (see follow_me.speed_limit).
        self._nav_feed = NavFeed()
        self._subject_motion = SubjectMotion()
        # The shortest standoff flown on the range the follow has (see
        # follow_me.range_tier).
        self._range_tier = RangeTier()
        # The follow height under leaves the pilot reports ahead (see
        # follow_me.canopy).
        self._canopy = CanopyHeight()
        # The engine's state of the designated subject, flown on while fresh
        # (see follow_me.subject).
        self._subject = SubjectFeed()
        # The arm-edge write of predictive_search, kept so it is not
        # collected before it runs.
        self._arm_reset_task: asyncio.Task | None = None
        self._phase = PHASE_IDLE
        # The pilot's motion lease, the last refusal and when it was asked.
        self._lease_id: str | None = None
        self._lease_tried_s: float = -math.inf
        self._lease_refusal: str | None = None
        self._revoked_reason: str | None = None
        self._nudges = Nudges()
        # Follow reference heading and orbit phase, reset on a new track or a
        # mode change.
        self._ref_heading: float | None = None
        self._orbit_phase: float | None = None
        self._geom_mode: str | None = None
        self._geom_tick_s: float | None = None
        self._pending_latency_ts_ms: int | None = None
        self._latency_ms: int | None = None
        # The newest camera-filtered batch, examined for re-acquire candidates.
        self._latest_batch: DetectionBatch | None = None
        self._latest_batch_s: float = -math.inf
        # When the behaviour last became active (None while inactive), and
        # whether the current camera-lost episode was logged.
        self._active_since_s: float | None = None
        self._camera_lost = False
        self._scan: Scan | None = None
        self._scan_at: float = -math.inf
        self._scan_subscribed = False
        self._scan_subscribe_tried_s: float = -math.inf
        self._loop_task: asyncio.Task | None = None
        self._published = FollowState()
        self._last_heartbeat: float = -math.inf
        self._last_publish_s: float = -math.inf
        # Cached per-drone config, refreshed on a slow interval (see
        # _config_for_tick) instead of re-fetched every loop.
        self._cfg: FollowConfig | None = None
        self._cfg_read_at: float = -math.inf
        # Counts the times the follow switched itself off: a config read begun
        # before the last one still says on, and is dropped.
        self._config_epoch = 0
        # The camera whose detections the follow loop consumes. ``None`` (no
        # config read yet) accepts any camera; once set, _on_batch filters to
        # it, so a runtime designate_camera change takes effect immediately.
        self._active_camera: str | None = None
        # The detection lease on the follow camera, held while active.
        self._lease = DetectionLease()

    # -- lifecycle ----------------------------------------------------

    async def on_start(self, ctx: Any) -> None:
        self._ctx = ctx
        cfg = await self._read_config()
        if cfg.active:
            # Left on by a process that is gone: the operator may have taken
            # the vehicle since, so only a new switch-on flies it again.
            await ctx.config.set("active", False)
            cfg = replace(cfg, active=False)
            await ctx.events.publish(FOLLOW_STOPPED_TOPIC, {"reason": STOPPED_RESTARTED})
            ctx.log.info("follow_me_switched_off", reason=STOPPED_RESTARTED)
        self._cfg = cfg
        self._cfg_read_at = fc_state.monotonic()
        self._active_camera = self._resolve_designate_camera(cfg.designate_camera)

        # Flight-controller state: attitude, the local NED position and
        # velocity control runs in, and the arm + mode state the command gate
        # needs.
        await ctx.mavlink.subscribe("ATTITUDE", self._on_attitude)
        await ctx.mavlink.subscribe("LOCAL_POSITION_NED", self._on_local_position)
        await ctx.mavlink.subscribe("HEARTBEAT", self._on_heartbeat)
        # The GPS fix: without a 3-D fix the pilot flies at its GNSS-denied
        # cap, the limit a subject is judged faster than.
        await ctx.mavlink.subscribe("GPS_RAW_INT", self._on_gps_raw)
        # The pilot's height above ground, which every goal's height and the
        # ground range cue are built on.
        await ctx.events.subscribe(HEIGHT_TOPIC, self._on_height)

        # Detection stream, with re-identification embeddings for the smart
        # re-acquire appearance match. The SDK has no unsubscribe, so we
        # subscribe to every camera once and filter to the configured camera
        # locally in _on_batch.
        await ctx.vision.subscribe_detections(
            self._on_batch, camera_id=None, embeddings=True
        )
        await self._subscribe_scan(fc_state.monotonic())
        # The engine's world state of the designated subject (optional).
        await self._subscribe_subject(ctx)

        # The pilot revokes the motion lease (pause, stick takeover, land,
        # RTH, FC mode change) and forwards the operator's sticks while it is
        # held; both arrive only to the holder.
        await ctx.events.subscribe(LEASE_REVOKED_TOPIC, self._on_lease_revoked)
        await ctx.events.subscribe(STICKS_TOPIC, self._on_sticks)
        await self._subscribe_sticks(ctx)
        # The pilot's report on a vantage goal, to the holder only. Without
        # it a reposition times out and the search sweeps from where the
        # vehicle is.
        try:
            await ctx.events.subscribe(GOAL_STATUS_TOPIC, self._on_goal_status)
        except Exception as exc:  # noqa: BLE001
            ctx.log.warning("follow_me_goal_status_unavailable", reason=str(exc))
        # The pilot's report of leaves overhead ahead, to the holder only.
        # Without it the follow flies its set height.
        try:
            await ctx.events.subscribe(OVERHEAD_TOPIC, self._on_overhead)
        except Exception as exc:  # noqa: BLE001
            ctx.log.info("follow_me_overhead_unavailable", reason=str(exc))
        # The navigation extension's navigation state names the active EKF
        # source set, which decides the pilot's GNSS-denied cap with the GPS
        # fix. Optional; without it the boot set 1 and the GPS fix decide.
        try:
            await ctx.events.subscribe(NAV_STATE_TOPIC, self._on_nav_state)
        except Exception as exc:  # noqa: BLE001
            ctx.log.info("follow_me_nav_state_unavailable", reason=str(exc))

        # MCP tools (guarded: the host injects ctx.tools only when the
        # mcp.expose capability is granted). Read-only + stop; there is no
        # AI-initiated follow-start.
        self._register_tools(ctx)

        self._loop_task = asyncio.create_task(self._follow_loop())
        ctx.log.info("follow_me_started", camera=cfg.designate_camera)
        self._publish_state(
            cfg, phase=PHASE_IDLE, hold_reason=HOLD_INACTIVE, force=True
        )

    def _on_background_error(self, lane: str, exc: Exception) -> None:
        if self._ctx is not None:
            self._ctx.log.warning("follow_me_request_failed", request=lane, error=str(exc))

    def _housekeeping(self, now: float) -> None:
        """Start what is due: the detection lease's renewal and the scan's
        subscription."""
        if self._lease.due(self._lease_camera(), now):
            self._background.start(
                "detection", lambda: self._lease.update(self._ctx, self._lease_camera(), now)
            )
        if (
            not self._scan_subscribed
            and (now - self._scan_subscribe_tried_s) >= _SCAN_SUBSCRIBE_RETRY_S
        ):
            self._background.start("scan", lambda: self._subscribe_scan(now))

    def _lease_camera(self) -> str | None:
        """The camera to hold a detection lease on: none while inactive,
        else the follow camera. On auto with no subject the engine's own
        designate lease covers the camera the operator designates on."""
        if self._cfg is None or not self._cfg.active:
            return None
        return self._follow_camera()

    def _follow_camera(self) -> str | None:
        """The one camera follow-me reads: the pinned designate camera, or on
        auto the camera of the designated subject while it is locked or being
        re-acquired. None (any camera) only on auto with no subject, so the
        operator can designate on any camera; once a subject exists another
        camera's batches (a belly camera's whole-frame box) never feed the
        lock gate or a re-acquire."""
        if self._active_camera is not None:
            return self._active_camera
        if self._sighting is not None and (
            self._tracker.has_lock or self._recovery is not None
        ):
            return self._sighting.camera_id
        return None

    async def _subscribe_sticks(self, ctx: Any) -> None:
        """Ask the pilot for the operator's sticks while the lease is held.
        An agent without the method (or one that refuses it) leaves follow
        flying without nudges rather than failing the plugin start."""
        subscribe = getattr(ctx.flight, "sticks_subscribe", None)
        if subscribe is None:
            ctx.log.warning("follow_me_sticks_unavailable", reason="host has no sticks_subscribe")
            return
        try:
            await subscribe()
        except Exception as exc:  # noqa: BLE001
            ctx.log.warning("follow_me_sticks_unavailable", reason=str(exc))

    async def _subscribe_scan(self, now: float) -> None:
        self._scan_subscribe_tried_s = now
        try:
            await self._ctx.events.subscribe(SCAN_TOPIC, self._on_scan)
        except Exception as exc:  # noqa: BLE001
            self._ctx.log.debug("follow_me_scan_unavailable", error=str(exc))
            return
        self._scan_subscribed = True

    def _on_scan(self, payload: dict[str, Any]) -> None:
        scan = parse_scan(payload)
        if scan is not None:
            self._scan = scan
            self._scan_at = fc_state.monotonic()

    def _on_nav_state(self, payload: dict[str, Any]) -> None:
        self._nav_feed.on_nav_state(payload, fc_state.monotonic())

    # -- camera binding + MCP tools -----------------------------------

    def _resolve_designate_camera(self, selection: Any) -> str | None:
        """Resolve the camera-selector value to the detection-subscription
        filter. By-requirement (auto / empty) accepts detections from any
        camera (``None``); a pinned id filters to that camera."""
        if selection is None:
            return None
        s = str(selection).strip()
        if s == "" or s == CAMERA_SELECTOR_AUTO:
            return None
        return s

    def _register_tools(self, ctx: Any) -> None:
        tools = getattr(ctx, "tools", None)
        if tools is None or not hasattr(tools, "register"):
            return
        tools.register("follow_status", self._tool_follow_status)
        tools.register("stop_follow", self._tool_stop_follow)

    async def _tool_follow_status(self, _args: dict) -> dict:
        """Report the current follow read-back (read-only)."""
        return self._published.to_dict()

    async def _tool_stop_follow(self, _args: dict) -> dict:
        """Disarm the follow behaviour. Only ever stops — an assistant cannot
        start a follow (that requires an operator to designate a subject)."""
        ctx = self._ctx
        if ctx is None:
            return {"ok": False, "reason": "not running"}
        setter = getattr(ctx.config, "set", None)
        if setter is None:
            return {"ok": False, "reason": "no config seam"}
        await setter("active", False)
        return {"ok": True, "active": False}

    async def on_stop(self, ctx: Any) -> None:
        await self._teardown()
        ctx.log.info("follow_me_stopped")

    async def on_disable(self, ctx: Any) -> None:
        await self._teardown()

    async def _teardown(self) -> None:
        if self._loop_task is not None:
            self._loop_task.cancel()
            try:
                await self._loop_task
            except asyncio.CancelledError:
                pass
            self._loop_task = None
        await self._background.close()
        self._tracker.drop()
        self._recovery = None
        self._filter.reset()
        self._filter_track_id = None
        self._range_tier.reset()
        if self._ctx is not None:
            await self._release_lease()
            await self._lease.release(self._ctx)
            self._publish_state(
                self._cfg, phase=PHASE_IDLE, hold_reason=HOLD_INACTIVE, force=True
            )
            await self._background.settle()

    # -- config -------------------------------------------------------

    async def _read_config(self) -> FollowConfig:
        live: dict[str, object] = {}
        for key in _CONFIG_KEYS:
            value = await self._ctx.config.get(key, None)
            if value is not None:
                live[key] = value
        static = dict(getattr(self._ctx, "static_config", {}) or {})
        cfg = FollowConfig.resolve(live, static)
        # Stick nudges fly at once; the config catches up on the write-back.
        self._nudges.settle(cfg)
        return self._nudges.apply_to(cfg)

    def _refresh_config(self, now: float) -> None:
        """Read the per-drone config for the coming iterations: the full key
        set every ``_CONFIG_REFRESH_S``, the live ``active`` toggle else."""
        epoch = self._config_epoch
        self._background.start("config", lambda: self._load_config(now, epoch))

    async def _load_config(self, now: float, epoch: int) -> None:
        await self._nudges.write_back(self._ctx, now)
        if self._cfg is None or (now - self._cfg_read_at) >= _CONFIG_REFRESH_S:
            cfg = await self._read_config()
            if epoch == self._config_epoch:
                self._cfg = cfg
                self._cfg_read_at = now
            return
        active = await self._ctx.config.get("active", None)
        if active is not None and epoch == self._config_epoch:
            self._cfg = replace(self._cfg, active=bool(active))

    def _config_for_tick(self, now: float) -> FollowConfig | None:
        """The config one loop iteration flies; ``None`` before the first is
        read."""
        if self._cfg is None:
            return None
        # A stick nudge reaches the next goal, not the next config read.
        self._cfg = self._nudges.apply_to(self._cfg)
        self._active_camera = self._resolve_designate_camera(
            self._cfg.designate_camera
        )
        # Flown no nearer than the range the follow has allows; the
        # configured values (and the stick nudges on them) are kept.
        self._range_tier.step(now, still=self._still.still)
        # Flown under leaves the pilot reports ahead, never under the
        # lowest follow height (see follow_me.canopy).
        return self._canopy.apply_to(
            self._range_tier.apply_to(self._cfg), now, self._pose_ne(now)
        )

    def _pose_ne(self, now: float) -> tuple[float, float] | None:
        """The vehicle's local north, east while the position is fresh."""
        if not self._pose.position.is_fresh(now):
            return None
        return (self._pose.north_m, self._pose.east_m)

    def _on_height(self, payload: dict[str, Any]) -> None:
        """The pilot's height above ground (``flight.height``)."""
        self._height.on_height(payload, fc_state.monotonic())

    def _on_overhead(self, payload: dict[str, Any]) -> None:
        """The pilot's overhead report (``flight.overhead``) for our lease."""
        if self._lease_id is None or str(payload.get("lease_id")) != str(self._lease_id):
            return
        now = fc_state.monotonic()
        self._canopy.on_overhead(payload, now, self._pose_ne(now))

    # -- detections --------------------------------------------------

    def _on_batch(self, batch: DetectionBatch) -> None:
        # Subscribed to every camera, so filter to the follow camera here:
        # the pinned designate camera, or on auto the designated subject's
        # camera once there is one (any camera before).
        camera = self._follow_camera()
        if camera is not None and str(batch.camera_id) != camera:
            return
        now = fc_state.monotonic()
        fw = getattr(batch, "frame_width", None)
        fh = getattr(batch, "frame_height", None)
        frame_wh = (int(fw), int(fh)) if fw and fh else None
        if frame_wh is not None:
            self._last_frame_wh = frame_wh
        self._latest_batch = batch
        self._latest_batch_s = now
        self._camera = follow_camera(batch, self._cfg)
        tracked_id: int | None = None
        for det in batch.detections or ():
            if det.track_id is not None and det.lock_state is not None:
                tracked_id = int(det.track_id)
                if det.bbox is not None:
                    self._sighting = Sighting(
                        track_id=int(det.track_id),
                        bbox=det.bbox,
                        camera_id=str(batch.camera_id),
                        frame_wh=frame_wh,
                        ts_ms=int(getattr(batch, "ts_ms", 0) or 0),
                        received_s=now,
                        confidence=float(det.confidence),
                        class_label=str(getattr(det, "class_label", "") or ""),
                        embedding=embedding_of(det),
                        ts_sensor_ms=sensor_ts_ms(batch),
                        camera=self._camera,
                    )
                break
        # During a recovery the tracks it gave up on (the lost one, which the
        # engine keeps reporting as lost, and abandoned re-acquire
        # designates) never re-latch the gate. Every other track does: the
        # recovery's own re-acquire designate, or an operator designate,
        # which ends the recovery whatever phase it is in.
        rec = self._recovery
        if rec is not None and tracked_id in rec.excluded_tracks:
            return
        # The shared gate adopts the engine's designated target and never
        # chooses one itself.
        self._tracker.record(batch, now)


__all__ = ["FollowMePlugin", "PLUGIN_ID", "SCAN_TOPIC", "parse_scan"]
