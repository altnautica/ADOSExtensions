/**
 * Shared types for the Follow-Me GCS half.
 *
 * The iframe runs sandboxed with no access to the host's source, so the
 * event shapes the host streams in are mirrored here as plain serializable
 * interfaces.
 *
 * @license GPL-3.0-or-later
 */

import { normalizeHoldReason, type HoldReason } from "./hold-reasons";

/** Lock state words shared with the agent + vision contract. */
export type LockState = "locked" | "uncertain" | "lost";

/** The follow phase the agent publishes. Once the lock is lost the follow
 * predicts, repositions to a vantage point and searches, then holds for the
 * operator. */
export type FollowPhase =
  | "idle"
  | "acquiring"
  | "following"
  | "holding"
  | "predicting"
  | "repositioning"
  | "searching"
  | "holding-await-operator";

const PHASES: readonly FollowPhase[] = [
  "idle",
  "acquiring",
  "following",
  "holding",
  "predicting",
  "repositioning",
  "searching",
  "holding-await-operator",
];

/** The phases in which the follow is looking for a lost subject. */
export const RECOVERY_PHASES: readonly FollowPhase[] = [
  "predicting",
  "repositioning",
  "searching",
];

/** What the follow does when the lock on the subject is lost. */
export type ReacquireMode = "strict" | "smart";

/** What an uncertain lock does: keep following the prediction, or hold. */
export type UncertainMode = "follow" | "hold";

/** The pilot's report on the vantage point it was asked for. */
export type VantageState = "enroute" | "arrived" | "no-vantage";

/** What hides the subject from the vantage point: a trunk or column
 * (`narrow`), or a wall or corner (`wide`). */
export interface Occluder {
  ne: [number, number];
  kind: "narrow" | "wide";
}

/** The predicted subject's spread, as an ellipse on the ground. */
export interface SearchArea {
  centerNe: [number, number];
  semiMajorM: number;
  semiMinorM: number;
  /** Bearing of the major axis from north. */
  headingDeg: number;
}

/** Where the pilot's height above ground came from: read by the downward
 * rangefinder now, the ground level its last reading gave held through a
 * dropout, or the EKF height above the take-off point. */
export type AglSource = "rangefinder" | "held" | "ekf";
const AGL_SOURCES: readonly AglSource[] = ["rangefinder", "held", "ekf"];

/** Where the follow camera geometry came from: the camera roster carried on
 * the detection batches, or the operator's settings (an agent that does not
 * report the roster). With neither there is none, and the follow holds. */
export type CameraGeometrySource = "roster" | "settings";

export type RangeCueKind = "ground" | "box_height" | "lidar";

/** One range cue the agent fused into the subject range. */
export interface RangeCue {
  kind: RangeCueKind;
  rangeM: number;
  sigmaM: number;
}

/** Follow at a distance and an angle, or orbit the subject. */
export type FollowMode = "follow" | "orbit";
export type OrbitDirection = "cw" | "ccw";

/** The topic the agent publishes its follow read-back on (must equal the
 * manifest skill state.topic). */
export const FOLLOW_STATE_TOPIC = "follow.state";

/** The follow read-back the agent publishes on FOLLOW_STATE_TOPIC. */
export interface FollowState {
  active: boolean;
  phase: FollowPhase;
  lockState: LockState | null;
  targetId: number | null;
  /** Detector confidence of the locked subject's latest box. */
  confidence: number | null;
  /** Horizontal range to the subject and its 1-sigma uncertainty. */
  rangeM: number | null;
  rangeSigmaM: number | null;
  rangeCues: RangeCue[];
  targetSpeedMps: number | null;
  aglM: number | null;
  aglSource: AglSource | null;
  distanceSetpointM: number | null;
  heightSetpointM: number | null;
  /** The set follow height was below the lowest allowed and is held there. */
  heightRaised: boolean;
  /** The height flown is lowered under trees the pilot reports ahead (null when not). */
  heightReason: HeightReason | null;
  /** The agent's subject estimate in use: vision cues, the operator's phone
   * alone, or its prediction; null on the follow's own estimate. */
  subjectSource: SubjectSource | null;
  /**
   * The shortest follow distance and orbit radius flown on the range the
   * follow has, whether the set one was shorter and is held at it, and why
   * (null when it is not held).
   */
  standoffMinM: number | null;
  standoffRaised: boolean;
  standoffReason: StandoffReason | null;
  reacquireMode: ReacquireMode;
  uncertainMode: UncertainMode;
  /** Whether a smart loss searches from a vantage point. */
  predictiveSearch: boolean;
  /** Seconds left of the recovery's search budget; 0 outside a recovery. */
  reacquireRemainingS: number;
  searchBudgetS: number;
  /** 0-based widening step while searching, else null. */
  searchStep: number | null;
  searchArea: SearchArea | null;
  /** At most 10 points 0.5 s apart while recovering, else null. */
  predictedPathNe: [number, number][] | null;
  vantageNe: [number, number] | null;
  vantageState: VantageState | null;
  occluder: Occluder | null;
  /** The latched hover point while holding for the operator. */
  holdNe: [number, number] | null;
  /** The resume number the follow has seen; a surface writes this + 1. */
  operatorResumeSeq: number;
  /** Detection frame to goal send, milliseconds. */
  pipelineLatencyMs: number | null;
  /** Pilot goals sent per second over the last 2 s. */
  setpointRateHz: number;
  commanding: boolean;
  /** Flight-controller armed state, as of the last HEARTBEAT. False once
   * that heartbeat goes stale: a remembered arm state is not an observed one. */
  fcArmed: boolean;
  /** Flight controller in a guided/offboard mode that accepts setpoints. */
  fcGuided: boolean;
  /** Which gate is holding, when not commanding. Null while commanding. */
  holdReason: HoldReason | null;
  followMode: FollowMode;
  followAngleDeg: number;
  orbitRadiusM: number;
  orbitRateDps: number;
  orbitDirection: OrbitDirection;
  /** Bearing of the vehicle's ring point from the subject; null outside an orbit. */
  orbitPhaseDeg: number | null;
  /** The pilot motion lease the follow holds (the pilot issues an integer),
   * or null. Shown only as held / none, never as the raw id. */
  leaseId: number | string | null;
  /** The operator nudged the parameters with the sticks this session. */
  nudged: boolean;
  /** The follow camera's horizontal field of view in use, degrees. */
  cameraHfovDeg?: number | null;
  /** The follow camera's mount pitch in use, degrees, negative below the
   * nose (the camera roster's sign). */
  cameraMountPitchDeg?: number | null;
  /** Where that geometry came from; null when the camera has none set. */
  cameraGeometrySource?: CameraGeometrySource | null;
  /** The subject has been faster than the follow's speed limit for 2 s. */
  outpaced: boolean;
  /** The speed limit the subject's speed is compared with, m/s. */
  speedLimitMps: number | null;
  /** The pilot's or the host's own refusal code while the lease or a goal is
   * refused, else null. */
  refusal: string | null;
  /** The likely match the follow asks the operator to confirm
   * (`confirm-subject`), else null. */
  candidateTrackId: number | null;
}

/** The agent emits snake_case keys; normalize to the camelCase shape. */
export interface RawFollowState {
  active?: boolean;
  phase?: FollowPhase | string;
  lock_state?: LockState | null;
  target_id?: number | null;
  confidence?: number | null;
  range_m?: number | null;
  range_sigma_m?: number | null;
  range_cues?: { kind?: string; range_m?: number; sigma_m?: number }[];
  target_speed_mps?: number | null;
  agl_m?: number | null;
  agl_source?: AglSource | string | null;
  distance_setpoint_m?: number | null;
  height_setpoint_m?: number | null;
  height_raised?: boolean;
  height_reason?: string | null;
  subject_source?: string | null;
  refusal?: string | null;
  candidate_track_id?: number | null;
  standoff_min_m?: number | null;
  standoff_raised?: boolean;
  standoff_reason?: string | null;
  reacquire_mode?: ReacquireMode | string;
  uncertain_mode?: string;
  predictive_search?: boolean;
  reacquire_remaining_s?: number;
  search_budget_s?: number;
  search_step?: number | null;
  search_area?: {
    center_ne?: unknown;
    semi_major_m?: number;
    semi_minor_m?: number;
    heading_deg?: number;
  } | null;
  predicted_path_ne?: unknown[] | null;
  vantage_ne?: unknown;
  vantage_state?: string | null;
  occluder?: { ne?: unknown; kind?: string } | null;
  hold_ne?: unknown;
  operator_resume_seq?: number;
  pipeline_latency_ms?: number | null;
  setpoint_rate_hz?: number;
  commanding?: boolean;
  fc_armed?: boolean;
  fc_guided?: boolean;
  hold_reason?: HoldReason | string | null;
  follow_mode?: string;
  follow_angle_deg?: number;
  orbit_radius_m?: number;
  orbit_rate_dps?: number;
  orbit_direction?: string;
  orbit_phase_deg?: number | null;
  lease_id?: number | string | null;
  /** The kind of the last goal sent to the pilot while commanding. */
  goal_kind?: string | null;
  /** Agent wall-clock time of the report, when the host forwards it. */
  ts_ms?: number;
  nudged?: boolean;
  camera_hfov_deg?: number | null;
  camera_mount_pitch_deg?: number | null;
  camera_geometry_source?: CameraGeometrySource | string | null;
  outpaced?: boolean;
  speed_limit_mps?: number | null;
}

/** Empty follow state baseline before the first read-back arrives. */
export const EMPTY_FOLLOW_STATE: FollowState = {
  active: false,
  phase: "idle",
  lockState: null,
  targetId: null,
  confidence: null,
  rangeM: null,
  rangeSigmaM: null,
  rangeCues: [],
  targetSpeedMps: null,
  aglM: null,
  aglSource: null,
  distanceSetpointM: null,
  heightSetpointM: null,
  heightRaised: false,
  heightReason: null,
  subjectSource: null,
  standoffMinM: null,
  standoffRaised: false,
  standoffReason: null,
  reacquireMode: "smart",
  uncertainMode: "follow",
  predictiveSearch: true,
  reacquireRemainingS: 0,
  searchBudgetS: 25,
  searchStep: null,
  searchArea: null,
  predictedPathNe: null,
  vantageNe: null,
  vantageState: null,
  occluder: null,
  holdNe: null,
  operatorResumeSeq: 0,
  pipelineLatencyMs: null,
  setpointRateHz: 0,
  commanding: false,
  fcArmed: false,
  fcGuided: false,
  holdReason: null,
  followMode: "follow",
  followAngleDeg: 180,
  orbitRadiusM: 8,
  orbitRateDps: 10,
  orbitDirection: "cw",
  orbitPhaseDeg: null,
  leaseId: null,
  nudged: false,
  cameraHfovDeg: null,
  cameraMountPitchDeg: null,
  cameraGeometrySource: null,
  outpaced: false,
  speedLimitMps: null,
  refusal: null,
  candidateTrackId: null,
};

/** Map the agent's snake_case read-back onto the camelCase FollowState. */
export function normalizeFollowState(raw: RawFollowState | null): FollowState {
  if (!raw || typeof raw !== "object") return { ...EMPTY_FOLLOW_STATE };
  return {
    active: raw.active === true,
    phase: PHASES.includes(raw.phase as FollowPhase)
      ? (raw.phase as FollowPhase)
      : "idle",
    lockState: normalizeLockState(raw.lock_state),
    targetId: num(raw.target_id),
    confidence: num(raw.confidence),
    rangeM: num(raw.range_m),
    rangeSigmaM: num(raw.range_sigma_m),
    rangeCues: normalizeCues(raw.range_cues),
    targetSpeedMps: num(raw.target_speed_mps),
    aglM: num(raw.agl_m),
    aglSource: AGL_SOURCES.find((s) => s === raw.agl_source) ?? null,
    distanceSetpointM: num(raw.distance_setpoint_m),
    heightSetpointM: num(raw.height_setpoint_m),
    heightRaised: raw.height_raised === true,
    heightReason: normalizeHeightReason(raw.height_reason),
    subjectSource:
      raw.subject_source === "vision" || raw.subject_source === "beacon" || raw.subject_source === "predicted"
        ? raw.subject_source
        : null,
    standoffMinM: num(raw.standoff_min_m),
    standoffRaised: raw.standoff_raised === true,
    standoffReason: raw.standoff_raised === true ? normalizeStandoffReason(raw.standoff_reason) : null,
    reacquireMode: normalizeReacquireMode(raw.reacquire_mode),
    uncertainMode: normalizeUncertainMode(raw.uncertain_mode),
    predictiveSearch: raw.predictive_search === true,
    reacquireRemainingS: num(raw.reacquire_remaining_s) ?? 0,
    searchBudgetS: num(raw.search_budget_s) ?? EMPTY_FOLLOW_STATE.searchBudgetS,
    searchStep: num(raw.search_step),
    searchArea: normalizeSearchArea(raw.search_area),
    predictedPathNe: normalizePath(raw.predicted_path_ne),
    vantageNe: pair(raw.vantage_ne),
    vantageState:
      raw.vantage_state === "enroute" ||
      raw.vantage_state === "arrived" ||
      raw.vantage_state === "no-vantage"
        ? raw.vantage_state
        : null,
    occluder: normalizeOccluder(raw.occluder),
    holdNe: pair(raw.hold_ne),
    operatorResumeSeq: num(raw.operator_resume_seq) ?? 0,
    pipelineLatencyMs: num(raw.pipeline_latency_ms),
    setpointRateHz: num(raw.setpoint_rate_hz) ?? 0,
    commanding: raw.commanding === true,
    fcArmed: raw.fc_armed === true,
    fcGuided: raw.fc_guided === true,
    holdReason: normalizeHoldReason(raw.hold_reason),
    followMode: normalizeFollowMode(raw.follow_mode),
    followAngleDeg: num(raw.follow_angle_deg) ?? 180,
    orbitRadiusM: num(raw.orbit_radius_m) ?? 8,
    orbitRateDps: num(raw.orbit_rate_dps) ?? 10,
    orbitDirection: normalizeOrbitDirection(raw.orbit_direction),
    orbitPhaseDeg: num(raw.orbit_phase_deg),
    leaseId:
      (typeof raw.lease_id === "number" && Number.isFinite(raw.lease_id)) ||
      (typeof raw.lease_id === "string" && raw.lease_id)
        ? (raw.lease_id ?? null)
        : null,
    nudged: raw.nudged === true,
    cameraHfovDeg: num(raw.camera_hfov_deg),
    cameraMountPitchDeg: num(raw.camera_mount_pitch_deg),
    cameraGeometrySource:
      raw.camera_geometry_source === "roster" || raw.camera_geometry_source === "settings"
        ? raw.camera_geometry_source
        : null,
    outpaced: raw.outpaced === true,
    speedLimitMps: num(raw.speed_limit_mps),
    refusal: typeof raw.refusal === "string" && raw.refusal ? raw.refusal : null,
    candidateTrackId: num(raw.candidate_track_id),
  };
}

/** Anything but exactly "orbit" is the follow mode (the agent's rule). */
export function normalizeFollowMode(v: unknown): FollowMode {
  return v === "orbit" ? "orbit" : "follow";
}

/** Anything but exactly "ccw" is clockwise (the agent's rule). */
export function normalizeOrbitDirection(v: unknown): OrbitDirection {
  return v === "ccw" ? "ccw" : "cw";
}

/** Strict unless the value is exactly "smart": an unknown mode must never
 * read as the mode that re-designates on its own. */
export function normalizeReacquireMode(v: unknown): ReacquireMode {
  return v === "smart" ? "smart" : "strict";
}

/** Follow only when the value is exactly "follow": an unknown mode reads as
 * the conservative hold (the agent's rule). */
export function normalizeUncertainMode(v: unknown): UncertainMode {
  return v === "follow" ? "follow" : "hold";
}

/** Why a shorter follow distance or orbit radius is flown farther. */
export type StandoffReason = "camera-range" | "range-unknown" | "subject-standing" | "closing-in";

const STANDOFF_REASONS: readonly StandoffReason[] = ["camera-range", "range-unknown", "subject-standing", "closing-in"];

/** A reason the agent names, or null for one this panel does not know. */
export function normalizeStandoffReason(v: unknown): StandoffReason | null {
  return STANDOFF_REASONS.find((r) => r === v) ?? null;
}

/**
 * Why the follow height flown is lower than the one set: `canopy` (under
 * trees the pilot reports ahead) or `canopy_floor` (held at the lowest
 * follow height, the trees lower still).
 */
export type HeightReason = "canopy" | "canopy_floor";

/** A reason the agent names, or null for none or one this panel does not know. */
export function normalizeHeightReason(v: unknown): HeightReason | null {
  return v === "canopy" || v === "canopy_floor" ? v : null;
}

export type SubjectSource = "vision" | "beacon" | "predicted";

function num(v: unknown): number | null {
  return typeof v === "number" && Number.isFinite(v) ? v : null;
}

function pair(v: unknown): [number, number] | null {
  if (!Array.isArray(v) || v.length !== 2) return null;
  const [a, b] = [num(v[0]), num(v[1])];
  return a === null || b === null ? null : [a, b];
}

function normalizePath(v: unknown): [number, number][] | null {
  if (!Array.isArray(v)) return null;
  const out = v.map(pair).filter((p): p is [number, number] => p !== null);
  return out.length > 0 ? out : null;
}

function normalizeSearchArea(v: RawFollowState["search_area"]): SearchArea | null {
  const center = pair(v?.center_ne);
  const major = num(v?.semi_major_m);
  const minor = num(v?.semi_minor_m);
  const heading = num(v?.heading_deg);
  if (center === null || major === null || minor === null || heading === null) return null;
  return { centerNe: center, semiMajorM: major, semiMinorM: minor, headingDeg: heading };
}

function normalizeOccluder(v: RawFollowState["occluder"]): Occluder | null {
  const ne = pair(v?.ne);
  if (ne === null || (v?.kind !== "narrow" && v?.kind !== "wide")) return null;
  return { ne, kind: v.kind };
}

function normalizeCues(v: RawFollowState["range_cues"]): RangeCue[] {
  if (!Array.isArray(v)) return [];
  const out: RangeCue[] = [];
  for (const c of v) {
    if (
      (c?.kind === "ground" || c?.kind === "box_height" || c?.kind === "lidar") &&
      typeof c.range_m === "number" &&
      typeof c.sigma_m === "number"
    ) {
      out.push({ kind: c.kind, rangeM: c.range_m, sigmaM: c.sigma_m });
    }
  }
  return out;
}

function normalizeLockState(v: unknown): LockState | null {
  if (v === "locked" || v === "uncertain" || v === "lost") return v;
  return null;
}
