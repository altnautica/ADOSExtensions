/**
 * Why the follow loop is not commanding, as published by the agent.
 *
 * `commanding: false` alone cannot be read: a disarmed flight controller is
 * a normal pre-flight state, while telemetry that stopped arriving mid-follow
 * is a fault, and both look identical without this. `pose-stale`,
 * `fc-stale` and `height-unknown` are the fault readings.
 *
 * @license GPL-3.0-or-later
 */

const HOLD_REASONS = [
  "inactive",
  "no-lock",
  "lock-uncertain",
  "awaiting-operator",
  "search-exhausted",
  "predictive-search-off",
  "pose-stale",
  "fc-stale",
  "fc-disarmed",
  "height-unknown",
  "no-range",
  "lease-busy",
  "lease-refused",
  "camera-lost",
  "goal-refused",
  "camera-uncalibrated",
  "gimbal-unknown",
  "camera-pose-unknown",
  "zoom-unknown",
  "zoomed-in",
  "confirm-subject",
] as const;

export type HoldReason = (typeof HOLD_REASONS)[number];

/** Hold reasons that mean an input the follow depends on stopped arriving,
 * rather than a normal not-flying-yet state. */
const STALE_HOLD_REASONS: readonly HoldReason[] = ["pose-stale", "fc-stale", "height-unknown"];

/** Whether a hold reason represents a telemetry fault worth flagging. */
export function isStaleHold(reason: HoldReason | null): boolean {
  return reason != null && STALE_HOLD_REASONS.includes(reason);
}

export function normalizeHoldReason(v: unknown): HoldReason | null {
  // An unrecognized reason is dropped rather than rendered raw: a key the
  // locale has no label for would surface as an untranslated token, and a
  // wrong-looking label is worse than none on a status surface.
  return HOLD_REASONS.find((r) => r === v) ?? null;
}
