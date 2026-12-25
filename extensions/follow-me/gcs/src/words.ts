/**
 * The follow read-back in the locale's words: why it holds, and the mode and
 * geometry it flies.
 *
 * @license GPL-3.0-or-later
 */

import type { HoldReason } from "./hold-reasons";
import type { FollowState } from "./types";

export type Translate = (key: string, params?: Record<string, string | number>) => string;

/** The locale key for a hold reason label. */
export function holdReasonLabelKey(reason: HoldReason): string {
  const camel = reason.replace(/-([a-z])/g, (_m, c: string) => c.toUpperCase());
  return `hold.${camel}`;
}

/** The refusal codes the locale words (`refusal.<code>`). */
const REFUSALS: readonly string[] = [
  "no_obstacle_data",
  "operator_hold",
  "firmware_unsupported",
  "vehicle_class",
  "not_holder",
  "pilot_timeout",
  "goal_timeout",
  "unavailable",
];

/** Why the follow holds: the refusal's own reason when the pilot gave one,
 * else the hold reason's label. */
export function holdText(f: Pick<FollowState, "holdReason" | "refusal">, t: Translate): string | null {
  if (f.holdReason === null) return null;
  if (f.refusal && (f.holdReason === "lease-refused" || f.holdReason === "goal-refused")) {
    return REFUSALS.includes(f.refusal) ? t(`refusal.${f.refusal}`) : t("refusal.other", { code: f.refusal });
  }
  return t(holdReasonLabelKey(f.holdReason));
}

/** "Follow 180° · 8 m" or "Orbit 8 m · 10°/s · Clockwise", built from the
 * locale so the mode and direction words are translated. */
export function modeSummary(f: FollowState, distanceM: number | null, t: Translate): string {
  const mode = t(`follow_mode.${f.followMode}`);
  if (f.followMode === "orbit") {
    return t("mode.orbitSummary", {
      mode,
      radius: t("unit.m", { value: f.orbitRadiusM }),
      rate: t("unit.dps", { value: f.orbitRateDps }),
      direction: t(`orbit_direction.${f.orbitDirection}`),
    });
  }
  const angle = t("unit.deg", { value: Math.round(f.followAngleDeg) });
  if (distanceM == null) return t("mode.followSummaryNoDistance", { mode, angle });
  return t("mode.followSummary", {
    mode,
    angle,
    distance: t("unit.m", { value: distanceM }),
  });
}
