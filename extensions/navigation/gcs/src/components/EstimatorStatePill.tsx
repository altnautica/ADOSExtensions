import type { CSSProperties } from "react";

import { noDataLabel, type Freshness } from "../freshness";
import { tr, type TFn } from "../i18n";
import type { EstimatorState } from "../types";

interface Props {
  t: TFn;
  state: EstimatorState | string | undefined;
  freshness: Freshness;
  /** `data-testid` prefix; the state (or `stale` / `none`) is appended. */
  testId: string;
}

const COLORS: Record<EstimatorState, string> = {
  off: "var(--text-tertiary, #909090)",
  init: "var(--status-warning, #F59E0B)",
  converging: "var(--status-warning, #F59E0B)",
  converged: "var(--status-success, #22C55E)",
  degraded: "var(--status-warning, #F59E0B)",
  failed: "var(--status-error, #F25050)",
};
const MUTED = "var(--text-tertiary, #909090)";

/** The estimator state, or "No data" with its age when the navigation
 * block is stale or has not arrived. */
export function EstimatorStatePill({ t, state, freshness, testId }: Props): JSX.Element {
  if (freshness.kind !== "live") {
    return (
      <span style={pill(MUTED)} data-testid={`${testId}-${freshness.kind}`}>
        <span style={dot(MUTED)} aria-hidden />
        {noDataLabel(t, freshness)}
      </span>
    );
  }
  const known: EstimatorState =
    state !== undefined && state in COLORS ? (state as EstimatorState) : "off";
  return (
    <span style={pill(COLORS[known])} data-testid={`${testId}-${known}`}>
      <span style={dot(COLORS[known])} aria-hidden />
      {tr(t, `navigation.estimatorState.${known}`)}
    </span>
  );
}

const pill = (color: string): CSSProperties => ({
  display: "inline-flex",
  alignItems: "center",
  gap: "0.375rem",
  padding: "0.25rem 0.5rem",
  borderRadius: "999px",
  border: `1px solid ${color}`,
  color,
  fontSize: "0.7rem",
  fontWeight: 600,
});
const dot = (color: string): CSSProperties => ({
  width: "0.5rem",
  height: "0.5rem",
  borderRadius: "50%",
  background: color,
  display: "inline-block",
});
