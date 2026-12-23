import type { CSSProperties } from "react";

import { noDataLabel, type Freshness } from "../freshness";
import { tr, type TFn } from "../i18n";
import type { NavigationTelemetry } from "../types";

type CompanionState = NonNullable<NavigationTelemetry["companionState"]>;

interface Props {
  t: TFn;
  state: NavigationTelemetry["companionState"];
  /** The navigation block's freshness; only a live block names a state. */
  freshness: Freshness;
}

const DOTS: Record<CompanionState, string> = {
  active: "var(--status-success, #22C55E)",
  critical: "var(--status-error, #F25050)",
  terminating: "var(--status-error, #F25050)",
  inactive: "var(--status-warning, #F59E0B)",
};
const MUTED = "var(--text-tertiary, #909090)";

export function CompanionStatusPill({ t, state, freshness }: Props): JSX.Element {
  const known = freshness.kind === "live" && state !== undefined && state in DOTS;
  const dataState = known ? state : freshness.kind === "stale" ? "stale" : "none";
  const word = known
    ? tr(t, `navigation.companion.state.${state}`)
    : noDataLabel(t, freshness);
  const dotStyle: CSSProperties = {
    width: "0.5rem",
    height: "0.5rem",
    borderRadius: "9999px",
    background: known ? DOTS[state] : MUTED,
  };
  return (
    <span style={pillStyle} data-testid="vn-companion-pill" data-state={dataState}>
      <span style={dotStyle} aria-hidden="true" />
      <span>{tr(t, "navigation.companion.pill", { state: word })}</span>
    </span>
  );
}

const pillStyle: CSSProperties = {
  display: "inline-flex",
  alignItems: "center",
  gap: "0.5rem",
  padding: "0.25rem 0.75rem",
  borderRadius: "9999px",
  background: "var(--bg-tertiary, #1B1B1B)",
  color: "var(--text-primary, #EDEDED)",
  border: "1px solid var(--border-default, #222222)",
  fontSize: "0.8125rem",
  fontWeight: 500,
};
