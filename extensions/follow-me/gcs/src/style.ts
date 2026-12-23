/**
 * Shared inline styling helpers for the Follow-Me iframe surfaces.
 *
 * The sandboxed iframe has no access to the host's Tailwind classes, so
 * colors and small style fragments are defined here as plain values that
 * fall back to dark-theme defaults and pick up host theme vars when the
 * host streams them in.
 *
 * @license GPL-3.0-or-later
 */

import type { CSSProperties } from "react";

import type { FollowPhase, LockState } from "./types";

/** Border/text color for a lock state: green locked, amber uncertain, red
 * lost. Untracked detections fall back to a neutral tertiary tone. */
export function lockColor(lockState: LockState | null): string {
  switch (lockState) {
    case "locked":
      return "var(--status-success, #22C55E)";
    case "uncertain":
      return "var(--status-warning, #F59E0B)";
    case "lost":
      return "var(--status-error, #F25050)";
    default:
      return "var(--text-tertiary, #909090)";
  }
}

/** Colour for a follow phase, from the HUD tokens the host theme streams in
 * (with dark-theme fallbacks). The phase is always shown with its word too, so
 * colour is never the only signal. */
export function phaseColor(phase: FollowPhase): string {
  switch (phase) {
    case "following":
      return "var(--hud-track, #FF5A1F)";
    case "predicting":
    case "repositioning":
    case "searching":
      return "var(--hud-coast, #f59e0b)";
    case "holding-await-operator":
      return "var(--status-error, #F25050)";
    case "holding":
      return "var(--hud-warn, #f59e0b)";
    case "acquiring":
      return "var(--hud-track, #FF5A1F)";
    default:
      return "var(--text-tertiary, #909090)";
  }
}

export const card: CSSProperties = {
  background: "var(--bg-secondary, #101010)",
  border: "1px solid var(--border-default, #222222)",
  borderRadius: "0.5rem",
  padding: "0.75rem 0.875rem",
};

export const sectionTitle: CSSProperties = {
  margin: "0 0 0.5rem 0",
  fontSize: "0.75rem",
  fontWeight: 600,
  textTransform: "uppercase",
  letterSpacing: "0.04em",
  color: "var(--text-secondary)",
};

export const labelRow: CSSProperties = {
  display: "flex",
  justifyContent: "space-between",
  alignItems: "center",
  gap: "0.75rem",
  fontSize: "0.8125rem",
  padding: "0.25rem 0",
};

/** Every row label reads in the same muted tone. */
export const mutedLabel: CSSProperties = {
  color: "var(--text-secondary)",
};
