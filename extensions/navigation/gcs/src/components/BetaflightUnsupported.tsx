import type { CSSProperties } from "react";

import type { PluginContext } from "@altnautica/plugin-sdk";

import { tr } from "../i18n";

const LINES = ["estimator", "ekf", "upstream", "crossFlash"];

export function BetaflightUnsupported({ ctx }: { ctx: PluginContext }): JSX.Element {
  const t = ctx.i18n.t;
  return (
    <section style={card} data-testid="vn-betaflight-unsupported">
      <h3 style={heading}>{tr(t, "navigation.params.betaflight.title")}</h3>
      <ul style={list}>
        {LINES.map((id) => (
          <li key={id}>{tr(t, `navigation.params.betaflight.lines.${id}`)}</li>
        ))}
      </ul>
    </section>
  );
}

const card: CSSProperties = {
  background: "var(--bg-secondary, #101010)",
  border: "1px solid var(--border-default, #222222)",
  borderRadius: "0.5rem",
  padding: "0.875rem 1rem",
  color: "var(--text-secondary, #B4B4B4)",
  display: "flex",
  flexDirection: "column",
  gap: "0.5rem",
};
const heading: CSSProperties = {
  fontSize: "0.8125rem",
  fontWeight: 600,
  margin: 0,
  color: "var(--text-primary, #EDEDED)",
};
const list: CSSProperties = {
  fontSize: "0.8125rem",
  color: "var(--text-secondary, #B4B4B4)",
  margin: 0,
  paddingLeft: "1.25rem",
};
