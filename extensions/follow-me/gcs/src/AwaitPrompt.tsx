/**
 * The hold-for-the-operator prompt: why the follow stopped, and what the
 * operator can do about it. Nothing is sent until a button is pressed.
 *
 * @license GPL-3.0-or-later
 */

import { useState, type CSSProperties } from "react";

import type { PluginContext } from "@altnautica/plugin-sdk";

import { card, mutedLabel, sectionTitle } from "./style";
import type { FollowState } from "./types";
import type { Translate } from "./words";

/** The host command that writes this plugin's own per-drone config. */
const CONFIG_WRITE = "plugin.config.write";

const BUTTON: CSSProperties = {
  font: "inherit",
  fontSize: "0.8rem",
  padding: "0.3rem 0.6rem",
  borderRadius: "0.35rem",
  border: "1px solid var(--border-default, #222222)",
  background: "var(--bg-secondary, #101010)",
  color: "inherit",
  cursor: "pointer",
};

export function AwaitPrompt({
  t,
  ctx,
  follow,
}: {
  t: Translate;
  ctx: PluginContext;
  follow: FollowState;
}): JSX.Element {
  const [error, setError] = useState<string | null>(null);
  const send = (command: string, args: unknown): void => {
    setError(null);
    ctx.command.send(command, args).catch((e: unknown) => {
      setError(t("prompt.notSent", { reason: e instanceof Error ? e.message : String(e) }));
    });
  };
  const reason = follow.holdReason ?? "awaiting-operator";
  // Nothing to resume from with no prediction left or no frames to search
  // in, and in strict re-acquire a resumed search gives up again at once.
  const canResume =
    reason !== "no-range" && reason !== "camera-lost" && follow.reacquireMode !== "strict";
  return (
    <section
      style={{ ...card, borderColor: "var(--status-error, #F25050)" }}
      data-testid="fm-prompt"
      role="alert"
    >
      <h3 style={{ ...sectionTitle, color: "var(--status-error, #F25050)" }} data-testid="fm-prompt-title">
        {t("prompt.title")}
      </h3>
      <p style={{ margin: "0 0 0.5rem", fontSize: "0.8rem" }} data-testid="fm-prompt-body">
        {t(`prompt.body.${reason}`, { id: follow.candidateTrackId ?? "—" })}
      </p>
      <div style={{ display: "flex", flexWrap: "wrap", gap: "0.4rem" }}>
        {canResume ? (
          <button
            type="button"
            style={BUTTON}
            data-testid="fm-prompt-resume"
            onClick={() =>
              send(CONFIG_WRITE, { key: "operator_resume_seq", value: follow.operatorResumeSeq + 1 })
            }
          >
            {t("prompt.action.resume")}
          </button>
        ) : null}
        <button type="button" style={BUTTON} data-testid="fm-prompt-rth" onClick={() => send("rtl", {})}>
          {t("prompt.action.rth")}
        </button>
        <button type="button" style={BUTTON} data-testid="fm-prompt-land" onClick={() => send("land", {})}>
          {t("prompt.action.land")}
        </button>
        <button
          type="button"
          style={BUTTON}
          data-testid="fm-prompt-stop"
          onClick={() => send(CONFIG_WRITE, { key: "active", value: false })}
        >
          {t("prompt.action.stop")}
        </button>
      </div>
      <p style={{ margin: "0.5rem 0 0", fontSize: "0.7rem", ...mutedLabel }} data-testid="fm-prompt-redesignate">
        {t("prompt.action.redesignate")}
      </p>
      {error ? (
        <p style={{ margin: "0.4rem 0 0", fontSize: "0.75rem", color: "var(--status-error, #F25050)" }} data-testid="fm-prompt-error">
          {error}
        </p>
      ) : null}
    </section>
  );
}
