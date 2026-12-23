/**
 * What an extension's own page needs beside the settings the host draws from
 * the manifest: this extension's per-node config, for a setting the manifest
 * format has no control for (a list), and rows for reported facts.
 */

import { useCallback, useEffect, useState, type ReactNode } from "react";

import { useHost } from "../../host/context";
import { translator } from "../../host/i18n";

const t = translator("config");

export type ConfigRecord = Record<string, unknown>;
export type SetConfigValue = (key: string, value: unknown) => Promise<void>;

export interface PluginConfigState {
  /** The node's plugin config by flat key, or null until the first read lands. */
  config: ConfigRecord | null;
  /** Write one key, then re-read so `config` holds the persisted value.
   * Rejects when the write fails. */
  setValue: SetConfigValue;
  /** Why the last read failed, or null. */
  error: string | null;
}

/**
 * This extension's plugin config on `deviceId`: read once through the node's
 * agent, kept current by the host's config push when `deviceId` is the mounted
 * node, and re-read after every write.
 */
export function usePluginConfig(deviceId: string | null): PluginConfigState {
  const host = useHost();
  const [state, setState] = useState<{ deviceId: string; config: ConfigRecord | null; error: string | null } | null>(
    null,
  );

  const reload = useCallback(
    async (id: string): Promise<void> => {
      try {
        const next = await host.nodes.pluginConfig(id).get();
        setState({ deviceId: id, config: next, error: null });
      } catch (err) {
        setState((prev) => ({
          deviceId: id,
          config: prev && prev.deviceId === id ? prev.config : null,
          error: err instanceof Error ? err.message : String(err),
        }));
      }
    },
    [host],
  );

  useEffect(() => {
    if (!deviceId) return;
    let cancelled = false;
    void reload(deviceId);
    const unsubscribe =
      deviceId === host.node.deviceId
        ? host.ctx.config.onChange<unknown>((next) => {
            if (!cancelled && typeof next === "object" && next !== null && !Array.isArray(next)) {
              setState({ deviceId, config: next as ConfigRecord, error: null });
            }
          })
        : null;
    return () => {
      cancelled = true;
      unsubscribe?.();
    };
  }, [host, deviceId, reload]);

  const setValue = useCallback<SetConfigValue>(
    async (key, value) => {
      if (!deviceId) throw new Error(t("applyFailed"));
      await host.nodes.pluginConfig(deviceId).set(key, value);
      await reload(deviceId);
    },
    [host, deviceId, reload],
  );

  const current = state && state.deviceId === deviceId ? state : null;
  return { config: current?.config ?? null, setValue, error: current?.error ?? null };
}

/** A label and a reported value; a null or empty one says "not reported"
 * rather than rendering a blank. */
export function ReadRow({ label, value }: { label: string; value: string | null }) {
  return (
    <div className="map:flex map:min-h-8 map:items-center map:justify-between map:gap-3">
      <span className="map:text-xs map:text-text-secondary">{label}</span>
      <span className="map:min-w-0 map:truncate map:text-right map:font-mono map:text-xs map:text-text-primary">
        {value != null && value.length > 0 ? (
          value
        ) : (
          <span className="map:text-text-tertiary">{t("notReported")}</span>
        )}
      </span>
    </div>
  );
}

/** A muted explanatory note. */
export function InfoNote({ children }: { children: ReactNode }) {
  return (
    <div className="map:rounded map:border map:border-border-default/60 map:bg-bg-tertiary/40 map:px-3 map:py-2 map:text-[11px] map:text-text-tertiary">
      {children}
    </div>
  );
}
