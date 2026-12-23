import type { FirmwareType } from "./types";

/** The plugin config key the tab reads. */
export interface NavigationConfig {
  "firmware.type"?: unknown;
}

const FIRMWARE_TYPES: readonly FirmwareType[] = ["ardupilot", "px4", "betaflight", "inav"];

/** The firmware a plugin config names; the agent's default when it names
 * none, and ``null`` for one the tab does not know. */
export function firmwareFromConfig(next: NavigationConfig | null | undefined): FirmwareType | null {
  const type = next?.["firmware.type"] ?? "ardupilot";
  return typeof type === "string" && (FIRMWARE_TYPES as readonly string[]).includes(type)
    ? (type as FirmwareType)
    : null;
}
