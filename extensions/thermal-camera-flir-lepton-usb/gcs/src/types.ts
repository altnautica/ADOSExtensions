/**
 * Shared types for the thermal camera plugin GCS half.
 *
 * `ThermalFrame` is the host-normalised event shape published on the
 * `camera.thermal.frame` topic. The agent ships a lightweight radiometric
 * read-back — the centre-reticle `spot` temperature plus the frame extrema —
 * while the colorized picture rides the video pipeline (the stream leg), so
 * the overlay reads the video leg for the image and this event for the
 * temperatures. A full-frame payload carrying the whole `y16` grid is also
 * accepted (client-side colorize + click-to-spot), so both shapes render.
 */

export type PaletteName = "ironbow" | "rainbow" | "grayscale";

export const PALETTE_NAMES: ReadonlyArray<PaletteName> = [
  "ironbow",
  "rainbow",
  "grayscale",
];

export interface ThermalFrame {
  /**
   * Agent wall-clock time (ms since the epoch) the read-back was measured.
   * The overlay treats a repeat of the same value as no new frame.
   */
  timestampMs?: number;
  /**
   * Agent time (ms since the epoch, drone clock) of the state entry this
   * payload came from, attached by the host. The overlay ages the reading
   * through the plugin SDK's `SampleClock`, which judges the first entry of a
   * run by this stamp and ignores one stamped earlier than the one before.
   */
  ts_ms?: number;
  /** Sequence number from the driver, when the payload carries one. */
  sequence?: number;
  /** Frame width in pixels. */
  width: number;
  /** Frame height in pixels. */
  height: number;
  /**
   * Flat ``Uint16Array`` of length ``width * height`` carrying raw Y16
   * counts. Present only on a full-frame payload; the lightweight agent
   * read-back omits it and carries `spot` instead. Hosts that ship
   * structured-clone-safe transports may pass an Array; both shapes are
   * accepted.
   */
  y16?: ArrayLike<number>;
  /**
   * The agent-computed spot temperature at a reticle position. Present on the
   * lightweight read-back (the agent measured the Y16 grid on the drone); the
   * overlay renders this directly rather than reading pixels client-side.
   */
  spot?: { x: number; y: number; temperatureC: number };
  /** Per-frame extrema in deg C, as reported by the agent. Optional. */
  minC?: number;
  maxC?: number;
  /** Default tlinear resolution (K/count). Defaults to 0.01. */
  resolutionKPerCount?: number;
}

export interface SpotMeterState {
  /** X column in the frame's coordinate system. */
  x: number;
  /** Y row in the frame's coordinate system. */
  y: number;
  /** Most recent reading in deg C, or ``null`` until the first frame. */
  temperatureC: number | null;
}

export interface IsothermConfig {
  enabled: boolean;
  lowerC: number;
  upperC: number;
}

/** The per-drone settings the overlay reads, one flat key each. */
export interface ThermalCameraConfig {
  palette: PaletteName;
  range_mode: "auto" | "fixed";
  range_min_c: number;
  range_max_c: number;
  spot_x: number;
  spot_y: number;
  isotherm_enabled: boolean;
  isotherm_lower_c: number;
  isotherm_upper_c: number;
  alarm_enabled: boolean;
  alarm_threshold_c: number;
}

export const DEFAULT_THERMAL_CONFIG: ThermalCameraConfig = {
  palette: "ironbow",
  range_mode: "auto",
  range_min_c: 0,
  range_max_c: 100,
  spot_x: 80,
  spot_y: 60,
  isotherm_enabled: false,
  isotherm_lower_c: 30,
  isotherm_upper_c: 60,
  alarm_enabled: false,
  alarm_threshold_c: 80,
};

export const KELVIN_C_OFFSET = 273.15;
export const DEFAULT_TLINEAR_RESOLUTION_K_PER_COUNT = 0.01;
