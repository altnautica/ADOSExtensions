/**
 * The settings panel vocabulary: sections, conditions, drawings and diagrams,
 * with the pure helpers that decide what a panel shows. The Mission Control
 * host carries this file unchanged, and both repositories run the cases in
 * `schema/settings-cases.json` against it, so a plugin can test its settings
 * with the rules the host applies.
 *
 * Everything here is data. A manifest cannot carry an expression or markup: a
 * condition is a fixed comparison, and a drawing's number is a constant or a
 * straight-line map from one parameter.
 */

/** A value one setting holds. */
export type SettingValue = string | number | boolean;

/** Setting values by key. A key without a value is absent or `undefined`. */
export type SettingValues = Readonly<Record<string, SettingValue | undefined>>;

/**
 * When a control is shown or can be used. A comparison may carry several
 * tests; all of them must hold. A setting without a value passes only `not`.
 */
export type SettingCondition =
  | {
      key: string;
      equals?: SettingValue;
      in?: readonly SettingValue[];
      not?: SettingValue;
      min?: number;
      max?: number;
    }
  | { all: readonly SettingCondition[] }
  | { any: readonly SettingCondition[] };

/** One choice of an enum or a small integer range. */
export interface SettingOption {
  value: SettingValue;
  /** i18n key or literal label. */
  label: string;
  /** i18n key or literal, shown by the `cards` widget. */
  description?: string;
  /** Named icon, shown by the `cards` and `segmented` widgets. */
  icon?: string;
  /** Colour ramp the `palette` widget draws, one of `PALETTE_RAMPS`. Absent:
   * the option's own value names the ramp. */
  ramp?: string;
}

/** A set of values an operator can stage with one press. */
export interface SettingsPreset {
  id: string;
  /** i18n key or literal label. */
  label: string;
  values: Readonly<Record<string, SettingValue>>;
}

/** Where a drawing reads what the vehicle reports now: a topic the plugin's
 * agent half publishes, and a (dotted) numeric field of its payload. */
export interface LiveReading {
  topic: string;
  field: string;
}

/** The parameters each built-in drawing understands, by role. A `pitch` or
 * `tilt` counts degrees down from level; an `elevation` counts them up, so -90
 * looks straight down. */
export const VISUAL_ROLES = {
  orbit: ["mode", "distance", "angle", "radius", "direction", "rate"],
  "side-view": ["height", "distance", "tilt", "fov"],
  "camera-cone": ["fov", "pitch", "elevation"],
  "travel-limits": ["pitch_min", "pitch_max", "yaw_min", "yaw_max", "roll_min", "roll_max"],
  band: ["lower", "upper"],
  palette: ["palette"],
  "frame-point": ["x", "y", "width", "height", "zone"],
  gauge: ["value"],
} as const;

/** A built-in drawing bound to parameters by role. */
export type BoundVisualKind = keyof typeof VISUAL_ROLES;

export interface BoundVisual {
  kind: BoundVisualKind;
  /** Role to parameter key. */
  bind: Readonly<Record<string, string>>;
  /** Role to the reading that marks it. */
  live?: Readonly<Record<string, LiveReading>>;
}

/** One step of a `steps` drawing. */
export interface VisualStep {
  /** i18n key or literal label. */
  label: string;
  /** Parameter holding how long the step lasts. */
  duration?: string;
  /** Parameter holding how far it reaches. */
  distance?: string;
  visible_if?: SettingCondition;
}

export interface StepsVisual {
  kind: "steps";
  steps: readonly VisualStep[];
}

/** The canvas of a `diagram`, in drawing units. */
export const DIAGRAM_WIDTH = 400;
export const DIAGRAM_HEIGHT = 280;
/** Most shapes one diagram may hold. */
export const DIAGRAM_MAX_SHAPES = 64;

/** Theme colours a shape can take. */
export const DIAGRAM_TONES = ["ink", "muted", "accent", "good", "warn", "crit"] as const;
export type DiagramTone = (typeof DIAGRAM_TONES)[number];

/** A straight-line map from a parameter to a drawing number. Outside `in` the
 * result stays at the nearer end of `out`. */
export interface DiagramScale {
  param: string;
  in: readonly [number, number];
  out: readonly [number, number];
}

export type DiagramNumber = number | DiagramScale;

interface DiagramStroke {
  tone?: DiagramTone;
  /** Line width. */
  stroke?: number;
  dashed?: boolean;
  /** Fill a closed shape with its tone. */
  fill?: boolean;
  /** Parameter this shape is the handle of. One of the shape's numbers must
   * be a scale of that parameter. */
  drag?: string;
}

export type DiagramShape =
  | ({ shape: "line"; x1: DiagramNumber; y1: DiagramNumber; x2: DiagramNumber; y2: DiagramNumber } & DiagramStroke)
  | ({ shape: "circle"; cx: DiagramNumber; cy: DiagramNumber; r: DiagramNumber } & DiagramStroke)
  /** Degrees clockwise from the top. */
  | ({ shape: "arc"; cx: DiagramNumber; cy: DiagramNumber; r: DiagramNumber; from: DiagramNumber; to: DiagramNumber } & DiagramStroke)
  | ({ shape: "rect"; x: DiagramNumber; y: DiagramNumber; width: DiagramNumber; height: DiagramNumber } & DiagramStroke)
  | ({ shape: "path"; points: readonly (readonly [DiagramNumber, DiagramNumber])[]; closed?: boolean } & DiagramStroke)
  | {
      shape: "text";
      x: DiagramNumber;
      y: DiagramNumber;
      /** i18n key or literal. */
      text?: string;
      /** Parameter whose value is written, with its unit. */
      value?: string;
      size?: number;
      anchor?: "start" | "middle" | "end";
      tone?: DiagramTone;
    };

export interface DiagramVisual {
  kind: "diagram";
  /** What the drawing shows, for assistive technology. */
  label?: string;
  shapes: readonly DiagramShape[];
}

/** A section's drawing. */
export type SettingsVisual = BoundVisual | StepsVisual | DiagramVisual;

/** Colour ramps the `palette` widget and drawing know. */
export const PALETTE_RAMPS = [
  "white_hot",
  "black_hot",
  "grayscale",
  "sepia",
  "ironbow",
  "rainbow",
  "night",
  "aurora",
  "red_hot",
  "jungle",
  "medical",
  "glory_hot",
] as const;
export type PaletteRamp = (typeof PALETTE_RAMPS)[number];

/** Whether `condition` holds for `values`. An empty group never does. */
export function evaluateCondition(condition: SettingCondition, values: SettingValues): boolean {
  if ("all" in condition) {
    return condition.all.length > 0 && condition.all.every((c) => evaluateCondition(c, values));
  }
  if ("any" in condition) return condition.any.some((c) => evaluateCondition(c, values));
  const value = values[condition.key];
  if (condition.equals !== undefined && value !== condition.equals) return false;
  if (condition.in !== undefined && !condition.in.some((v) => v === value)) return false;
  if (condition.not !== undefined && value === condition.not) return false;
  if (condition.min === undefined && condition.max === undefined) return true;
  return (
    typeof value === "number" &&
    (condition.min === undefined || value >= condition.min) &&
    (condition.max === undefined || value <= condition.max)
  );
}

/** Where `at` falls between `from` and `to`, 0 to 1. */
function fraction(at: number, from: number, to: number): number {
  return from === to ? 0 : Math.max(0, Math.min(1, (at - from) / (to - from)));
}

/** A drawing number for `values`; `undefined` while its parameter has no
 * numeric value, and the shape is then left out. */
export function resolveScale(number: DiagramNumber, values: SettingValues): number | undefined {
  if (typeof number === "number") return number;
  const value = values[number.param];
  if (typeof value !== "number" || !Number.isFinite(value)) return undefined;
  return number.out[0] + fraction(value, number.in[0], number.in[1]) * (number.out[1] - number.out[0]);
}

/** The parameter value that `resolveScale` maps to `at`: a dragged handle. */
export function invertScale(scale: DiagramScale, at: number): number {
  return scale.in[0] + fraction(at, scale.out[0], scale.out[1]) * (scale.in[1] - scale.in[0]);
}
