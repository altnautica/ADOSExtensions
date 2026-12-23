import { describe, expect, it } from "vitest";

import {
  contributesModel,
  defaultFor,
  evaluateCondition,
  invertScale,
  resolveScale,
  type DiagramNumber,
  type DiagramScale,
  type ParameterSchema,
  type SettingCondition,
  type SettingValues,
} from "../src/index";
import cases from "../schema/settings-cases.json";

describe("the shared settings cases", () => {
  it.each(cases.evaluateCondition)("condition: $name", ({ condition, values, expected }) => {
    expect(evaluateCondition(condition as SettingCondition, values as SettingValues)).toBe(expected);
  });

  it.each(cases.defaultFor)("default: $name", ({ schema, expected }) => {
    expect(defaultFor(schema as ParameterSchema) ?? null).toBe(expected);
  });

  it.each(cases.resolveScale)("scale: $name", ({ number, values, expected }) => {
    expect(resolveScale(number as DiagramNumber, values as SettingValues) ?? null).toBe(expected);
  });

  it.each(cases.invertScale)("inverse scale: $name", ({ scale, at, expected }) => {
    expect(invertScale(scale as unknown as DiagramScale, at)).toBeCloseTo(expected, 9);
  });
});

describe("a settings section", () => {
  it("types a section with a drawing, presets and a diagram handle", () => {
    const model = contributesModel({
      settings: [
        {
          id: "position",
          title: "settings.position.title",
          visual: { kind: "orbit", bind: { distance: "distance_m" } },
          presets: [{ id: "close", label: "Close", values: { distance_m: 4 } }],
        },
        {
          id: "arm",
          collapsed: true,
          visual: {
            kind: "diagram",
            shapes: [
              { shape: "circle", cx: { param: "arm_mm", in: [0, 50], out: [40, 360] }, cy: 140, r: 8, drag: "arm_mm" },
            ],
          },
        },
      ],
    });
    const visual = model.settings?.[1]?.visual;
    if (visual?.kind !== "diagram") throw new Error("the diagram lost its kind");
    const shape = visual.shapes[0];
    if (shape?.shape !== "circle") throw new Error("the circle lost its shape");
    expect(resolveScale(shape.cx, { arm_mm: 50 })).toBe(360);
  });
});
