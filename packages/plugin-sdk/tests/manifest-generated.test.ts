/**
 * `src/manifest.generated.ts` is current with `schema/plugin-manifest.schema.json`,
 * and that schema is the agent's (byte copy, checked when a sibling agent
 * checkout is present).
 */
import { existsSync, readFileSync } from "node:fs";
import { resolve } from "node:path";

import { describe, expect, it } from "vitest";

// @ts-expect-error untyped build script
import { OUT_PATH, SCHEMA_PATH, render } from "../scripts/gen-manifest.mjs";

const AGENT_SCHEMA = resolve(
  __dirname,
  "../../../../ADOSDroneAgent/schemas/plugin-manifest.schema.json",
);

describe("generated manifest types", () => {
  it("are current with the schema copy", async () => {
    expect(readFileSync(OUT_PATH, "utf8")).toBe(await render());
  }, 30_000);

  it.skipIf(!existsSync(AGENT_SCHEMA))("read the agent's schema", () => {
    expect(readFileSync(SCHEMA_PATH, "utf8")).toBe(readFileSync(AGENT_SCHEMA, "utf8"));
  });
});
