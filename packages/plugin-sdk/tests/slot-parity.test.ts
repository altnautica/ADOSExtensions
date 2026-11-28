/**
 * The SDK's slot list is the host's slot list.
 *
 * Both are generated from the agent's `crates/ados-protocol/slots.toml`: the
 * SDK copy is `src/slots.generated.ts`, Mission Control's is
 * `src/lib/plugins/slots.generated.ts`, and the agent's codegen pins both by
 * hash. When a sibling Mission Control checkout is present the two files are
 * compared byte for byte; the type test below runs everywhere.
 */
import { existsSync, readFileSync } from "node:fs";
import { resolve } from "node:path";

import { describe, expect, it } from "vitest";

import { PLUGIN_SLOTS, type PluginSlotName } from "../src/manifest";

const SDK_COPY = resolve(__dirname, "../src/slots.generated.ts");
const GCS_COPY = resolve(
  __dirname,
  "../../../../ADOSMissionControlGCS/src/lib/plugins/slots.generated.ts",
);

describe("plugin slot parity", () => {
  it.skipIf(!existsSync(GCS_COPY))("matches the host's generated slot registry", () => {
    expect(readFileSync(SDK_COPY, "utf8")).toBe(readFileSync(GCS_COPY, "utf8"));
  });

  it("lists unique dotted slot names", () => {
    expect(new Set(PLUGIN_SLOTS).size).toBe(PLUGIN_SLOTS.length);
    for (const slot of PLUGIN_SLOTS) expect(slot).toMatch(/^[a-z]+(\.[a-z]+)+$/);
  });

  it("does not type-check a slot the host has no registry for", () => {
    // @ts-expect-error connection.protocol exists in no host slot registry.
    const bogus: PluginSlotName = "connection.protocol";
    expect(bogus).toBe("connection.protocol");
  });
});
