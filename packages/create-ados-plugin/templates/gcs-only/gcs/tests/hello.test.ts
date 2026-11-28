import { describe, expect, it } from "vitest";

import { createPluginContext, MemoryTransport, PluginClient } from "@altnautica/plugin-sdk";

import enLocale from "../../locales/en.json";
import { helloText } from "../src/hello";

/** A context over an in-memory transport: the same shape the host provides,
 * with no iframe. */
function makeCtx() {
  const client = new PluginClient({ transport: new MemoryTransport() });
  return createPluginContext({ client, locale: enLocale as Record<string, string> });
}

describe("hello panel", () => {
  it("shows the localized title", () => {
    expect(helloText(makeCtx())).toBe("Hello from a plugin");
  });
});
