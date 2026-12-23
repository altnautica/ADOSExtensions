// @vitest-environment happy-dom
import { afterEach, beforeEach, describe, expect, it } from "vitest";

import { createPluginHarness } from "@altnautica/plugin-sdk/harness";

import { mountOverlay } from "../src/overlay";

async function mounted() {
  const harness = createPluginHarness({
    grantedCapabilities: [
      "telemetry.subscribe.thermal",
      "telemetry.subscribe.camera.thermal.frame",
    ],
    mount: () => undefined,
  });
  await harness.start();
  const handle = await mountOverlay(harness.ctx, document);
  harness.pushTelemetry("thermal", { connected: true, palette: "ironbow" });
  harness.pushTelemetry("camera.thermal.frame", {
    timestampMs: Date.now(),
    width: 160,
    height: 120,
    spot: { x: 80, y: 60, temperatureC: 85 },
  });
  return { harness, handle };
}

const isHot = () =>
  document
    .querySelector(".thm-overlay__readout")
    ?.classList.contains("thm-overlay__readout--hot");

describe("overlay settings", () => {
  beforeEach(() => {
    document.body.innerHTML = "";
  });
  afterEach(() => {
    document.body.innerHTML = "";
  });

  it("raises the alarm at the stored temperature, and only while it is on", async () => {
    const { harness, handle } = await mounted();
    expect(isHot()).toBe(false);
    harness.pushConfig({ alarm_enabled: true });
    expect(isHot()).toBe(true);
    harness.pushConfig({ alarm_enabled: true, alarm_threshold_c: 90 });
    expect(isHot()).toBe(false);
    handle.unmount();
  });
});
