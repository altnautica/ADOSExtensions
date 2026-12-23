/** The camera list is written whole, on Save, and never with a row the capture
 * service would refuse. */

import { afterEach, describe, expect, it, vi } from "vitest";
import { cleanup, fireEvent, render, screen, waitFor } from "@testing-library/react";
import type { InlineHostApi } from "@altnautica/plugin-sdk/inline";
import { ToastProvider } from "@altnautica/mapping-ui/components/ui/Toast";
import { HostProvider } from "@altnautica/mapping-ui/host/context";

import messages from "../../../../locales/en.json";
import { CameraRigCard } from "../../../src/components/setup/CameraRigCard";

afterEach(cleanup);

const words = messages.cameraRig;

async function show(stored: Record<string, unknown>) {
  const set = vi.fn((key: string, value: unknown) => {
    stored[key] = value;
    return Promise.resolve();
  });
  const host = {
    node: { deviceId: "d1", profile: "drone" },
    ctx: { config: { onChange: () => () => {} } },
    nodes: { pluginConfig: () => ({ get: () => Promise.resolve({ ...stored }), set }) },
  } as unknown as InlineHostApi;
  render(
    <HostProvider host={host}>
      <ToastProvider>
        <CameraRigCard />
      </ToastProvider>
    </HostProvider>,
  );
  await waitFor(() => expect(screen.getByRole("button", { name: words.add })).toHaveProperty("disabled", false));
  return set;
}

const save = () => screen.getByRole("button", { name: words.save }) as HTMLButtonElement;
const idOf = (n: number) => screen.getByLabelText(words.idOf.replace("{n}", String(n)));

describe("CameraRigCard", () => {
  it("adds a camera beside the stored ones and writes the list once", async () => {
    const set = await show({ "capture.cameras": [{ id: "main" }] });
    fireEvent.click(screen.getByRole("button", { name: words.add }));
    expect(save().disabled).toBe(true);
    expect(screen.getByText(words.needsId)).toBeTruthy();

    fireEvent.change(idOf(2), { target: { value: "main" } });
    expect(screen.getByText(words.sameId)).toBeTruthy();
    fireEvent.change(idOf(2), { target: { value: " belly " } });
    expect(set).not.toHaveBeenCalled();

    fireEvent.click(save());
    await waitFor(() => expect(screen.queryByRole("button", { name: words.save })).toBeNull());
    expect(set.mock.calls).toEqual([
      [
        "capture.cameras",
        [
          { id: "main", role: "primary", enabled: true, reconstruct: true },
          { id: "belly", role: "aux", enabled: true, reconstruct: true },
        ],
      ],
    ]);
  });
});
