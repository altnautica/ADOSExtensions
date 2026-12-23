/**
 * @module pages/offload/OffloadPage
 * @description Where perception executes for the mounted node: what a drone
 * offloads to right now, or a workstation's GPU. The settings
 * (`reconstruct.offload.*`, `reconstruct.serving.*`) stand below, drawn by the
 * host from the manifest.
 */

import { InfoNote } from "@altnautica/mapping-ui/components/config/ConfigFields";
import { useHost } from "@altnautica/mapping-ui/host/context";
import { translator } from "../../host/i18n";
import { DroneOffload } from "./DroneOffload";
import { WorkstationGpu } from "./WorkstationGpu";

const t = translator("nodeSettings.perception");

export function OffloadPage() {
  const { profile, deviceId } = useHost().node;
  const isServer = profile === "workstation" || profile === "compute";
  return (
    <div className="rec:p-4 rec:pb-0">
      {profile === "drone" && deviceId ? (
        <DroneOffload />
      ) : isServer && deviceId ? (
        <WorkstationGpu deviceId={deviceId} />
      ) : (
        <InfoNote>{t("unsupportedProfile")}</InfoNote>
      )}
    </div>
  );
}
