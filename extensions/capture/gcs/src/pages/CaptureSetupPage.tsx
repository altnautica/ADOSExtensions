/**
 * Capture setup (an Agent page on a drone or Visor): the cameras a session
 * records. Every other setting stands below, drawn by the host from the
 * manifest.
 */

import { CameraRigCard } from "../components/setup/CameraRigCard";

export function CaptureSetupPage() {
  return (
    <div className="cap:p-4 cap:pb-0">
      <CameraRigCard />
    </div>
  );
}
