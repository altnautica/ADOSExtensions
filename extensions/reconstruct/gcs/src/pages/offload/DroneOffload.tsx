/**
 * @module pages/offload/DroneOffload
 * @description What this drone offloads perception to right now (the host's
 * perception tier, re-read on an interval), and the paired workstations it
 * could use with the address to enter to always use one.
 */

import { useEffect, useState } from "react";
import { Layers } from "lucide-react";

import { ReadRow } from "@altnautica/mapping-ui/components/config/ConfigFields";
import { Section } from "@altnautica/mapping-ui/components/ui/Section";
import { useHost } from "@altnautica/mapping-ui/host/context";
import { usePairedNodes } from "@altnautica/mapping-ui/hooks/use-paired-nodes";
import { NO_DATA_GLYPH } from "@altnautica/mapping-ui/lib/utils";
import { translator } from "../../host/i18n";
import { nodeLabelForAddr } from "../../lib/nodes/node-label";
import { nodeToOffloadAddr } from "../../lib/vision/offload-target";

const t = translator("nodeSettings.perception");

/** How often the active offload target is re-read, in ms. */
const TIER_POLL_MS = 5000;

/** The active target: a `host:port`, null when not offloading, or undefined
 * while unknown (no read landed yet, or the last read was refused). */
type ActiveTarget = string | null | undefined;

function useActiveOffloadTarget(): ActiveTarget {
  const host = useHost();
  const [target, setTarget] = useState<ActiveTarget>(undefined);
  useEffect(() => {
    let cancelled = false;
    const read = () => {
      host.ctx.perception.readTier().then(
        (info) => {
          if (!cancelled) setTarget(info.offloadTarget);
        },
        () => {
          if (!cancelled) setTarget(undefined);
        },
      );
    };
    read();
    const id = setInterval(read, TIER_POLL_MS);
    return () => {
      cancelled = true;
      clearInterval(id);
    };
  }, [host]);
  return target;
}

export function DroneOffload() {
  const nodes = usePairedNodes();
  const activeTarget = useActiveOffloadTarget();
  // The address the host reports, named by the paired node serving it.
  const active = activeTarget ? nodeLabelForAddr(activeTarget, nodes) : null;
  const workstations = nodes.filter((n) => n.profile === "workstation" || n.profile === "compute");

  return (
    <Section title={t("title")} icon={Layers} description={t("offload.blurb")}>
      <ReadRow
        label={t("offload.activeLabel")}
        value={active ? active.label : activeTarget === null ? t("offload.activeNone") : NO_DATA_GLYPH}
      />
      <div className="rec:border-t rec:border-border-default rec:pt-2">
        <p className="rec:text-xs rec:text-text-tertiary">
          {workstations.length === 0 ? t("offload.noWorkstation") : t("offload.workstations")}
        </p>
        {workstations.map((n) => (
          <ReadRow key={n.deviceId} label={n.name || n.deviceId} value={nodeToOffloadAddr(n) ?? t("offload.noAddress")} />
        ))}
      </div>
    </Section>
  );
}
