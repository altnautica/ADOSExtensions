/**
 * @module pages/offload/WorkstationGpu
 * @description The GPU a workstation runs the detector for drones on, from
 * the node's compute telemetry: reported values only.
 */

import { Cpu } from "lucide-react";

import { InfoNote, ReadRow } from "@altnautica/mapping-ui/components/config/ConfigFields";
import { Section } from "@altnautica/mapping-ui/components/ui/Section";
import { translator } from "../../host/i18n";
import { EMPTY_COMPUTE_NODE, useComputeStore } from "../../stores/compute-store";

const t = translator("nodeSettings.perception");

export function WorkstationGpu({ deviceId }: { deviceId: string }) {
  const gpu = useComputeStore((s) => (s.nodes[deviceId] ?? EMPTY_COMPUTE_NODE).gpu);
  const facts: [string, string | null][] = [
    [t("serving.gpuName"), gpu?.name ?? null],
    [t("serving.gpuCores"), gpu?.cores != null ? String(gpu.cores) : null],
    [t("serving.gpuMemory"), gpu?.unifiedMemoryMb != null ? `${Math.round(gpu.unifiedMemoryMb / 1024)} GB` : null],
    [t("serving.gpuUtil"), gpu?.utilizationPct != null ? `${gpu.utilizationPct.toFixed(0)}%` : null],
  ];
  const known = facts.filter(([, value]) => value !== null);
  return (
    <Section title={t("title")} icon={Cpu} description={t("serving.blurb")}>
      {known.length === 0 ? (
        <InfoNote>{t("serving.gpuUnknown")}</InfoNote>
      ) : (
        known.map(([label, value]) => <ReadRow key={label} label={label} value={value} />)
      )}
    </Section>
  );
}
