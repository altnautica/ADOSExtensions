/**
 * The cameras a session records (`capture.cameras`): one row each, by the
 * vision engine's camera id. The list is one setting, so edits wait here until
 * Save writes them together; nothing is written while a row has no id or two
 * rows share one.
 */

import { useState } from "react";
import { Camera, Plus, Trash2 } from "lucide-react";

import { InfoNote, usePluginConfig } from "@altnautica/mapping-ui/components/config/ConfigFields";
import { Button } from "@altnautica/mapping-ui/components/ui/Button";
import { Section } from "@altnautica/mapping-ui/components/ui/Section";
import { Select } from "@altnautica/mapping-ui/components/ui/Select";
import { useToast } from "@altnautica/mapping-ui/components/ui/Toast";
import { useHost } from "@altnautica/mapping-ui/host/context";
import { translator } from "../../host/i18n";

const t = translator("cameraRig");

const CAMERAS_KEY = "capture.cameras";
const ROLES = ["primary", "aux", "down", "left", "right", "back", "up"];

interface RigCamera {
  id: string;
  role: string;
  enabled: boolean;
  reconstruct: boolean;
}

/** The stored list; an entry's absent fields take the capture service's defaults. */
export function readCameras(raw: unknown): RigCamera[] {
  return (Array.isArray(raw) ? raw : [])
    .filter((c): c is Record<string, unknown> => typeof c === "object" && c !== null && !Array.isArray(c))
    .map((c) => ({
      id: typeof c.id === "string" ? c.id : "",
      role: typeof c.role === "string" ? c.role : "primary",
      enabled: c.enabled !== false,
      reconstruct: c.reconstruct !== false,
    }));
}

function Check({ label, checked, onChange }: { label: string; checked: boolean; onChange: (on: boolean) => void }) {
  return (
    <label className="cap:flex cap:min-h-8 cap:cursor-pointer cap:items-center cap:gap-1.5 cap:text-xs cap:text-text-secondary">
      <input type="checkbox" checked={checked} onChange={(e) => onChange(e.target.checked)} className="cap:accent-accent-primary" />
      {label}
    </label>
  );
}

export function CameraRigCard() {
  const { config, setValue, error } = usePluginConfig(useHost().node.deviceId);
  const { toast } = useToast();
  const [draft, setDraft] = useState<RigCamera[] | null>(null);
  const [saving, setSaving] = useState(false);

  const cameras = draft ?? readCameras(config?.[CAMERAS_KEY]);
  const ids = cameras.map((c) => c.id.trim());
  const problem = ids.includes("") ? t("needsId") : new Set(ids).size < ids.length ? t("sameId") : null;
  const change = (at: number, patch: Partial<RigCamera>) =>
    setDraft(cameras.map((c, i) => (i === at ? { ...c, ...patch } : c)));

  const save = async () => {
    setSaving(true);
    try {
      await setValue(CAMERAS_KEY, cameras.map((c) => ({ ...c, id: c.id.trim() })));
      setDraft(null);
      toast(t("saved"), "success");
    } catch (err) {
      toast(err instanceof Error ? err.message : t("saveFailed"), "error");
    } finally {
      setSaving(false);
    }
  };

  return (
    <Section title={t("title")} icon={Camera} description={t("description")}>
      {error && <InfoNote>{error}</InfoNote>}
      {config !== null && cameras.length === 0 && <p className="cap:text-xs cap:text-text-tertiary">{t("empty")}</p>}
      {cameras.map((camera, i) => {
        const name = camera.id || String(i + 1);
        return (
          <div key={i} className="cap:flex cap:flex-wrap cap:items-center cap:gap-x-4 cap:gap-y-1.5">
            <input
              aria-label={t("idOf", { n: i + 1 })}
              value={camera.id}
              placeholder={t("id")}
              spellCheck={false}
              onChange={(e) => change(i, { id: e.target.value })}
              className="cap:h-8 cap:w-44 cap:rounded cap:border cap:border-border-default cap:bg-bg-tertiary cap:px-2.5 cap:font-mono cap:text-xs cap:text-text-primary cap:outline-none cap:focus:border-accent-primary"
            />
            <div role="group" aria-label={t("roleOf", { name })} className="cap:w-32">
              <Select
                options={ROLES.map((value) => ({ value, label: t(`role.${value}`) }))}
                value={camera.role}
                onChange={(role) => change(i, { role })}
              />
            </div>
            <Check label={t("enabled")} checked={camera.enabled} onChange={(enabled) => change(i, { enabled })} />
            <Check label={t("reconstruct")} checked={camera.reconstruct} onChange={(reconstruct) => change(i, { reconstruct })} />
            <Button
              variant="ghost"
              size="sm"
              aria-label={t("remove", { name })}
              icon={<Trash2 size={13} aria-hidden />}
              onClick={() => setDraft(cameras.filter((_, j) => j !== i))}
            />
          </div>
        );
      })}
      <div className="cap:flex cap:flex-wrap cap:items-center cap:gap-2 cap:pt-1">
        <Button
          variant="secondary"
          size="sm"
          disabled={config === null}
          icon={<Plus size={13} aria-hidden />}
          onClick={() =>
            setDraft([...cameras, { id: "", role: cameras.length === 0 ? "primary" : "aux", enabled: true, reconstruct: true }])
          }
        >
          {t("add")}
        </Button>
        {draft !== null && (
          <>
            <Button size="sm" loading={saving} disabled={problem !== null} onClick={() => void save()}>
              {t("save")}
            </Button>
            <Button variant="ghost" size="sm" disabled={saving} onClick={() => setDraft(null)}>
              {t("discard")}
            </Button>
            {problem && (
              <span role="status" className="cap:text-xs cap:text-status-warning">
                {problem}
              </span>
            )}
          </>
        )}
      </div>
    </Section>
  );
}
