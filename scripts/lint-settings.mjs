/**
 * The settings checks of `lint-manifest.mjs`: the `gcs.contributes.settings[]`
 * sections and `parameters[]` a host draws as the extension's settings panel.
 * The host works around each of these (it drops the drawing, shows a key made
 * readable, or leaves a value without a word), so the author would not see
 * them; here they fail.
 */

import { readFileSync } from "node:fs";

/** The string the host looks up in the extension's locale file: words joined
 * by dots. Anything else is shown as written. */
const STRING_KEY = /^[A-Za-z][\w-]*(\.[\w-]+)+$/;

const PROFILES = ["drone", "ground-station", "compute", "workstation", "visor"];

const isObject = (v) => typeof v === "object" && v !== null && !Array.isArray(v);
const list = (v) => (Array.isArray(v) ? v : []);

/** Drawing kind to the roles it understands, from the SDK's `VISUAL_ROLES`. */
export function loadVisualRoles(path) {
  const block = readFileSync(path, "utf8").match(/VISUAL_ROLES\s*=\s*\{([\s\S]*?)\n\}/);
  if (!block) throw new Error(`no VISUAL_ROLES in ${path}`);
  return new Map(
    [...block[1].matchAll(/"?([\w-]+)"?:\s*\[([^\]]*)\]/g)].map(([, kind, roles]) => [
      kind,
      [...roles.matchAll(/"([^"]+)"/g)].map((m) => m[1]),
    ]),
  );
}

/** Why a declared schema refuses `value`, or null. */
function refusal(schema, value) {
  if (!isObject(schema)) return null;
  if (Array.isArray(schema.enum) && !schema.enum.includes(value)) return `is not one of ${schema.enum.join(", ")}`;
  if (schema.type === "number" || schema.type === "integer") {
    if (typeof value !== "number") return "is not a number";
    if (schema.type === "integer" && !Number.isInteger(value)) return "is not a whole number";
    if (value < (schema.minimum ?? -Infinity)) return `is under the minimum ${schema.minimum}`;
    if (value > (schema.maximum ?? Infinity)) return `is over the maximum ${schema.maximum}`;
  } else if (schema.type && typeof value !== schema.type) return `is not a ${schema.type}`;
  return null;
}

/** The parameter keys a condition tests. */
function conditionKeys(condition) {
  if (!isObject(condition)) return [];
  const group = condition.all ?? condition.any;
  if (group !== undefined) return list(group).flatMap(conditionKeys);
  return [String(condition.key)];
}

/** What a section's drawing says, and the parameters it reads. */
function drawing(visual, roles, at, fail) {
  const keys = [];
  const strings = [];
  if (visual.kind === "steps") {
    for (const step of list(visual.steps)) {
      strings.push(step?.label);
      keys.push(...[step?.duration, step?.distance].filter(Boolean), ...conditionKeys(step?.visible_if));
    }
  } else if (visual.kind === "diagram") {
    strings.push(visual.label);
    for (const shape of list(visual.shapes)) {
      if (!isObject(shape)) continue;
      if (shape.shape === "text") strings.push(shape.text);
      if (shape.shape === "text" && shape.value) keys.push(shape.value);
      if (shape.drag) keys.push(shape.drag);
      const numbers = [...Object.values(shape), ...list(shape.points).flat()];
      keys.push(...numbers.filter((n) => isObject(n) && n.param !== undefined).map((n) => String(n.param)));
    }
  } else if (roles.has(visual.kind)) {
    for (const [role, key] of Object.entries(isObject(visual.bind) ? visual.bind : {})) {
      if (!roles.get(visual.kind).includes(role)) {
        fail(`${at} binds the role '${role}', which a ${visual.kind} drawing does not have (${roles.get(visual.kind).join(", ")})`);
      }
      keys.push(String(key));
    }
  } else {
    fail(`${at} has a drawing of the unknown kind '${visual.kind}' (${[...roles.keys(), "steps", "diagram"].join(", ")})`);
  }
  return { keys, strings };
}

/**
 * Lint the settings of one `gcs.contributes` block. `strings` holds the
 * English locale file; `schemaKeys` the keys of config-schema.json, or null
 * without one. Returns the failures.
 */
export function settingsFailures(contributes, { strings, schemaKeys, roles }) {
  const failures = [];
  const fail = (msg) => failures.push(`FAIL settings: ${msg}`);
  const words = [];

  // A parameter declared inside a section joins that section.
  const sections = new Map();
  const params = [];
  for (const section of list(contributes.settings)) {
    const id = section?.id;
    if (typeof id !== "string") {
      fail("a section has no id");
      continue;
    }
    if (sections.has(id)) fail(`two sections have the id '${id}'`);
    sections.set(id, section);
  }
  for (const p of list(contributes.parameters)) if (isObject(p)) params.push(p);
  for (const [id, section] of sections) {
    for (const p of list(section.parameters)) if (isObject(p)) params.push({ ...p, ui: { ...p.ui, group: id } });
  }
  const byKey = new Map(params.map((p) => [String(p.key), p]));
  const known = (at, key) => {
    if (!byKey.has(key)) fail(`${at} names '${key}', which no parameter declares`);
  };

  const pages = list(contributes.agent_pages).map((p) => p?.id);
  for (const [id, section] of sections) {
    const at = `section '${id}'`;
    words.push(section.title, section.description);
    if (section.page !== undefined && !pages.includes(section.page)) {
      fail(`${at} is drawn on the page '${section.page}', which agent_pages does not declare`);
    }
    for (const profile of list(section.profile)) {
      if (!PROFILES.includes(profile)) fail(`${at} names the unknown profile '${profile}'`);
    }
    if (section.visual !== undefined) {
      const { keys, strings: drawn } = drawing(isObject(section.visual) ? section.visual : {}, roles, at, fail);
      for (const key of new Set(keys)) known(at, key);
      words.push(...drawn);
    }
    for (const preset of list(section.presets)) {
      words.push(preset?.label);
      for (const [key, value] of Object.entries(preset?.values ?? {})) {
        known(`preset '${preset.id}'`, key);
        const why = refusal(byKey.get(key)?.schema, value);
        if (why) fail(`preset '${preset.id}' sets '${key}' to ${value}, which ${why}`);
      }
    }
  }

  for (const p of params) {
    const at = `parameter '${p.key}'`;
    const ui = isObject(p.ui) ? p.ui : {};
    const schema = isObject(p.schema) ? p.schema : {};
    words.push(p.label, ui.label, ui.help, ui.unset, ui.disabled_reason, ui.confirm, ...list(ui.bits).map((b) => b?.label));
    for (const option of list(ui.options)) {
      words.push(option?.label, option?.description);
      const why = refusal(schema, option?.value);
      if (why) fail(`${at} offers the choice ${option?.value}, which ${why}`);
    }
    for (const value of list(schema.enum)) {
      if (typeof value === "string" && !list(ui.options).some((o) => o?.value === value)) words.push(`${p.key}.${value}`);
    }
    if (ui.group === undefined ? sections.size > 0 : !sections.has(ui.group)) {
      fail(`${at} is in the group '${ui.group ?? ""}', which no settings[] section describes`);
    }
    for (const key of [...conditionKeys(ui.visible_if), ...conditionKeys(ui.enabled_if)]) known(`${at} condition`, key);
    const partner = ui.order_with?.below ?? ui.order_with?.above;
    if (partner !== undefined) known(`${at} order_with`, partner);

    if ((p.binding ?? "plugin.config") !== "plugin.config" || p.control !== undefined) continue;
    if (schema.default === undefined && !ui.unset) {
      fail(`${at} has neither a default nor 'unset', so the panel cannot say what applies while nothing is stored`);
    }
    const why = schema.default === undefined ? null : refusal(schema, schema.default);
    if (why) fail(`${at} has the default ${schema.default}, which ${why}`);
    if (schemaKeys && !schemaKeys.has(p.key)) fail(`${at} is not in config-schema.json`);
  }

  for (const text of new Set(words)) {
    if (typeof text === "string" && STRING_KEY.test(text) && typeof strings[text] !== "string") {
      fail(`the string '${text}' is not in locales/en.json (as one flat key)`);
    }
  }
  return failures;
}
