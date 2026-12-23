import type { PluginContext } from "@altnautica/plugin-sdk";

/** The panel's text: kept apart from the DOM so a unit test can check it. */
export function helloText(ctx: PluginContext): string {
  return ctx.i18n.t("hello.title");
}

/** The stored `text_size`, or the manifest's default while none is stored. */
export function textSize(config: unknown): number {
  const size = typeof config === "object" && config !== null && "text_size" in config ? config.text_size : undefined;
  return typeof size === "number" ? size : 12;
}
