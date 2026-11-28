import type { PluginContext } from "@altnautica/plugin-sdk";

/** The panel's text: kept apart from the DOM so a unit test can check it. */
export function helloText(ctx: PluginContext): string {
  return ctx.i18n.t("hello.title");
}
