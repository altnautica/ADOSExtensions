import { definePlugin } from "@altnautica/plugin-sdk";

import enLocale from "../../locales/en.json";
import { helloText, textSize } from "./hello";

definePlugin({
  id: "__PLUGIN_ID__",
  version: "0.1.0",
  locale: enLocale as Record<string, string>,
  async mount(ctx) {
    const root = document.body;
    root.style.background = "var(--bg, #0c0c0c)";
    root.style.color = "var(--fg, #e6e6e6)";
    root.style.padding = "12px";
    root.textContent = helloText(ctx);
    const applySettings = (config: unknown) => {
      root.style.font = `${textSize(config)}px system-ui, sans-serif`;
    };
    applySettings(null);
    // The host delivers the stored settings on mount and after every save.
    ctx.config.onChange(applySettings);
  },
});
