# create-ados-plugin

Scaffold a new ADOS plugin from a template. Four templates: `gcs-only`,
`agent-only` (Python), `hybrid` (Python agent half plus a GCS half) and
`rust-agent`.

The scaffolder is not published to a package registry. Run it from a clone
of ADOSExtensions; the generated plugin links the plugin SDK, the packer and
the signer from that clone.

## Usage

```sh
git clone https://github.com/altnautica/ADOSExtensions
pnpm -C ADOSExtensions install
pnpm -C ADOSExtensions/packages/plugin-sdk build

node ADOSExtensions/packages/create-ados-plugin/bin/cli.mjs my-plugin
# or unattended
node ADOSExtensions/packages/create-ados-plugin/bin/cli.mjs my-plugin \
  --half hybrid --id com.example.my-plugin --author "You" --signer you-2026-A
```

The CLI prompts for missing values. With `--half`, `--id`, `--author`,
`--signer`, or piped input, it runs unattended.

The Python and Rust agent halves build against an ADOSDroneAgent checkout:
by default the one cloned beside ADOSExtensions, or the path given with
`--agent <path>`. Python agent tests run through `ados plugin test .`
(install the agent checkout with `pip install -e .`, or set `ADOS_CLI` to
its `ados` command); the Rust template takes `ados-sdk` from the checkout by
path.

## What you get

- `manifest.yaml` (schema version 2) with the template's permissions and
  `contributes` block
- A GCS bundle (`gcs/src/plugin.ts`) with Vitest tests, for gcs-only and
  hybrid, with the SDK linked as `link:<clone>/packages/plugin-sdk`
- A Python agent half (`agent/plugin.py`) typed against
  `ados.sdk.PluginContext`, tested with `PluginTestHarness`, for agent-only
  and hybrid
- A Rust agent half (`agent/` crate on `ados_sdk::run_plugin`) with unit
  tests and its own `scripts/pack-rust.sh`, for rust-agent
- `pnpm lint`, `pnpm archive` and `pnpm sign` scripts wired to the clone's
  `scripts/lint-manifest.mjs`, `scripts/pack.sh` and `scripts/sign.sh`
- A `.gitignore` that keeps signing keys (`*.pem`, `*.key`), `.env*` and
  build output out of the plugin repo. `pnpm sign` reads the key path from
  `ADOS_SIGNING_KEY`; keep the key outside the plugin directory.

The **hybrid** template is the living "everything a plugin can do"
example. It demonstrates the full platform from one manifest:

- a flight **Skill** in the cockpit Skill Bar,
- a **node-detail tab** (the `node.detail.tab` slot, narrowed to the
  `drone` profile),
- native declarative **settings** (`contributes.settings` and
  `contributes.parameters`): a section with a drawing, a range slider, a
  choice of words, and a **model picker** bound to `engine.detector`,
- and a **model requirement** (`contributes.models`) with per-board
  variants, shipped commented out until you point it at a real artifact
  and its sha256.

The **gcs-only** template has one settings section with one drawing. The
other templates stay minimal.

## License

GPL-3.0-or-later.
