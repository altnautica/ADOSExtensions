# AGENTS.md - ADOSExtensions

Agent instructions for the first-party ADOS plugin extensions. Each extension
can include a GCS half, an agent half, a manifest, locales, tests, packaging
output and its own changelog. Identify the extension you are touching before
changing shared workspace files, and build and test only that extension unless
shared tooling changed.

## Stack and Commands

pnpm workspaces for the TypeScript and React GCS halves; a uv workspace
(Python 3.11) and a root Cargo workspace for the agent halves.

```bash
pnpm install
pnpm typecheck                     # first, across the workspace

# GCS halves: one build + test pair per extension.
pnpm build:thermal-camera          pnpm test:thermal-camera
pnpm build:mavlink-gimbal-v2       pnpm test:mavlink-gimbal-v2
pnpm build:follow-me               pnpm test:follow-me
pnpm build:siyi-pod                pnpm test:siyi-pod
pnpm build:navigation              pnpm test:navigation
pnpm build:capture                 pnpm test:capture
pnpm build:reconstruct             pnpm test:reconstruct
pnpm test:mapping-ui

# Manifest against the code it describes (permissions, slots, versions).
node scripts/lint-manifest.mjs extensions/<name>/manifest.yaml
```

Python agent halves run from the uv workspace at the repo root, one extension
per pytest run: several extensions share test-module basenames, so collecting
two agent suites in one invocation is an import-file mismatch.

```bash
uv sync --all-packages --all-extras --group dev
uv run pytest extensions/follow-me/agent/tests
uv run pytest extensions/mavlink-gimbal-v2/agent/tests
uv run pytest extensions/siyi-pod/agent/tests
uv run pytest extensions/thermal-camera-flir-lepton-usb/agent/tests
```

Rust agent halves and the shared crates build against a sibling
`ADOSDroneAgent` checkout: `cargo test -p navigation`, and likewise
`capture-service`, `capture-link`, `reconstruct-node`, `reconstruct-offload`,
`ados-scan2d`, `ados-livemap` and `ados-voxmap`.

Packing asserts both halves are present, so pack before you claim an extension
ships: `./scripts/pack.sh <name>` (python or gcs-only) or
`./scripts/pack-rust.sh <name>` (rust agent half).

## Repository Map

- Extensions in `extensions/`: `thermal-camera-flir-lepton-usb/`,
  `mavlink-gimbal-v2/`, `follow-me/`, `siyi-pod/`, `navigation/`, `capture/`,
  `reconstruct/`. Inside each: `gcs/`, `agent/`, `locales/`, packaged output
  `dist/`.
- Shared Rust crates in `crates/` (mapping wire contract, transport, pose,
  planar SLAM, live map, voxel map); Rust plugin notes in `docs/rust-plugins.md`.
- Shared packages: `packages/mapping-ui/`, `packages/plugin-sdk/`,
  `packages/extension-ui/`, `packages/create-ados-plugin/`.
- Do not commit generated archives unless the release workflow expects them.

## Extension Rules

- The manifest is the public contract: permissions, capabilities, version,
  changelog and docs match actual runtime behavior, and no runtime behavior
  exists that the manifest does not declare.
- GCS halves keep UI inside declared slots and never couple to host app
  internals.
- Agent halves validate inputs, enforce permissions and fail closed when
  hardware or services are unavailable; hardware-aware code sits behind
  boundaries testable without the device.
- Each extension is independently versioned and documented.
- Locale keys stay stable; update locale files when user-visible UI changes.

## Verification

- GCS half: that extension's `pnpm build:<name>` and `pnpm test:<name>`.
- Agent half: focused tests for the changed agent package plus its configured
  lint and type checks.
- Manifest or permission change: the manifest matches runtime usage and
  enforcement fails closed.
- Locale or UI text: locale files and rendered labels for the extension.
- Shared workspace change: every affected extension's build and test.
- Before finalizing, run `git diff --check` and report skipped checks.
- Cross-repo: Mission Control host changes may need GCS half updates; Drone
  Agent plugin host or permission changes may need agent half and manifest
  updates; authoring, packaging or operator workflow changes may need the
  public Documentation updated.

## Working in the Open

This is a public repository: every commit, diff and branch is visible once
pushed and stays in history. Review what a change contains before committing.

- No secrets (keys, tokens, passwords, certificates, `.env` files); generated
  secrets live only in gitignored files, and a committed secret is rotated.
- No real deployment detail (hostnames, IPs, tunnel names, device ids, account
  names); use `example-oem`, `cloud.example.com`, `192.168.1.50`,
  `mycompany-fleet`.
- No other people's data: personal names, emails, customer or employer names,
  real flight logs, GPS traces or raw log dumps. Fixtures, sample payloads,
  locale files and packaging metadata are published too.
- Third-party source is vendored with its license intact, never pasted into our
  modules. Keep contributions technical: no commercial, pricing or roadmap
  commentary. Comments, log strings, commit messages and PR titles stay bland
  and factual.
