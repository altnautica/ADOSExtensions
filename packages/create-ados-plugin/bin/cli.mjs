#!/usr/bin/env node
import {
  chmodSync,
  copyFileSync,
  existsSync,
  mkdirSync,
  readdirSync,
  readFileSync,
  statSync,
  writeFileSync,
} from "node:fs";
import { dirname, join, relative, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import readline from "node:readline";

const SELF = fileURLToPath(import.meta.url);
const ROOT = resolve(dirname(SELF), "..");
const TEMPLATES = resolve(ROOT, "templates");
// The SDK, the packer and the signer come from the ADOSExtensions checkout this
// scaffolder runs from; nothing is fetched from a package registry.
const EXTENSIONS_ROOT = resolve(ROOT, "..", "..");
const PLUGIN_SDK = join(EXTENSIONS_ROOT, "packages", "plugin-sdk");

const TEMPLATE_HALVES = ["gcs-only", "agent-only", "hybrid", "rust-agent"];

/** The packaging scripts a rust-agent plugin carries in its own `scripts/`:
 * `pack-rust.sh` builds the binary from the plugin's Cargo workspace. */
const RUST_VENDORED_SCRIPTS = ["pack-rust.sh", "_pack-exclude.sh", "build-rust.sh"];

main().catch((err) => {
  process.stderr.write(`create-ados-plugin: ${err.message}\n`);
  process.exit(1);
});

async function main() {
  const opts = parseArgs(process.argv.slice(2));
  if (
    !existsSync(join(PLUGIN_SDK, "package.json")) ||
    !existsSync(join(EXTENSIONS_ROOT, "scripts", "pack.sh"))
  ) {
    throw new Error("Run create-ados-plugin from an ADOSExtensions checkout.");
  }

  const target = await prompt(opts.target, "Plugin folder name", "my-ados-plugin");
  const id = await prompt(
    opts.id,
    "Reverse-DNS plugin id (e.g. com.example.hello)",
    `com.example.${slug(target)}`,
  );
  const half = await pickHalf(opts.half);
  const author = await prompt(opts.author, "Author", "Anonymous");
  const signer = await prompt(
    opts.signer,
    "Signer id your public key is enrolled under",
    `${slug(author) || "example"}-2026-A`,
  );

  // A Rust agent half builds against the agent checkout's `ados-sdk` crate.
  const agentRoot = resolve(opts.agent ?? join(EXTENSIONS_ROOT, "..", "ADOSDroneAgent"));
  if (half === "rust-agent" && !existsSync(join(agentRoot, "crates", "ados-sdk", "Cargo.toml"))) {
    throw new Error(
      `the rust-agent template needs an ADOSDroneAgent checkout (looked in ${agentRoot}); ` +
        "clone it beside ADOSExtensions or pass --agent <path>",
    );
  }

  const dest = resolve(process.cwd(), target);
  if (existsSync(dest)) {
    throw new Error(`refusing to overwrite existing folder: ${dest}`);
  }

  copyTemplate(resolve(TEMPLATES, half), dest, {
    __PLUGIN_ID__: id,
    __PLUGIN_AUTHOR__: author,
    __PLUGIN_HALF__: half,
    __PLUGIN_SIGNER__: signer,
    __PLUGIN_SDK__: PLUGIN_SDK,
    __ADOS_EXTENSIONS__: EXTENSIONS_ROOT,
    __ADOS_AGENT__: agentRoot,
  });
  if (half === "rust-agent") {
    mkdirSync(join(dest, "scripts"), { recursive: true });
    for (const name of RUST_VENDORED_SCRIPTS) {
      const out = join(dest, "scripts", name);
      copyFileSync(join(EXTENSIONS_ROOT, "scripts", name), out);
      chmodSync(out, 0o755);
    }
  }

  process.stdout.write(`\nCreated ${relative(process.cwd(), dest)}\n`);
  process.stdout.write("\nNext steps:\n");
  if (half === "gcs-only" || half === "hybrid") {
    process.stdout.write(
      `  pnpm -C ${EXTENSIONS_ROOT} install && pnpm -C ${PLUGIN_SDK} build   # once per checkout\n`,
    );
  }
  process.stdout.write(`  cd ${target}\n`);
  if (half === "gcs-only" || half === "hybrid") process.stdout.write("  pnpm install\n");
  process.stdout.write("  pnpm test\n");
  if (half !== "agent-only") process.stdout.write("  pnpm build\n");
  process.stdout.write("  See README.md for the full release flow.\n");
}

function parseArgs(argv) {
  const out = { target: null, id: null, half: null, author: null, signer: null, agent: null };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i];
    if (a === "--target") out.target = argv[++i];
    else if (a === "--id") out.id = argv[++i];
    else if (a === "--half") out.half = argv[++i];
    else if (a === "--author") out.author = argv[++i];
    else if (a === "--signer") out.signer = argv[++i];
    else if (a === "--agent") out.agent = argv[++i];
    else if (!a.startsWith("--") && out.target === null) out.target = a;
  }
  return out;
}

async function pickHalf(preset) {
  if (preset && TEMPLATE_HALVES.includes(preset)) return preset;
  const ans = await prompt(null, `Plugin half (${TEMPLATE_HALVES.join(" / ")})`, "gcs-only");
  if (!TEMPLATE_HALVES.includes(ans)) {
    throw new Error(`unknown half: ${ans}`);
  }
  return ans;
}

function prompt(preset, question, fallback) {
  if (preset !== null && preset !== undefined) return Promise.resolve(preset);
  if (!process.stdin.isTTY) return Promise.resolve(fallback);
  return new Promise((resolve) => {
    const rl = readline.createInterface({
      input: process.stdin,
      output: process.stdout,
    });
    rl.question(`${question} [${fallback}] `, (answer) => {
      rl.close();
      resolve(answer.trim() || fallback);
    });
  });
}

function copyTemplate(srcDir, destDir, vars) {
  mkdirSync(destDir, { recursive: true });
  for (const entry of readdirSync(srcDir)) {
    const srcPath = join(srcDir, entry);
    // npm drops a packed `.gitignore`, so templates carry it as `_gitignore`.
    const destPath = join(destDir, entry === "_gitignore" ? ".gitignore" : entry);
    if (statSync(srcPath).isDirectory()) {
      copyTemplate(srcPath, destPath, vars);
      continue;
    }
    let body = readFileSync(srcPath, "utf-8");
    for (const [key, value] of Object.entries(vars)) body = body.replaceAll(key, value);
    writeFileSync(destPath, body);
  }
}

function slug(value) {
  return value.toLowerCase().replace(/[^a-z0-9-]+/g, "-").replace(/^-+|-+$/g, "");
}
