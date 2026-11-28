#!/usr/bin/env bash
#
# Plugin conformance kit: every validator of the plugin manifest and the
# .adosplug signature, run against the same inputs.
#
#   - The manifest corpus (ADOSDroneAgent/schemas/fixtures/plugin-manifest/,
#     valid and invalid cases with the rule each breaks) through the agent's
#     schema-source model (pytest), the agent's install-time host check
#     (cargo), and Mission Control's install preview (Vitest).
#   - The generated TypeScript manifest types against the schema copy, and the
#     manifest linter's schema check on every first-party manifest.
#   - The signature vectors in conformance/vectors/.
#
# The agent and Mission Control checkouts are expected beside ADOSExtensions;
# a missing one is reported and its validators are skipped. Exit 1 when any
# validator that ran failed.
#
# Usage: conformance/run.sh

set -uo pipefail

ext_root="$(cd "$(dirname "$0")/.." && pwd)"
agent="${ADOS_AGENT_DIR:-${ext_root}/../ADOSDroneAgent}"
gcs="${ADOS_GCS_DIR:-${ext_root}/../ADOSMissionControlGCS}"
failed=0

run() {
  local name="$1"
  shift
  echo "== ${name}"
  if "$@"; then
    echo "ok: ${name}"
  else
    echo "FAIL: ${name}"
    failed=1
  fi
}

if [[ -d "${agent}" ]]; then
  run "agent schema-source model" \
    bash -c "cd '${agent}' && .venv/bin/python -m pytest -q tests/test_manifest_corpus.py"
  run "agent install-time host check" \
    bash -c "cd '${agent}/crates' && cargo test -q -p ados-plugin-host --test manifest_corpus"
else
  echo "skip: no ADOSDroneAgent checkout at ${agent}"
fi

if [[ -d "${gcs}" ]]; then
  run "Mission Control install preview" \
    bash -c "cd '${gcs}' && npx vitest run tests/unit/plugin-manifest-corpus.test.ts"
else
  echo "skip: no ADOSMissionControlGCS checkout at ${gcs}"
fi

run "SDK manifest types" node "${ext_root}/packages/plugin-sdk/scripts/gen-manifest.mjs" --check
for manifest in "${ext_root}"/extensions/*/manifest.yaml; do
  run "lint $(basename "$(dirname "${manifest}")")" node "${ext_root}/scripts/lint-manifest.mjs" "${manifest}"
done
run "signature vectors" python3 "${ext_root}/conformance/verify-vectors.py"

exit "${failed}"
