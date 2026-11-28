#!/usr/bin/env python3
"""Check the .adosplug signature vectors in conformance/vectors/.

For each vector: the canonical payload hash recomputed from the archive equals
``payloadHashHex`` (sorted ``<path>\\n<sha256-hex>\\n`` over every entry except
SIGNATURE, the rule scripts/sign.sh and the agent's archive reader follow), the
signature verifies under the signer's SubjectPublicKeyInfo, and the tampered
signature does not. Needs Python 3 with ``cryptography`` (as scripts/sign.sh).
"""

from __future__ import annotations

import base64
import hashlib
import io
import json
import sys
import zipfile
from pathlib import Path

from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives.serialization import load_der_public_key

VECTORS = Path(__file__).resolve().parent / "vectors"


def payload_hash(archive: bytes) -> bytes:
    with zipfile.ZipFile(io.BytesIO(archive)) as z:
        entries = sorted(
            (i.filename, z.read(i)) for i in z.infolist() if not i.is_dir() and i.filename != "SIGNATURE"
        )
    agg = hashlib.sha256()
    for name, data in entries:
        agg.update(f"{name}\n{hashlib.sha256(data).hexdigest()}\n".encode())
    return agg.digest()


def check(path: Path) -> list[str]:
    v = json.loads(path.read_text(encoding="utf-8"))
    problems = []
    digest = payload_hash(base64.b64decode(v["archiveB64"]))
    if digest.hex() != v["payloadHashHex"]:
        problems.append("payload hash differs from payloadHashHex")
    key = load_der_public_key(base64.b64decode(v["signerSpkiBase64"]))
    try:
        key.verify(base64.b64decode(v["signatureB64"]), digest)  # type: ignore[union-attr]
    except InvalidSignature:
        problems.append("signatureB64 does not verify")
    try:
        key.verify(base64.b64decode(v["tamperedSignatureB64"]), digest)  # type: ignore[union-attr]
        problems.append("tamperedSignatureB64 verifies")
    except InvalidSignature:
        pass
    return problems


def main() -> int:
    bad = 0
    for path in sorted(VECTORS.glob("*.json")):
        problems = check(path)
        print(f"{'FAIL' if problems else 'ok  '} {path.name}")
        for p in problems:
            print(f"  {p}")
        bad += bool(problems)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
