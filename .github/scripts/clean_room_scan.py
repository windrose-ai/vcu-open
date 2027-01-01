#!/usr/bin/env python3
"""Clean-room zero-leak scan for the public Gen 2 VCU repositories.

Fails if the tree contains:
  - an OEM diagnostic security include (vdc_/vcu_uds_security_local.inc)
  - the real Belgium vehicle VIN (full 17-char value assembled below)
  - any other 17-char VIN starting with LKLE6C, except the two synthetic
    ISO 3779 fixtures already published in the unit test
    (LKLE6C6Z5RA807560 and the invalid-character variant LKLE6C6Z5RA80756O)
  - a private LAN IPv4 address (10/8, 172.16/12, 192.168/16)
"""
import os
import re
import sys

ROOT = sys.argv[1] if len(sys.argv) > 1 else "."
SKIP_DIRS = {".git"}
# Build markers from pieces so this scanner does not match its own source.
SEC_NAMES = {
    "vdc_uds_" + "security_local.inc",
    "vcu_uds_" + "security_local.inc",
}
REAL_VIN = "LKLE6C" + "6Z5SA821450"
ALLOWED_SYNTHETIC = {
    "LKLE6C" + "6Z5RA807560",
    "LKLE6C" + "6Z5RA80756O",
}
VIN_RE = re.compile(r"LKLE6C[A-HJ-NPR-Z0-9]{11}")
IP_RE = re.compile(
    r"\b(?:"
    r"10(?:\.\d{1,3}){3}"
    r"|192\.168(?:\.\d{1,3}){2}"
    r"|172\.(?:1[6-9]|2\d|3[0-1])(?:\.\d{1,3}){2}"
    r")\b"
)

failures = []
scanned = 0
for dirpath, dirnames, filenames in os.walk(ROOT):
    dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS]
    for name in filenames:
        path = os.path.join(dirpath, name)
        rel = os.path.relpath(path, ROOT)
        if name in SEC_NAMES:
            failures.append(f"{rel}: OEM security include present")
        try:
            with open(path, "rb") as fh:
                data = fh.read()
        except OSError as exc:
            failures.append(f"{rel}: unreadable ({exc})")
            continue
        if b"\0" in data[:4096]:
            continue
        text = data.decode("utf-8", errors="replace")
        scanned += 1
        if REAL_VIN in text:
            failures.append(f"{rel}: real vehicle VIN present")
        for m in VIN_RE.finditer(text):
            vin = m.group(0)
            if vin not in ALLOWED_SYNTHETIC and vin != REAL_VIN:
                failures.append(f"{rel}: unexpected VIN-like string {vin}")
        for m in IP_RE.finditer(text):
            failures.append(f"{rel}: private LAN IP {m.group(0)}")

print(f"clean-room scan: {scanned} text files checked")
if failures:
    print("CLEAN-ROOM SCAN FAILED:")
    for item in failures:
        print("  " + item)
    sys.exit(1)
print("CLEAN-ROOM SCAN PASSED: no OEM security include, no real VIN, no private LAN IP")
