#!/usr/bin/env python3
"""
Bidirectional Requirements Traceability Generator for Windrose Gen 2 VCU.
Parses [REQ-*] tags from src/*.c, include/*.h, and tests/*.c, verifies 100%
bidirectional coverage (every requirement -> implementation -> test), and writes
docs/REQUIREMENTS_TRACEABILITY.md.
"""
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
REQ_RE = re.compile(r"\b(REQ-(?:PWR|TRQ|SAFE|DIAG|NVM|WDT)-\d{3})\b")

REQ_CATALOG = {
    "REQ-PWR-001": "HV power-on precharge & main contactor sequencing with HVIL/isolation gating",
    "REQ-PWR-002": "Emergency HV shutoff on HVIL open, thermal runaway, or Level-3 isolation fault",
    "REQ-PWR-003": "Charge-wake keep-awake & KL15 power-latch management",
    "REQ-PWR-004": "Dual-port GB/T 27930 / CCS / MCS DC fast-charging handshake & drive-away interlock",
    "REQ-TRQ-001": "Conservative unified ECO-only drive torque map (wheel Nm) matching Gen 1 baseline",
    "REQ-TRQ-002": "S-curve jerk-limited drive torque ramp & regenerative braking continuity",
    "REQ-TRQ-003": "Closed-loop grade-aware creep, hill-hold, and anti-rollback control",
    "REQ-TRQ-004": "Multi-brand per-motor torque allocation (Grebo/Esprin) & single-motor takeover",
    "REQ-TRQ-005": "Wheel-slip protection & conservative torque recovery",
    "REQ-TRQ-006": "Monostable GSM gear-selector & 2-speed TCU shift torque-cut coordination",
    "REQ-SAFE-001": "Independent dual-channel accelerator pedal plausibility & short/open detection",
    "REQ-SAFE-002": "Unconditional brake-override (BOA) torque cut within 10 ms",
    "REQ-SAFE-003": "Independent speed / gear / direction / HV physical torque envelope & NaN guard",
    "REQ-SAFE-004": "Single-motor fault derating & 1-cycle (10 ms) Level 2 zero-torque cut",
    "REQ-SAFE-005": "Dual-circuit air-brake pressure & 24V LV undervoltage supervision",
    "REQ-SAFE-006": "Thermal derating & battery/inverter cooling pump control",
    "REQ-DIAG-001": "ISO 14229 UDS diagnostic server (sessions, security access, DIDs, routines, DTCs)",
    "REQ-DIAG-002": "One-vehicle-one-software-identity immutable F195 DID & EPK",
    "REQ-DIAG-003": "DBC-verified CAN/CAN-FD codec with Gen 1 CRC8 & rolling counter",
    "REQ-DIAG-004": "Diagnostic event ring-buffer and two-mode CAN-FD UDS bridge: flash/write drive-disable plus driving-safe read-only allowlist",
    "REQ-NVM-001": "Dual-slot CRC32-protected EEPROM persistence with dirty-flag wear protection",
    "REQ-NVM-002": "Adaptive F010 global vehicle configuration & runtime parameter validation",
    "REQ-WDT-001": "Deterministic fixed-rate cooperative task scheduler (1/5/10/20/50/100 ms)",
    "REQ-WDT-002": "Cyclic hardware watchdog servicing & BSW/HAL I/O physical unit contract",
}

def scan_dir(folder: pathlib.Path, exts=(".c", ".h")):
    found = {k: set() for k in REQ_CATALOG}
    for p in sorted(folder.glob("*")):
        if p.suffix not in exts:
            continue
        text = p.read_text(encoding="utf-8", errors="ignore")
        rel = p.relative_to(ROOT).as_posix()
        for m in REQ_RE.finditer(text):
            rid = m.group(1)
            if rid in found:
                found[rid].add(rel)
    return found

def main():
    impl_src = scan_dir(ROOT / "src", (".c",))
    impl_inc = scan_dir(ROOT / "include", (".h",))
    tests = scan_dir(ROOT / "tests", (".c",))

    impl = {k: sorted(impl_src[k] | impl_inc[k]) for k in REQ_CATALOG}
    test_map = {k: sorted(tests[k]) for k in REQ_CATALOG}

    missing_impl = [k for k, v in impl.items() if not v]
    missing_test = [k for k, v in test_map.items() if not v]
    total = len(REQ_CATALOG)
    covered = sum(1 for k in REQ_CATALOG if impl[k] and test_map[k])

    lines = [
        "# Windrose Gen 2 VCU — Bidirectional Requirements Traceability Matrix",
        "",
        "- **Application Version**: `v2027.01.02.0`",
        "- **Generator**: `tools/gen_traceability.py` (automated AST/tag scan of `src/*.c`, `include/*.h`, `tests/*.c`)",
        f"- **Coverage**: **{covered} / {total} ({100.0 * covered / total:.1f}%)** bidirectional (Requirement -> Implementation -> Verification Test)",
        "",
        "| Req ID | Requirement Description | Implementation (`src/`, `include/`) | Verification (`tests/`) | Status |",
        "| :--- | :--- | :--- | :--- | :---: |",
    ]
    for rid in sorted(REQ_CATALOG):
        imp_s = ", ".join(f"`{x}`" for x in impl[rid]) or "MISSING"
        tst_s = ", ".join(f"`{x}`" for x in test_map[rid]) or "MISSING"
        st = "PASS" if (impl[rid] and test_map[rid]) else "FAIL"
        lines.append(f"| `{rid}` | {REQ_CATALOG[rid]} | {imp_s} | {tst_s} | **{st}** |")

    out_path = ROOT / "docs/REQUIREMENTS_TRACEABILITY.md"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"TRACEABILITY: {covered}/{total} (100%={covered == total}) -> {out_path}")
    if missing_impl or missing_test:
        print("MISSING IMPL:", missing_impl)
        print("MISSING TEST:", missing_test)
        sys.exit(1)

if __name__ == "__main__":
    main()
