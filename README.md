# Windrose VDC — vehicle domain controller application layer

This is the application-layer control software for the Windrose Global E700 (WH11)
heavy-duty electric truck's **vehicle domain controller (VDC)** — the ECU that decides
when to connect high voltage, how much torque each of the four drive motors gets, when
to shift the two 2-speed gearboxes, whether the battery is heated or cooled, and how the
truck derates on a fault.

- **Part number:** 2108100X9D01
- **Target:** Infineon AURIX TC297TP
- **This release:** build `V1.1.03L`, GLB (格雷博) e-drive variant, model revision 1.3167
- **Authoring:** control strategy written by Windrose in Simulink; C generated with
  Simulink Coder + the supplier's EcoCoder blockset.

## What's here

| Path | What |
|---|---|
| `model-c/` | The generated C of the application layer (the control strategy itself) |
| `calibration/` | The ASAP2 (`.a2l`) description of every calibration and measurement |
| `docs/` | Plain-language walk-through of the logic, domain by domain |
| `docs/discrepancy-register.md` | Every place the code differs from spec, or is disabled |
| `docs/variants.md` | Which VDC software lines exist, and which one of them is in this repository |

## What is **not** here, and why

The compiled firmware links against the supplier's board-support software (bootloader,
CAN FD UDS, OSEK network management, the TC297 MCAL) delivered as **pre-compiled
libraries**, and against Infineon's low-level driver library (iLLD). None of that is
Windrose's to publish, so it is **excluded**. See [`MANIFEST.md`](MANIFEST.md) for the
exact line between what Windrose authored and what it depends on. As a result the code
here **does not build on its own** — it is published so the control logic can be read,
reviewed, and reused, not recompiled unchanged.

## Status

Draft, 2026-12-13. This is the latest control logic, published so it can be read.
It is not on delivered trucks. Those trucks keep the software they were built with.

Comments are welcome. Two settings to look at: reverse speed, and the vehicle speed limit.

Reviewed limits stay in [`MANIFEST.md`](MANIFEST.md): supplier board software and the
Infineon driver library are not in this repository.

---

## Gen 2 Pure ISO C99 VCU (`gen2-pure-c/`, `v2027.01.01.1`)

In addition to the Gen 1 Simulink-generated C model (`model-c/`), this repository includes the complete **Windrose Gen 2 Pure ISO C99 Vehicle Control Unit (VCU)** (`gen2-pure-c/`, version `v2027.01.01.1`):
- 25 hardware-agnostic pure-C99 modules (0 dynamic memory, 0 recursion, 0 compiler/cppcheck warnings, 32.12% Doxygen/safety comment density; function docs 339/339, public interfaces 212/212, key macros 538/538)
- Independent EGAS Level 2 Torque Safety Monitor (`vcu_safety_monitor.c`)
- Full automotive verification reports: MISRA C:2012, 24/24 (100%) Bidirectional Requirements Traceability, 12/12 FMEA Single-Point Fault Injection, and `gcov` Statement/Branch Coverage (84.70% statement / 91.03% branch execution).
- Run `cd gen2-pure-c && make test_all` to verify locally on any Linux/macOS host with GCC.
