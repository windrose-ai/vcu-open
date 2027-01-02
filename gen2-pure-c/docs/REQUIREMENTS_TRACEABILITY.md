# Windrose Gen 2 VCU — Bidirectional Requirements Traceability Matrix

- **Application Version**: `v2027.01.02.0`
- **Generator**: `tools/gen_traceability.py` (automated AST/tag scan of `src/*.c`, `include/*.h`, `tests/*.c`)
- **Coverage**: **24 / 24 (100.0%)** bidirectional (Requirement -> Implementation -> Verification Test)

| Req ID | Requirement Description | Implementation (`src/`, `include/`) | Verification (`tests/`) | Status |
| :--- | :--- | :--- | :--- | :---: |
| `REQ-DIAG-001` | ISO 14229 UDS diagnostic server (sessions, security access, DIDs, routines, DTCs) | `src/vcu_diag_uds.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-DIAG-002` | One-vehicle-one-software-identity immutable F195 DID & EPK | `src/vcu_diag_uds.c`, `src/vcu_nvm_eeprom.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-DIAG-003` | DBC-verified CAN/CAN-FD codec with Gen 1 CRC8 & rolling counter | `src/vcu_can_c7_diag.c`, `src/vcu_can_codec.c`, `src/vcu_can_if.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-DIAG-004` | Diagnostic event ring-buffer and two-mode CAN-FD UDS bridge: flash/write drive-disable plus driving-safe read-only allowlist | `src/vcu_can_passthrough.c`, `src/vcu_diag_event.c`, `src/vcu_uds_bridge.c` | `tests/test_fault_injection.c`, `tests/test_vcu_uds_bridge.c` | **PASS** |
| `REQ-NVM-001` | Dual-slot CRC32-protected EEPROM persistence with dirty-flag wear protection | `src/vcu_nvm_eeprom.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-NVM-002` | Adaptive F010 global vehicle configuration & runtime parameter validation | `src/vcu_adaptive_cfg.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-PWR-001` | HV power-on precharge & main contactor sequencing with HVIL/isolation gating | `src/vcu_power_hv.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-PWR-002` | Emergency HV shutoff on HVIL open, thermal runaway, or Level-3 isolation fault | `include/vcu_main.h`, `src/vcu_main.c`, `src/vcu_power_hv.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-PWR-003` | Charge-wake keep-awake & KL15 power-latch management | `include/vcu_main.h`, `src/vcu_hal_io.c`, `src/vcu_main.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-PWR-004` | Dual-port GB/T 27930 / CCS / MCS DC fast-charging handshake & drive-away interlock | `src/vcu_charge_gun_detect.c`, `src/vcu_dc_charge.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-SAFE-001` | Independent dual-channel accelerator pedal plausibility & short/open detection | `include/vcu_safety_monitor.h`, `src/vcu_main.c`, `src/vcu_safety_mon.c`, `src/vcu_safety_monitor.c` | `tests/test_fault_injection.c`, `tests/test_safety_monitor.c` | **PASS** |
| `REQ-SAFE-002` | Unconditional brake-override (BOA) torque cut within 10 ms | `include/vcu_safety_monitor.h`, `src/vcu_safety_mon.c`, `src/vcu_safety_monitor.c` | `tests/test_fault_injection.c`, `tests/test_safety_monitor.c` | **PASS** |
| `REQ-SAFE-003` | Independent speed / gear / direction / HV physical torque envelope & NaN guard | `include/vcu_safety_monitor.h`, `src/vcu_safety_monitor.c` | `tests/test_fault_injection.c`, `tests/test_safety_monitor.c` | **PASS** |
| `REQ-SAFE-004` | Single-motor fault derating & 1-cycle (10 ms) Level 2 zero-torque cut | `include/vcu_main.h`, `include/vcu_safety_monitor.h`, `src/vcu_main.c`, `src/vcu_safety_monitor.c` | `tests/test_fault_injection.c`, `tests/test_safety_monitor.c` | **PASS** |
| `REQ-SAFE-005` | Dual-circuit air-brake pressure & 24V LV undervoltage supervision | `src/vcu_aux_chassis.c`, `src/vcu_safety_mon.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-SAFE-006` | Thermal derating & battery/inverter cooling pump control | `src/vcu_safety_mon.c`, `src/vcu_thermal.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-TRQ-001` | Conservative unified ECO-only drive torque map (wheel Nm) matching Gen 1 baseline | `src/vcu_torque_arb.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-TRQ-002` | S-curve jerk-limited drive torque ramp & regenerative braking continuity | `src/vcu_regen_alloc.c`, `src/vcu_torque_arb.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-TRQ-003` | Closed-loop grade-aware creep, hill-hold, and anti-rollback control | `src/vcu_torque_arb.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-TRQ-004` | Multi-brand per-motor torque allocation (Grebo/Esprin) & single-motor takeover | `src/vcu_brand_cfg.c`, `src/vcu_mcu_ctrl.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-TRQ-005` | Wheel-slip protection & conservative torque recovery | `src/vcu_slip_prot.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-TRQ-006` | Monostable GSM gear-selector & 2-speed TCU shift torque-cut coordination | `src/vcu_can_codec.c`, `src/vcu_shift_tcu.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-WDT-001` | Deterministic fixed-rate cooperative task scheduler (1/5/10/20/50/100 ms) | `src/vcu_sched.c` | `tests/test_fault_injection.c` | **PASS** |
| `REQ-WDT-002` | Cyclic hardware watchdog servicing & BSW/HAL I/O physical unit contract | `include/vcu_main.h`, `src/vcu_hal_io.c`, `src/vcu_main.c` | `tests/test_fault_injection.c` | **PASS** |
