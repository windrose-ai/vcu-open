# Windrose Gen 2 VCU — Automated FMEA Single-Point Fault Injection Report

- **Application Version**: `v2026.12.31.12` (`Windrose_VCU_Gen2_Global_v2026.12.31.12`)
- **Test Suite**: `tests/test_fault_injection.c` (compiled with `-O2 -Wall -Wextra -Werror -Wshadow -Wundef -Wstrict-prototypes -Wconversion -std=c99`)
- **Result**: **12 / 12 PASS (0 FAIL)**

| Fault ID | Requirement | Injected Single-Point Fault | Expected Safe State | Measured Response | Result |
| :--- | :--- | :--- | :--- | :---: | :---: |
| `FI-001` | `REQ-SAFE-001` | Dual pedal short-to-GND (AD1=50 mV) + short-to-5V (AD2=4950 mV) | L4 force_zero_torque + validated_pedal=0% | 10 ms | **PASS** |
| `FI-002` | `REQ-SAFE-001` | Dual-channel pedal divergence (CH1=60%, CH2=20%) | EGAS L2 PEDAL_PLAUS fault -> 0 Nm cut after 30 ms debounce | 30 ms | **PASS** |
| `FI-003` | `REQ-SAFE-002` | Simultaneous brake (40%) + accelerator (55%) at 50 km/h | Unconditional BOA zero-torque cut within 10 ms | 10 ms | **PASS** |
| `FI-004` | `REQ-DIAG-003` | BMS + MCU CAN RX frames lost (watchdog timeout) | L4 force_zero_torque within CAN timeout budget (<= 500 ms) | 150 ms | **PASS** |
| `FI-005` | `REQ-DIAG-003` | Single-bit corruption in Gen 1 CAN CRC8 payload | Gen 1 CRC8 detects corruption deterministically (0 ms) | 10 ms | **PASS** |
| `FI-006` | `REQ-TRQ-004` | Single inverter dropout (MCU4 fault_active=true) | MCU4 forced 0 Nm/disabled; remaining 3 motors carry safe derated load | 10 ms | **PASS** |
| `FI-007` | `REQ-PWR-002` | HVIL loop opened during HV_READY operation | Immediate transition to VCU_HV_EMERG_OFF, main contactor open in 10 ms | 10 ms | **PASS** |
| `FI-008` | `REQ-SAFE-005` | 24V auxiliary battery drop to 18.5 V | lv_uv_warn + lv_uv_crit asserted, DC/DC boost prioritized | 50 ms | **PASS** |
| `FI-009` | `REQ-PWR-004` | Drive torque requested while DC charging gun connected | Drive-away interlock cuts torque to 0 Nm in 10 ms | 10 ms | **PASS** |
| `FI-010` | `REQ-NVM-001` | Stale/corrupted Gen 1 version written into EEPROM F195 slot | UDS 0x22 F195 returns immutable compile-time VCU_SW_VERSION | 10 ms | **PASS** |
| `FI-011` | `REQ-WDT-001` | Out-of-range BSW PWM count (25000 > 10000) + 1 ms scheduler tick | HAL clamps duty_x10 strictly to 1000 (100.0%) and scheduler advances cleanly | 1 ms | **PASS** |
| `FI-012` | `REQ-SAFE-003` | Injected Level 1 runaway torque (50,000 Nm) & NaN fault | EGAS L2 independently cuts torque to 0 Nm within 1 cycle (10 ms) | 10 ms | **PASS** |

## Key Functional Safety Evidence (ISO 26262-6 / FTTI)
- Every severe single-point fault (dual pedal short/open, brake override, HVIL open, charge-gun drive-away, L1 runaway/NaN torque) reaches a safe 0 Nm or open-contactor state within **1 control cycle (10 ms)**.
- Cross-channel pedal divergence trips cleanly at the configured **30 ms** debounce threshold.
- BMS + MCU CAN RX loss reaches safe zero-torque state in **150 ms** (well inside the 500 ms FTTI budget).
