# Windrose Gen 2 VDC — Host Statement & Branch Coverage Report (`gcov`)

- **Application Version**: `v2026.12.31.9` (`Windrose_VDC_Gen2_Global_v2026.12.31.9`)
- **Toolchain**: `gcc 14.2.0` + `gcov -b` (`-O0 --coverage -std=c99`)
- **Test Suites Executed**: `test_vdc_gen2`, `test_vdc_physics_sanity`, `test_vdc_longitudinal_sim`, `test_vdc_e2e`, `test_vdc_c7_passthrough`, `test_vdc_uds_bridge`, `test_safety_monitor`, `test_fault_injection`
- **Aggregate Application Coverage (25 pure-C modules)**: **84.60% statement (6152/7272 lines)** | **90.84% branches executed (4611/5076)** | **69.98% branches taken**

| Module (`src/*.c`) | Lines Executed | Executable Lines | Branches Executed | Branches Taken | Total Branches |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `src/vdc_sched.c` | **86.11%** | 36 | 100.00% | 66.67% | 24 |
| `src/vdc_safety_mon.c` | **89.02%** | 164 | 100.00% | 82.95% | 129 |
| `src/vdc_safety_monitor.c` | **96.97%** | 132 | 100.00% | 81.62% | 136 |
| `src/vdc_power_hv.c` | **79.79%** | 94 | 91.11% | 65.56% | 90 |
| `src/vdc_torque_arb.c` | **96.05%** | 456 | 98.31% | 87.64% | 356 |
| `src/vdc_regen_alloc.c` | **90.51%** | 137 | 100.00% | 80.99% | 142 |
| `src/vdc_slip_prot.c` | **96.67%** | 90 | 100.00% | 85.71% | 98 |
| `src/vdc_charge_gun_detect.c` | **64.57%** | 381 | 70.33% | 49.45% | 273 |
| `src/vdc_mcu_ctrl.c` | **89.78%** | 450 | 96.02% | 82.39% | 352 |
| `src/vdc_brand_cfg.c` | **78.40%** | 162 | 72.73% | 55.68% | 88 |
| `src/vdc_adaptive_cfg.c` | **89.44%** | 284 | 96.33% | 65.14% | 218 |
| `src/vdc_shift_tcu.c` | **90.53%** | 169 | 100.00% | 88.89% | 126 |
| `src/vdc_thermal.c` | **83.33%** | 72 | 86.21% | 63.79% | 58 |
| `src/vdc_aux_chassis.c` | **94.12%** | 51 | 91.89% | 74.32% | 74 |
| `src/vdc_diag_uds.c` | **66.97%** | 1087 | 72.61% | 47.67% | 774 |
| `src/vdc_diag_event.c` | **100.00%** | 26 | 100.00% | 77.78% | 18 |
| `src/vdc_nvm_eeprom.c` | **83.76%** | 234 | 96.88% | 60.16% | 128 |
| `src/vdc_dc_charge.c` | **57.67%** | 404 | 77.42% | 50.00% | 186 |
| `src/vdc_hal_io.c` | **92.96%** | 71 | 94.44% | 72.22% | 36 |
| `src/vdc_can_if.c` | **81.30%** | 123 | 93.33% | 65.00% | 120 |
| `src/vdc_can_codec.c` | **87.02%** | 786 | 92.58% | 71.46% | 431 |
| `src/vdc_can_passthrough.c` | **92.59%** | 189 | 100.00% | 80.54% | 149 |
| `src/vdc_can_c7_diag.c` | **97.62%** | 546 | 100.00% | 78.33% | 300 |
| `src/vdc_uds_bridge.c` | **93.25%** | 385 | 97.83% | 71.74% | 276 |
| `src/vdc_main.c` | **98.38%** | 743 | 99.19% | 83.00% | 494 |

## Safety-Critical Module Highlights
- `src/vdc_main.c`: **98.38%** statement, **99.19%** branches executed
- `src/vdc_safety_monitor.c` (EGAS Level 2): **96.97%** statement, **100.00%** branches executed
- `src/vdc_slip_prot.c`: **96.67%** statement, **100.00%** branches executed
- `src/vdc_torque_arb.c`: **96.05%** statement, **98.31%** branches executed
- `src/vdc_diag_event.c`: **100.00%** statement, **100.00%** branches executed
- Remaining uncovered lines are primarily target-only `#ifdef VDC_TARGET_TC297B_BSW` hardware register paths, defensive null-pointer guards, and optional GB/T/CCS charging corner states exercised on HIL.
