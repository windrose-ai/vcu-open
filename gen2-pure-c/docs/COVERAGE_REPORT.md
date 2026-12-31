# Windrose Gen 2 VCU — Host Statement & Branch Coverage Report (`gcov`)

- **Application Version**: `v2026.12.31.12` (`Windrose_VCU_Gen2_Global_v2026.12.31.12`)
- **Toolchain**: `gcc 14.2.0` + `gcov -b` (`-O0 --coverage -std=c99`)
- **Test Suites Executed**: `test_vcu_gen2`, `test_vcu_physics_sanity`, `test_vcu_longitudinal_sim`, `test_vcu_e2e`, `test_vcu_c7_passthrough`, `test_vcu_uds_bridge`, `test_safety_monitor`, `test_fault_injection`
- **Aggregate Application Coverage (25 pure-C modules)**: **84.70% statement (6205/7326 lines)** | **91.03% branches executed (4681/5142)** | **70.13% branches taken**

| Module (`src/*.c`) | Lines Executed | Executable Lines | Branches Executed | Branches Taken | Total Branches |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `src/vcu_adaptive_cfg.c` | **89.44%** | 284 | 96.33% | 65.14% | 218 |
| `src/vcu_aux_chassis.c` | **94.12%** | 51 | 91.89% | 74.32% | 74 |
| `src/vcu_brand_cfg.c` | **78.40%** | 162 | 72.73% | 55.68% | 88 |
| `src/vcu_can_c7_diag.c` | **97.62%** | 546 | 100.00% | 79.00% | 300 |
| `src/vcu_can_codec.c` | **87.02%** | 786 | 92.58% | 71.46% | 431 |
| `src/vcu_can_if.c` | **81.30%** | 123 | 93.33% | 65.00% | 120 |
| `src/vcu_can_passthrough.c` | **92.59%** | 189 | 100.00% | 80.54% | 149 |
| `src/vcu_charge_gun_detect.c` | **64.57%** | 381 | 70.33% | 49.45% | 273 |
| `src/vcu_dc_charge.c` | **57.67%** | 404 | 77.42% | 50.00% | 186 |
| `src/vcu_diag_event.c` | **100.00%** | 26 | 100.00% | 77.78% | 18 |
| `src/vcu_diag_uds.c` | **66.97%** | 1087 | 72.61% | 47.67% | 774 |
| `src/vcu_hal_io.c` | **92.96%** | 71 | 94.44% | 72.22% | 36 |
| `src/vcu_main.c` | **98.42%** | 759 | 99.60% | 83.27% | 502 |
| `src/vcu_mcu_ctrl.c` | **89.78%** | 450 | 96.02% | 82.39% | 352 |
| `src/vcu_nvm_eeprom.c` | **84.85%** | 264 | 97.75% | 65.17% | 178 |
| `src/vcu_power_hv.c` | **82.35%** | 102 | 93.88% | 67.35% | 98 |
| `src/vcu_regen_alloc.c` | **90.51%** | 137 | 100.00% | 80.28% | 142 |
| `src/vcu_safety_mon.c` | **89.02%** | 164 | 100.00% | 82.95% | 129 |
| `src/vcu_safety_monitor.c` | **96.97%** | 132 | 100.00% | 81.62% | 136 |
| `src/vcu_sched.c` | **86.11%** | 36 | 100.00% | 66.67% | 24 |
| `src/vcu_shift_tcu.c` | **90.53%** | 169 | 100.00% | 88.89% | 126 |
| `src/vcu_slip_prot.c` | **96.67%** | 90 | 100.00% | 84.69% | 98 |
| `src/vcu_thermal.c` | **83.33%** | 72 | 86.21% | 63.79% | 58 |
| `src/vcu_torque_arb.c` | **96.05%** | 456 | 98.31% | 87.64% | 356 |
| `src/vcu_uds_bridge.c` | **93.25%** | 385 | 97.83% | 71.74% | 276 |
