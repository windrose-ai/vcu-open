# Windrose VDC Gen 2 — Pure C99 Heavy-Duty EV Vehicle Domain Controller

**Author / 作者**: Wen Han (韩文), Founder & CEO, Windrose Technology ([windrose.ai](https://windrose.ai))  
**License / 开源协议**: MIT

---

## English Overview

### Why I Rewrote the VDC From Scratch in Under 48 Hours

Legacy commercial-vehicle Vehicle Domain Controller (VDC) software is typically auto-generated from monolithic MATLAB/Simulink models—producing **191,505 lines** of opaque C code (including a single **171,849-line** `.c` file and a **110,121-line** `step2()` 10 ms task with over 17,000 branches and hundreds of residual debug bypasses).

I skipped MATLAB/Simulink completely and rewrote the entire **Windrose Gen 2 VDC** application software in **under 48 hours** as clean, auditable, zero-bloat **pure ISO C99**:

| Metric | Legacy MATLAB/Simulink Export | Windrose Gen 2 Pure C99 (Open-Source) | Reduction |
|---|---:|---:|---:|
| Core C source (`.c`) | 171,849 lines (1 file) | **11,249 lines** (23 modules) | **-93.5%** |
| Total application code (`.c` + `.h`) | 191,505 lines | **14,652 lines** (52 files) | **-92.3%** |
| Independent host unit & E2E tests | — | **6,429 lines** (**2,027 assertions**, ASan/UBSan clean) | — |
| Compiler strictness | Auto-generated warnings | `-O2 -std=c99 -Wall -Wextra -Werror` (0 warnings) | — |

### Hardware-Agnostic, Multi-Brand MCU Architecture

A core design mandate for Windrose Gen 2 VDC is **never being locked into a single hardware vendor** and **preserving backward compatibility for existing fleet trucks**:

- **Multi-Brand Motor Controller (MCU) Abstraction (`vdc_brand_cfg.c` / `vdc_mcu_ctrl.c`)**: Each motor channel resolves its active MCU profile cleanly through a data-driven brand abstraction table (`VDC_MCU_BRAND_VENDOR_A`, `VDC_MCU_BRAND_VENDOR_B`, and extensible `VDC_MCU_GENERIC`) rather than hard-coded supplier branches.
- **Backward Compatibility for Existing Fleet Hardware**: Existing trucks running legacy MCU hardware and newer trucks running Gen 2 hardware run the **same unified global software image** (`Windrose_VDC_Gen2_Global_v...`), with per-motor thermal curves, cooling-pump policies, and torque/speed clamps driven by configuration and fail-safe conflict checks.
- **Fail-Safe by Default**: Any unconfigured, implausible, or runtime-conflicting MCU brand identity is rejected and isolated—safety always overrides adaptivity.
- **Flexible 2 / 3 / 4-Motor & Global Market Support**: Supports single-motor decoupling, multi-axle torque arbitration, continuous regenerative braking, dual-port DC fast charging, and region-aware homologation speed limiters in one unified binary.

### Architecture & Module Breakdown (23 Core C99 Modules)

| Module | Lines | Responsibility |
|---|---:|---|
| `src/vdc_diag_uds.c` | 1,420 | ISO 14229 UDS diagnostic server (DIDs, DTCs, routines, session control) |
| `src/vdc_main.c` | 1,042 | Top-level deterministic 10 ms / 100 ms control loop orchestration |
| `src/vdc_can_codec.c` | 982 | Zero-allocation CAN / CAN-FD signal packing & unpacking |
| `src/vdc_can_c7_diag.c` | 830 | Compact diagnostic summary telemetry frames |
| `src/vdc_charge_gun_detect.c` | 812 | Dual-port charge gun detection, state machine & interlocks |
| `src/vdc_mcu_ctrl.c` | 795 | **Hardware-agnostic multi-brand MCU controller** (2/3/4-motor dispatch, clamps, isolation) |
| `src/vdc_torque_arb.c` | 688 | Driver pedal, brake-override, 10 km/h reverse cap, torque arbitration & smoothing |
| `src/vdc_uds_bridge.c` | 636 | UDS-over-CAN-FD transport bridge & ISO-TP handling |
| `src/vdc_adaptive_cfg.c` | 586 | Unified global configuration word (`0xF010`) & regional speed-limiter table |
| `src/vdc_dc_charge.c` | 499 | High-voltage DC fast-charging state machine & power coordination |
| `src/vdc_nvm_eeprom.c` | 458 | Non-volatile memory / EEPROM layout with CRC protection |
| `src/vdc_can_passthrough.c` | 430 | Safe raw CAN frame passthrough & diagnostic routing |
| `src/vdc_shift_tcu.c` | 293 | Dual-axle transmission (TCU) gear-shift coordination & CRC8 protection |
| `src/vdc_brand_cfg.c` | 286 | **Multi-brand MCU & peer hardware profile table** + conflict/robustness policy |
| `src/vdc_safety_mon.c` | 267 | Safety supervisor: HV interlock, pedal plausibility, fault escalation & limp-home |
| `src/vdc_can_if.c` | 258 | Abstract CAN / CAN-FD hardware interface |
| `src/vdc_regen_alloc.c` | 247 | Continuous regenerative braking allocation & near-stop fade |
| `src/vdc_hal_io.c` | 213 | Hardware I/O abstraction (ADC, DI, PWM, high/low-side outputs) |
| `src/vdc_power_hv.c` | 155 | High-voltage contactor sequencing, pre-charge & emergency shutdown |
| `src/vdc_thermal.c` | 133 | Multi-brand MCU / battery thermal derating & cooling-pump control |
| `src/vdc_aux_chassis.c` | 100 | Auxiliary chassis loads (steering, air compressor, 24V DCDC) |
| `src/vdc_sched.c` | 67 | Deterministic cooperative task scheduler |
| `src/vdc_diag_event.c` | 52 | Diagnostic trouble code (DTC) event & debounce manager |

### Build & Run Host Tests (Zero External Dependencies)

Requires only `gcc` (C99) and `make`:

```bash
# Build and run all 4 test suites (2,027 assertions)
make test_all

# Run with AddressSanitizer + UndefinedBehaviorSanitizer
make test_asan test_e2e_asan test_c7_passthrough_asan test_uds_bridge_asan
```

### Open-Source Release Note

To protect production fleet security and third-party intellectual property, this public edition intentionally excludes:
- Production OEM UDS `$27` SecurityAccess seed-key algorithms (replaced with a clearly marked non-secret test stub in `src/vdc_uds_security_stub.inc`).
- Proprietary target microcontroller BSW/MCAL libraries, compiled `.hex`/`.elf` binaries, and vendor-specific DBC/A2L files.
- Specific third-party supplier names and real vehicle VINs (genericized cleanly to `VendorA` / `VendorB` and synthetic ISO 3779 test VINs).

---

## 中文简介

### 为什么我要在 48 小时内从零重写整车域控（VDC）软件？

传统商用车整车域控制器（VDC）软件大多由庞大的 MATLAB/Simulink 模型自动生成，导出的 C 代码高达 **191,505 行**（其中单个 `.c` 文件就长达 **171,849 行**，10 ms 主任务函数 `step2()` 堆叠了 **110,121 行**、超过 1.7 万条分支和数百个量产残留调试旁路）。

我直接跳过 MATLAB/Simulink，在 **48 小时**内用干净、可审计的**纯 ISO C99** 从零重写了 **Windrose Gen 2 VDC** 应用层软件：

- **代码体量精简 92% 以上**：核心 C 源码压缩至 **11,249 行**（23 个清晰模块），含头文件与内存布局共 **14,652 行**，并配套 **6,429 行**独立主机单元测试与端到端集成测试（**2,027 项断言全部通过**，`-Wall -Wextra -Werror` 零警告，ASan/UBSan 零报错）。
- **硬件无关、支持多品牌电机控制器（MCU）**：通过 `vdc_brand_cfg.c` 与 `vdc_mcu_ctrl.c` 构建干净的硬件抽象层，原生支持多品牌 MCU 配置表与可扩展通用适配，**不挑硬件、向后兼容现有车队老硬件**，让不同配置、不同市场的车辆统一运行同一套全球软件镜像（`Windrose_VDC_Gen2_Global_v...`）。
- **安全优先与全球统一**：默认失效安全（配置冲突或非法品牌立即隔离扭矩）、支持 2/3/4 电机灵活配置与单电机解耦、倒车 10 km/h 限速、制动优先、双枪直流快充及全球法规限速表。

### 开源脱敏说明

本公开版已完整剔除生产环境 UDS `$27` 安全访问密钥算法（替换为 `src/vdc_uds_security_stub.inc` 测试桩）、底层芯片厂商 BSW/编译产物、具体供应商名称及真实车辆 VIN，仅需 `gcc` 和 `make` 即可在任意 Linux/macOS 主机一键编译并运行全部 2,027 项测试。

**作者**：韩文（Wen Han），创始人、董事长兼 CEO，苇渡科技（Windrose Technology）

---

## Automotive-Grade Verification Evidence (`v2026.12.31.11`)

- **Strict ISO C99 + MISRA C:2012**: 0 compiler warnings under `-O2 -std=c99 -Wall -Wextra -Werror -Wshadow -Wundef -Wstrict-prototypes -Wconversion`, 0 `cppcheck 2.17.1` native warnings, 0 dynamic memory allocations, 0 recursion, 0 MISRA C:2012 Mandatory violations ([MISRA Compliance Report](docs/MISRA_COMPLIANCE_REPORT.md)).
- **Independent EGAS Level 2 Torque Safety Monitor**: `include/vdc_safety_monitor.h` / `src/vdc_safety_monitor.c` independently supervises dual-channel pedal plausibility, unconditional brake-override (BOA), speed/gear/HV/NaN physical envelopes, and single-motor fault derating with 1-cycle (10 ms) zero-torque cut (26/26 unit tests PASS).
- **Bidirectional Requirements Traceability**: 24 / 24 (100.0%) automated traceability from `REQ-PWR/TRQ/SAFE/DIAG/NVM/WDT-*` to `src/*.c` and `tests/*.c` via `tools/gen_traceability.py` ([Traceability Matrix](docs/REQUIREMENTS_TRACEABILITY.md)).
- **Automated FMEA Single-Point Fault Injection**: 12 / 12 PASS across pedal short/open/mismatch, BOA, CAN timeout & CRC8 corruption, single MCU dropout, HVIL open, 24V undervoltage, charge-gun interlock, EEPROM F195 immutability, scheduler/HAL clamping, and L1 runaway/NaN caught by EGAS L2 ([Fault Injection Report](docs/FAULT_INJECTION_REPORT.md)).
- **Statement & Branch Coverage (`gcov`)**: 84.34% aggregate statement coverage across all 25 pure-C modules; 96.97% statement / 100.00% branches executed on `vdc_safety_monitor.c`, 98.38% on `vdc_main.c`, 96.05% on `vdc_torque_arb.c` ([Coverage Report](docs/COVERAGE_REPORT.md)).
- **Documentation Quality**: 27.29% Doxygen & safety-rationale comment density across `src/*.c` and `include/*.h`.
