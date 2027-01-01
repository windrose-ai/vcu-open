# Windrose VCU Gen 2 — Pure C99 Heavy-Duty EV Vehicle Domain Controller

**Author / 作者**: Wen Han (韩文), Founder & CEO, Windrose Technology ([windrose.ai](https://windrose.ai))  
**License / 开源协议**: MIT

---

## English Overview

### Why I Rewrote the VCU From Scratch in Under 48 Hours

Legacy commercial-vehicle Vehicle Domain Controller (VCU) software is typically auto-generated from monolithic MATLAB/Simulink models—producing **191,505 lines** of opaque C code (including a single **171,849-line** `.c` file and a **110,121-line** `step2()` 10 ms task with over 17,000 branches and hundreds of residual debug bypasses).

I skipped MATLAB/Simulink completely and rewrote the entire **Windrose Gen 2 VCU** application software in **under 48 hours** as clean, auditable, zero-bloat **pure ISO C99**:

| Metric | Legacy MATLAB/Simulink Export | Windrose Gen 2 Pure C99 (Open-Source) | Reduction |
|---|---:|---:|---:|
| Core C source (`.c`) | 171,849 lines (1 file) | **15,024 lines** (25 modules) | **-91.3%** |
| Total application code (`.c` + `.h`) | 191,505 lines | **19,827 lines** (55 files) | **-89.6%** |
| Independent host unit & E2E tests | — | **9,163 lines** (unit tests **1041/1041**, ASan/UBSan clean) | — |
| Compiler strictness | Auto-generated warnings | `-O2 -std=c99 -Wall -Wextra -Werror` (0 warnings) | — |

### Hardware-Agnostic, Multi-Brand MCU Architecture

A core design mandate for Windrose Gen 2 VCU is **never being locked into a single hardware vendor** and **preserving backward compatibility for existing fleet trucks**:

- **Multi-Brand Motor Controller (MCU) Abstraction (`vcu_brand_cfg.c` / `vcu_mcu_ctrl.c`)**: Each motor channel resolves its active MCU profile cleanly through a data-driven brand abstraction table (`VCU_MCU_BRAND_VENDOR_A`, `VCU_MCU_BRAND_VENDOR_B`, and extensible `VCU_MCU_GENERIC`) rather than hard-coded supplier branches.
- **Backward Compatibility for Existing Fleet Hardware**: Existing trucks running legacy MCU hardware and newer trucks running Gen 2 hardware run the **same unified global software image** (`Windrose_VCU_Gen2_Global_v...`), with per-motor thermal curves, cooling-pump policies, and torque/speed clamps driven by configuration and fail-safe conflict checks.
- **Fail-Safe by Default**: Any unconfigured, implausible, or runtime-conflicting MCU brand identity is rejected and isolated—safety always overrides adaptivity.
- **Flexible 2 / 3 / 4-Motor & Global Market Support**: Supports single-motor decoupling, multi-axle torque arbitration, continuous regenerative braking, dual-port DC fast charging, and region-aware homologation speed limiters in one unified binary.

### Architecture & Module Breakdown (25 Core C99 Modules)

| Module | Lines | Responsibility |
|---|---:|---|
| `src/vcu_diag_uds.c` | 1804 | ISO 14229 UDS diagnostic server (DIDs, DTCs, routines, session control) |
| `src/vcu_main.c` | 1303 | Top-level deterministic 10 ms / 100 ms control loop orchestration |
| `src/vcu_can_codec.c` | 1236 | Zero-allocation CAN / CAN-FD signal packing & unpacking |
| `src/vcu_can_c7_diag.c` | 1002 | Compact diagnostic summary telemetry frames |
| `src/vcu_charge_gun_detect.c` | 899 | Dual-port charge gun detection, state machine & interlocks |
| `src/vcu_mcu_ctrl.c` | 899 | **Hardware-agnostic multi-brand MCU controller** (2/3/4-motor dispatch, clamps, isolation) |
| `src/vcu_torque_arb.c` | 1053 | Driver pedal, brake-override, 10 km/h reverse cap, torque arbitration & smoothing |
| `src/vcu_uds_bridge.c` | 942 | UDS-over-CAN-FD transport bridge & ISO-TP handling |
| `src/vcu_adaptive_cfg.c` | 715 | Unified global configuration word (`0xF010`) & regional speed-limiter table |
| `src/vcu_dc_charge.c` | 701 | High-voltage DC fast-charging state machine & power coordination |
| `src/vcu_nvm_eeprom.c` | 655 | Non-volatile memory / EEPROM layout with CRC protection |
| `src/vcu_can_passthrough.c` | 546 | Safe raw CAN frame passthrough & diagnostic routing |
| `src/vcu_shift_tcu.c` | 337 | Dual-axle transmission (TCU) gear-shift coordination & CRC8 protection |
| `src/vcu_brand_cfg.c` | 390 | **Multi-brand MCU & peer hardware profile table** + conflict/robustness policy |
| `src/vcu_safety_mon.c` | 307 | Safety supervisor: HV interlock, pedal plausibility, fault escalation & limp-home |
| `src/vcu_can_if.c` | 385 | Abstract CAN / CAN-FD hardware interface |
| `src/vcu_regen_alloc.c` | 284 | Continuous regenerative braking allocation & near-stop fade |
| `src/vcu_hal_io.c` | 338 | Hardware I/O abstraction (ADC, DI, PWM, high/low-side outputs) |
| `src/vcu_power_hv.c` | 215 | High-voltage contactor sequencing, pre-charge & emergency shutdown |
| `src/vcu_thermal.c` | 163 | Multi-brand MCU / battery thermal derating & cooling-pump control |
| `src/vcu_aux_chassis.c` | 124 | Auxiliary chassis loads (steering, air compressor, 24V DCDC) |
| `src/vcu_sched.c` | 105 | Deterministic cooperative task scheduler |
| `src/vcu_diag_event.c` | 81 | Diagnostic trouble code (DTC) event & debounce manager |

### Build & Run Host Tests (Zero External Dependencies)

Requires only `gcc` (C99) and `make`:

```bash
# Build and run all host test suites
make test_all

# Run with AddressSanitizer + UndefinedBehaviorSanitizer
make test_asan test_e2e_asan test_c7_passthrough_asan test_uds_bridge_asan
```


### Documentation coverage (v2027.01.01.1)

- Function definitions in src/*.c: **339/339 (100%)**, including **139/139** static functions.
- Public API declarations in include/*.h: **212/212 (100%)**.
- Key object-like calibration/config macros: **538/538 (100%)**.
- Host/SIL tests of v2027.01.01.1 pass. HIL and real-truck validation of v2027.01.01.1 are still ahead.

### Open-Source Release Note

To protect production fleet security and third-party intellectual property, this public edition intentionally excludes:
- Production OEM UDS `$27` SecurityAccess seed-key algorithms (replaced with a clearly marked non-secret test stub in `src/vcu_uds_security_stub.inc`).
- Proprietary target microcontroller BSW/MCAL libraries, compiled `.hex`/`.elf` binaries, and vendor-specific DBC/A2L files.
- Specific third-party supplier names and real vehicle VINs (genericized cleanly to `VendorA` / `VendorB` and synthetic ISO 3779 test VINs).

---

## 中文简介

### 为什么我要在 48 小时内从零重写整车域控（VCU）软件？

传统商用车整车域控制器（VCU）软件大多由庞大的 MATLAB/Simulink 模型自动生成，导出的 C 代码高达 **191,505 行**（其中单个 `.c` 文件就长达 **171,849 行**，10 ms 主任务函数 `step2()` 堆叠了 **110,121 行**、超过 1.7 万条分支和数百个量产残留调试旁路）。

我直接跳过 MATLAB/Simulink，在 **48 小时**内用干净、可审计的**纯 ISO C99** 从零重写了 **Windrose Gen 2 VCU** 应用层软件：

- **代码体量精简 92% 以上**：核心 C 源码为 **15,024 行**（25 个模块），含头文件共 **19,827 行**（55 个文件），并配套 **9,163 行**独立主机测试（单元测试 **1041/1041** 通过，`-Wall -Wextra -Werror` 零警告，ASan/UBSan 零报错）。
- **硬件无关、支持多品牌电机控制器（MCU）**：通过 `vcu_brand_cfg.c` 与 `vcu_mcu_ctrl.c` 构建干净的硬件抽象层，原生支持多品牌 MCU 配置表与可扩展通用适配，**不挑硬件、向后兼容现有车队老硬件**，让不同配置、不同市场的车辆统一运行同一套全球软件镜像（`Windrose_VCU_Gen2_Global_v...`）。
- **安全优先与全球统一**：默认失效安全（配置冲突或非法品牌立即隔离扭矩）、支持 2/3/4 电机灵活配置与单电机解耦、倒车 10 km/h 限速、制动优先、双枪直流快充及全球法规限速表。

### 开源脱敏说明

本公开版已完整剔除生产环境 UDS `$27` 安全访问密钥算法（替换为 `src/vcu_uds_security_stub.inc` 测试桩）、底层芯片厂商 BSW/编译产物、具体供应商名称及真实车辆 VIN，仅需 `gcc` 和 `make` 即可在任意 Linux/macOS 主机一键编译并运行全部主机测试。

**作者**：韩文（Wen Han），创始人、董事长兼 CEO，苇渡科技（Windrose Technology）

---

## Automotive-Grade Verification Evidence (`v2027.01.01.1`)

- **Strict ISO C99 + MISRA C:2012**: 0 compiler warnings under `-O2 -std=c99 -Wall -Wextra -Werror -Wshadow -Wundef -Wstrict-prototypes -Wconversion`, 0 `cppcheck 2.17.1` native warnings, 0 dynamic memory allocations, 0 recursion, 0 MISRA C:2012 Mandatory violations ([MISRA Compliance Report](docs/MISRA_COMPLIANCE_REPORT.md)).
- **Independent EGAS Level 2 Torque Safety Monitor**: `include/vcu_safety_monitor.h` / `src/vcu_safety_monitor.c` independently supervises dual-channel pedal plausibility, unconditional brake-override (BOA), speed/gear/HV/NaN physical envelopes, and single-motor fault derating with 1-cycle (10 ms) zero-torque cut (26/26 unit tests PASS).
- **Bidirectional Requirements Traceability**: 24 / 24 (100.0%) automated traceability from `REQ-PWR/TRQ/SAFE/DIAG/NVM/WDT-*` to `src/*.c` and `tests/*.c` via `tools/gen_traceability.py` ([Traceability Matrix](docs/REQUIREMENTS_TRACEABILITY.md)).
- **Automated FMEA Single-Point Fault Injection**: 12 / 12 PASS across pedal short/open/mismatch, BOA, CAN timeout & CRC8 corruption, single MCU dropout, HVIL open, 24V undervoltage, charge-gun interlock, EEPROM F195 immutability, scheduler/HAL clamping, and L1 runaway/NaN caught by EGAS L2 ([Fault Injection Report](docs/FAULT_INJECTION_REPORT.md)).
- **Statement & Branch Coverage (`gcov`)**: 84.70% statement coverage (6205/7326) and 91.03% branches executed (4681/5142) across all 25 pure-C modules; 96.97% statement / 100.00% branches executed on `vcu_safety_monitor.c`, 98.38% on `vcu_main.c`, 96.05% on `vcu_torque_arb.c` ([Coverage Report](docs/COVERAGE_REPORT.md)).
- **Documentation Quality**: 32.12% Doxygen & safety-rationale comment density (6,368 comment lines / 19,827 total lines) across `src/*.c` and `include/*.h`. Function documentation is 339/339 (100%), public interface declarations in `include/*.h` are 212/212 (100%), and key object-like parameter macros are 538/538 (100%).
