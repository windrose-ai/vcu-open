# Windrose VCU Gen 2 — Open-Source Pure ISO C99 Edition (v2026.12.31.12)
# Author: Wen Han (韩文), Founder & CEO, Windrose Technology
# License: MIT

HOST_CC := gcc
CFLAGS_COMMON := -O2 -Wall -Wextra -Werror -Wshadow -Wundef -Wstrict-prototypes -Wconversion -std=c99 -Iinclude -DVCU_OPEN_SOURCE_TEST_STUB
ASAN_FLAGS    := -fsanitize=address,undefined -fno-omit-frame-pointer

SRCS := \
	src/vcu_sched.c \
	src/vcu_safety_mon.c \
	src/vcu_safety_monitor.c \
	src/vcu_power_hv.c \
	src/vcu_torque_arb.c \
	src/vcu_regen_alloc.c \
	src/vcu_slip_prot.c \
	src/vcu_charge_gun_detect.c \
	src/vcu_mcu_ctrl.c \
	src/vcu_brand_cfg.c \
	src/vcu_adaptive_cfg.c \
	src/vcu_shift_tcu.c \
	src/vcu_thermal.c \
	src/vcu_aux_chassis.c \
	src/vcu_diag_uds.c \
	src/vcu_diag_event.c \
	src/vcu_nvm_eeprom.c \
	src/vcu_dc_charge.c \
	src/vcu_hal_io.c \
	src/vcu_can_if.c \
	src/vcu_can_codec.c \
	src/vcu_can_passthrough.c \
	src/vcu_can_c7_diag.c \
	src/vcu_uds_bridge.c \
	src/vcu_main.c

.PHONY: all test test_all test_asan test_physics test_sim test_e2e test_c7_passthrough test_uds_bridge test_safety_monitor test_fault_injection traceability clean

all: test_all

test:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(SRCS) tests/test_vcu_gen2.c -lm -o build_host/test_vcu_gen2
	./build_host/test_vcu_gen2

test_asan:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(ASAN_FLAGS) $(SRCS) tests/test_vcu_gen2.c -lm -o build_host/test_vcu_gen2_asan
	./build_host/test_vcu_gen2_asan

test_physics:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(SRCS) tests/test_vcu_physics_sanity.c -lm -o build_host/test_vcu_physics_sanity
	./build_host/test_vcu_physics_sanity

test_sim:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(SRCS) tests/test_vcu_longitudinal_sim.c -lm -o build_host/test_vcu_longitudinal_sim
	./build_host/test_vcu_longitudinal_sim

test_e2e:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(SRCS) tests/test_vcu_e2e.c -lm -o build_host/test_vcu_e2e
	./build_host/test_vcu_e2e

test_c7_passthrough:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(SRCS) tests/test_vcu_c7_passthrough.c -lm -o build_host/test_vcu_c7_passthrough
	./build_host/test_vcu_c7_passthrough

test_uds_bridge:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(SRCS) tests/test_vcu_uds_bridge.c -lm -o build_host/test_vcu_uds_bridge
	./build_host/test_vcu_uds_bridge

test_safety_monitor:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(SRCS) tests/test_safety_monitor.c -lm -o build_host/test_safety_monitor
	./build_host/test_safety_monitor

test_fault_injection:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(SRCS) tests/test_fault_injection.c -lm -o build_host/test_fault_injection
	./build_host/test_fault_injection

traceability:
	python3 tools/gen_traceability.py

test_all: test_physics test_sim test test_e2e test_c7_passthrough test_uds_bridge test_safety_monitor test_fault_injection traceability

clean:
	rm -rf build_host
