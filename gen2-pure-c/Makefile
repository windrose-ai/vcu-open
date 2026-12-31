# Windrose VDC Gen 2 — Open-Source Pure ISO C99 Edition (v2026.12.31.9)
# Author: Wen Han (韩文), Founder & CEO, Windrose Technology
# License: MIT

HOST_CC := gcc
CFLAGS_COMMON := -O2 -Wall -Wextra -Werror -Wshadow -Wundef -Wstrict-prototypes -Wconversion -std=c99 -Iinclude -DVDC_OPEN_SOURCE_TEST_STUB
ASAN_FLAGS    := -fsanitize=address,undefined -fno-omit-frame-pointer

SRCS := \
	src/vdc_sched.c \
	src/vdc_safety_mon.c \
	src/vdc_safety_monitor.c \
	src/vdc_power_hv.c \
	src/vdc_torque_arb.c \
	src/vdc_regen_alloc.c \
	src/vdc_slip_prot.c \
	src/vdc_charge_gun_detect.c \
	src/vdc_mcu_ctrl.c \
	src/vdc_brand_cfg.c \
	src/vdc_adaptive_cfg.c \
	src/vdc_shift_tcu.c \
	src/vdc_thermal.c \
	src/vdc_aux_chassis.c \
	src/vdc_diag_uds.c \
	src/vdc_diag_event.c \
	src/vdc_nvm_eeprom.c \
	src/vdc_dc_charge.c \
	src/vdc_hal_io.c \
	src/vdc_can_if.c \
	src/vdc_can_codec.c \
	src/vdc_can_passthrough.c \
	src/vdc_can_c7_diag.c \
	src/vdc_uds_bridge.c \
	src/vdc_main.c

.PHONY: all test test_all test_asan test_physics test_sim test_e2e test_c7_passthrough test_uds_bridge test_safety_monitor test_fault_injection traceability clean

all: test_all

test:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(SRCS) tests/test_vdc_gen2.c -lm -o build_host/test_vdc_gen2
	./build_host/test_vdc_gen2

test_asan:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(ASAN_FLAGS) $(SRCS) tests/test_vdc_gen2.c -lm -o build_host/test_vdc_gen2_asan
	./build_host/test_vdc_gen2_asan

test_physics:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(SRCS) tests/test_vdc_physics_sanity.c -lm -o build_host/test_vdc_physics_sanity
	./build_host/test_vdc_physics_sanity

test_sim:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(SRCS) tests/test_vdc_longitudinal_sim.c -lm -o build_host/test_vdc_longitudinal_sim
	./build_host/test_vdc_longitudinal_sim

test_e2e:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(SRCS) tests/test_vdc_e2e.c -lm -o build_host/test_vdc_e2e
	./build_host/test_vdc_e2e

test_c7_passthrough:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(SRCS) tests/test_vdc_c7_passthrough.c -lm -o build_host/test_vdc_c7_passthrough
	./build_host/test_vdc_c7_passthrough

test_uds_bridge:
	@mkdir -p build_host
	$(HOST_CC) $(CFLAGS_COMMON) $(SRCS) tests/test_vdc_uds_bridge.c -lm -o build_host/test_vdc_uds_bridge
	./build_host/test_vdc_uds_bridge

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
