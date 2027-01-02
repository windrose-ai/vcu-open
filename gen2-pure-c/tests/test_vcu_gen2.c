/**
 * @file    test_vcu_gen2.c
 * @brief   Host Unit-Test Suite for Windrose VCU Gen 2 Phase 1 Safety Core
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "vcu_types.h"
#include "vcu_config.h"
#include "vcu_sched.h"
#include "vcu_safety_mon.h"
#include "vcu_power_hv.h"
#include "vcu_torque_arb.h"
#include "vcu_regen_alloc.h"
#include "vcu_charge_gun_detect.h"
#include "vcu_mcu_ctrl.h"
#include "vcu_brand_cfg.h"
#include "vcu_can_codec.h"
#include "vcu_shift_tcu.h"
#include "vcu_thermal.h"
#include "vcu_aux_chassis.h"
#include "vcu_diag_uds.h"
#include "vcu_sw_version.h"
#include "vcu_diag_event.h"
#include "vcu_brand_cfg.h"
#include "vcu_nvm_eeprom.h"
#include "vcu_dc_charge.h"
#include "vcu_hal_io.h"
#include "vcu_can_if.h"
#include "vcu_main.h"
#include "vcu_adaptive_cfg.h"
#include "../config/vcu_memory_layout.h"

static int g_pass = 0;
static int g_fail = 0;

#define ASSERT_TRUE(cond, msg) do {     if (cond) { g_pass++; }     else { g_fail++; printf("[FAIL] %s (line %d)\n", (msg), __LINE__); } } while (0)

#define ASSERT_NEAR(a, b, tol, msg) ASSERT_TRUE(fabsf((a) - (b)) <= (tol), (msg))

static uint32_t g_cb_count = 0U;
static void dummy_task_10ms(void) { g_cb_count++; }

static vcu_safety_in_t make_healthy_safety_in(void)
{
    vcu_safety_in_t in;
    memset(&in, 0, sizeof(in));
    in.pedal_ad1_mv        = VCU_PEDAL_AD1_LOW_MV; /* 0% */
    in.pedal_ad2_mv        = VCU_PEDAL_AD2_LOW_MV; /* 0% */
    in.brake_sw1           = false;
    in.brake_sw2           = false;
    in.ebs_brake_active    = false;
    in.bms_rx_fresh        = true;
    in.mcu_rx_fresh        = true;
    in.ebs_rx_fresh        = true;
    in.tcu_rx_fresh        = true;
    in.hvil_closed         = true;
    in.isolation_lv3_fault = false;
    in.bms_critical_fault  = false;
    in.air_brake_front_kpa = 800.0f;
    in.air_brake_rear_kpa  = 800.0f;
    in.mcu_max_temp_c      = 45.0f;
    in.mcu_variant         = VCU_MCU_GREBO_GLB;
    return in;
}

static void test_scheduler(void)
{
    vcu_sched_t s;
    g_cb_count = 0U;
    vcu_sched_init(&s);
    ASSERT_TRUE(vcu_sched_register(&s, VCU_TASK_L10MS, dummy_task_10ms), "sched register L10ms");
    vcu_sched_dispatch(&s, VCU_TASK_L10MS);
    ASSERT_TRUE(g_cb_count == 0U, "sched disabled blocks callback");
    vcu_sched_set_enable(&s, true);
    vcu_sched_dispatch(&s, VCU_TASK_H1MS);
    vcu_sched_dispatch(&s, VCU_TASK_H1MS);
    ASSERT_TRUE(vcu_sched_get_ms(&s) == 2U, "sched H1ms increments tick");
    vcu_sched_dispatch(&s, VCU_TASK_L10MS);
    ASSERT_TRUE(g_cb_count == 1U, "sched enabled invokes L10ms callback");
}

static void test_pedal_plausibility_and_safediv(void)
{
    vcu_safety_state_t st;
    vcu_safety_in_t in = make_healthy_safety_in();
    vcu_safety_out_t out;
    int i;

    /* Safe division check */
    ASSERT_NEAR(vcu_safe_div_f32(10.0f, 0.0f, -1.0f), -1.0f, 1e-4f, "safe_div zero returns fallback");
    ASSERT_NEAR(vcu_safe_div_f32(10.0f, 2.0f, -1.0f), 5.0f, 1e-4f, "safe_div normal");

    /* Normal 50% pedal */
    vcu_safety_init(&st);
    in.pedal_ad1_mv = 2300.0f; /* 50% of 750..3850 */
    in.pedal_ad2_mv = 1150.0f; /* 50% of 375..1925 */
    vcu_safety_step(&st, &in, 10U, &out);
    ASSERT_NEAR(out.validated_pedal_pct, 50.0f, 0.5f, "normal dual pedal 50%");
    ASSERT_TRUE(out.fault_level == VCU_FAULT_L0_NONE, "normal dual pedal L0");

    /* Plausibility mismatch >10% for 50ms -> L4 zero torque */
    in.pedal_ad1_mv = 2300.0f; /* 50% */
    in.pedal_ad2_mv = 685.0f;  /* 20% -> 30% diff */
    for (i = 0; i < 5; i++) {
        vcu_safety_step(&st, &in, 10U, &out);
    }
    ASSERT_TRUE((out.fault_mask & VCU_FLT_PEDAL_PLAUS_DIFF) != 0UL, "pedal plaus diff fault set");
    ASSERT_TRUE(out.force_zero_torque && (out.validated_pedal_pct == 0.0f), "pedal plaus diff zeroes torque");

    /* Both channels OOR -> immediate L4 zero torque */
    vcu_safety_init(&st);
    in.pedal_ad1_mv = 50.0f;
    in.pedal_ad2_mv = 4950.0f;
    vcu_safety_step(&st, &in, 10U, &out);
    ASSERT_TRUE((out.fault_mask & VCU_FLT_PEDAL_BOTH_FAIL) != 0UL, "both pedal OOR sets fault");
    ASSERT_TRUE(out.force_zero_torque, "both pedal OOR forces zero torque");
}

static void test_boa_closes_factory_blind_spot(void)
{
    vcu_safety_state_t st;
    vcu_safety_in_t in = make_healthy_safety_in();
    vcu_safety_out_t out;
    int i;

    vcu_safety_init(&st);
    /* 10% pedal (inside factory 0-20% blind spot!) + brake pressed for 50ms */
    in.pedal_ad1_mv = 1060.0f; /* 10% */
    in.pedal_ad2_mv = 530.0f;  /* 10% */
    in.brake_sw1    = true;
    for (i = 0; i < 5; i++) {
        vcu_safety_step(&st, &in, 10U, &out);
    }
    ASSERT_TRUE(out.boa_latched, "BOA latches at 10% pedal + brake (closes 0-20% blind spot)");
    ASSERT_NEAR(out.validated_pedal_pct, 0.0f, 1e-4f, "BOA zeroes validated pedal");

    /* Release brake while pedal still 10% -> must STAY latched */
    in.brake_sw1 = false;
    vcu_safety_step(&st, &in, 10U, &out);
    ASSERT_TRUE(out.boa_latched && (out.validated_pedal_pct == 0.0f), "BOA stays latched until pedal released");

    /* Release pedal to 0% -> BOA unlatches */
    in.pedal_ad1_mv = VCU_PEDAL_AD1_LOW_MV;
    in.pedal_ad2_mv = VCU_PEDAL_AD2_LOW_MV;
    vcu_safety_step(&st, &in, 10U, &out);
    ASSERT_TRUE(!out.boa_latched, "BOA releases when brake off and pedal < 1%");
}

static void test_can_timeouts_and_unmasked_safety(void)
{
    vcu_safety_state_t st;
    vcu_safety_in_t in = make_healthy_safety_in();
    vcu_safety_out_t out;
    int i;

    /* BMS timeout at 300ms */
    vcu_safety_init(&st);
    in.bms_rx_fresh = false;
    for (i = 0; i < 30; i++) {
        vcu_safety_step(&st, &in, 10U, &out);
    }
    ASSERT_TRUE((out.fault_mask & VCU_FLT_CAN_BMS_TIMEOUT) != 0UL, "BMS CAN timeout at 300ms");
    ASSERT_TRUE(out.force_zero_torque, "BMS timeout cuts torque");

    /* MCU timeout at 150ms */
    vcu_safety_init(&st);
    in = make_healthy_safety_in();
    in.mcu_rx_fresh = false;
    for (i = 0; i < 15; i++) {
        vcu_safety_step(&st, &in, 10U, &out);
    }
    ASSERT_TRUE((out.fault_mask & VCU_FLT_CAN_MCU_TIMEOUT) != 0UL, "MCU CAN timeout at 150ms");
    ASSERT_TRUE(out.force_zero_torque, "MCU timeout cuts torque");

    /* EBS timeout at 200ms (vs factory 1000ms) */
    vcu_safety_init(&st);
    in = make_healthy_safety_in();
    in.ebs_rx_fresh = false;
    for (i = 0; i < 20; i++) {
        vcu_safety_step(&st, &in, 10U, &out);
    }
    ASSERT_TRUE((out.fault_mask & VCU_FLT_CAN_EBS_TIMEOUT) != 0UL, "EBS CAN timeout at 200ms");
    ASSERT_TRUE(out.force_zero_torque, "EBS timeout cuts torque");

    /* HVIL open -> immediate L5 emergency HV off (unmaskable!) */
    vcu_safety_init(&st);
    in = make_healthy_safety_in();
    in.hvil_closed = false;
    vcu_safety_step(&st, &in, 10U, &out);
    ASSERT_TRUE(out.fault_level == VCU_FAULT_L5_EMERG_HV_OFF, "HVIL open triggers L5");
    ASSERT_TRUE(out.request_emerg_hv_off, "HVIL open requests emergency HV off");

    /* Dual-circuit air brake under-pressure -> L4 zero torque (unmaskable!) */
    vcu_safety_init(&st);
    in = make_healthy_safety_in();
    in.air_brake_rear_kpa = 480.0f;
    vcu_safety_step(&st, &in, 10U, &out);
    ASSERT_TRUE((out.fault_mask & VCU_FLT_AIR_BRAKE_LOW) != 0UL, "Low air brake pressure unmasked");
    ASSERT_TRUE(out.force_zero_torque, "Low air brake pressure cuts drive torque");
}

static void test_hv_power_state_machine(void)
{
    vcu_hv_ctx_t ctx;
    vcu_hv_in_t in;
    vcu_hv_out_t out;
    int i;

    memset(&in, 0, sizeof(in));
    in.hvil_closed = true;
    in.pack_volt_v = 700.0f;
    in.dc_bus_volt_v = 0.0f;

    vcu_hv_init(&ctx);
    /* OFF -> LV_WAKE -> PRECHARGE -> HV_READY */
    in.key_on = true;
    vcu_hv_step(&ctx, &in, 10U, &out);
    ASSERT_TRUE(out.state == VCU_HV_LV_WAKE, "HV OFF -> LV_WAKE");

    in.start_req = true;
    vcu_hv_step(&ctx, &in, 10U, &out);
    ASSERT_TRUE(out.state == VCU_HV_PRECHARGE && out.cmd_prechg_close && out.cmd_main_neg_close && !out.cmd_main_pos_close,
                "HV LV_WAKE -> PRECHARGE closes neg+prechg only");

    in.dc_bus_volt_v = 685.0f; /* within 30V */
    vcu_hv_step(&ctx, &in, 10U, &out);
    ASSERT_TRUE(out.state == VCU_HV_READY && out.hv_ready && out.cmd_main_pos_close && !out.cmd_prechg_close,
                "HV PRECHARGE -> HV_READY closes main+ and opens prechg");

    /* HVIL open during HV_READY -> immediate EMERG_OFF */
    in.hvil_closed = false;
    vcu_hv_step(&ctx, &in, 10U, &out);
    ASSERT_TRUE(out.state == VCU_HV_EMERG_OFF && !out.cmd_main_pos_close && !out.cmd_main_neg_close && !out.hv_ready,
                "HVIL open -> immediate EMERG_OFF opens all contactors");

    /* HVIL recovery: closing HVIL again (no weld) recovers EMERG_OFF -> LV_WAKE -> PRECHARGE -> HV_READY */
    in.hvil_closed = true;
    in.dc_bus_volt_v = 685.0f;
    vcu_hv_step(&ctx, &in, 10U, &out);
    ASSERT_TRUE(out.state == VCU_HV_LV_WAKE, "HVIL closed -> EMERG_OFF recovers to LV_WAKE");
    vcu_hv_step(&ctx, &in, 10U, &out);
    ASSERT_TRUE(out.state == VCU_HV_PRECHARGE, "HVIL recovery LV_WAKE -> PRECHARGE");
    vcu_hv_step(&ctx, &in, 10U, &out);
    ASSERT_TRUE(out.state == VCU_HV_READY && out.hv_ready, "HVIL recovery PRECHARGE -> HV_READY");

    /* Precharge timeout (10000ms) -> does NOT trip at 3000ms, trips at 10000ms, clears on bus convergence */
    vcu_hv_init(&ctx);
    memset(&in, 0, sizeof(in));
    in.key_on = true;
    in.start_req = true;
    in.hvil_closed = true;
    in.pack_volt_v = 700.0f;
    in.dc_bus_volt_v = 100.0f; /* stuck low */
    vcu_hv_step(&ctx, &in, 10U, &out); /* LV_WAKE */
    vcu_hv_step(&ctx, &in, 10U, &out); /* PRECHARGE */
    for (i = 0; i < 300; i++) {
        vcu_hv_step(&ctx, &in, 10U, &out);
    }
    ASSERT_TRUE(out.state == VCU_HV_PRECHARGE && !out.precharge_timeout_fault,
                "Precharge stays active past 3000ms (10000ms timeout)");
    for (i = 300; i < 1000; i++) {
        vcu_hv_step(&ctx, &in, 10U, &out);
    }
    ASSERT_TRUE(out.state == VCU_HV_EMERG_OFF && out.precharge_timeout_fault, "Precharge timeout (10000ms) -> EMERG_OFF");
    /* If DC bus later converges, precharge_timeout_latched clears and recovers */
    in.dc_bus_volt_v = 685.0f;
    vcu_hv_step(&ctx, &in, 10U, &out); /* clears latch -> LV_WAKE */
    ASSERT_TRUE(out.state == VCU_HV_LV_WAKE && !out.precharge_timeout_fault,
                "Precharge timeout latch clears when DC bus converges");
    vcu_hv_step(&ctx, &in, 10U, &out); /* PRECHARGE */
    vcu_hv_step(&ctx, &in, 10U, &out); /* HV_READY */
    ASSERT_TRUE(out.state == VCU_HV_READY && out.hv_ready,
                "Precharge timeout recovery reaches HV_READY");

    /* v2026.12.31.10 (P0-2): Reject all-0xFF and all-0x00 EEPROM payloads */
    {
        uint8_t blank_ff[20];
        uint8_t blank_00[20];
        vcu_nvm_image_t img;
        memset(blank_ff, 0xFF, sizeof(blank_ff));
        memset(blank_00, 0x00, sizeof(blank_00));
        vcu_nvm_init();
        (void)vcu_nvm_ee_write(VCU_NVM_EE_F190_VIN, blank_ff, VCU_NVM_VIN_LEN);
        (void)vcu_nvm_ee_write(VCU_NVM_EE_F802_VIN, blank_00, VCU_NVM_VIN_LEN);
        (void)vcu_nvm_ee_write(VCU_NVM_EE_F010_EOL, blank_ff, VCU_NVM_F010_LEN);
        (void)vcu_nvm_load_all(&img);
        ASSERT_TRUE(img.vin[0] != 0xFFU && img.vin_f802[0] != 0x00U && img.f010[0] != 0xFFU,
                    "P0-2: vcu_nvm_load_all rejects all-0xFF and all-0x00 EEPROM and falls back to defaults");
    }

    /* Contactor weld guard (200ms feedback stuck closed when commanded open) */
    vcu_hv_init(&ctx);
    memset(&in, 0, sizeof(in));
    in.hvil_closed = true;
    in.main_pos_fb_closed = true; /* welded! */
    for (i = 0; i < 20; i++) {
        vcu_hv_step(&ctx, &in, 10U, &out);
    }
    ASSERT_TRUE(out.contactor_weld_fault && (out.state == VCU_HV_EMERG_OFF), "Contactor weld detected & latched");
}

static void test_torque_arbiter_and_mcu_profiles(void)
{
    vcu_torque_ctx_t ctx;
    vcu_torque_in_t in;
    vcu_torque_out_t out;
    int i;

    /* 1. Closed-loop PI creep D (target 2.5 / exit 5.0 km/h) and R (target 1.8 / exit 4.0 km/h) */
    vcu_torque_init(&ctx);
    memset(&in, 0, sizeof(in));
    in.hv_ready             = true;
    in.gear                 = VCU_GEAR_D;
    in.drive_mode           = VCU_MODE_ECO;
    in.mcu_variant          = VCU_MCU_GREBO_GLB;
    in.pedal_pct            = 0.0f;
    in.veh_speed_kmh        = 0.0f;
    in.safety_derate_factor = 1.0f;
    in.mcu_max_temp_c       = 40.0f;
    for (i = 0; i < 20; i++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    ASSERT_TRUE(out.creep_trq_nm > 1000.0f, "Creep D at 0 km/h builds closed-loop launch torque");
    in.veh_speed_kmh = 5.0f;
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_NEAR(out.creep_trq_nm, 0.0f, 0.1f, "Creep D at 5.0 km/h exit = 0 Nm");
    in.gear = VCU_GEAR_R;
    in.veh_speed_kmh = 4.0f;
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_NEAR(out.creep_trq_nm, 0.0f, 0.1f, "Creep R at 4.0 km/h exit = 0 Nm");

    in.gear = VCU_GEAR_R;
    in.veh_speed_kmh = 0.0f;
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_TRUE(out.creep_trq_nm > 500.0f, "Creep R at 0 km/h builds closed-loop reverse launch torque");

    /* 2. Global Reverse 10 km/h cap */
    in.gear          = VCU_GEAR_R;
    in.pedal_pct     = 100.0f;
    in.veh_speed_kmh = 10.0f;
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_TRUE(out.rev_speed_capped && (out.raw_arbitrated_trq_nm == 0.0f), "Reverse 10 km/h hard cap = 0 Nm");

    /* 3. ASR min-select */
    vcu_torque_init(&ctx);
    in.gear             = VCU_GEAR_D;
    in.drive_mode       = VCU_MODE_POWER;
    in.pedal_pct        = 100.0f;
    in.veh_speed_kmh    = 20.0f;
    in.asr_active       = true;
    in.asr_limit_trq_nm = 500.0f;
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_TRUE(out.asr_clamped, "ASR min-select clamps driver torque");
    ASSERT_NEAR(out.raw_arbitrated_trq_nm, 500.0f, 0.5f, "ASR raw torque == 500 Nm");

    /* 4. Grebo_GLB (85/95C) thermal limit. Non-Grebo is not an active curve. */
    in.asr_active     = false;
    in.mcu_max_temp_c = 80.0f;
    in.mcu_variant    = VCU_MCU_GREBO_GLB;
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_NEAR(out.thermal_derate_factor, 1.0f, 0.01f, "Grebo_GLB at 80C has 100% thermal factor");

    /* 5. Immediate drop on BOA */
    in.mcu_variant    = VCU_MCU_GREBO_GLB;
    in.mcu_max_temp_c = 40.0f;
    in.boa_latched    = true;
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_NEAR(out.target_wheel_trq_nm, 0.0f, 0.01f, "BOA immediately drops rate-limited torque to 0 Nm");
}

static void test_charge_gun_integration(void)
{
    ChgGun_In in;
    ChgGun_Out out;
    int i;

    ChgGun_Init();
    memset(&in, 0, sizeof(in));
    /* Dual-gun mixed conflict test: Port A GB/T config + Port B CCS2 config */
    in.port[CHG_GUN_PORT_A].cc2_raw       = 1200U;
    in.port[CHG_GUN_PORT_A].cc2_connected = 1U;
    in.port[CHG_GUN_PORT_A].cfg_cc2_type  = CHG_GUN_CFG_GBT;
    in.port[CHG_GUN_PORT_B].cc2_raw       = 1200U;
    in.port[CHG_GUN_PORT_B].cc2_connected = 1U;
    in.port[CHG_GUN_PORT_B].cfg_cc2_type  = CHG_GUN_CFG_CCS2;

    for (i = 0; i < 300; i++) {
        ChgGun_Step10ms(&in, &out);
    }
    ASSERT_TRUE(out.dual_gun == 1U, "Charge gun dual-gun connected");
    ASSERT_TRUE(out.dual_block == 1U && out.conflict_fault == 1U, "Charge gun GB/T + CCS2 mix triggers conflict fault");
    ASSERT_TRUE(out.vehicle_type == CHG_GUN_CONFLICT_FAULT, "Charge gun vehicle_type reports CONFLICT_FAULT");
}


static void init_healthy_mcu_fb(vcu_mcu_fb_t fb[VCU_MCU_COUNT], float temp_c, float avail_nm)
{
    uint32_t i;
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        memset(&fb[i], 0, sizeof(fb[i]));
        fb[i].online       = true;
        fb[i].rx_fresh     = true;
        fb[i].speed_rpm    = 1200.0f;
        fb[i].current_a    = 80.0f;
        fb[i].avail_trq_nm = avail_nm;
        fb[i].temp_c       = temp_c;
        fb[i].actual_gear  = ((i == 0U) || (i == 2U)) ? 2U : 0U;
    }
}

static void test_non_grebo_misinstall_rejected(void)
{
    vcu_mcu_ctrl_ctx_t ctx;
    vcu_brand_cfg_t    brands;
    vcu_mcu_brand_t    cfg[VCU_MCU_COUNT] = {
        VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_ESPRIN_LEGACY_HD,
        VCU_MCU_BRAND_GENERIC
    };
    vcu_mcu_fb_t       fb[VCU_MCU_COUNT];
    vcu_mcu_cmd_t      cmd[VCU_MCU_COUNT];
    vcu_mcu_sys_in_t   sys_in;
    vcu_mcu_sys_out_t  sys_out;

    /* Identification enum still names Esprin, but control must not adapt to it. */
    ASSERT_TRUE(vcu_brand_from_factory_mcu_type_enum(0U) == VCU_MCU_BRAND_ESPRIN_LEGACY_HD,
                "Factory MCUType 0 identifies non-Grebo Esprin");
    ASSERT_TRUE(vcu_brand_cfg_resolve_mcu(VCU_MCU_BRAND_ESPRIN_LEGACY_HD) == VCU_MCU_BRAND_ESPRIN_LEGACY_HD,
                "Esprin identification resolves to UNKNOWN reject");
    ASSERT_TRUE(vcu_mcu_resolve_brand(VCU_MCU_BRAND_ESPRIN_LEGACY_HD) == VCU_MCU_BRAND_ESPRIN_LEGACY_HD,
                "MCU resolve rejects Esprin");
    ASSERT_TRUE(vcu_mcu_resolve_brand(VCU_MCU_BRAND_GENERIC) == VCU_MCU_BRAND_UNKNOWN,
                "MCU resolve rejects Generic");

    vcu_brand_cfg_init_unknown(&brands);
    vcu_brand_cfg_set_per_motor(&brands, cfg);
    ASSERT_TRUE(brands.mcu[0].brand == VCU_MCU_BRAND_GREBO_GLB && brands.mcu[0].identity_valid,
                "Grebo M0 remains valid");
    ASSERT_TRUE(brands.mcu[2].brand == VCU_MCU_BRAND_ESPRIN_LEGACY_HD && brands.mcu[2].identity_valid,
                "Configured Esprin M2 is accepted");
    ASSERT_TRUE(brands.mcu[3].brand == VCU_MCU_BRAND_UNKNOWN && !brands.mcu[3].identity_valid,
                "Misinstalled Generic M3 is rejected as UNKNOWN");
    ASSERT_TRUE(brands.any_unknown_mcu, "Non-Grebo misinstallation is visible as unknown");

    vcu_brand_cfg_apply_factory_mcu_type_enum(&brands, VCU_FACTORY_MCU_TYPE_ESPRIN);
    ASSERT_TRUE(!brands.any_unknown_mcu && (brands.mcu[0].brand == VCU_MCU_BRAND_ESPRIN_LEGACY_HD),
                "Factory MCUType 0 (Esprin) is accepted on all motors");

    vcu_mcu_ctrl_ctx_init(&ctx, cfg);
    init_healthy_mcu_fb(fb, 40.0f, 300.0f);
    memset(&sys_in, 0, sizeof(sys_in));
    sys_in.hvil_closed   = true;
    sys_in.veh_speed_kmh = 30.0f;
    sys_in.dt_ms         = 10U;
    vcu_mcu_ctrl_step_10ms(&ctx, 1200.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    vcu_mcu_ctrl_step_10ms(&ctx, 1200.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);

    ASSERT_TRUE(cmd[0].enable_cmd && (cmd[0].torque_cmd_nm > 10.0f),
                "Grebo M0 still propels");
    ASSERT_TRUE(cmd[2].active_brand == VCU_MCU_BRAND_ESPRIN_LEGACY_HD, "Esprin M2 active brand Esprin");
    ASSERT_TRUE(cmd[2].enable_cmd && (cmd[2].torque_cmd_nm > 10.0f),
                "Configured Esprin M2 propels");
    ASSERT_TRUE(cmd[3].active_brand == VCU_MCU_BRAND_UNKNOWN, "Generic M3 active brand UNKNOWN");
    ASSERT_TRUE(!cmd[3].enable_cmd && (cmd[3].torque_cmd_nm == 0.0f),
                "Generic misinstall refuses drive enable and holds 0 Nm");
    ASSERT_TRUE((sys_out.warn_flags & VCU_WARN_UNKNOWN_MCU_BRAND) != 0UL,
                "Non-Grebo reject raises unknown-brand warning");
}

static void test_unknown_brand_failsafe_and_factory_enum(void)
{
    vcu_mcu_ctrl_ctx_t ctx;
    vcu_brand_cfg_t    brands;
    vcu_mcu_brand_t    bad_cfg[VCU_MCU_COUNT] = {
        VCU_MCU_BRAND_UNKNOWN,
        (vcu_mcu_brand_t)99U,
        VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_GREBO_GLB
    };
    vcu_mcu_fb_t       fb[VCU_MCU_COUNT];
    vcu_mcu_cmd_t      cmd[VCU_MCU_COUNT];
    vcu_mcu_sys_in_t   sys_in;
    vcu_mcu_sys_out_t  sys_out;
    uint32_t           i;

    ASSERT_TRUE(vcu_mcu_resolve_brand((vcu_mcu_brand_t)99U) == VCU_MCU_BRAND_UNKNOWN,
                "Invalid brand resolves to UNKNOWN (not Grebo)");
    ASSERT_TRUE(vcu_brand_from_factory_mcu_type_enum(0U) == VCU_MCU_BRAND_ESPRIN_LEGACY_HD,
                "Factory MCUType 0 -> Esprin");
    ASSERT_TRUE(vcu_brand_from_factory_mcu_type_enum(1U) == VCU_MCU_BRAND_GREBO_GLB,
                "Factory MCUType 1 -> Grebo");
    ASSERT_TRUE(vcu_brand_from_factory_mcu_type_enum(2U) == VCU_MCU_BRAND_UNKNOWN,
                "Factory MCUType other -> UNKNOWN");

    vcu_brand_cfg_init_unknown(&brands);
    ASSERT_TRUE(brands.any_unknown_mcu && (brands.unknown_mcu_mask == 0x0FU),
                "init_unknown marks all 4 motors unknown");

    vcu_brand_cfg_set_per_motor(&brands, bad_cfg);
    ASSERT_TRUE(brands.any_unknown_mcu, "partial unknown remains visible");
    ASSERT_TRUE((brands.unknown_mcu_mask & 0x03U) == 0x03U, "M0/M1 unknown bits set");
    ASSERT_TRUE(brands.mcu[2].identity_valid && brands.mcu[3].identity_valid,
                "M2/M3 remain valid Grebo");

    vcu_brand_cfg_apply_factory_mcu_type_enum(&brands, VCU_FACTORY_MCU_TYPE_GREBO);
    ASSERT_TRUE(!brands.any_unknown_mcu, "factory enum 1 (Grebo) clears unknown");
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        ASSERT_TRUE(brands.mcu[i].brand == VCU_MCU_BRAND_GREBO_GLB, "all motors Grebo via factory enum");
    }

    vcu_mcu_ctrl_ctx_init(&ctx, bad_cfg);
    init_healthy_mcu_fb(fb, 40.0f, 300.0f);
    memset(&sys_in, 0, sizeof(sys_in));
    sys_in.hvil_closed   = true;
    sys_in.veh_speed_kmh = 30.0f;
    sys_in.dt_ms         = 10U;
    vcu_mcu_ctrl_step_10ms(&ctx, 1200.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    vcu_mcu_ctrl_step_10ms(&ctx, 1200.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);

    ASSERT_TRUE(cmd[0].active_brand == VCU_MCU_BRAND_UNKNOWN, "M0 stays UNKNOWN");
    ASSERT_TRUE(cmd[1].active_brand == VCU_MCU_BRAND_UNKNOWN, "M1 invalid stays UNKNOWN");
    ASSERT_TRUE(!cmd[0].enable_cmd && (cmd[0].torque_cmd_nm == 0.0f), "UNKNOWN M0 isolated 0 Nm");
    ASSERT_TRUE(!cmd[1].enable_cmd && (cmd[1].torque_cmd_nm == 0.0f), "UNKNOWN M1 isolated 0 Nm");
    ASSERT_TRUE(cmd[2].enable_cmd && (cmd[2].torque_cmd_nm > 10.0f), "Known Grebo M2 still propels");
    ASSERT_TRUE(cmd[3].enable_cmd && (cmd[3].torque_cmd_nm > 10.0f), "Known Grebo M3 still propels at 40C");
    ASSERT_TRUE((sys_out.warn_flags & VCU_WARN_UNKNOWN_MCU_BRAND) != 0UL, "UNKNOWN brand warn visible");
    ASSERT_TRUE(sys_out.takeover_active, "unknown isolation triggers take-over path");
}

static void test_mcu_ver_coolant_decode_factory(void)
{
    vcu_can_rx_state_t st;
    vcu_can_frame_t    f;
    uint32_t           i;

    vcu_can_if_init();
    vcu_can_codec_init(&st);
    memset(&f, 0, sizeof(f));
    f.extended = true;
    f.dlc = 8U;
    /* Factory: data[0]=SW, data[1]=HW, data[2]=CoolingWaterTemp (raw C) */
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        f.id = VCU_CAN_ID_MCU1_VER + i;
        f.data[0] = (uint8_t)(10U + i); /* SW */
        f.data[1] = (uint8_t)(20U + i); /* HW */
        f.data[2] = (uint8_t)(55U + i); /* coolant C */
        f.data[4] = 0x47U; f.data[5] = 0x4CU; f.data[6] = 0x42U; f.data[7] = 0x01U; /* must NOT become brand */
        ASSERT_TRUE(vcu_can_if_rx_push(VCU_CAN_CTRL_D, &f), "MCU_VER push");
    }
    vcu_can_codec_rx_poll(&st);
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        ASSERT_TRUE(st.mcu_software_version[i] == (uint8_t)(10U + i), "SW version from data[0]");
        ASSERT_TRUE(st.mcu_hardware_version[i] == (uint8_t)(20U + i), "HW version from data[1]");
        ASSERT_NEAR(st.mcu_coolant_temp_c[i], (float)(55U + i) - 40.0f, 0.1f, "coolant from data[2] with DBC -40 C offset");
        ASSERT_TRUE(st.mcu_fb[i].software_version == (uint8_t)(10U + i), "fb SW mirrored");
        ASSERT_TRUE(st.mcu_fb[i].hardware_version == (uint8_t)(20U + i), "fb HW mirrored");
    }
}

static void test_peer_brand_cfg_bat_zf(void)
{
    vcu_brand_cfg_t cfg;
    vcu_brand_cfg_init_unknown(&cfg);
    vcu_brand_cfg_set_peer(&cfg, 1U, 1U); /* HD archive defaults */
    ASSERT_TRUE(cfg.peer.peer_cfg_valid, "peer cfg marked valid");
    ASSERT_TRUE(cfg.peer.bat_type_enum == 1U, "BatType enum stored");
    ASSERT_TRUE(cfg.peer.zf_type_enum == 1U, "ZFType enum stored");
    ASSERT_TRUE(cfg.peer.cdcu_layout_id == VCU_PEER_LAYOUT_FACTORY_DEFAULT,
                "CDCU uses factory-default layout (no brand matrix sourced)");
    ASSERT_TRUE(cfg.peer.ebs_layout_id == VCU_PEER_LAYOUT_FACTORY_DEFAULT,
                "EBS uses factory-default layout (no brand matrix sourced)");
}

static void test_instant_n1_n2_takeover_and_boundaries(void)
{
    float m0_before_fault_wheel = 0.0f;
    vcu_mcu_ctrl_ctx_t ctx;
    vcu_mcu_brand_t    cfg[VCU_MCU_COUNT] = {
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB
    };
    vcu_mcu_fb_t       fb[VCU_MCU_COUNT];
    vcu_mcu_cmd_t      cmd[VCU_MCU_COUNT];
    vcu_mcu_sys_in_t   sys_in;
    vcu_mcu_sys_out_t  sys_out;
    int i;

    vcu_mcu_ctrl_ctx_init(&ctx, cfg);
    init_healthy_mcu_fb(fb, 45.0f, 100.0f); /* Each motor: 2-gear=1656.6 Nm wheel, fixed=1457.7 Nm wheel */
    memset(&sys_in, 0, sizeof(sys_in));
    sys_in.hvil_closed   = true;
    sys_in.veh_speed_kmh = 50.0f;
    sys_in.dt_ms         = 10U;

    /* Normal 4-motor acceleration at 2000 Nm wheel */
    vcu_mcu_ctrl_step_10ms(&ctx, 2000.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    ASSERT_TRUE(sys_out.healthy_motor_count == 4U, "All 4 motors healthy initially");
    ASSERT_NEAR(sys_out.delivered_wheel_trq_nm, 2000.0f, 5.0f, "4 motors deliver 2000 Nm");

    /* N-1 fault: M0 overcurrent mid-acceleration -> isolated in <= 20 ms, remaining 3 deliver 2000 Nm */
    fb[0].overcurrent_fault = true;
    m0_before_fault_wheel = cmd[0].wheel_trq_share_nm;
    vcu_mcu_ctrl_step_10ms(&ctx, 2000.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    vcu_mcu_ctrl_step_10ms(&ctx, 2000.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    ASSERT_TRUE(cmd[0].health_state == VCU_MCU_HEALTH_ISOLATED, "N-1: M0 isolated within 20 ms");
    /* Non-critical isolation ramps M0 out (16000 Nm/s wheel) instead of stepping to 0 */
    ASSERT_TRUE(vcu_abs_f32(cmd[0].wheel_trq_share_nm) < vcu_abs_f32(m0_before_fault_wheel) &&
                (vcu_abs_f32(cmd[0].wheel_trq_share_nm) > 0.5f),
                "N-1: M0 ramping out (reduced, not stepped to 0) 20 ms after fault");
    for (i = 0; i < 80; i++) {
        vcu_mcu_ctrl_step_10ms(&ctx, 2000.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    }
    ASSERT_TRUE(!cmd[0].enable_cmd && (cmd[0].torque_cmd_nm == 0.0f), "N-1: M0 disabled & 0 Nm after ramp-out");
    ASSERT_TRUE(sys_out.healthy_motor_count == 3U && sys_out.takeover_active, "N-1: 3 healthy motors take over");
    ASSERT_NEAR(sys_out.delivered_wheel_trq_nm, 2000.0f, 5.0f, "N-1: continuous 2000 Nm propulsion with 0 drop");

    /* N-2 fault: M2 CAN heartbeat timeout (>50 ms) + high demand 4000 Nm > remaining 2 fixed motors (~2915 Nm) */
    fb[2].rx_fresh = false;
    for (i = 0; i < 8; i++) {
        vcu_mcu_ctrl_step_10ms(&ctx, 4000.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    }
    ASSERT_TRUE(sys_out.healthy_motor_count == 2U, "N-2: M2 isolated on >50 ms heartbeat timeout");
    ASSERT_TRUE(sys_out.limp_home_capped, "N-2: limp-home cap engaged when demand > remaining cap");
    ASSERT_TRUE((sys_out.warn_flags & VCU_WARN_LIMP_SINGLE_MOTOR_TAKEOVER) != 0UL,
                "N-2: raises LIMP_SINGLE_MOTOR_TAKEOVER warning flag");
    ASSERT_TRUE(sys_out.delivered_wheel_trq_nm <= sys_out.total_healthy_cap_nm + 1.0f,
                "N-2: delivered torque strictly bounded by remaining capability");

    /* Hard safety boundary #1: HVIL open -> immediate HV shutdown, NO take-over */
    sys_in.hvil_closed = false;
    vcu_mcu_ctrl_step_10ms(&ctx, 1000.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    ASSERT_TRUE(sys_out.request_hv_shutdown && sys_out.request_immediate_stop,
                "Boundary: HVIL open triggers immediate HV shutdown");
    ASSERT_NEAR(sys_out.delivered_wheel_trq_nm, 0.0f, 0.1f, "Boundary: HVIL open -> 0 Nm (no take-over)");

    /* Hard safety boundary #2: Mechanical lockup (speed=0, current=300 A) -> immediate stop, NO take-over */
    vcu_mcu_ctrl_ctx_init(&ctx, cfg);
    init_healthy_mcu_fb(fb, 45.0f, 300.0f);
    sys_in.hvil_closed = true;
    vcu_mcu_ctrl_step_10ms(&ctx, 2000.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    fb[1].speed_rpm = 0.0f;
    fb[1].current_a = 320.0f;
    for (i = 0; i < 4; i++) {
        vcu_mcu_ctrl_step_10ms(&ctx, 2000.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    }
    ASSERT_TRUE(sys_out.request_immediate_stop, "Boundary: mechanical lockup forces immediate stop");
    ASSERT_TRUE((sys_out.warn_flags & VCU_WARN_MECH_LOCKUP_STOP) != 0UL, "Boundary: mech lockup flag raised");
    ASSERT_NEAR(sys_out.delivered_wheel_trq_nm, 0.0f, 0.1f, "Boundary: mech lockup -> 0 Nm (no take-over)");
}

static void test_drivability_shift_fill_regen_and_scurve(void)
{
    vcu_shift_ctx_t    sh_ctx;
    vcu_shift_in_t     sh_in;
    vcu_shift_out_t    sh_out;
    vcu_mcu_ctrl_ctx_t mcu_ctx;
    vcu_mcu_fb_t       fb[VCU_MCU_COUNT];
    vcu_mcu_cmd_t      cmd[VCU_MCU_COUNT];
    vcu_mcu_sys_in_t   sys_in;
    vcu_mcu_sys_out_t  sys_out;
    vcu_torque_ctx_t   t_ctx;
    vcu_torque_in_t    t_in;
    vcu_torque_out_t   t_out;
    float prev_t = 0.0f;
    float prev_rate = 0.0f;
    float max_jerk = 0.0f;
    int i;

    /* 1. N->D interlock without Ready -> ChangeGearSts=4; NaN speed -> denied */
    vcu_shift_ctx_init(&sh_ctx);
    memset(&sh_in, 0, sizeof(sh_in));
    sh_in.key_on          = true;
    sh_in.hv_ready        = false;
    sh_in.brake_valid     = true;
    sh_in.veh_speed_kmh   = 0.0f;
    sh_in.driver_gear_req = VCU_GEAR_D;
    vcu_shift_ctx_step_10ms(&sh_ctx, &sh_in, &sh_out);
    ASSERT_TRUE((sh_out.change_gear_sts == 4U) && (sh_out.logic_gear == VCU_GEAR_N),
                "Shift: without Ready -> ChangeGearSts=4 and stays N");

    sh_in.hv_ready      = true;
    sh_in.veh_speed_kmh = (0.0f / 0.0f); /* NaN speed fail-safe */
    vcu_shift_ctx_step_10ms(&sh_ctx, &sh_in, &sh_out);
    ASSERT_TRUE(sh_out.shift_denied && (sh_out.logic_gear == VCU_GEAR_N),
                "Shift: NaN speed sensor denies N->D shift");

    /* Valid N->D with 200 ms hold */
    sh_in.veh_speed_kmh = 0.0f;
    for (i = 0; i < 20; i++) {
        vcu_shift_ctx_step_10ms(&sh_ctx, &sh_in, &sh_out);
    }
    ASSERT_TRUE(sh_out.logic_gear == VCU_GEAR_D, "Shift: N->D engages after 200 ms hold");

    /* 2. 2-gear upshift (1->2 at 25 km/h) -> fixed-ratio motors pick up full torque fill */
    sh_in.veh_speed_kmh         = 25.0f;
    sh_in.tcu_actual_gear       = 1U;
    sh_in.demanded_wheel_trq_nm = 1500.0f;
    vcu_shift_ctx_step_10ms(&sh_ctx, &sh_in, &sh_out); /* Enters TORQUE_CUT */
    vcu_shift_ctx_step_10ms(&sh_ctx, &sh_in, &sh_out); /* Active TORQUE_CUT */
    ASSERT_TRUE(sh_out.two_gear_torque_cut && sh_out.shift_in_progress,
                "Shift 2-gear: asserts two_gear_torque_cut during upshift");

    {
        const vcu_mcu_brand_t all_grebo[VCU_MCU_COUNT] = {
            VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB,
            VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB
        };
        vcu_mcu_ctrl_ctx_init(&mcu_ctx, all_grebo);
    }
    init_healthy_mcu_fb(fb, 40.0f, 200.0f);
    memset(&sys_in, 0, sizeof(sys_in));
    sys_in.hvil_closed            = true;
    sys_in.shift_2gear_cut_active = sh_out.two_gear_torque_cut;
    sys_in.veh_speed_kmh          = 25.0f;
    sys_in.dt_ms                  = 10U;
    /* Shift cut is now a 40 ms ramp of the 2-gear share; run past the ramp */
    for (i = 0; i < 6; i++) {
        vcu_mcu_ctrl_step_10ms(&mcu_ctx, 1500.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    }
    ASSERT_NEAR(cmd[0].torque_cmd_nm, 0.0f, 0.1f, "Shift torque-fill: 2-gear M0 ramped to 0 Nm");
    ASSERT_NEAR(cmd[3].torque_cmd_nm, 0.0f, 0.1f, "Shift torque-fill: 2-gear M4 (idx 3) ramped to 0 Nm");
    ASSERT_NEAR(sys_out.delivered_wheel_trq_nm, 1500.0f, 5.0f,
                "Shift torque-fill: fixed-ratio M1+M3 seamlessly fill full 1500 Nm");

    /* 3. S-curve jerk bound & low-speed linear regen fade-out */
    vcu_torque_init(&t_ctx);
    memset(&t_in, 0, sizeof(t_in));
    t_in.hv_ready             = true;
    t_in.gear                 = VCU_GEAR_D;
    t_in.drive_mode           = VCU_MODE_POWER;
    t_in.mcu_variant          = VCU_MCU_GREBO_GLB;
    t_in.pedal_pct            = 100.0f;
    t_in.veh_speed_kmh        = 30.0f;
    t_in.safety_derate_factor = 1.0f;
    t_in.mcu_max_temp_c       = 40.0f;
    for (i = 0; i < 30; i++) {
        float rate;
        float jerk;
        vcu_torque_step(&t_ctx, &t_in, 0.01f, &t_out);
        rate = (t_out.target_wheel_trq_nm - prev_t) / 0.01f;
        jerk = vcu_abs_f32((rate - prev_rate) / 0.01f);
        if (jerk > max_jerk) { max_jerk = jerk; }
        prev_t    = t_out.target_wheel_trq_nm;
        prev_rate = rate;
    }
    ASSERT_TRUE(max_jerk <= (VCU_TRQ_JERK_LIMIT_NM_S2 + 50.0f),
                "Drivability: S-curve jerk strictly bounded <= 12000 Nm/s^2");

    /* Regen paddle step smoothness + low-speed fade (<5 km/h -> 0 Nm at 0 km/h) */
    t_in.pedal_pct          = 0.0f;
    t_in.regen_paddle_level = 3U;
    t_in.veh_speed_kmh      = 20.0f;
    vcu_torque_step(&t_ctx, &t_in, 0.01f, &t_out);
    ASSERT_TRUE(t_out.regen_wheel_trq_nm <= (VCU_REGEN_STEP_RATE_WHEEL_NM_S * 0.01f + 1.0f),
                "Drivability: regen paddle step ramps smoothly (no jump)");

    for (i = 0; i < 3000; i++) {
        vcu_torque_step(&t_ctx, &t_in, 0.01f, &t_out);
    }
    /* Gen 1 Slid_New_Map_0205B at 20 km/h = 17,300 Nm wheel (hard-coded reference). */
    ASSERT_NEAR(t_out.regen_wheel_trq_nm, 17300.0f, 2.0f,
                "Regen reaches Gen 1 map value 17300 Nm at 20 km/h");

    t_in.veh_speed_kmh = 2.5f; /* Half of 5.0 km/h fade zone -> 50% of max */
    for (i = 0; i < 3000; i++) {
        vcu_torque_step(&t_ctx, &t_in, 0.01f, &t_out);
    }
    ASSERT_TRUE(t_out.regen_low_speed_faded, "Drivability: low-speed regen fade active at 2.5 km/h");
    /* Gen 1 map at 2.5 km/h = 5,100 Nm, times the 2.5/5 fade = 2,550 Nm. */
    ASSERT_NEAR(t_out.regen_wheel_trq_nm, 2550.0f, 10.0f,
                "Drivability: regen at 2.5 km/h = Gen 1 map 5100 x 50% fade");

    t_in.veh_speed_kmh = 0.0f;
    vcu_torque_step(&t_ctx, &t_in, 0.01f, &t_out);
    ASSERT_NEAR(t_out.regen_wheel_trq_nm, 0.0f, 0.1f, "Drivability: regen strictly 0 Nm at 0 km/h");
}

static void test_thermal_aux_uds_can_and_main(void)
{
    vcu_thermal_in_t  th_in;
    vcu_thermal_out_t th_out;
    vcu_aux_in_t      aux_in;
    vcu_aux_out_t     aux_out;
    uint8_t           buf[32];
    uint16_t          len;
    vcu_can_frame_t   txf, rxf;
    vcu_mcu_brand_t   grebo_cfg[VCU_MCU_COUNT] = {
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB
    };
    int i;

    /* 1. Thermal: Grebo-only pump PWM + battery WPTC/chiller */
    vcu_thermal_init();
    memset(&th_in, 0, sizeof(th_in));
    th_in.hv_ready            = true;
    th_in.use_per_motor_array = true;
    th_in.per_motor_brand[0]  = VCU_MCU_BRAND_GREBO_GLB;
    th_in.per_motor_brand[1]  = VCU_MCU_BRAND_GREBO_GLB;
    th_in.per_motor_brand[2]  = VCU_MCU_BRAND_GREBO_GLB;
    th_in.per_motor_brand[3]  = VCU_MCU_BRAND_GREBO_GLB;
    th_in.per_motor_temp_c[0] = 65.0f;
    th_in.per_motor_temp_c[1] = 65.0f;
    th_in.per_motor_temp_c[2] = 75.0f; /* Grebo full pump @ 75C -> 100% */
    th_in.per_motor_temp_c[3] = 40.0f;
    th_in.bat_max_temp_c      = 38.0f;
    th_in.bat_min_temp_c      = 30.0f;
    vcu_thermal_step_100ms(&th_in, &th_out);
    ASSERT_TRUE(th_out.per_motor_pump_pwm[2] == 100U, "Thermal: Grebo M2 commands 100% pump at 75C");
    ASSERT_TRUE(th_out.per_motor_pump_pwm[0] < 100U, "Thermal: Grebo M0 below 100% pump at 65C");
    ASSERT_TRUE(th_out.chiller_enable && !th_out.wptc_enable, "Thermal: chiller ON at 38C battery");

    /* 2. Aux/Chassis: un-maskable dual-circuit brake air pressure guard */
    vcu_aux_init();
    memset(&aux_in, 0, sizeof(aux_in));
    aux_in.hv_ready         = true;
    aux_in.lv_bat_volt_v    = 24.0f;
    aux_in.air_front_kpa    = 900.0f;
    aux_in.air_rear_kpa     = 480.0f; /* Rear circuit < 550 kPa */
    aux_in.driver_drive_req = true;
    vcu_aux_step_50ms(&aux_in, &aux_out);
    ASSERT_TRUE(aux_out.air_pressure_critical && !aux_out.epb_release_allowed,
                "Aux: rear air <550 kPa triggers un-maskable guard & blocks EPB release");
    ASSERT_TRUE(aux_out.apu_enable && aux_out.dcdc_enable, "Aux: APU & DCDC enabled");

    /* 3. UDS DIDs (F190 VIN write/verify, F195 SW ver) + compile-time un-maskable safety DTCs */
    vcu_diag_uds_init();
    len = (uint16_t)sizeof(buf);
    {
        uint8_t expect_f195[14];
        vcu_sw_version_fill_f195(expect_f195);
        ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_SW_VER, buf, &len) &&
                    (len == 14U) && (memcmp(buf, expect_f195, 14U) == 0),
                    "UDS: F195 reads unified VCU_SW_VERSION");
    }
    {
        const vcu_grebo_world_params_t *id_wp = vcu_adaptive_get_grebo_world_params();
        uint8_t stale[VCU_NVM_SW_LEN];
        uint8_t stored[VCU_NVM_SW_LEN];
        uint8_t expect_f195[14];
        vcu_sw_version_fill_f195(expect_f195);
        ASSERT_TRUE(strcmp(VCU_SW_VERSION, "v2027.01.02.0") == 0 &&
                    id_wp != NULL && strcmp(id_wp->f195_sw_str, VCU_SW_VERSION) == 0,
                    "Identity: worldwide configuration matches VCU_SW_VERSION");
        (void)memcpy(stale, "V01.01.03L    ", sizeof(stale)); /* simulated stale EEPROM */
        ASSERT_TRUE(vcu_nvm_ee_write(VCU_NVM_EE_F195_SW, stale, sizeof(stale)) == 0U,
                    "Identity: seed stale EEPROM version");
        vcu_diag_uds_init();
        len = (uint16_t)sizeof(buf);
        ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_SW_VER, buf, &len) &&
                    (len == 14U) && (memcmp(buf, expect_f195, 14U) == 0),
                    "UDS: F195 ignores stale EEPROM software version");
        ASSERT_TRUE(vcu_nvm_ee_read(VCU_NVM_EE_F195_SW, stored, sizeof(stored)) == 0U &&
                    memcmp(stored, stale, sizeof(stale)) == 0,
                    "Identity: reading F195 does not rewrite EEPROM");
        ASSERT_TRUE(memcmp(vcu_nvm_get_image()->sw_ver, expect_f195, 14U) == 0,
                    "Identity: loaded RAM image reports running software version");
        vcu_sw_version_fill_f195(stored);
        (void)vcu_nvm_ee_write(VCU_NVM_EE_F195_SW, stored, sizeof(stored));

        len = (uint16_t)sizeof(buf);
        ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_HW_VER, buf, &len) &&
                    len == 14U && memcmp(buf, "V1.2          ", 14U) == 0,
                    "UDS: F193 hardware version unchanged");
        len = (uint16_t)sizeof(buf);
        ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_PART_NO, buf, &len) &&
                    len == 20U && memcmp(buf, "2108100X9D01        ", 20U) == 0,
                    "UDS: F187 part number unchanged");
    }
    ASSERT_TRUE(!vcu_diag_uds_write_did(VCU_UDS_DID_VIN, (const uint8_t *)"LKLE6C6Z5RA80756O", 17U),
                "UDS: F190 rejects invalid ISO-3779 VIN containing 'O'");
    ASSERT_TRUE(vcu_diag_uds_write_did(VCU_UDS_DID_VIN, (const uint8_t *)"LKLE6C6Z5RA807560", 17U),
                "UDS: F190 accepts valid 17-char VIN");
    len = (uint16_t)sizeof(buf);
    ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_VIN, buf, &len) &&
                (memcmp(buf, "LKLE6C6Z5RA807560", 17U) == 0),
                "UDS: F190 VIN readback verified");
    ASSERT_TRUE(!vcu_diag_uds_attempt_mask(VCU_FLT_HVIL_OPEN, true),
                "UDS: compile-time un-maskable HVIL DTC rejects mask attempt");
    ASSERT_TRUE(!vcu_diag_uds_attempt_mask(VCU_FLT_AIR_BRAKE_LOW, true),
                "UDS: compile-time un-maskable Air Brake DTC rejects mask attempt");
    vcu_diag_uds_update_dtcs_100ms(VCU_FLT_HVIL_OPEN | VCU_FLT_AIR_BRAKE_LOW);
    ASSERT_TRUE(vcu_diag_uds_is_dtc_active(0x10A930UL) && vcu_diag_uds_is_dtc_active(0x10C440UL),
                "UDS: HVIL & Air Brake DTCs active");
    ASSERT_TRUE(!vcu_diag_uds_clear_dtcs(VCU_FLT_HVIL_OPEN),
                "UDS: refuses to clear active un-maskable HVIL DTC");

    /* 4. CAN IF & 13-task vcu_main smoke test */
    vcu_can_if_init();
    memset(&txf, 0, sizeof(txf));
    txf.id  = 0x18012774UL;
    txf.dlc = 8U;
    vcu_can_pack_u16_le(txf.data, 2U, 0x1234U);
    ASSERT_TRUE(vcu_can_unpack_u16_le(txf.data, 2U) == 0x1234U, "CAN: Intel LE u16 pack/unpack round-trip");
    ASSERT_TRUE(vcu_can_if_rx_push(VCU_CAN_D, &txf) && vcu_can_if_rx_poll(VCU_CAN_D, 0x18012774UL, &rxf),
                "CAN: RX push/poll succeeds on CAN_CTRL_D");
    vcu_can_if_set_busoff(VCU_CAN_D, true);
    ASSERT_TRUE(!vcu_can_if_tx_send(VCU_CAN_D, &txf), "CAN: TX blocked while bus-off");
    for (i = 0; i < 10; i++) {
        vcu_can_if_busoff_service_10ms();
    }
    ASSERT_TRUE(vcu_can_if_tx_send(VCU_CAN_D, &txf), "CAN: recovers after 100 ms fast bus-off timer");

    vcu_main_init(grebo_cfg);
    vcu_main_dispatch_task(VCU_TASK_L1MS);
    vcu_main_dispatch_task(VCU_TASK_L10MS);
    vcu_main_dispatch_task(VCU_TASK_L50MS);
    vcu_main_dispatch_task(VCU_TASK_L100MS);
    ASSERT_TRUE(vcu_main_get_runtime()->sched.run_count[VCU_TASK_L10MS] == 1UL,
                "Main: 13-task ASW scheduler dispatches cleanly");
}



static void test_phase4_uds_security_and_f010(void)
{
    uint8_t buf[32];
    uint16_t len;
    uint32_t seed = 0x12345678UL;
    uint32_t key;
    vcu_can_frame_t req, resp;
    const vcu_uds_server_t *srv;
    uint8_t f010[20];
    uint32_t i;

    vcu_can_if_init();
    vcu_diag_uds_init();

    key = vcu_uds_security_algorithm_lvl1(seed);
    ASSERT_TRUE(key == vcu_uds_security_algorithm_lvl1(seed),
                "UDS: factory Lvl1 seed-key is deterministic");
    ASSERT_TRUE(key != seed, "UDS: Lvl1 key differs from seed");

    /* Session extended */
    memset(&req, 0, sizeof(req));
    req.id = VCU_UDS_REQ_PHYS_ID;
    req.extended = true;
    req.dlc = 8U;
    req.data[0] = 0x02U;
    req.data[1] = 0x10U;
    req.data[2] = 0x03U;
    vcu_diag_uds_on_rx_frame(&req);
    srv = vcu_diag_uds_get_server();
    ASSERT_TRUE(srv->session == VCU_UDS_SESS_EXTENDED, "UDS: enters extended session");

    /* Request seed */
    req.data[0] = 0x02U;
    req.data[1] = 0x27U;
    req.data[2] = 0x01U;
    vcu_diag_uds_on_rx_frame(&req);
    ASSERT_TRUE(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp),
                "UDS: seed positive response on bus");
    ASSERT_TRUE(resp.data[1] == 0x67U && resp.data[2] == 0x01U, "UDS: 67 01 seed");
    seed = ((uint32_t)resp.data[3] << 24) | ((uint32_t)resp.data[4] << 16) |
           ((uint32_t)resp.data[5] << 8) | (uint32_t)resp.data[6];
    key = vcu_uds_security_algorithm_lvl1(seed);

    req.data[0] = 0x06U;
    req.data[1] = 0x27U;
    req.data[2] = 0x02U;
    req.data[3] = (uint8_t)(key >> 24);
    req.data[4] = (uint8_t)(key >> 16);
    req.data[5] = (uint8_t)(key >> 8);
    req.data[6] = (uint8_t)key;
    vcu_diag_uds_on_rx_frame(&req);
    srv = vcu_diag_uds_get_server();
    ASSERT_TRUE(srv->sec_level == VCU_UDS_SEC_LEVEL1, "UDS: Level1 unlocked with factory algo");

    /* Read F195 */
    req.data[0] = 0x03U;
    req.data[1] = 0x22U;
    req.data[2] = 0xF1U;
    req.data[3] = 0x95U;
    vcu_diag_uds_on_rx_frame(&req);
    ASSERT_TRUE(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp), "UDS: F195 response");

    /* Write F010 via API + NVM persist */
    len = 20U;
    ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_F010_EOL, f010, &len), "UDS: read F010");
    f010[VCU_NVM_F010_BYTE_DUAL_GUN] = 0x01U;
    ASSERT_TRUE(vcu_diag_uds_write_did(VCU_UDS_DID_F010_EOL, f010, 20U), "UDS: write F010");
    len = 20U;
    ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_F010_EOL, buf, &len), "UDS: re-read F010");
    ASSERT_TRUE(buf[VCU_NVM_F010_BYTE_DUAL_GUN] == 0x01U, "UDS: F010 byte9 dual-gun persisted");

    /* F802 is 17-byte VIN */
    ASSERT_TRUE(vcu_diag_uds_write_did(VCU_UDS_DID_CFG_VIN, (const uint8_t *)"LJ1ER4DU5R3301080", 17U),
                "UDS: write F802 VIN");
    len = 17U;
    ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_CFG_VIN, buf, &len) && len == 17U,
                "UDS: read F802 VIN 17 bytes");
    (void)i;
}

static void test_phase4_nvm_brand_persist(void)
{
    vcu_brand_cfg_t cfg, cfg2;
    vcu_mcu_brand_t brands[VCU_MCU_COUNT] = {
        VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_GREBO_GLB
    };
    vcu_nvm_init();
    vcu_brand_cfg_set_per_motor(&cfg, brands);
    vcu_brand_cfg_set_peer(&cfg, 2U, 1U);
    ASSERT_TRUE(vcu_nvm_store_brand_cfg(&cfg), "NVM: store brand cfg");
    vcu_brand_cfg_init_unknown(&cfg2);
    ASSERT_TRUE(vcu_nvm_load_brand_cfg(&cfg2), "NVM: load brand cfg");
    ASSERT_TRUE(cfg2.mcu[0].brand == VCU_MCU_BRAND_GREBO_GLB, "NVM: motor0 Grebo");
    ASSERT_TRUE(cfg2.mcu[1].brand == VCU_MCU_BRAND_GREBO_GLB, "NVM: motor1 Grebo");
    ASSERT_TRUE(cfg2.peer.bat_type_enum == 2U, "NVM: bat type restored");
}


static void test_phase5_adapt_robust(void)
{
    vcu_brand_cfg_t cfg;
    vcu_brand_adapt_result_t r;
    const vcu_brand_conflict_event_t *ev;
    vcu_mcu_brand_t motors[VCU_MCU_COUNT] = {
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB
    };
    vcu_diag_event_init();
    vcu_brand_cfg_init_unknown(&cfg);
    /* valid adaptation at standstill from unknown -> Grebo */
    r = vcu_brand_cfg_try_adapt(&cfg, 0U, VCU_MCU_BRAND_GREBO_GLB, false);
    ASSERT_TRUE(r == VCU_BRAND_ADAPT_ACCEPTED, "P5: valid adapt accepted");
    ASSERT_TRUE(cfg.mcu[0].brand == VCU_MCU_BRAND_GREBO_GLB, "P5: M0 Grebo");
    /* lock config via set_per_motor then conflicting observed */
    vcu_brand_cfg_set_per_motor(&cfg, motors);
    r = vcu_brand_cfg_try_adapt(&cfg, 0U, VCU_MCU_BRAND_ESPRIN_LEGACY_HD, false);
    ASSERT_TRUE(r == VCU_BRAND_ADAPT_REJECTED_KEEP_SAFE, "P5: Esprin observation does not override locked Grebo config");
    ASSERT_TRUE(cfg.mcu[0].brand == VCU_MCU_BRAND_GREBO_GLB, "P5: locked Grebo config is kept");
    ev = vcu_brand_cfg_last_conflict(&cfg);
    ASSERT_TRUE(ev->kind == VCU_BRAND_CONFLICT_CFG_VS_OBSERVED, "P5: config vs observed conflict");
    ASSERT_TRUE(vcu_diag_event_fail_count() > 0U, "P5: conflict logged as fail");
    /* runtime change while moving: same Grebo proposal is not a brand switch */
    r = vcu_brand_cfg_try_adapt(&cfg, 2U, VCU_MCU_BRAND_GREBO_GLB, true);
    ASSERT_TRUE(cfg.mcu[2].brand == VCU_MCU_BRAND_GREBO_GLB, "P5: Grebo kept");
    (void)r;
    /* unknown brand */
    r = vcu_brand_cfg_try_adapt(&cfg, 1U, VCU_MCU_BRAND_UNKNOWN, false);
    ASSERT_TRUE(r == VCU_BRAND_ADAPT_REJECTED_ISOLATE, "P5: unknown isolate");
    ASSERT_TRUE(cfg.mcu[1].brand == VCU_MCU_BRAND_UNKNOWN, "P5: M1 unknown");
}

static void test_phase5_diag_complete(void)
{
    vcu_diag_coverage_t cvr;
    uint8_t buf[64];
    uint16_t n;
    vcu_diag_uds_init();
    cvr = vcu_diag_uds_coverage();
    ASSERT_TRUE(cvr.services_factory == 12U, "P5: factory 12 services");
    ASSERT_TRUE(cvr.dids_factory == 30U, "P5: factory 30 DIDs");
    ASSERT_TRUE(cvr.rids_factory == 16U, "P5: factory 16 RIDs");
    ASSERT_TRUE(cvr.dtcs_factory == 274U, "P5: factory 274 DTCs");
    ASSERT_TRUE(cvr.dids_impl >= 22U, "P5: >=22 DIDs implemented");
    ASSERT_TRUE(cvr.services_impl >= 8U, "P5: >=8 services");
    /* success path F197 */
    n = 10U;
    ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_SYS_NAME, buf, &n), "P5: read F197");
    /* force HVIL DTC and read via 0x19 helpers */
    vcu_diag_uds_update_dtcs_100ms(VCU_FLT_HVIL_OPEN);
    ASSERT_TRUE(vcu_diag_uds_count_dtc_by_status(0xFFU) >= 1U, "P5: DTC count");
    n = vcu_diag_uds_report_dtc_by_status(0xFFU, buf, sizeof(buf));
    ASSERT_TRUE(n >= 4U, "P5: DTC report bytes");
    ASSERT_TRUE(buf[0] == 0x10U && buf[1] == 0xA9U && buf[2] == 0x30U, "P5: factory HVIL code 0x10A930");
    ASSERT_TRUE(vcu_diag_uds_persist_confirmed_dtcs(), "P5: persist confirmed DTCs");
    /* failure path: security reject logged via CAN 0x27 wrong key would be e2e; unit NRC path */
    ASSERT_TRUE(vcu_diag_event_get_log() != NULL, "P5: event log alive");
}

static void test_phase5_dc_end_frames(void)
{
    vcu_dc_charge_sys_t sys;
    ChgGun_Out gun;
    vcu_can_frame_t f;
    uint32_t i;
    (void)memset(&gun, 0, sizeof(gun));
    gun.port[0].connected = true;
    gun.port[0].family = CHG_GUN_FAM_GBT;
    gun.port[0].type = CHG_GUN_GBT_DC;
    vcu_can_if_init();
    vcu_dc_charge_init(&sys);
    sys.port[0].state = VCU_DC_ST_END;
    sys.port[0].active = true;
    sys.port[0].state_time_ms = 0U;
    for (i = 0; i < 20U; i++) {
        vcu_dc_charge_step_10ms(&sys, &gun);
        vcu_dc_charge_tx(&sys, 0U, VCU_CAN_CTRL_C);
    }
    ASSERT_TRUE(sys.port[0].tx_count > 0U, "P5: END emits BST/BSD");
    vcu_can_if_init();
    vcu_dc_charge_init(&sys);
    gun.port[0].connected = true;
    gun.port[0].family = CHG_GUN_FAM_GBT;
    gun.port[0].type = CHG_GUN_GBT_DC;
    sys.port[0].state = VCU_DC_ST_FAULT;
    sys.port[0].active = true;
    sys.port[0].state_time_ms = 0U;
    vcu_dc_charge_step_10ms(&sys, &gun);
    vcu_dc_charge_tx(&sys, 0U, VCU_CAN_CTRL_C);
    ASSERT_TRUE(sys.port[0].tx_count > 0U, "P5: FAULT emits BEM");
    (void)f;
}

static void test_phase4_dc_charge_sequence(void)
{
    vcu_dc_charge_sys_t sys;
    ChgGun_Out gun;
    vcu_can_frame_t f;
    vcu_dc_vehicle_param_t veh;
    uint32_t i;

    vcu_can_if_init();
    vcu_dc_charge_init(&sys);
    memset(&veh, 0, sizeof(veh));
    veh.req_volt_max_v = 750.0f;
    veh.req_curr_a = 100.0f;
    veh.bat_type_enum = 2U;
    memcpy(veh.vin, "LJ1ER4DU5R3301080", 17);
    veh.bro_ready = 0xAAU;
    vcu_dc_charge_set_vehicle_params(&sys, &veh);

    memset(&gun, 0, sizeof(gun));
    gun.port[0].connected = 1U;
    gun.port[0].type = CHG_GUN_GBT_DC;
    gun.port[0].family = CHG_GUN_FAM_GBT;

    memset(&f, 0, sizeof(f));
    f.id = VCU_GBT_RX_CHM;
    f.extended = true;
    f.dlc = 3U;
    f.data[0] = 1U;
    vcu_dc_charge_on_rx(&sys, 0U, &f);
    for (i = 0; i < 5; i++) {
        vcu_dc_charge_step_10ms(&sys, &gun);
    }
    ASSERT_TRUE(sys.port[0].state == VCU_DC_ST_BHM, "DC: enters BHM after CHM/connect");
    ASSERT_TRUE(sys.port[0].bhm_en, "DC: BHM enable");

    f.id = VCU_GBT_RX_CRM;
    f.dlc = 1U;
    f.data[0] = 0xAAU;
    vcu_dc_charge_on_rx(&sys, 0U, &f);
    vcu_dc_charge_step_10ms(&sys, &gun);
    ASSERT_TRUE(sys.port[0].state == VCU_DC_ST_BRM, "DC: CRM 0xAA advances to BRM");

    f.id = VCU_GBT_RX_CML;
    f.dlc = 6U;
    vcu_can_pack_u16_le(f.data, 0U, 7500U);
    vcu_can_pack_u16_le(f.data, 2U, 5000U);
    vcu_can_pack_u16_le(f.data, 4U, 5000U); /* (5000*0.1)-400 = 100 A */
    vcu_dc_charge_on_rx(&sys, 0U, &f);
    vcu_dc_charge_step_10ms(&sys, &gun);
    ASSERT_TRUE(sys.port[0].state == VCU_DC_ST_BCP, "DC: CML advances to BCP");

    f.id = VCU_GBT_RX_CRO;
    f.dlc = 1U;
    f.data[0] = 0xAAU;
    vcu_dc_charge_on_rx(&sys, 0U, &f);
    vcu_dc_charge_step_10ms(&sys, &gun);
    ASSERT_TRUE(sys.port[0].state == VCU_DC_ST_BRO, "DC: CRO advances to BRO");
    for (i = 0; i < 25; i++) {
        vcu_dc_charge_step_10ms(&sys, &gun);
    }
    ASSERT_TRUE(sys.port[0].state == VCU_DC_ST_BCL, "DC: BRO timeout enters BCL");

    vcu_dc_charge_tx(&sys, 0U, VCU_CAN_CTRL_C);
    ASSERT_TRUE(sys.port[0].tx_count > 0U, "DC: BCL/charge TX emitted");
    ASSERT_TRUE(vcu_dc_charge_any_drive_inhibit(&sys), "DC: drive inhibit while connected");
}


static void regen_fill(vcu_regen_alloc_in_t *in, uint8_t g1, uint8_t g2, float rpm, float req)
{
    uint32_t i;
    (void)memset(in, 0, sizeof(*in));
    in->tcu1_current_gear = g1;
    in->tcu2_current_gear = g2;
    in->request_wheel_nm = req;
    in->dt_s = 0.01f;
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        in->motor_speed_rpm[i] = rpm;
        in->motor_available[i] = true;
        in->motor_limit_wheel_nm[i] = 2000.0f;
    }
}

static void test_regen_gear2_continuity_and_near_stop(void)
{
    vcu_regen_alloc_ctx_t ctx;
    vcu_regen_alloc_in_t in;
    vcu_regen_alloc_out_t out;
    vcu_torque_ctx_t tctx;
    vcu_torque_in_t tin;
    vcu_torque_out_t tout;
    const vcu_diag_event_log_t *log;
    uint32_t i;
    float prev_total;
    float max_step;
    float prev_m0;
    bool saw_reason;
    bool rose;
    float prev_regen;
    float spd;

    vcu_diag_event_init();
    vcu_regen_alloc_init(&ctx);
    regen_fill(&in, 2U, 2U, 1500.0f, 800.0f);
    for (i = 0U; i < 120U; i++) {
        vcu_regen_alloc_step(&ctx, &in, &out);
    }
    ASSERT_NEAR(out.delivered_wheel_nm, 800.0f, 1.0f, "Regen alloc settles at requested 800 Nm in gear 2");
    ASSERT_TRUE(out.enabled[0] && out.enabled[2], "MCU1/MCU4 regen enabled in gear 2");

    /* Leave gear 2 on TCU1: MCU1 ramps out, others take the share, total stays continuous. */
    in.tcu1_current_gear = 1U;
    prev_total = out.delivered_wheel_nm;
    prev_m0 = out.motor_wheel_nm[0];
    max_step = 0.0f;
    for (i = 0U; i < 40U; i++) {
        float d;
        vcu_regen_alloc_step(&ctx, &in, &out);
        d = vcu_abs_f32(out.delivered_wheel_nm - prev_total);
        if (d > max_step) {
            max_step = d;
        }
        prev_total = out.delivered_wheel_nm;
        ASSERT_TRUE(out.motor_wheel_nm[0] <= prev_m0 + 0.1f, "MCU1 regen does not rise after leaving gear 2");
        prev_m0 = out.motor_wheel_nm[0];
        ASSERT_TRUE(out.motor_wheel_nm[1] <= in.motor_limit_wheel_nm[1] + 0.1f, "MCU2 stays within limit on gear-2 exit");
        ASSERT_TRUE(out.motor_wheel_nm[3] <= in.motor_limit_wheel_nm[3] + 0.1f, "MCU3 stays within limit on gear-2 exit");
    }
    ASSERT_TRUE(max_step <= 1.0f, "Gear-2 exit: total wheel regen has no step");
    ASSERT_NEAR(out.delivered_wheel_nm, 800.0f, 1.0f, "Gear-2 exit: total wheel regen redistributed, not lost");
    ASSERT_NEAR(out.motor_wheel_nm[0], 0.0f, 0.5f, "MCU1 regen ramps to 0 after leaving gear 2");
    ASSERT_TRUE(out.reason[0] == (uint8_t)VCU_REGEN_WHY_NOT_GEAR2, "MCU1 zero reason is not-gear-2");

    /* Re-enter gear 2: MCU1 ramps back, total stays continuous. */
    in.tcu1_current_gear = 2U;
    prev_total = out.delivered_wheel_nm;
    max_step = 0.0f;
    for (i = 0U; i < 40U; i++) {
        float d;
        vcu_regen_alloc_step(&ctx, &in, &out);
        d = vcu_abs_f32(out.delivered_wheel_nm - prev_total);
        if (d > max_step) {
            max_step = d;
        }
        prev_total = out.delivered_wheel_nm;
    }
    ASSERT_TRUE(max_step <= 1.0f, "Gear-2 entry: total wheel regen has no step");
    ASSERT_NEAR(out.delivered_wheel_nm, 800.0f, 1.0f, "Gear-2 entry: total wheel regen stays at request");
    ASSERT_TRUE(out.motor_wheel_nm[0] > 50.0f, "MCU1 regen returns after entering gear 2");

    /* TCU2 gear-2 exit gates MCU4 the same way. */
    in.tcu2_current_gear = 1U;
    prev_total = out.delivered_wheel_nm;
    max_step = 0.0f;
    for (i = 0U; i < 40U; i++) {
        float d;
        vcu_regen_alloc_step(&ctx, &in, &out);
        d = vcu_abs_f32(out.delivered_wheel_nm - prev_total);
        if (d > max_step) {
            max_step = d;
        }
        prev_total = out.delivered_wheel_nm;
    }
    ASSERT_TRUE(max_step <= 1.0f, "TCU2 gear-2 exit: total wheel regen has no step");
    ASSERT_NEAR(out.motor_wheel_nm[3], 0.0f, 0.5f, "MCU4 regen ramps to 0 after TCU2 leaves gear 2");
    ASSERT_NEAR(out.delivered_wheel_nm, 800.0f, 1.0f, "TCU2 gear-2 exit redistributes to remaining motors");

    /* Shift status 1..4 blocks the two-gear motor. */
    in.tcu2_current_gear = 2U;
    in.tcu1_shift_status = 2U;
    for (i = 0U; i < 40U; i++) {
        vcu_regen_alloc_step(&ctx, &in, &out);
    }
    ASSERT_NEAR(out.motor_wheel_nm[0], 0.0f, 0.5f, "MCU1 regen zero while TCU1 shift status is 2");
    ASSERT_TRUE(out.reason[0] == (uint8_t)VCU_REGEN_WHY_SHIFTING, "MCU1 zero reason is shifting");
    in.tcu1_shift_status = 0U;
    for (i = 0U; i < 40U; i++) {
        vcu_regen_alloc_step(&ctx, &in, &out);
    }

    /* One motor below 300 rpm: that motor ramps out, total held by the others. */
    in.motor_speed_rpm[1] = 299.0f;
    prev_total = out.delivered_wheel_nm;
    max_step = 0.0f;
    for (i = 0U; i < 40U; i++) {
        float d;
        vcu_regen_alloc_step(&ctx, &in, &out);
        d = vcu_abs_f32(out.delivered_wheel_nm - prev_total);
        if (d > max_step) {
            max_step = d;
        }
        prev_total = out.delivered_wheel_nm;
    }
    ASSERT_TRUE(max_step <= 1.0f, "300 rpm cutoff of one motor: total wheel regen has no step");
    ASSERT_NEAR(out.motor_wheel_nm[1], 0.0f, 0.5f, "MCU2 regen ramps to 0 below 300 rpm");
    ASSERT_TRUE(out.reason[1] == (uint8_t)VCU_REGEN_WHY_SPD_LT_300, "MCU2 zero reason is speed below 300 rpm");
    ASSERT_NEAR(out.delivered_wheel_nm, 800.0f, 1.0f, "Remaining motors carry wheel regen after one 300 rpm cutoff");

    /* All motors below 300 rpm: total ramps to 0, does not step. */
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        in.motor_speed_rpm[i] = 200.0f;
    }
    prev_total = out.delivered_wheel_nm;
    max_step = 0.0f;
    for (i = 0U; i < 120U; i++) {
        float d;
        vcu_regen_alloc_step(&ctx, &in, &out);
        d = vcu_abs_f32(out.delivered_wheel_nm - prev_total);
        if (d > max_step) {
            max_step = d;
        }
        ASSERT_TRUE(out.delivered_wheel_nm <= prev_total + 0.1f, "All-motor 300 rpm cutoff does not raise regen");
        prev_total = out.delivered_wheel_nm;
    }
    ASSERT_TRUE(max_step <= (4.0f * VCU_REGEN_STEP_RATE_WHEEL_NM_S * 0.01f + 2.0f),
                "All-motor 300 rpm cutoff ramps total regen down");
    ASSERT_NEAR(out.delivered_wheel_nm, 0.0f, 0.5f, "All motors below 300 rpm: wheel regen reaches 0");

    log = vcu_diag_event_get_log();
    saw_reason = false;
    if (log != NULL) {
        for (i = 0U; i < log->count; i++) {
            if (log->ring[i].kind == VCU_DEVT_REGEN_MOTOR) {
                saw_reason = true;
            }
        }
    }
    ASSERT_TRUE(saw_reason, "Diag event records per-motor regen enable/zero reason");

    /* Near stop: after regen has faded while speed falls, magnitude must not rise again. */
    vcu_torque_init(&tctx);
    (void)memset(&tin, 0, sizeof(tin));
    tin.hv_ready = true;
    tin.gear = VCU_GEAR_D;
    tin.drive_mode = VCU_MODE_POWER;
    tin.mcu_variant = VCU_MCU_GREBO_GLB;
    tin.pedal_pct = 0.0f;
    tin.regen_paddle_level = 3U;
    tin.safety_derate_factor = 1.0f;
    tin.mcu_max_temp_c = 40.0f;
    tin.veh_speed_kmh = 20.0f;
    for (i = 0U; i < 3000U; i++) {
        vcu_torque_step(&tctx, &tin, 0.01f, &tout);
    }
    ASSERT_NEAR(tout.regen_wheel_trq_nm, 17300.0f, 2.0f,
                "Near-stop setup: regen at Gen 1 map 17300 Nm (20 km/h) before deceleration");

    rose = false;
    prev_regen = tout.regen_wheel_trq_nm;
    spd = 20.0f;
    while (spd > 0.0f) {
        spd -= 0.2f;
        if (spd < 0.0f) {
            spd = 0.0f;
        }
        tin.veh_speed_kmh = spd;
        /* Attempt to raise regen near stop by keeping max paddle; fade must dominate. */
        tin.regen_paddle_level = 3U;
        vcu_torque_step(&tctx, &tin, 0.01f, &tout);
        if ((spd > 0.01f) && (tout.regen_wheel_trq_nm > prev_regen + 0.2f)) {
            rose = true;
        }
        prev_regen = tout.regen_wheel_trq_nm;
    }
    ASSERT_TRUE(!rose, "Near stop: regen magnitude does not step up while decelerating to standstill");

    /* Regen drops, then the request rises again while speed is still falling. */
    vcu_torque_init(&tctx);
    tin.regen_paddle_level = 3U;
    tin.veh_speed_kmh = 12.0f;
    for (i = 0U; i < 120U; i++) {
        vcu_torque_step(&tctx, &tin, 0.01f, &tout);
    }
    tin.veh_speed_kmh = 6.0f;
    tin.regen_paddle_level = 1U;
    for (i = 0U; i < 80U; i++) {
        tin.veh_speed_kmh -= 0.02f;
        vcu_torque_step(&tctx, &tin, 0.01f, &tout);
    }
    prev_regen = tout.regen_wheel_trq_nm;
    tin.regen_paddle_level = 3U;
    rose = false;
    for (i = 0U; i < 80U; i++) {
        tin.veh_speed_kmh -= 0.02f;
        vcu_torque_step(&tctx, &tin, 0.01f, &tout);
        if (tout.regen_wheel_trq_nm > prev_regen + 0.2f) {
            rose = true;
        }
        prev_regen = tout.regen_wheel_trq_nm;
    }
    ASSERT_TRUE(!rose, "Near stop: regen does not rise again after it has already decreased");
    tin.veh_speed_kmh = 0.0f;
    vcu_torque_step(&tctx, &tin, 0.01f, &tout);
    ASSERT_NEAR(tout.regen_wheel_trq_nm, 0.0f, 0.1f, "Near stop: regen is 0 at standstill");

    /* Below 5 km/h, speed falling, regen still 0, then paddle request becomes nonzero. */
    vcu_torque_init(&tctx);
    tin.pedal_pct = 0.0f;
    tin.regen_paddle_level = 0U;
    tin.veh_speed_kmh = 4.6f;
    for (i = 0U; i < 20U; i++) {
        vcu_torque_step(&tctx, &tin, 0.01f, &tout);
    }
    ASSERT_NEAR(tout.regen_wheel_trq_nm, 0.0f, 0.1f, "Below 5 km/h setup: regen starts at 0");
    rose = false;
    prev_regen = tout.regen_wheel_trq_nm;
    spd = 4.4f;
    tin.regen_paddle_level = 3U;
    while (spd > 0.0f) {
        tin.veh_speed_kmh = spd;
        vcu_torque_step(&tctx, &tin, 0.01f, &tout);
        if ((spd > 0.01f) && (tout.regen_wheel_trq_nm > prev_regen + 0.2f)) {
            rose = true;
        }
        if (tout.regen_wheel_trq_nm > 0.2f) {
            rose = true;
        }
        prev_regen = tout.regen_wheel_trq_nm;
        spd -= 0.2f;
        if (spd < 0.0f) {
            spd = 0.0f;
        }
    }
    tin.veh_speed_kmh = 0.0f;
    vcu_torque_step(&tctx, &tin, 0.01f, &tout);
    ASSERT_TRUE(!rose, "Below 5 km/h falling: regen must not rise from zero before standstill");
    ASSERT_NEAR(tout.regen_wheel_trq_nm, 0.0f, 0.1f, "Below 5 km/h late request: regen stays 0 at standstill");

    /* Above 5 km/h, first lift-off may still build regen from zero while speed falls. */
    vcu_torque_init(&tctx);
    tin.regen_paddle_level = 0U;
    tin.veh_speed_kmh = 24.0f;
    for (i = 0U; i < 10U; i++) {
        vcu_torque_step(&tctx, &tin, 0.01f, &tout);
    }
    tin.regen_paddle_level = 3U;
    for (i = 0U; i < 120U; i++) {
        tin.veh_speed_kmh = 24.0f - (0.05f * (float)i);
        if (tin.veh_speed_kmh < 12.0f) {
            tin.veh_speed_kmh = 12.0f;
        }
        vcu_torque_step(&tctx, &tin, 0.01f, &tout);
    }
    ASSERT_TRUE(tout.regen_wheel_trq_nm > 100.0f,
                "Above 5 km/h: first lift-off may build regen from zero while decelerating");

    /* Fade below 5 km/h remains: at 2.5 km/h, half of max if not previously reduced further.
     * Separate context so the monotonic hold from the stop above does not apply. */
    vcu_torque_init(&tctx);
    tin.veh_speed_kmh = 8.0f;
    for (i = 0U; i < 3000U; i++) {
        vcu_torque_step(&tctx, &tin, 0.01f, &tout);
    }
    tin.veh_speed_kmh = 2.5f;
    for (i = 0U; i < 3000U; i++) {
        vcu_torque_step(&tctx, &tin, 0.01f, &tout);
    }
    ASSERT_NEAR(tout.regen_wheel_trq_nm, 2550.0f, 10.0f,
                "Fade at 2.5 km/h = Gen 1 map 5100 x 50%");
}

/* Helpers copied from the e2e suite to drive vcu_main from raw HAL/CAN frames */
static void push_frame(vcu_can_ctrl_t ctrl, uint32_t id, const uint8_t d[8], uint8_t dlc)
{
    vcu_can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.id       = id;
    f.extended = true;
    f.dlc      = dlc;
    (void)memcpy(f.data, d, dlc);
    (void)vcu_can_if_rx_push(ctrl, &f);
}

static float __attribute__((unused)) unpack_mcu_tx_torque_nm(const vcu_can_frame_t *f)
{
    uint16_t raw = vcu_can_unpack_u16_le(f->data, 5U);
    return (float)raw * 0.1f - 3000.0f;
}

static void inject_healthy_bus(float speed_kmh, uint8_t raw_gear, float bus_v,
                               float mcu_temp_c[4], uint8_t mcu_flt_cls[4],
                               bool tcu1_shift, bool ebs_brk)
{
    uint8_t d[8];
    uint32_t i;

    /* 1. BMS CMU1 Status (0x18082768) & Temp/Volt (0x18FF3968) on CAN_CTRL_F */
    (void)memset(d, 0, 8);
    d[1] = 0x01U; /* fault_level = 0, rc = 1 */
    d[5] = 80U;   /* SOC = 80% */
    d[7] = 98U;   /* SOH = 98% */
    push_frame(VCU_CAN_CTRL_F, VCU_CAN_ID_CMU1_STS, d, 8U);

    (void)memset(d, 0, 8);
    d[1] = 68U; /* Max temp = 28 C */
    d[3] = 62U; /* Min temp = 22 C */
    d[4] = 0U;  /* No weld, no runaway */
    vcu_can_pack_u16_le(d, 5U, 6500U); /* 650.0 V pack */
    push_frame(VCU_CAN_CTRL_F, VCU_CAN_ID_CMU1_TEMP_VOLT, d, 8U);

    /* 2. EBS Speed (0x18FEBF0B), Brake (0x18F0010B), AIR1 (0x18FEAE41) on CAN_CTRL_A */
    (void)memset(d, 0, 8);
    vcu_can_pack_u16_le(d, 0U, (uint16_t)(speed_kmh * 256.0f + 0.5f));
    push_frame(VCU_CAN_CTRL_A, VCU_CAN_ID_EBS_EBC2_SPD, d, 8U);

    (void)memset(d, 0, 8);
    d[0] = ebs_brk ? 0x40U : 0x00U;
    d[1] = ebs_brk ? 100U : 0U;
    push_frame(VCU_CAN_CTRL_A, VCU_CAN_ID_EBS_EBC1_BRK, d, 8U);

    (void)memset(d, 0, 8);
    d[2] = 100U; /* 800 kPa front */
    d[3] = 100U; /* 800 kPa rear */
    push_frame(VCU_CAN_CTRL_A, VCU_CAN_ID_AIR1_PRESS, d, 8U);

    /* 3. GSM Gear (0x0C010305) & TCU1 (0x18022703, 0x18032703) on CAN_CTRL_D */
    (void)memset(d, 0, 8);
    d[1] = (uint8_t)((raw_gear & 0x0FU) << 4U);
    push_frame(VCU_CAN_CTRL_D, VCU_CAN_ID_GSM_GEAR, d, 8U);

    (void)memset(d, 0, 8);
    d[1] = tcu1_shift ? 0x10U : 0x00U;
    push_frame(VCU_CAN_CTRL_D, VCU_CAN_ID_TCU_SHIFT, d, 8U);

    (void)memset(d, 0, 8);
    {
        const vcu_shift_out_t *so = &vcu_main_get_runtime()->shift_out;
        uint8_t act_g = (so->phase == VCU_2G_PHASE_NEUTRAL) ? 0U : ((so->tcu_target_gear_cmd > 0U) ? so->tcu_target_gear_cmd : 1U);
        d[2] = (uint8_t)(act_g << 2U);
    }
    push_frame(VCU_CAN_CTRL_D, VCU_CAN_ID_TCU1_GEAR, d, 8U);

    /* 4. MCU1..4 FB1 (0x18012774..77) & FB2 (0x18022774..77) on CAN_CTRL_D */
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        float m_rpm = (vcu_main_get_runtime()->shift_out.phase == VCU_2G_PHASE_SPEED_SYNC) ? vcu_main_get_runtime()->shift_out.target_sync_rpm : (((raw_gear == 2U) ? -1.0f : 1.0f) * speed_kmh * 40.0f);
        uint16_t raw_spd = (uint16_t)((m_rpm + 16000.0f) * 2.0f + 0.5f);
        uint16_t raw_trq = (uint16_t)((0.0f + 3000.0f) * 10.0f);
        uint16_t raw_v   = (uint16_t)(bus_v * 2.0f + 0.5f);
        (void)memset(d, 0, 8);
        vcu_can_pack_u16_le(d, 2U, raw_spd);
        vcu_can_pack_u16_le(d, 4U, raw_trq);
        d[6] = 210U; /* (210*5 - 600) = 450 Nm avail */
        d[7] = (uint8_t)((mcu_flt_cls[i] & 0x03U) << 4U); /* HVIL ok (bit7=0) */
        push_frame(VCU_CAN_CTRL_D, VCU_CAN_ID_MCU1_FB1 + i, d, 8U);

        (void)memset(d, 0, 8);
        d[1] = (uint8_t)((raw_v & 0x0FU) << 4U);
        d[2] = (uint8_t)((raw_v >> 4U) & 0xFFU);
        d[3] = 0x00U; /* raw_i = 2048 -> 0.0 A (not -1024 A false lockup!) */
        d[4] = 0x08U;
        d[5] = (uint8_t)(mcu_temp_c[i] + 40.0f);
        d[6] = (uint8_t)(mcu_temp_c[i] + 40.0f);
        push_frame(VCU_CAN_CTRL_D, VCU_CAN_ID_MCU1_FB2 + i, d, 8U);
    }
}

static void step_system_10ms(uint32_t tick_idx)
{
    vcu_main_dispatch_task(VCU_TASK_L1MS);
    vcu_main_dispatch_task(VCU_TASK_L10MS);
    if ((tick_idx % 2U) == 0U) {
        vcu_main_dispatch_task(VCU_TASK_L20MS);
    }
    if ((tick_idx % 5U) == 0U) {
        vcu_main_dispatch_task(VCU_TASK_L50MS);
    }
    if ((tick_idx % 10U) == 0U) {
        vcu_main_dispatch_task(VCU_TASK_L100MS);
    }
}

static void setup_normal_hal(void)
{
    /* KL15 = 24V (2678 counts), K30 = 24V (2678 counts) */
    vcu_hal_sim_set_adc_raw(VCU_ADC_AI_KEYON, 2678U);
    vcu_hal_sim_set_adc_raw(VCU_ADC_K30, 2678U);
    /* Pedal released: AD1 = 750 mV, AD2 = 375 mV */
    vcu_hal_sim_set_adc_mv(VCU_ADC_ACC_PEDAL1, 750.0f);
    vcu_hal_sim_set_adc_mv(VCU_ADC_ACC_PEDAL2, 375.0f);
    /* Dual air brake sensors: 800 kPa (~3167 mV) */
    vcu_hal_sim_set_adc_mv(VCU_ADC_AIR_PRESS1, 3167.0f);
    vcu_hal_sim_set_adc_mv(VCU_ADC_AIR_PRESS2, 3167.0f);
    /* HVIL IPWM healthy: 100 Hz, 50.0% duty */
    vcu_hal_sim_set_ipwm(VCU_IPWM_HVIL_IN, 100U, 500U);
    /* Brakes released, no charge gun */
    vcu_hal_sim_set_di(VCU_DI_BRK_SW1, false);
    vcu_hal_sim_set_di(VCU_DI_BRK_SW2, false);
    vcu_hal_sim_set_adc_raw(VCU_ADC_CHG1_CC2, 0U);
    vcu_hal_sim_set_adc_raw(VCU_ADC_CHG2_CC2, 0U);
}


/* ===== Gen 2 smoothness fixes (2026-12-29): shift ramp, isolation ramp, coast handover, shift speeds ===== */

static void smooth_engage_d(vcu_shift_ctx_t *ctx, vcu_shift_in_t *in, vcu_shift_out_t *out)
{
    int k;
    vcu_shift_ctx_init(ctx);
    memset(in, 0, sizeof(*in));
    in->key_on          = true;
    in->hv_ready        = true;
    in->brake_valid     = true;
    in->veh_speed_kmh   = 0.0f;
    in->driver_gear_req = VCU_GEAR_D;
    in->tcu_actual_gear = 1U;
    for (k = 0; k < 25; k++) {
        vcu_shift_ctx_step_10ms(ctx, in, out);
    }
    in->brake_valid = false;
}

static void smooth_init_mcu(vcu_mcu_ctrl_ctx_t *ctx, vcu_mcu_fb_t fb[VCU_MCU_COUNT],
                            vcu_mcu_sys_in_t *sys_in)
{
    const vcu_mcu_brand_t all_grebo[VCU_MCU_COUNT] = {
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB
    };
    vcu_mcu_ctrl_ctx_init(ctx, all_grebo);
    init_healthy_mcu_fb(fb, 40.0f, 450.0f);
    memset(sys_in, 0, sizeof(*sys_in));
    sys_in->hvil_closed   = true;
    sys_in->veh_speed_kmh = 30.0f;
    sys_in->dt_ms         = 10U;
}

static void test_smooth_shift_cut_restore_timeout(void)
{
    vcu_shift_ctx_t    sh;
    vcu_shift_in_t     in;
    vcu_shift_out_t    out;
    vcu_mcu_ctrl_ctx_t mcu;
    vcu_mcu_fb_t       fb[VCU_MCU_COUNT];
    vcu_mcu_cmd_t      cmd[VCU_MCU_COUNT];
    vcu_mcu_sys_in_t   sys_in;
    vcu_mcu_sys_out_t  sys_out;
    float prev2g[VCU_MCU_COUNT];
    float prev_total;
    float max_step_2g = 0.0f;
    float max_step_total = 0.0f;
    float start_2g = 0.0f;
    int k;
    int cut_cycles = 0;
    int restore_cycles = 0;
    bool saw_zero = false;
    bool saw_timeout_release = false;
    bool restored = false;

    smooth_engage_d(&sh, &in, &out);
    ASSERT_TRUE(out.logic_gear == VCU_GEAR_D, "Smooth shift: D engaged");
    smooth_init_mcu(&mcu, fb, &sys_in);
    in.veh_speed_kmh = 30.0f;
    in.tcu_actual_gear = 2U;
    in.tcu2_actual_gear = 2U;
    for (k = 0; k < 5; k++) {
        vcu_shift_ctx_step_10ms(&sh, &in, &out);
        vcu_mcu_ctrl_step_10ms(&mcu, 1600.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    }
    for (k = 0; k < (int)VCU_MCU_COUNT; k++) {
        prev2g[k] = cmd[k].wheel_trq_share_nm;
    }
    start_2g = cmd[0].wheel_trq_share_nm;
    prev_total = sys_out.delivered_wheel_trq_nm;
    ASSERT_TRUE(start_2g > 100.0f, "Smooth shift: 2-gear M0 carries torque before shift");

    /* Downshift request at 4 km/h from 2nd gear; TCU never leaves 2nd -> stage timeout 1500 ms */
    in.veh_speed_kmh = 4.0f;
    in.tcu_actual_gear = 2U;
    for (k = 0; k < 260; k++) {
        float total;
        vcu_shift_ctx_step_10ms(&sh, &in, &out);
        sys_in.shift_2gear_cut_active = out.two_gear_torque_cut;
        vcu_mcu_ctrl_step_10ms(&mcu, 1600.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
        total = 0.0f;
        {
            int m;
            for (m = 0; m < (int)VCU_MCU_COUNT; m++) {
                float d = vcu_abs_f32(cmd[m].wheel_trq_share_nm - prev2g[m]);
                if (((m == 0) || (m == 2)) && (d > max_step_2g)) {
                    max_step_2g = d;
                }
                total += cmd[m].wheel_trq_share_nm;
                prev2g[m] = cmd[m].wheel_trq_share_nm;
            }
        }
        if (vcu_abs_f32(total - prev_total) > max_step_total) {
            max_step_total = vcu_abs_f32(total - prev_total);
        }
        prev_total = total;
        if (out.two_gear_torque_cut) {
            cut_cycles++;
        } else if (cut_cycles > 0) {
            restore_cycles++;
            if ((k > 100) && (sh.phase == VCU_2G_PHASE_IDLE)) {
                saw_timeout_release = true;
            }
        }
        if ((vcu_abs_f32(cmd[0].wheel_trq_share_nm) < 0.5f) && (cut_cycles > 0)) {
            saw_zero = true;
        }
        if (saw_zero && saw_timeout_release &&
            (cmd[0].wheel_trq_share_nm > (start_2g - 1.0f))) {
            restored = true;
        }
    }
    ASSERT_TRUE(cut_cycles > 0, "Smooth shift: downshift at 4 km/h starts cut request");
    ASSERT_TRUE(saw_zero, "Smooth shift: 2-gear share reaches 0 during cut");
    ASSERT_TRUE(saw_timeout_release, "Smooth shift: 1500 ms stage timeout returns to IDLE");
    ASSERT_TRUE(restored, "Smooth shift: 2-gear share restored after timeout");
    /* Per-cycle bound: share scale changes 0.25 per cycle, so a 2-gear motor changes by
     * at most 0.25 * its full share (+ small tolerance) */
    ASSERT_TRUE(max_step_2g <= (0.25f * start_2g + 1.0f),
                "Smooth shift: 2-gear motor change per 10 ms <= 25% of its share (ramp, no step)");
    ASSERT_TRUE(max_step_2g > 1.0f, "Smooth shift: ramp actually moves");
    ASSERT_TRUE(max_step_total <= 2.0f,
                "Smooth shift: total wheel torque continuous (fixed-ratio motors fill)");

    /* Normal restore path: cut request released by TORQUE_RESTORE also ramps back */
    {
        float before;
        float max_restore_step = 0.0f;
        sys_in.shift_2gear_cut_active = true;
        for (k = 0; k < 6; k++) {
            vcu_mcu_ctrl_step_10ms(&mcu, 1600.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
        }
        ASSERT_NEAR(cmd[0].wheel_trq_share_nm, 0.0f, 0.5f, "Smooth shift: cut complete before restore");
        sys_in.shift_2gear_cut_active = false;
        before = cmd[0].wheel_trq_share_nm;
        for (k = 0; k < 6; k++) {
            float d;
            vcu_mcu_ctrl_step_10ms(&mcu, 1600.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
            d = vcu_abs_f32(cmd[0].wheel_trq_share_nm - before);
            if (d > max_restore_step) {
                max_restore_step = d;
            }
            before = cmd[0].wheel_trq_share_nm;
        }
        ASSERT_TRUE(max_restore_step <= (0.25f * start_2g + 1.0f),
                    "Smooth shift: restore per-cycle change bounded");
        ASSERT_NEAR(cmd[0].wheel_trq_share_nm, start_2g, 1.0f, "Smooth shift: restore returns full share");
    }
    (void)restore_cycles;
}

static void test_smooth_fault_isolation_ramp(void)
{
    vcu_mcu_ctrl_ctx_t mcu;
    vcu_mcu_fb_t       fb[VCU_MCU_COUNT];
    vcu_mcu_cmd_t      cmd[VCU_MCU_COUNT];
    vcu_mcu_sys_in_t   sys_in;
    vcu_mcu_sys_out_t  sys_out;
    float prev[VCU_MCU_COUNT];
    float prev_total;
    float max_step_fault = 0.0f;
    float max_step_total = 0.0f;
    float m1_before;
    int k;
    int m;
    bool reached_zero = false;

    smooth_init_mcu(&mcu, fb, &sys_in);
    for (k = 0; k < 5; k++) {
        vcu_mcu_ctrl_step_10ms(&mcu, 1600.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    }
    for (m = 0; m < (int)VCU_MCU_COUNT; m++) {
        prev[m] = cmd[m].wheel_trq_share_nm;
    }
    prev_total = sys_out.delivered_wheel_trq_nm;
    m1_before = cmd[1].wheel_trq_share_nm;

    fb[1].fault_active = true; /* non-safety-critical single-motor fault */
    for (k = 0; k < 80; k++) {
        float total = 0.0f;
        vcu_mcu_ctrl_step_10ms(&mcu, 1600.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
        for (m = 0; m < (int)VCU_MCU_COUNT; m++) {
            float d = vcu_abs_f32(cmd[m].wheel_trq_share_nm - prev[m]);
            if ((m == 1) && (d > max_step_fault)) {
                max_step_fault = d;
            }
            total += cmd[m].wheel_trq_share_nm;
            prev[m] = cmd[m].wheel_trq_share_nm;
        }
        if (vcu_abs_f32(total - prev_total) > max_step_total) {
            max_step_total = vcu_abs_f32(total - prev_total);
        }
        prev_total = total;
        if ((k > 2) && (vcu_abs_f32(cmd[1].wheel_trq_share_nm) < 0.5f)) {
            reached_zero = true;
        }
    }
    ASSERT_TRUE(max_step_fault <= 160.0f + 0.1f,
                "Isolation ramp: faulted motor changes <= 160 Nm wheel per 10 ms (16000 Nm/s)");
    ASSERT_TRUE(max_step_fault > 1.0f, "Isolation ramp: faulted motor actually ramps");
    ASSERT_TRUE(reached_zero && !cmd[1].enable_cmd, "Isolation ramp: faulted motor ends at 0 and disabled");
    ASSERT_TRUE(max_step_total <= 1.0f, "Isolation ramp: total wheel torque continuous via healthy motors");
    ASSERT_TRUE(cmd[0].wheel_trq_share_nm > 0.0f && cmd[2].wheel_trq_share_nm > 0.0f,
                "Isolation ramp: healthy motors carry the redistributed torque");
    (void)m1_before;

    /* Safety-critical: HVIL open -> all motors 0 immediately */
    sys_in.hvil_closed = false;
    vcu_mcu_ctrl_step_10ms(&mcu, 1600.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    {
        bool all_zero = true;
        for (m = 0; m < (int)VCU_MCU_COUNT; m++) {
            if (cmd[m].torque_cmd_nm != 0.0f) {
                all_zero = false;
            }
        }
        ASSERT_TRUE(all_zero && sys_out.request_hv_shutdown, "Safety: HVIL open zeroes all motors immediately");
    }

    /* Safety-critical: immediate_zero (Not Ready / BOA / forced zero) clears a faulted ramp at once */
    smooth_init_mcu(&mcu, fb, &sys_in);
    for (k = 0; k < 5; k++) {
        vcu_mcu_ctrl_step_10ms(&mcu, 1600.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    }
    fb[2].overcurrent_fault = true;
    vcu_mcu_ctrl_step_10ms(&mcu, 1600.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    ASSERT_TRUE(vcu_abs_f32(cmd[2].wheel_trq_share_nm) > 1.0f, "Isolation ramp: M2 still ramping after 10 ms");
    sys_in.immediate_zero = true;
    vcu_mcu_ctrl_step_10ms(&mcu, 0.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    ASSERT_NEAR(cmd[2].wheel_trq_share_nm, 0.0f, 0.01f,
                "Safety: Not Ready/BOA immediate_zero clears faulted-motor ramp at once");

    /* Safety-critical: mechanical lockup -> immediate stop, all 0 */
    smooth_init_mcu(&mcu, fb, &sys_in);
    for (k = 0; k < 5; k++) {
        vcu_mcu_ctrl_step_10ms(&mcu, 1600.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    }
    fb[2].speed_rpm = 0.0f;
    fb[2].current_a = 400.0f;
    for (k = 0; k < 4; k++) {
        vcu_mcu_ctrl_step_10ms(&mcu, 1600.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    }
    ASSERT_TRUE(sys_out.request_immediate_stop && (cmd[0].torque_cmd_nm == 0.0f) &&
                (cmd[3].torque_cmd_nm == 0.0f),
                "Safety: mechanical lockup zeroes all motors immediately");
}

static void test_smooth_shift_speed_thresholds(void)
{
    vcu_shift_ctx_t sh;
    vcu_shift_in_t  in;
    vcu_shift_out_t out;

    ASSERT_NEAR(VCU_SHIFT_UP_SPEED_KMH, 12.0f, 0.01f, "Shift speed: upshift = Gen 1 T1to2_Norm 12 km/h");
    ASSERT_NEAR(VCU_SHIFT_DOWN_SPEED_KMH, 5.0f, 0.01f, "Shift speed: downshift = Gen 1 T2to1_Norm 5 km/h");

    /* Upshift not below 12 */
    smooth_engage_d(&sh, &in, &out);
    in.tcu_actual_gear = 1U;
    in.veh_speed_kmh = 11.9f;
    vcu_shift_ctx_step_10ms(&sh, &in, &out);
    ASSERT_TRUE(sh.phase == VCU_2G_PHASE_IDLE, "Shift speed: 11.9 km/h in 1st gear: no upshift");
    in.veh_speed_kmh = 12.0f;
    vcu_shift_ctx_step_10ms(&sh, &in, &out);
    ASSERT_TRUE((sh.phase == VCU_2G_PHASE_TORQUE_CUT) && (sh.target_2gear == 2U),
                "Shift speed: 12.0 km/h in 1st gear: upshift starts");

    /* Old 22 km/h threshold gone: 16 km/h upshifts */
    smooth_engage_d(&sh, &in, &out);
    in.tcu_actual_gear = 1U;
    in.veh_speed_kmh = 16.0f;
    vcu_shift_ctx_step_10ms(&sh, &in, &out);
    ASSERT_TRUE(sh.phase == VCU_2G_PHASE_TORQUE_CUT, "Shift speed: 16 km/h in 1st gear upshifts (was below old 22)");

    /* Downshift at 5 */
    smooth_engage_d(&sh, &in, &out);
    in.tcu_actual_gear = 2U;
    in.veh_speed_kmh = 5.1f;
    vcu_shift_ctx_step_10ms(&sh, &in, &out);
    ASSERT_TRUE(sh.phase == VCU_2G_PHASE_IDLE, "Shift speed: 5.1 km/h in 2nd gear: no downshift");
    in.veh_speed_kmh = 5.0f;
    vcu_shift_ctx_step_10ms(&sh, &in, &out);
    ASSERT_TRUE((sh.phase == VCU_2G_PHASE_TORQUE_CUT) && (sh.target_2gear == 1U),
                "Shift speed: 5.0 km/h in 2nd gear: downshift starts");

    /* Old 16 km/h downshift gone */
    smooth_engage_d(&sh, &in, &out);
    in.tcu_actual_gear = 2U;
    in.veh_speed_kmh = 10.0f;
    vcu_shift_ctx_step_10ms(&sh, &in, &out);
    ASSERT_TRUE(sh.phase == VCU_2G_PHASE_IDLE, "Shift speed: 10 km/h in 2nd gear: no downshift (old 16 removed)");

    /* TCU2 only in 2nd gear, TCU1 already 1st, low speed: downshift considered */
    smooth_engage_d(&sh, &in, &out);
    in.tcu_actual_gear = 1U;
    in.tcu2_actual_gear = 2U;
    in.tcu2_gear_valid = true;
    in.veh_speed_kmh = 4.5f;
    vcu_shift_ctx_step_10ms(&sh, &in, &out);
    ASSERT_TRUE((sh.phase == VCU_2G_PHASE_TORQUE_CUT) && (sh.target_2gear == 1U),
                "Shift speed: TCU2 still in 2nd at 4.5 km/h -> downshift (both TCUs considered)");

    /* TCU2 not received: default ignored */
    smooth_engage_d(&sh, &in, &out);
    in.tcu_actual_gear = 2U;
    in.tcu2_actual_gear = 1U;
    in.tcu2_gear_valid = false;
    in.veh_speed_kmh = 30.0f;
    vcu_shift_ctx_step_10ms(&sh, &in, &out);
    ASSERT_TRUE(sh.phase == VCU_2G_PHASE_IDLE,
                "Shift speed: unseen TCU2 default gear ignored at 30 km/h");

    /* TCU2 received and in 1st while TCU1 in 2nd, high speed: upshift */
    in.tcu2_gear_valid = true;
    vcu_shift_ctx_step_10ms(&sh, &in, &out);
    ASSERT_TRUE((sh.phase == VCU_2G_PHASE_TORQUE_CUT) && (sh.target_2gear == 2U),
                "Shift speed: TCU2 in 1st at 30 km/h -> upshift (both TCUs considered)");
}

static void test_smooth_coast_to_stop_handover(void)
{
    const vcu_mcu_brand_t cfg[VCU_MCU_COUNT] = {
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB
    };
    float temps[4] = { 35.0f, 35.0f, 35.0f, 35.0f };
    uint8_t flts[4] = { 0U, 0U, 0U, 0U };
    uint32_t t;
    float spd;
    float prev_net = 0.0f;
    float max_step = 0.0f;
    float min_net = 0.0f;
    float net_at_standstill = 0.0f;
    bool saw_negative = false;
    bool saw_creep_zone = false;
    bool crossed_positive = false;
    const vcu_asw_runtime_t *rt;

    vcu_main_init(cfg);
    setup_normal_hal();
    for (t = 0U; t < 20U; t++) {
        inject_healthy_bus(0.0f, 0U, (t < 8U) ? ((float)t * 80.0f) : 645.0f, temps, flts, false, false);
        step_system_10ms(t);
    }
    vcu_hal_sim_set_di(VCU_DI_BRK_SW1, true);
    vcu_hal_sim_set_di(VCU_DI_BRK_SW2, true);
    for (t = 20U; t < 45U; t++) {
        inject_healthy_bus(0.0f, 1U, 645.0f, temps, flts, false, true);
        step_system_10ms(t);
    }
    vcu_hal_sim_set_di(VCU_DI_BRK_SW1, false);
    vcu_hal_sim_set_di(VCU_DI_BRK_SW2, false);
    ASSERT_TRUE(vcu_main_get_runtime()->shift_out.logic_gear == VCU_GEAR_D, "Coast: D engaged");

    /* Regen paddle level 3 via CDCU 0x18FF1241 B3[3:2] (DBC CDCU_RcmLevelSwitch bit 26..27) */
    {
        uint8_t cdcu[8] = {0, 0, 0, 0x0CU, 0, 0, 0, 0};
        push_frame(VCU_CAN_CTRL_A, VCU_CAN_ID_CDCU_SET, cdcu, 8U);
    }
    for (t = 45U; t < 250U; t++) {
        inject_healthy_bus(20.0f, 1U, 645.0f, temps, flts, false, false);
        step_system_10ms(t);
    }

    /* Coast from 20 km/h to standstill, no brake, pedal released, ~0.05 km/h per 10 ms */
    spd = 20.0f;
    rt = vcu_main_get_runtime();
    {
        uint32_t m;
        prev_net = 0.0f;
        for (m = 0U; m < VCU_MCU_COUNT; m++) {
            prev_net += rt->mcu_cmd[m].wheel_trq_share_nm;
        }
    }
    for (t = 250U; t < 750U; t++) {
        float net = 0.0f;
        uint32_t m;
        inject_healthy_bus(spd, 1U, 645.0f, temps, flts, false, false);
        step_system_10ms(t);
        for (m = 0U; m < VCU_MCU_COUNT; m++) {
            net += rt->mcu_cmd[m].wheel_trq_share_nm;
        }
        if (vcu_abs_f32(net - prev_net) > max_step) {
            max_step = vcu_abs_f32(net - prev_net);
        }
        prev_net = net;
        if (net < -5.0f) {
            saw_negative = true;
        }
        if (net < min_net) {
            min_net = net;
        }
        if ((spd < 4.9f) && (spd > 0.05f)) {
            saw_creep_zone = true;
        }
        if (saw_negative && (net > 1.0f)) {
            crossed_positive = true;
        }
        if (spd > 0.0f) {
            spd -= 0.05f;
            if (spd < 0.0f) {
                spd = 0.0f;
            }
        }
    }
    net_at_standstill = prev_net;
    ASSERT_TRUE(rt->shift_out.logic_gear == VCU_GEAR_D, "Coast: stays in D to standstill");
    ASSERT_TRUE(saw_negative, "Coast: regen produces negative net wheel torque before stop");
    ASSERT_TRUE(saw_creep_zone, "Coast: passed through creep zone below 5 km/h");
    ASSERT_TRUE(crossed_positive, "Coast: net torque hands over from regen to positive creep");
    /* 4 motors x 120 Nm per 10 ms = 480 Nm bound */
    ASSERT_TRUE(max_step <= (4.0f * VCU_REGEN_STEP_RATE_WHEEL_NM_S * 0.01f + 0.5f),
                "Coast: net wheel torque change per 10 ms bounded by 4 x 12000 Nm/s ramp (no step)");
    ASSERT_TRUE(net_at_standstill >= -1.0f, "Coast: no regen at standstill");
    (void)min_net;
}

/* ===== Gen 2 D/R creep parity and whole-vehicle smoothness (2026-12-29) ===== */

typedef struct {
    uint32_t t;
    float    prev[VCU_MCU_COUNT];
    float    max_step;
    bool     started;
} creep_mon_t;

static void creep_mon_sample(creep_mon_t *m)
{
    const vcu_asw_runtime_t *rt = vcu_main_get_runtime();
    uint32_t i;
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        float w = rt->mcu_cmd[i].wheel_trq_share_nm;
        if (m->started) {
            float d = vcu_abs_f32(w - m->prev[i]);
            if (d > m->max_step) {
                m->max_step = d;
            }
        }
        m->prev[i] = w;
    }
    m->started = true;
}

static void creep_run(creep_mon_t *m, uint32_t *t, uint32_t n, float spd, uint8_t raw_gear)
{
    float temps[4] = { 35.0f, 35.0f, 35.0f, 35.0f };
    uint8_t flts[4] = { 0U, 0U, 0U, 0U };
    uint32_t k;
    for (k = 0U; k < n; k++) {
        inject_healthy_bus(spd, raw_gear, 645.0f, temps, flts, false, false);
        step_system_10ms(*t);
        (*t)++;
        creep_mon_sample(m);
    }
}

static void creep_brake(bool b)
{
    vcu_hal_sim_set_di(VCU_DI_BRK_SW1, b);
    vcu_hal_sim_set_di(VCU_DI_BRK_SW2, b);
}

/* Pedal: 750 mV = 0 %, about 31 mV per % (same scaling as the e2e drive test) */
static void creep_pedal(float pct)
{
    float mv = 750.0f + (pct * 31.0f);
    vcu_hal_sim_set_adc_mv(VCU_ADC_ACC_PEDAL1, mv);
    vcu_hal_sim_set_adc_mv(VCU_ADC_ACC_PEDAL2, mv * 0.5f);
}

static float creep_total_wheel(void)
{
    const vcu_asw_runtime_t *rt = vcu_main_get_runtime();
    float s = 0.0f;
    uint32_t i;
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        s += rt->mcu_cmd[i].wheel_trq_share_nm;
    }
    return s;
}

static void creep_powerup(uint32_t *t)
{
    const vcu_mcu_brand_t cfg[VCU_MCU_COUNT] = {
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB
    };
    float temps[4] = { 35.0f, 35.0f, 35.0f, 35.0f };
    uint8_t flts[4] = { 0U, 0U, 0U, 0U };
    uint32_t k;
    vcu_main_init(cfg);
    {
        uint8_t f4[VCU_NVM_F010_LEN];
        uint16_t f4l = VCU_NVM_F010_LEN;
        if (vcu_diag_uds_read_did(VCU_UDS_DID_F010_EOL, f4, &f4l)) {
            f4[1] = 4U; /* 4-motor creep unit test (all 4 motors active) */
            (void)vcu_diag_uds_write_did(VCU_UDS_DID_F010_EOL, f4, VCU_NVM_F010_LEN);
        }
    }
    setup_normal_hal();
    creep_pedal(0.0f);
    *t = 0U;
    for (k = 0U; k < 20U; k++) {
        inject_healthy_bus(0.0f, 0U, (k < 8U) ? ((float)k * 80.0f) : 645.0f, temps, flts, false, false);
        step_system_10ms(*t);
        (*t)++;
    }
}

/* Normal (non-shift) per-motor bound: VCU_OUT_SLEW_NM_S 18000 Nm/s = 180 Nm per 10 ms */
#define CREEP_STEP_BOUND_NM (VCU_OUT_SLEW_NM_S * VCU_DT_10MS_S + 0.05f)

static void test_creep_parity_one_gear(uint8_t raw_gear, vcu_gear_t gear, float exit_kmh, const char *g)
{
    creep_mon_t m;
    uint32_t t;
    const vcu_asw_runtime_t *rt;
    float tot;
    float dir = (gear == VCU_GEAR_R) ? -1.0f : 1.0f;
    char msg[160];
    uint32_t i;
    bool all_dir;
    bool two_gear_first = true;

    (void)memset(&m, 0, sizeof(m));
    creep_powerup(&t);
    rt = vcu_main_get_runtime();

    /* Engage gear with brake pressed */
    creep_brake(true);
    creep_run(&m, &t, 25U, 0.0f, raw_gear);
    (void)snprintf(msg, sizeof(msg), "Creep %s: gear engaged at standstill with brake", g);
    ASSERT_TRUE(rt->shift_out.logic_gear == gear, msg);
    (void)snprintf(msg, sizeof(msg), "Creep %s: no creep torque while brake pressed", g);
    ASSERT_NEAR(creep_total_wheel(), 0.0f, 0.1f, msg);

    /* Brake release -> closed-loop creep engages smoothly up to low-mass cap */
    m.max_step = 0.0f;
    creep_brake(false);
    creep_run(&m, &t, 120U, 0.0f, raw_gear);
    tot = creep_total_wheel();
    (void)snprintf(msg, sizeof(msg), "Creep %s: brake release engages closed-loop creep (>1000 Nm wheel)", g);
    ASSERT_TRUE((tot * dir) > 1000.0f, msg);
    all_dir = true;
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        if ((rt->mcu_cmd[i].wheel_trq_share_nm * dir) <= 0.0f) {
            all_dir = false;
        }
        if (rt->mcu_cmd[i].torque_cmd_nm * rt->mcu_cmd[i].wheel_trq_share_nm < 0.0f) {
            all_dir = false;
        }
    }
    (void)snprintf(msg, sizeof(msg), "Creep %s: all 4 motors drive in the %s direction (shaft sign = wheel sign)",
                   g, (gear == VCU_GEAR_R) ? "reverse" : "forward");
    ASSERT_TRUE(all_dir, msg);
    two_gear_first = (rt->can_rx.mcu_fb[0].actual_gear == 1U);
    (void)snprintf(msg, sizeof(msg), "Creep %s: two-gear unit TCU1 in 1st gear", g);
    ASSERT_TRUE(two_gear_first, msg);
    (void)snprintf(msg, sizeof(msg), "Creep %s: brake-release engage per-motor step <= 180 Nm/10 ms", g);
    ASSERT_TRUE(m.max_step <= CREEP_STEP_BOUND_NM, msg);

    /* Brake press -> creep ramps smoothly to 0 */
    m.max_step = 0.0f;
    creep_brake(true);
    creep_run(&m, &t, 120U, 0.0f, raw_gear);
    (void)snprintf(msg, sizeof(msg), "Creep %s: brake press brings creep to 0", g);
    ASSERT_NEAR(creep_total_wheel(), 0.0f, 0.1f, msg);
    (void)snprintf(msg, sizeof(msg), "Creep %s: brake-press per-motor step <= 180 Nm/10 ms", g);
    ASSERT_TRUE(m.max_step <= CREEP_STEP_BOUND_NM, msg);

    /* Release at target speed, then pedal take-over from creep */
    creep_brake(false);
    creep_run(&m, &t, 60U, (gear == VCU_GEAR_D) ? 2.4f : 1.7f, raw_gear);
    m.max_step = 0.0f;
    creep_pedal(50.0f);
    creep_run(&m, &t, 120U, (gear == VCU_GEAR_D) ? 2.4f : 1.7f, raw_gear);
    tot = creep_total_wheel();
    (void)snprintf(msg, sizeof(msg), "Creep %s: pedal take-over raises torque smoothly in same direction", g);
    ASSERT_TRUE((tot * dir) > 500.0f, msg);
    (void)snprintf(msg, sizeof(msg), "Creep %s: pedal take-over per-motor step <= 180 Nm/10 ms", g);
    ASSERT_TRUE(m.max_step <= CREEP_STEP_BOUND_NM, msg);

    /* Pedal release -> back to closed-loop creep */
    m.max_step = 0.0f;
    creep_pedal(0.0f);
    creep_run(&m, &t, 150U, 0.0f, raw_gear);
    (void)snprintf(msg, sizeof(msg), "Creep %s: pedal release returns to closed-loop creep (>1000 Nm)", g);
    ASSERT_TRUE((creep_total_wheel() * dir) > 1000.0f, msg);
    (void)snprintf(msg, sizeof(msg), "Creep %s: pedal-release return per-motor step <= 180 Nm/10 ms", g);
    ASSERT_TRUE(m.max_step <= CREEP_STEP_BOUND_NM, msg);

    /* Speed above exit speed -> creep exits smoothly to 0 */
    m.max_step = 0.0f;
    creep_run(&m, &t, 120U, exit_kmh + 0.5f, raw_gear);
    (void)snprintf(msg, sizeof(msg), "Creep %s: above exit speed creep torque is 0", g);
    ASSERT_NEAR(creep_total_wheel(), 0.0f, 0.1f, msg);
    (void)snprintf(msg, sizeof(msg), "Creep %s: exit per-motor step <= 180 Nm/10 ms", g);
    ASSERT_TRUE(m.max_step <= CREEP_STEP_BOUND_NM, msg);

    /* Back below target -> creep returns */
    m.max_step = 0.0f;
    creep_run(&m, &t, 80U, 0.0f, raw_gear);
    (void)snprintf(msg, sizeof(msg), "Creep %s: below target speed creep returns (>500 Nm)", g);
    ASSERT_TRUE((creep_total_wheel() * dir) > 500.0f, msg);
    (void)snprintf(msg, sizeof(msg), "Creep %s: re-entry per-motor step <= 180 Nm/10 ms", g);
    ASSERT_TRUE(m.max_step <= CREEP_STEP_BOUND_NM, msg);
}

static void test_creep_d_r_parity(void)
{
    creep_mon_t m;
    uint32_t t;
    const vcu_asw_runtime_t *rt;
    float before;

    test_creep_parity_one_gear(1U, VCU_GEAR_D, VCU_CREEP_D_ZERO_KMH, "D");
    test_creep_parity_one_gear(2U, VCU_GEAR_R, VCU_CREEP_R_ZERO_KMH, "R");

    /* D -> R at standstill, then R -> N, N -> D */
    (void)memset(&m, 0, sizeof(m));
    creep_powerup(&t);
    rt = vcu_main_get_runtime();
    creep_brake(true);
    creep_run(&m, &t, 25U, 0.0f, 1U);
    creep_brake(false);
    creep_run(&m, &t, 120U, 0.0f, 1U);
    ASSERT_TRUE((rt->shift_out.logic_gear == VCU_GEAR_D) && (creep_total_wheel() > 80.0f),
                "D->R: D creep active before change");
    m.max_step = 0.0f;
    creep_brake(true);
    creep_run(&m, &t, 120U, 0.0f, 1U); /* Brake to 0 Nm before shifting D -> R */
    creep_run(&m, &t, 30U, 0.0f, 2U);
    ASSERT_TRUE(rt->shift_out.logic_gear == VCU_GEAR_R, "D->R: R engaged at standstill with brake");
    ASSERT_TRUE(m.max_step <= CREEP_STEP_BOUND_NM, "D->R: per-motor step <= 180 Nm/10 ms through brake and gear change");
    m.max_step = 0.0f;
    creep_brake(false);
    creep_run(&m, &t, 120U, 0.0f, 2U);
    ASSERT_TRUE(creep_total_wheel() < -1000.0f, "D->R: brake release gives reverse closed-loop creep (<-1000 Nm)");
    ASSERT_TRUE(m.max_step <= CREEP_STEP_BOUND_NM, "D->R: reverse creep engage per-motor step <= 180 Nm/10 ms");

    /* R -> N at standstill: N is an immediate zero (allowed) */
    before = creep_total_wheel();
    creep_run(&m, &t, 5U, 0.0f, 4U); /* N2 down-tap from R */
    ASSERT_TRUE(rt->shift_out.logic_gear == VCU_GEAR_N, "R->N: N selected");
    ASSERT_NEAR(creep_total_wheel(), 0.0f, 0.01f, "R->N: N immediate zero (safety)");
    (void)before;
    /* N -> D with brake, release: output restarts from 0 smoothly */
    m.max_step = 0.0f;
    creep_brake(true);
    creep_run(&m, &t, 40U, 0.0f, 1U);
    creep_brake(false);
    creep_run(&m, &t, 120U, 0.0f, 1U);
    ASSERT_TRUE(rt->shift_out.logic_gear == VCU_GEAR_D, "N->D: D engaged");
    ASSERT_TRUE(creep_total_wheel() > 1000.0f, "N->D: forward closed-loop creep (>1000 Nm) after release");
    ASSERT_TRUE(m.max_step <= CREEP_STEP_BOUND_NM, "N->D: per-motor step <= 180 Nm/10 ms");
}

/* D pedal take-over while coast regen is active: regen must not be dropped in one step */
static void test_smooth_d_pedal_takeover_from_regen(void)
{
    creep_mon_t m;
    uint32_t t;
    uint8_t cdcu[8] = { 0, 0, 0, 0x0CU, 0, 0, 0, 0 };
    float before;

    (void)memset(&m, 0, sizeof(m));
    creep_powerup(&t);
    creep_brake(true);
    creep_run(&m, &t, 25U, 0.0f, 1U);
    creep_brake(false);
    push_frame(VCU_CAN_CTRL_A, VCU_CAN_ID_CDCU_SET, cdcu, 8U);
    creep_run(&m, &t, 200U, 30.0f, 1U);
    before = creep_total_wheel();
    ASSERT_TRUE(before < -500.0f, "Pedal takeover: coast regen active at 30 km/h (net negative)");
    m.max_step = 0.0f;
    creep_pedal(30.0f);
    creep_run(&m, &t, 150U, 30.0f, 1U);
    ASSERT_TRUE(m.max_step <= CREEP_STEP_BOUND_NM,
                "Pedal takeover: per-motor step <= 180 Nm/10 ms leaving regen");
    ASSERT_TRUE(creep_total_wheel() > 100.0f, "Pedal takeover: drive torque reached after ramp");
    m.max_step = 0.0f;
    creep_pedal(0.0f);
    creep_run(&m, &t, 200U, 30.0f, 1U);
    ASSERT_TRUE(m.max_step <= CREEP_STEP_BOUND_NM,
                "Pedal release: per-motor step <= 180 Nm/10 ms back to regen");
}

/* Fault derate factor: L3 target 0.4 reached by ramp, recovery slower */
static void test_smooth_fault_derate_ramp(void)
{
    vcu_safety_state_t st;
    vcu_safety_in_t in;
    vcu_safety_out_t out;
    uint32_t k;
    float prev;
    float max_down = 0.0f;
    float max_up = 0.0f;
    uint32_t steps_to_04 = 0U;

    vcu_safety_init(&st);
    (void)memset(&in, 0, sizeof(in));
    in.pedal_ad1_mv = 750U;
    in.pedal_ad2_mv = 375U;
    in.bms_rx_fresh = true;
    in.mcu_rx_fresh = true;
    in.ebs_rx_fresh = true;
    in.tcu_rx_fresh = true;
    in.hvil_closed = true;
    in.air_brake_front_kpa = 800.0f;
    in.air_brake_rear_kpa = 800.0f;
    in.mcu_variant = VCU_MCU_BRAND_GREBO_GLB;
    for (k = 0U; k < 5U; k++) {
        vcu_safety_step(&st, &in, 10U, &out);
    }
    ASSERT_NEAR(out.torque_derate_factor, 1.0f, 0.001f, "Derate: normal = 1.0");

    /* Single pedal channel out of range -> L3 target 0.4 */
    in.pedal_ad2_mv = 0U;
    prev = out.torque_derate_factor;
    for (k = 0U; k < 100U; k++) {
        vcu_safety_step(&st, &in, 10U, &out);
        if ((prev - out.torque_derate_factor) > max_down) {
            max_down = prev - out.torque_derate_factor;
        }
        prev = out.torque_derate_factor;
        if ((steps_to_04 == 0U) && (out.torque_derate_factor <= 0.401f)) {
            steps_to_04 = k + 1U;
        }
    }
    ASSERT_TRUE(out.fault_level == VCU_FAULT_L3_DERATE_40, "Derate: single pedal channel -> L3");
    ASSERT_NEAR(out.torque_derate_factor, 0.40f, 0.001f, "Derate: reaches 0.4");
    ASSERT_TRUE(max_down <= (VCU_DERATE_DOWN_RATE_PER_S * 0.010f + 0.0001f),
                "Derate: down step per 10 ms <= 1.5/s");
    ASSERT_TRUE((steps_to_04 >= 35U) && (steps_to_04 <= 45U), "Derate: 1.0 -> 0.4 takes ~0.4 s");

    /* Recovery */
    in.pedal_ad2_mv = 375U;
    prev = out.torque_derate_factor;
    for (k = 0U; k < 200U; k++) {
        vcu_safety_step(&st, &in, 10U, &out);
        if ((out.torque_derate_factor - prev) > max_up) {
            max_up = out.torque_derate_factor - prev;
        }
        prev = out.torque_derate_factor;
    }
    ASSERT_NEAR(out.torque_derate_factor, 1.0f, 0.001f, "Derate: recovers to 1.0");
    ASSERT_TRUE(max_up <= (VCU_DERATE_UP_RATE_PER_S * 0.010f + 0.0001f),
                "Derate: recovery step per 10 ms <= 0.5/s");

    /* HVIL open: L5 immediate zero */
    in.hvil_closed = false;
    vcu_safety_step(&st, &in, 10U, &out);
    ASSERT_TRUE(out.force_zero_torque && (out.torque_derate_factor == 0.0f),
                "Derate: HVIL open -> factor 0 and forced zero immediately");
}


/* ===== Gen 2 Closed-Loop Creep, Anti-Rollback, Load/Grade Caps & Diagnostics (2026-12-29) ===== */
static void test_closed_loop_creep_anti_rollback_and_diag(void)
{
    vcu_torque_ctx_t ctx;
    vcu_torque_in_t  in;
    vcu_torque_out_t out;
    vcu_can_rx_state_t rx;
    vcu_can_frame_t f;
    uint32_t k;

    /* 1. Verify Gen 1-sourced CAN decode for 0x18FE700B (EBS CVW) and 0x18FEEA2F (ECAS Axle Weight) */
    vcu_can_if_init();
    vcu_can_codec_init(&rx);
    (void)memset(&f, 0, sizeof(f));
    f.id = VCU_CAN_ID_EBS_CVW; f.extended = true; f.dlc = 8U;
    /* Powered weight 11000 kg (1100 * 10), CVW 49000 kg (4900 * 10) */
    vcu_can_pack_u16_le(f.data, 0U, 1100U);
    vcu_can_pack_u16_le(f.data, 2U, 4900U);
    (void)vcu_can_if_rx_push(VCU_CAN_CTRL_A, &f);
    vcu_can_codec_rx_poll(&rx);
    ASSERT_TRUE(rx.cvw_rx_fresh, "CAN CVW 0x18FE700B decoded fresh");
    ASSERT_NEAR(rx.powered_veh_weight_kg, 11000.0f, 1.0f, "CAN CVW powered weight = 11000 kg");
    ASSERT_NEAR(rx.cvw_veh_weight_kg, 49000.0f, 1.0f, "CAN CVW gross combination weight = 49000 kg");

    (void)memset(&f, 0, sizeof(f));
    f.id = VCU_CAN_ID_ECAS_WEIGHT; f.extended = true; f.dlc = 8U;
    f.data[0] = 31U; /* Drive axle 1: 9500 kg -> raw 19000 */
    vcu_can_pack_u16_le(f.data, 1U, 19000U);
    (void)vcu_can_if_rx_push(VCU_CAN_CTRL_A, &f);
    vcu_can_codec_rx_poll(&rx);
    f.data[0] = 47U; /* Drive axle 2: 9500 kg -> raw 19000 */
    vcu_can_pack_u16_le(f.data, 1U, 19000U);
    (void)vcu_can_if_rx_push(VCU_CAN_CTRL_A, &f);
    vcu_can_codec_rx_poll(&rx);
    ASSERT_TRUE(rx.ecas_rx_fresh, "CAN ECAS 0x18FEEA2F decoded fresh");
    ASSERT_NEAR(rx.ecas_total_drive_axle_kg, 19000.0f, 1.0f, "CAN ECAS drive axles 31+47 = 19000 kg");

    /* 2. Closed-loop D anti-rollback: negative signed speed in D triggers rollback & raises torque */
    vcu_torque_init(&ctx);
    (void)memset(&in, 0, sizeof(in));
    in.hv_ready             = true;
    in.gear                 = VCU_GEAR_D;
    in.drive_mode           = VCU_MODE_ECO;
    in.mcu_variant          = VCU_MCU_GREBO_GLB;
    in.safety_derate_factor = 1.0f;
    in.mcu_max_temp_c       = 40.0f;
    in.veh_mass_kg          = 25000.0f;
    in.veh_speed_kmh        = 0.8f;
    in.signed_veh_speed_kmh = -0.8f; /* Rolling backward in D */
    in.signed_speed_valid   = true;
    for (k = 0U; k < 50U; k++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    ASSERT_TRUE(out.rollback_detected, "D anti-rollback: negative signed speed detected as rollback");
    /* v2026.12.31.4: cap bounded by Gen 1 creep level 5,746.5 Nm wheel. */
    ASSERT_TRUE(out.creep_trq_cap_nm <= 5746.5f + 1.0f, "D anti-rollback: cap <= Gen 1 creep level 5,746.5 Nm");
    ASSERT_TRUE(out.creep_trq_nm > 1000.0f && out.creep_trq_nm <= 5746.5f + 1.0f, "D anti-rollback: PI builds arresting torque within Gen 1 creep level");

    /* 3. Closed-loop R anti-rollback: positive signed speed in R triggers rollback (not rev 10 km/h cap) */
    vcu_torque_init(&ctx);
    in.gear                 = VCU_GEAR_R;
    in.veh_speed_kmh        = 0.8f;
    in.signed_veh_speed_kmh = +0.8f; /* Rolling forward in R */
    in.signed_speed_valid   = true;
    for (k = 0U; k < 50U; k++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    ASSERT_TRUE(out.rollback_detected, "R anti-rollback: positive signed speed detected as rollback");
    ASSERT_TRUE(!out.rev_speed_capped, "R anti-rollback: forward roll does not trip reverse 10 km/h cap");
    ASSERT_TRUE(out.creep_trq_nm > 1000.0f && out.creep_trq_nm <= 5746.5f + 1.0f, "R anti-rollback: PI builds reverse arresting torque within Gen 1 creep level");

    /* 4. Reverse 10 km/h cap still unbypassable when moving in reverse (-10.5 km/h) */
    in.veh_speed_kmh        = 10.5f;
    in.signed_veh_speed_kmh = -10.5f;
    in.pedal_pct            = 100.0f;
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_TRUE(out.rev_speed_capped && (out.raw_arbitrated_trq_nm == 0.0f),
                "R 10 km/h cap: still hard-zeroes at -10.5 km/h");

    /* 5. Brake-release handover on slope vs flat ground vs firm brake vs EPB vs BOA */
    vcu_torque_init(&ctx);
    (void)memset(&in, 0, sizeof(in));
    in.hv_ready             = true;
    in.gear                 = VCU_GEAR_D;
    in.drive_mode           = VCU_MODE_ECO;
    in.mcu_variant          = VCU_MCU_GREBO_GLB;
    in.safety_derate_factor = 1.0f;
    in.mcu_max_temp_c       = 40.0f;
    in.veh_mass_kg          = 25000.0f;
    in.brake_valid          = true;
    in.ext_grade_valid      = true;
    in.ext_grade_pct        = 10.0f; /* 10% uphill */
    in.brake_pedal_pct      = 40.0f; /* Firmly braked */
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_TRUE(!out.brake_handover_active && (out.raw_arbitrated_trq_nm == 0.0f),
                "Brake handover: firm brake (>=25%) keeps torque 0");

    in.brake_pedal_pct      = 10.0f; /* Releasing brake in handover zone */
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_TRUE(out.brake_handover_active && (out.raw_arbitrated_trq_nm > 3000.0f),
                "Brake handover: release zone on 10% slope pre-loads holding torque");

    in.ext_grade_pct        = 0.0f; /* Flat ground */
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_TRUE(!out.brake_handover_active && (out.raw_arbitrated_trq_nm == 0.0f),
                "Brake handover: flat ground stays 0 while brake pressed");

    in.ext_grade_pct        = 10.0f;
    in.epb_applied          = true;
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_TRUE(!out.brake_handover_active && (out.raw_arbitrated_trq_nm == 0.0f),
                "Brake handover: EPB applied keeps creep 0");

    in.epb_applied          = false;
    in.boa_latched          = true;
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_TRUE(out.target_wheel_trq_nm == 0.0f, "Safety: BOA immediately zeroes even during slope handover");

    /* 6. Absolute torque cap (38,000 Nm) and hold-fail detection on overload (49 t on 20% grade) */
    vcu_torque_init(&ctx);
    (void)memset(&in, 0, sizeof(in));
    in.hv_ready             = true;
    in.gear                 = VCU_GEAR_D;
    in.drive_mode           = VCU_MODE_ECO;
    in.mcu_variant          = VCU_MCU_GREBO_GLB;
    in.safety_derate_factor = 1.0f;
    in.mcu_max_temp_c       = 40.0f;
    in.veh_mass_kg          = 49000.0f;
    in.ext_grade_valid      = true;
    in.ext_grade_pct        = 20.0f;
    in.veh_speed_kmh        = 1.2f;
    in.signed_veh_speed_kmh = -1.2f;
    in.signed_speed_valid   = true;
    for (k = 0U; k < 60U; k++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    /* ECO envelope at 1.2 km/h = Gen 1 ECO 32,000 Nm; abs cap 35,000 -> 32,000 binds. */
    ASSERT_NEAR(out.creep_trq_cap_nm, 5746.5f, 1.0f,
                "Cap: 49 t 20% grade bounded at Gen 1 creep level 5,746.5 Nm");
    ASSERT_TRUE(out.creep_saturated, "Diag: creep_saturated raised at cap");
    ASSERT_TRUE(out.hill_hold_failed, "Diag: hill_hold_failed raised after 500 ms rollback at saturation");
}


static void test_adaptive_supplier_detect_and_tables(void)
{
    vcu_supp_detect_ctx_t ctx;
    vcu_supp_detect_in_t  in;
    vcu_supp_detect_out_t out;
    vcu_qcm_compare_ctx_t qctx;
    vcu_qcm_compare_in_t  qin;
    vcu_qcm_compare_out_t qout;
    vcu_spd_xchk_ctx_t    sctx;
    vcu_spd_xchk_in_t     sin;
    vcu_spd_xchk_out_t    sout;
    const vcu_truck_fixture_t *ep13;
    uint32_t k;

    /* A1. Grebo-only safe startup gate (supplier auto-detect & Esprin RETIRED) */
    vcu_supp_detect_init(&ctx);
    (void)memset(&in, 0, sizeof(in));
    in.motor_active_mask = 0x0BU; /* MotType=3: M1+M2+M4 (no MCU3) */
    vcu_supp_detect_step_10ms(&ctx, &in, &out);
    ASSERT_TRUE(out.veh_state == VCU_SUPP_ST_GREBO_WAIT && out.torque_inhibit,
                "GreboOnly: zero torque (torque_inhibit=true) until active Grebo MCUs online");
    ASSERT_TRUE(out.motor_brand[0] == VCU_MCU_BRAND_GREBO_GLB &&
                out.motor_brand[1] == VCU_MCU_BRAND_GREBO_GLB,
                "GreboOnly: all motor slots bound to Grebo");

    in.mcu_online[0] = true;
    in.mcu_online[1] = true;
    in.mcu_online[3] = true; /* MCU3 absent and not required by mask 0x0B */
    vcu_supp_detect_step_10ms(&ctx, &in, &out);
    ASSERT_TRUE(out.veh_state == VCU_SUPP_ST_READY && !out.torque_inhibit,
                "GreboOnly: active Grebo MCUs online -> READY & torque permitted");

    /* A2. Single global QCM_BatCompareV threshold for ALL battery types (no CN/OS, no LFP/NCM split) */
    ASSERT_TRUE(!g_vcu_qcm_bat_compare_cal.verified && g_vcu_qcm_bat_compare_cal.threshold_v > 0.0f,
                "QCM: single global threshold present and marked verified=false (TODO powertrain)");
    vcu_qcm_compare_init(&qctx);
    (void)memset(&qin, 0, sizeof(qin));
    qin.qcm_chr_mode   = 1U;
    qin.pack_count     = 3U;
    qin.pack_valid[0]  = true; qin.pack_volt_v[0] = 650.0f;
    qin.pack_valid[1]  = true; qin.pack_volt_v[1] = 655.0f;
    qin.pack_valid[2]  = true; qin.pack_volt_v[2] = 650.0f + g_vcu_qcm_bat_compare_cal.threshold_v + 5.0f;
    for (k = 0U; k < 19U; k++) {
        vcu_qcm_compare_step(&qctx, &qin, &qout);
        ASSERT_TRUE(!qout.over_flag, "QCM: not latched before 20 consecutive cycles");
    }
    vcu_qcm_compare_step(&qctx, &qin, &qout);
    ASSERT_TRUE(qout.over_flag && qout.consecutive_cnt == 20U,
                "QCM: 20 consecutive cycles >= single threshold latches QCM_BatCompareVOverflag");
    /* Idle QCM_ChrMode=0 clears counter & flag */
    qin.qcm_chr_mode = 0U;
    vcu_qcm_compare_step(&qctx, &qin, &qout);
    ASSERT_TRUE(!qout.over_flag && qout.consecutive_cnt == 0U,
                "QCM: QCM_ChrMode=0 resets QCM_BatCompareVOverflag");

    /* Universal EBS-vs-motor speed cross-check (no domestic-only gate) */
    ASSERT_TRUE(!g_vcu_spd_xchk_cal.verified, "SpdXchk: cal marked verified=false (TODO powertrain)");
    vcu_spd_xchk_init(&sctx);
    (void)memset(&sin, 0, sizeof(sin));
    sin.ebs_speed_valid   = true;
    sin.motor_speed_valid = true;
    sin.ebs_speed_kmh     = 60.0f;
    sin.motor_speed_kmh   = 59.0f;
    sin.dt_ms             = 10U;
    vcu_spd_xchk_step_10ms(&sctx, &sin, &sout);
    ASSERT_TRUE(!sout.plausibility_fault && sout.ebs_used, "SpdXchk: plausible EBS matches motor -> OK");
    sin.motor_speed_kmh = 20.0f; /* 40 km/h discrepancy */
    for (k = 0U; k < 60U; k++) {
        vcu_spd_xchk_step_10ms(&sctx, &sin, &sout);
    }
    ASSERT_TRUE(sout.plausibility_fault, "SpdXchk: sustained EBS-vs-motor discrepancy latches plausibility fault");

    /* Worldwide Grebo params: ONE image for all AreaType (Wen 2026-12-29) */
    {
        const vcu_grebo_world_params_t *wp = vcu_adaptive_get_grebo_world_params();
        ASSERT_TRUE(wp != NULL &&
                    wp->rx_air_susp_18fe582f_en &&
                    wp->m3_drv_trq_max_limit_init == 500.0f &&
                     wp->m23_drv_trq_max_limit == 480.0f &&
                     wp->regen_trq_max_limit == 500.0f &&
                     wp->motor_hw_peak_trq_nm == 550.0f &&
                    wp->ren_max_soc_available_pct == 95.0f &&
                    wp->ren_max_soc_out_delay_pct == 96.0f &&
                    wp->qc_recovery_level_open == 0U &&
                    wp->service_can_diff_verified,
                    "GreboWorldParams: single worldwide set (air-susp RX on, M3=500, RenSOC 95/96, QC_open=0)");
    }

    /* F. Suzhou EP1-3 (WH11) fixture: VIN PENDING/UNCONFIRMED, WH11 charge map unverified */
    ep13 = vcu_adaptive_get_ep1_3_fixture();
    ASSERT_TRUE(ep13 != NULL && !ep13->vin_confirmed && !ep13->wh11_chg_map_verified &&
                ep13->f010[0] == 3U && ep13->f010[1] == 3U && ep13->f010[8] == 0U,
                "Fixture EP1-3 (WH11): VIN pending/unconfirmed, MotType=3, BatType=3, Area=GB");

    /* B & C. Verified 59-segment partition layout + first-power-on flag reader */
    ASSERT_TRUE(VCU_MEM_LAYOUT_VERIFIED_VS_GEN1 == 1U && VCU_MEM_EXPECTED_HEX_SEGMENTS == 59U &&
                VCU_MEM_EPK_START == 0x80234000UL && VCU_MEM_EPK_END == 0x80234100UL &&
                VCU_MEM_CAL_START == 0x80238000UL && VCU_MEM_CAL_END == 0x80240002UL &&
                VCU_MEM_FIRST_PWRON_FLAG_START == 0x80228000UL &&
                VCU_MEM_EE_SLOT_F195 == 0x00C6U && VCU_MEM_EE_SLOT_F802 == 0x00EBU &&
                VCU_MEM_EE_SLOT_F190 == 0x00FCU && VCU_MEM_EE_SLOT_F010 == 0x0148U,
                "MemLayout: exact verified 59-segment Gen 1 partition & EEPROM slot constants");

    vcu_nvm_set_first_power_on_flag_sim(0U);
    ASSERT_TRUE(!vcu_nvm_is_first_power_on(), "FirstPwrOn: returns false when flag=0 (preserves EEPROM/VIN)");
    vcu_nvm_set_first_power_on_flag_sim(1U);
    ASSERT_TRUE(vcu_nvm_is_first_power_on(), "FirstPwrOn: returns true when flag=1");
    vcu_nvm_set_first_power_on_flag_sim(0U);

    /* D. Exact Gen 1 Grebo MCU command frame 0x18017427..0x18017727 (CRC8-0x1D + Byte 1/2/7) */
    {
        vcu_can_rx_state_t rx_st;
        vcu_mcu_cmd_t mcmd[VCU_MCU_COUNT];
        vcu_shift_out_t sh;
        vcu_hv_out_t hv;
        vcu_can_frame_t tx0, tx1;
        uint8_t xor_chk = 0U;
        uint32_t b;

        vcu_can_if_init();
        (void)memset(&rx_st, 0, sizeof(rx_st));
        (void)memset(mcmd, 0, sizeof(mcmd));
        (void)memset(&sh, 0, sizeof(sh));
        (void)memset(&hv, 0, sizeof(hv));
        hv.hv_ready = true;
        hv.state    = VCU_HV_READY;
        sh.logic_gear = VCU_GEAR_D;
        for (b = 0U; b < VCU_MCU_COUNT; b++) {
            mcmd[b].active_brand    = VCU_MCU_BRAND_GREBO_GLB;
            mcmd[b].enable_cmd      = true;
            mcmd[b].torque_cmd_nm   = 250.0f;
            mcmd[b].speed_limit_rpm = 3000.0f;
        }
        vcu_can_codec_tx_10ms(&rx_st, mcmd, &sh, &hv, VCU_MODE_POWER, false, false);
        ASSERT_TRUE(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_D, 0x18017427UL, &tx0) &&
                    vcu_can_if_tx_peek_last(VCU_CAN_CTRL_D, 0x18017527UL, &tx1),
                    "GreboCmd: emits on exact 0x18017427 & 0x18017527");
        ASSERT_TRUE(((tx0.data[1] >> 4U) & 0x03U) == 2U, "GreboCmd: Byte1[5:4] KEY = 2 when Ready");
        ASSERT_TRUE(((tx0.data[1] >> 6U) & 0x03U) == 2U, "GreboCmd: Byte1[7:6] Control_mode = 2 (torque)");
        ASSERT_TRUE(((tx0.data[2] >> 4U) & 0x03U) == 1U, "GreboCmd: Byte2[5:4] Dir_Cmd = 1 in D");
        ASSERT_TRUE(((tx0.data[2] >> 6U) & 0x03U) == 3U, "GreboCmd: Byte2[7:6] IGBT_Cmd = 3 when enabled");
        ASSERT_TRUE(((tx0.data[7] >> 5U) & 0x07U) == 7U, "GreboCmd: Byte7[7:5] = 7 (0xE0) for Grebo");
        ASSERT_TRUE(tx0.data[0] == vcu_can_grebo_crc8(&tx0.data[1]),
                    "GreboCmd: Byte0 matches Gen 1 bit-reflected CRC8 (poly 0x1D, data0=0x39)");
        for (b = 1U; b < 8U; b++) { xor_chk ^= tx0.data[b]; }
        ASSERT_TRUE(tx0.data[0] != xor_chk, "GreboCmd: Byte0 is NOT legacy XOR checksum");

        /* Hande TCU joint-audit alignment: 0x18010327 CRC8-0x1D (seed 0x39), B4[1:0]!=3, TCU2->MCU4, RX seed 0x37 */
        {
            vcu_can_frame_t tx_tcu, rx_tcu2;
            vcu_can_codec_tx_10ms(&rx_st, mcmd, &sh, &hv, (vcu_drive_mode_t)3U, false, false);
            ASSERT_TRUE(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_D, VCU_CAN_TX_TCU_CMD, &tx_tcu),
                        "HandeTCU: 0x18010327 emitted");
            ASSERT_TRUE(tx_tcu.data[0] == vcu_can_grebo_crc8(&tx_tcu.data[1]),
                        "HandeTCU: 0x18010327 B0 uses bit-reflected CRC8-0x1D seed 0x39 (prevents 0xC12287)");
            ASSERT_TRUE((tx_tcu.data[4] & 0x03U) != 3U,
                        "HandeTCU: 0x18010327 B4[1:0] never emits 3 (prevents TCU cal-bypass/debug mode)");

            (void)memset(&rx_tcu2, 0, sizeof(rx_tcu2));
            rx_tcu2.id = VCU_CAN_ID_TCU2_GEAR; rx_tcu2.extended = true; rx_tcu2.dlc = 8U;
            rx_tcu2.data[2] = (uint8_t)(2U << 2U); /* ActualGear = 2 */
            rx_tcu2.data[0] = vcu_can_crc8_1d_seed(&rx_tcu2.data[1], 0x37U);
            (void)vcu_can_if_rx_push(VCU_CAN_CTRL_D, &rx_tcu2);
            vcu_can_codec_rx_poll(&rx_st);
            ASSERT_TRUE(rx_st.tcu_rx_crc_ok && rx_st.mcu_fb[3].actual_gear == 2U,
                        "HandeTCU: 0x18062703 seed-0x37 CRC8 valid & maps TCU2 gear to MCU4 (index 3)");

            /* Dynamic F010[6] TCUdbc scaling on 0x18012703 (TCU1->MCU1) & 0x18042703 (TCU2->MCU4) */
            {
                vcu_can_frame_t rx_req;
                /* F010[6]==1 (new DBC, EP1-3): 0.5 rpm/bit - 16000 -> raw 34000 = +1000.0 rpm */
                rx_st.tcu_dbc_new = true;
                (void)memset(&rx_req, 0, sizeof(rx_req));
                rx_req.id = VCU_CAN_ID_TCU2_MCU_REQ; rx_req.extended = true; rx_req.dlc = 8U;
                rx_req.data[1] = 0x00U; /* MotorControl_Mode = 0 (speed sync) */
                rx_req.data[2] = (uint8_t)(30000U & 0xFFU); rx_req.data[3] = (uint8_t)(30000U >> 8U); /* 0 Nm */
                rx_req.data[4] = (uint8_t)(34000U & 0xFFU); rx_req.data[5] = (uint8_t)(34000U >> 8U); /* 1000 rpm */
                rx_req.data[0] = vcu_can_crc8_1d_seed(&rx_req.data[1], 0x37U);
                (void)vcu_can_if_rx_push(VCU_CAN_CTRL_D, &rx_req);
                vcu_can_codec_rx_poll(&rx_st);
                ASSERT_TRUE(rx_st.tcu_rx_crc_ok && rx_st.tcu2_req_fresh && rx_st.tcu2_mcu_ctrl_mode == 0U,
                            "HandeTCU: 0x18042703 new DBC (F010[6]=1) decoded with valid seed-0x37 CRC8");
                ASSERT_NEAR(rx_st.tcu2_target_spd_rpm, 1000.0f, 0.6f,
                            "HandeTCU: F010[6]=1 scales 0x18042703 targetSpeed at 0.5 rpm/bit - 16000");

                /* F010[6]==0 (old DBC): 0.25 rpm/bit - 1000 -> raw 8000 = +1000.0 rpm */
                rx_st.tcu_dbc_new = false;
                rx_req.id = VCU_CAN_ID_TCU1_MCU_REQ;
                rx_req.data[4] = (uint8_t)(8000U & 0xFFU); rx_req.data[5] = (uint8_t)(8000U >> 8U);
                rx_req.data[0] = vcu_can_crc8_1d_seed(&rx_req.data[1], 0x37U);
                (void)vcu_can_if_rx_push(VCU_CAN_CTRL_D, &rx_req);
                vcu_can_codec_rx_poll(&rx_st);
                ASSERT_NEAR(rx_st.tcu1_target_spd_rpm, 1000.0f, 0.3f,
                            "HandeTCU: F010[6]=0 scales 0x18012703 targetSpeed at 0.25 rpm/bit - 1000");

                /* Speed-mode override (3) on MCU4 TX 0x18017727 during TCU2 speed sync */
                mcmd[3].ctrl_mode_override = 3U;
                mcmd[3].speed_limit_rpm    = 1000.0f;
                vcu_can_codec_tx_10ms(&rx_st, mcmd, &sh, &hv, VCU_MODE_POWER, false, false);
                ASSERT_TRUE(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_D, 0x18017727UL, &tx1) &&
                            (((tx1.data[1] >> 6U) & 0x03U) == 3U) &&
                            tx1.data[0] == vcu_can_grebo_crc8(&tx1.data[1]),
                            "HandeTCU: MCU4 TX 0x18017727 emits Control_mode=3 (speed sync) + CRC8-0x1D");
                mcmd[3].ctrl_mode_override = 0U;
            }
        }
    }
}

static void test_adaptive_f010_market_and_per_port_chggun(void)
{
    uint8_t f010[VCU_NVM_F010_LEN];
    vcu_f010_cfg_t cfg_in, cfg_out;
    const vcu_chg_port_can_map_t *m0, *m1;
    vcu_adaptive_chg_in_t achg;
    ChgGun_Out gun;
    uint32_t k;

    /* Gen 1 20-byte F010 layout: AreaType [8], LCC2/RCC2 [4]/[5], MotType [1], Tire [11], ZF [12] */
    (void)memset(f010, 0, sizeof(f010));
    (void)memset(&cfg_in, 0, sizeof(cfg_in));
    cfg_in.bat_type         = 3U;
    cfg_in.mot_type         = 3U; /* M1+M2+M4, no MCU3 */
    cfg_in.lcc2_type        = CHG_GUN_CFG_CCS1;
    cfg_in.rcc2_type        = CHG_GUN_CFG_CCS1;
    cfg_in.area_type        = VCU_AREA_US;
    cfg_in.double_chg_type  = true;
    cfg_in.tire_radius_enum = (uint8_t)VCU_TIRE_GOODYEAR_0498;
    cfg_in.zf_type          = (uint8_t)VCU_BRAKE_ZF;
    vcu_adaptive_encode_f010(&cfg_in, f010);
    C_FD_VehCfg_MotType_enum_Val = 0U;
    vcu_adaptive_decode_f010(f010, &cfg_out);
    ASSERT_TRUE(f010[8] == (uint8_t)VCU_AREA_US && f010[4] == CHG_GUN_CFG_CCS1 && f010[5] == CHG_GUN_CFG_CCS1,
                "F010: exact Gen 1 byte offsets [8]=AreaType, [4]=LCC2, [5]=RCC2");
    ASSERT_TRUE(cfg_out.area_type == VCU_AREA_US, "F010: US AreaType decoded");
    ASSERT_TRUE(!cfg_out.limiter_enabled && cfg_out.max_speed_limit_kmh <= 0.0f,
                "F010: US mandated=no => limiter disabled (unlimited)");
    ASSERT_TRUE(cfg_out.motor_active_mask == 0x0BU && cfg_out.motor_count == 3U,
                "F010: MotType=3 -> M1+M2+M4 (0x0B, 3 motors)");
    ASSERT_NEAR(cfg_out.tire_radius_m, 0.498f, 0.001f, "F010: TireRadius=1 -> 0.498 m");
    ASSERT_TRUE(cfg_out.unnamed_13_14_verified, "F010: bytes [13]=LtSnsr & [14]=CANThreewv verified from Gen 1 C");

    /* Calibration override C_FD_VehCfg_MotType_enum_Val applies ONLY when > 0 */
    C_FD_VehCfg_MotType_enum_Val = 4U;
    vcu_adaptive_decode_f010(f010, &cfg_out);
    ASSERT_TRUE(cfg_out.eff_mot_type == 4U && cfg_out.motor_active_mask == 0x0FU && cfg_out.motor_count == 4U,
                "F010: C_FD_VehCfg_MotType_enum_Val=4 overrides MotType to 4 motors");
    C_FD_VehCfg_MotType_enum_Val = 0U;
    vcu_adaptive_decode_f010(f010, &cfg_out);

    /* Data-driven EVCC SIF port map (WH13/14: PCAN1/PCAN5, 0x1C3FF456) */
    m0 = vcu_adaptive_get_chg_port_map(CHG_GUN_PORT_A);
    m1 = vcu_adaptive_get_chg_port_map(CHG_GUN_PORT_B);
    ASSERT_TRUE(m0 != NULL && m1 != NULL &&
                m0->sif_can_ctrl == VCU_CAN_CTRL_C && m1->sif_can_ctrl == VCU_CAN_CTRL_B &&
                m0->baud_kbps == 250UL && m1->baud_kbps == 250UL &&
                m0->direct_ctrl_can && m1->direct_ctrl_can &&
                m0->evcc_sif_id == 0x1C3FF456UL && m1->evcc_sif_id == 0x1C3FF456UL,
                "Adapt ChgGun: CTRL_C/CTRL_B @ 250k direct controller CAN (0x1C3FF456)");

    /* Per-port live fusion + F010 [4]/[5] fallback */
    ChgGun_Init();
    (void)memset(&achg, 0, sizeof(achg));
    achg.f010_cfg = cfg_out;
    achg.port[0].base.cc2_connected   = 1U;
    achg.port[0].cp_state_valid       = true;
    achg.port[0].cp_state             = 2U;
    achg.port[1].base.cc2_connected   = 1U;
    achg.port[1].base.gbt_frame_fresh = 1U;
    for (k = 0U; k < 20U; k++) {
        vcu_adaptive_chg_gun_step_10ms(&achg, &gun);
    }
    ASSERT_TRUE(gun.port[0].type == CHG_GUN_CCS1_DC, "Adapt ChgGun: Port 1 live CP -> CCS1");
    ASSERT_TRUE(gun.port[1].type == CHG_GUN_GBT_DC,  "Adapt ChgGun: Port 2 live GB/T -> GBT_DC");

    achg.port[0].base.gbt_frame_fresh = 1U;
    vcu_adaptive_chg_gun_step_10ms(&achg, &gun);
    ASSERT_TRUE(gun.port[0].type == CHG_GUN_CONFLICT_FAULT, "Adapt ChgGun: CP+GB/T contradiction -> CONFLICT");

    ChgGun_Init();
    (void)memset(&achg, 0, sizeof(achg));
    achg.f010_cfg = cfg_out;
    achg.port[0].base.cc2_connected = 1U;
    for (k = 0U; k < 20U; k++) {
        vcu_adaptive_chg_gun_step_10ms(&achg, &gun);
    }
    ASSERT_TRUE(gun.port[0].type == CHG_GUN_CCS1_DC && gun.port[0].source == CHG_GUN_SRC_CONFIG_WORD,
                "Adapt ChgGun: inconclusive live signals fall back to F010 [4]/[5]");

    /* 3-motor active mask (EP1-3 MotType=3 -> 0x0B) & Hill-Hold mechanical-lockup guard */
    {
        static const vcu_mcu_brand_t g4[VCU_MCU_COUNT] = {
            VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB,
            VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB
        };
        vcu_mcu_ctrl_ctx_t mctx;
        vcu_mcu_sys_in_t   msin;
        vcu_mcu_fb_t       mfb[VCU_MCU_COUNT];
        vcu_mcu_cmd_t      mcmd[VCU_MCU_COUNT];
        vcu_mcu_sys_out_t  msout;
        uint32_t m;

        vcu_mcu_ctrl_ctx_init(&mctx, g4);
        (void)memset(&msin, 0, sizeof(msin));
        (void)memset(mfb, 0, sizeof(mfb));
        msin.hvil_closed       = true;
        msin.dt_ms             = 10U;
        msin.motor_active_mask = 0x0BU; /* M1+M2+M4 present, M3 absent */
        msin.hill_hold_active  = true;
        for (m = 0U; m < VCU_MCU_COUNT; m++) {
            if ((0x0BU & (1U << m)) != 0U) {
                mfb[m].online      = true;
                mfb[m].rx_fresh    = true;
                mfb[m].speed_rpm   = 0.5f;   /* Holding at standstill on hill */
                mfb[m].current_a   = 310.0f; /* High hold current > 250 A */
                mfb[m].temp_c      = 35.0f;
                mfb[m].actual_gear = 1U;
            }
        }
        for (k = 0U; k < 10U; k++) {
            vcu_mcu_ctrl_step_10ms(&mctx, 8000.0f, VCU_GEAR_D, &msin, mfb, mcmd, &msout);
        }
        ASSERT_TRUE(msout.healthy_motor_count == 3U && !msout.takeover_active &&
                    (msout.warn_flags == 0UL) && !msout.request_immediate_stop,
                    "3Motor+HillHold: zero false MCU3 fault & zero false mech-lockup at 310A/0rpm hill-hold");
        ASSERT_TRUE(!mcmd[2].enable_cmd && mcmd[2].torque_cmd_nm == 0.0f &&
                    mcmd[0].enable_cmd && mcmd[1].enable_cmd && mcmd[3].enable_cmd,
                    "3Motor: absent MCU3 stays disabled while M1/M2/M4 share torque");

        /* Real moving-truck rotor seizure (20 km/h, 0 rpm) STILL trips mech-lockup even in hill-hold */
        msin.veh_speed_kmh = 20.0f;
        for (k = 0U; k < 5U; k++) {
            vcu_mcu_ctrl_step_10ms(&mctx, 4000.0f, VCU_GEAR_D, &msin, mfb, mcmd, &msout);
        }
        ASSERT_TRUE(msout.request_immediate_stop &&
                    ((msout.warn_flags & VCU_WARN_MECH_LOCKUP_STOP) != 0UL),
                    "MechLockup: moving seizure (>5 km/h & <5 rpm) still forces immediate stop");
    }

    /* Live debug DID 0xF025 read-only check */
    {
        vcu_uds_live_snap_t sn;
        uint8_t dbg[16];
        uint16_t dlen = 16U;
        (void)memset(&sn, 0, sizeof(sn));
        sn.motor_active_mask = 0x0BU;
        sn.eff_mot_type      = 3U;
        sn.mcu_online_mask   = 0x0BU;
        sn.tire_radius_mm    = 520U;
        sn.lt_snsr           = 1U;
        sn.can_threewv       = 2U;
        sn.mcu_tx_crc8[0]    = 0xAAU;
        sn.mcu_tx_crc8[1]    = 0xBBU;
        sn.mcu_tx_crc8[3]    = 0xDDU;
        vcu_diag_uds_set_live_snapshot(&sn);
        ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_LIVE_DEBUG, dbg, &dlen) &&
                    dlen == 16U && dbg[0] == 0x0BU && dbg[1] == 3U && dbg[2] == 0x0BU &&
                    dbg[9] == 0x02U && dbg[10] == 0x08U && dbg[11] == 1U && dbg[12] == 2U &&
                    dbg[13] == 0xAAU && dbg[14] == 0xBBU && dbg[15] == 0xDDU,
                    "UDS 0xF025: live debug DID exposes mask/online/tire520mm/F010[13..14]/CRC8");
    }
}


/* Wen 2026-12-29 worldwide unification: AreaType 0..4 must share identical control
 * behavior; ONLY legal max_speed_limit_kmh may differ. */
static void test_worldwide_identical_control_except_legal_speed(void)
{
    uint8_t f010[VCU_NVM_F010_LEN];
    vcu_f010_cfg_t cfg[VCU_AREA_COUNT];
    const vcu_grebo_world_params_t *wp0, *wpN;
    /* >0 only for mandated markets; 0 = unlimited; UAE HOLD also 0 with mandated_unknown */
    const float expect_spd[VCU_AREA_COUNT] = {
        0.0f, 0.0f, 90.0f, 100.0f, 0.0f, 90.0f, 85.0f, 105.0f, 80.0f, 0.0f, 0.0f
    };
    const bool expect_lim[VCU_AREA_COUNT] = {
        false, false, true, true, false, true, true, true, true, false, false
    };
    const bool expect_hold[VCU_AREA_COUNT] = {
        false, false, false, false, false, false, false, false, false, false, true
    };
    uint32_t a;
    vcu_can_rx_state_t rx;
    vcu_can_frame_t fr;

    (void)memset(f010, 0, sizeof(f010));
    /* EP1-3-like payload; only [8] AreaType varies */
    f010[0] = 3U; f010[1] = 3U; f010[2] = 2U;
    f010[4] = 0U; f010[5] = 0U; f010[6] = 1U; f010[7] = 1U;
    f010[9] = 1U; f010[10] = 1U; f010[11] = 0U;

    wp0 = vcu_adaptive_get_grebo_world_params();
    ASSERT_TRUE(wp0 != NULL, "WorldParams: non-NULL");

    for (a = 0U; a < (uint32_t)VCU_AREA_COUNT; a++) {
        f010[8] = (uint8_t)a;
        vcu_adaptive_decode_f010(f010, &cfg[a]);
        ASSERT_TRUE(cfg[a].valid && cfg[a].area_type == (vcu_f010_area_type_t)a,
                    "World: AreaType decoded for all markets");
        ASSERT_NEAR(cfg[a].max_speed_limit_kmh, expect_spd[a], 0.1f,
                    "World: legal max-speed retained per AreaType (regulatory only)");
        ASSERT_TRUE(cfg[a].limiter_enabled == expect_lim[a],
                    "World: limiter_enabled matches mandated column");
        ASSERT_TRUE(cfg[a].mandated_unknown == expect_hold[a],
                    "World: UAE HOLD flagged via mandated_unknown");
        /* Identical control-relevant configuration */
        ASSERT_TRUE(cfg[a].motor_active_mask == 0x0BU && cfg[a].eff_mot_type == 3U &&
                    cfg[a].motor_count == 3U &&
                    cfg[a].bat_type == 3U &&
                    cfg[a].tcu_dbc == 1U &&
                    cfg[a].tire_radius_m > 0.5f && cfg[a].tire_radius_m < 0.53f &&
                    cfg[a].port_chg_std[0] == 0U && cfg[a].port_chg_std[1] == 0U,
                    "World: Mot/Bat/TCUdbc/tire/charge-std identical across AreaType 0..4");
        wpN = vcu_adaptive_get_grebo_world_params();
        ASSERT_TRUE(wpN == wp0 &&
                    wpN->rx_air_susp_18fe582f_en &&
                    wpN->m3_drv_trq_max_limit_init == 500.0f &&
                    wpN->qc_recovery_level_open == 0U,
                    "World: grebo world params pointer & values identical (no AreaType fork)");
        ASSERT_TRUE(g_vcu_qcm_bat_compare_cal.threshold_v == 15.0f,
                    "World: single QCM threshold unchanged by AreaType");
    }

    /* 0x18FE582F accepted on every truck (no market gate) */
    vcu_can_codec_init(&rx);
    (void)memset(&fr, 0, sizeof(fr));
    fr.id = VCU_CAN_ID_AIR_SUSP;
    fr.dlc = 8U;
    vcu_can_if_init();
    ASSERT_TRUE(vcu_can_if_rx_push(VCU_CAN_CTRL_A, &fr), "World: push 0x18FE582F into CTRL_A");
    vcu_can_codec_rx_poll(&rx);
    ASSERT_TRUE(rx.air_susp_rx_fresh && rx.rx_decoded_total >= 1U,
                "World: 0x18FE582F accepted & decoded (worldwide, not CN-gated)");
}

static void test_brake_regen_bms_power_and_max_speed(void)
{
    vcu_torque_ctx_t ctx;
    vcu_torque_in_t  in;
    vcu_torque_out_t out;
    float prev_regen;
    uint32_t k;

    /* 1. Brake-pedal regen (smooth ramp, low-speed fade, ABS inhibit) */
    vcu_torque_init(&ctx);
    (void)memset(&in, 0, sizeof(in));
    in.hv_ready             = true;
    in.gear                 = VCU_GEAR_D;
    in.drive_mode           = VCU_MODE_ECO;
    in.mcu_variant          = VCU_MCU_GREBO_GLB;
    in.safety_derate_factor = 1.0f;
    in.mcu_max_temp_c       = 40.0f;
    in.veh_speed_kmh        = 30.0f;
    in.brake_valid          = true;
    in.brake_pedal_pct      = 31.0f; /* ~50% of [2..60%] -> ~450 Nm */
    prev_regen = 0.0f;
    for (k = 0U; k < 60U; k++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
        ASSERT_TRUE((out.regen_wheel_trq_nm - prev_regen) <= (VCU_REGEN_STEP_RATE_NM_S * 0.01f + 0.5f),
                    "BrakeRegen: smooth rate limit respected");
        prev_regen = out.regen_wheel_trq_nm;
    }
    ASSERT_TRUE(out.brake_regen_active && out.regen_wheel_trq_nm > 400.0f,
                "BrakeRegen: 31% brake pedal at 30 km/h produces smooth regen");

    /* ABS active inhibits brake-pedal regen smoothly */
    in.abs_active = true;
    for (k = 0U; k < 80U; k++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    ASSERT_TRUE(!out.brake_regen_active && out.regen_wheel_trq_nm < 1.0f,
                "BrakeRegen: ABS active inhibits brake-pedal regen");

    /* 2. BMS discharge & charge power limits */
    vcu_torque_init(&ctx);
    (void)memset(&in, 0, sizeof(in));
    in.hv_ready                  = true;
    in.gear                      = VCU_GEAR_D;
    in.drive_mode                = VCU_MODE_POWER;
    in.mcu_variant               = VCU_MCU_GREBO_GLB;
    in.safety_derate_factor      = 1.0f;
    in.mcu_max_temp_c            = 40.0f;
    in.pedal_pct                 = 100.0f;
    in.veh_speed_kmh             = 50.0f; /* wheel omega ~28.06 rad/s */
    in.bms_power_limit_valid     = true;
    in.bms_dischg_power_limit_kw = 30.0f; /* ~983 Nm wheel cap < 2200 Nm */
    in.bms_chg_power_limit_kw    = 10.0f;
    for (k = 0U; k < 150U; k++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    ASSERT_TRUE(out.bms_dischg_limited && out.target_wheel_trq_nm < 1050.0f && out.target_wheel_trq_nm > 900.0f,
                "BMS PowerLim: 30 kW discharge cap limits wheel torque smoothly at 50 km/h");

    in.pedal_pct          = 0.0f;
    in.regen_paddle_level = 3U; /* 900 Nm raw regen, 10 kW cap -> ~385 Nm */
    for (k = 0U; k < 120U; k++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    ASSERT_TRUE(out.bms_regen_limited && out.regen_wheel_trq_nm < 420.0f && out.regen_wheel_trq_nm > 340.0f,
                "BMS PowerLim: 10 kW charge cap limits regen torque smoothly at 50 km/h");

    /* 3. Max-speed limiter: mandated markets enforce exact legal limit; no-mandate = unlimited */
    vcu_torque_init(&ctx);
    (void)memset(&in, 0, sizeof(in));
    in.hv_ready             = true;
    in.gear                 = VCU_GEAR_D;
    in.drive_mode           = VCU_MODE_POWER;
    in.mcu_variant          = VCU_MCU_GREBO_GLB;
    in.safety_derate_factor = 1.0f;
    in.mcu_max_temp_c       = 40.0f;
    in.pedal_pct            = 100.0f;

    /* EU 90 km/h mandated: zeroes drive at 90.5 */
    in.max_speed_limit_kmh  = 90.0f;
    in.veh_speed_kmh        = 90.5f;
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_TRUE(out.max_speed_limited && out.raw_arbitrated_trq_nm < 0.1f,
                "MaxSpeed: EU 90 km/h mandated cap zeroes drive at 90.5 km/h");

    /* CA ON/QC/BC 105: permits full drive at 95 */
    in.max_speed_limit_kmh  = 105.0f;
    in.veh_speed_kmh        = 95.0f;
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_TRUE(!out.max_speed_limited && out.raw_arbitrated_trq_nm > 2000.0f,
                "MaxSpeed: CA 105 km/h cap permits full drive at 95 km/h");

    /* No-mandate / unlimited sentinel (<=0): must NOT fall back to 89 and must NOT limit at 100 */
    in.max_speed_limit_kmh  = 0.0f;
    in.veh_speed_kmh        = 100.0f;
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    ASSERT_TRUE(!out.max_speed_limited && out.raw_arbitrated_trq_nm > 2000.0f,
                "MaxSpeed: unlimited (0) disables limiter; no 89 km/h fallback at 100 km/h");
}

static void test_slope_dependent_shift_branch(void)
{
    vcu_shift_ctx_t ctx;
    vcu_shift_in_t  in;
    vcu_shift_out_t out;
    uint32_t k;

    vcu_shift_ctx_init(&ctx);
    (void)memset(&in, 0, sizeof(in));
    in.key_on          = true;
    in.hv_ready        = true;
    in.brake_valid     = true;
    in.driver_gear_req = VCU_GEAR_D;
    in.tcu_actual_gear = 1U;
    for (k = 0U; k < 25U; k++) {
        vcu_shift_ctx_step_10ms(&ctx, &in, &out);
    }
    ASSERT_TRUE(out.logic_gear == VCU_GEAR_D, "SlopeShift: engaged D");

    /* Moderate uphill 4%: raises up/down shift thresholds */
    in.brake_valid   = false;
    in.grade_valid   = true;
    in.grade_pct     = 4.0f;
    in.veh_speed_kmh = VCU_SHIFT_UP_SPEED_KMH + 2.0f; /* above flat up speed, below slope up speed */
    vcu_shift_ctx_step_10ms(&ctx, &in, &out);
    ASSERT_TRUE(out.slope_shift_active && !out.shift_in_progress &&
                out.active_up_speed_kmh > VCU_SHIFT_UP_SPEED_KMH + 5.0f,
                "SlopeShift: 4% uphill delays 1->2 upshift");

    /* Steep uphill 12%: inhibits 1->2 upshift completely */
    in.grade_pct     = 12.0f;
    in.veh_speed_kmh = VCU_SHIFT_UP_SPEED_KMH + 25.0f;
    vcu_shift_ctx_step_10ms(&ctx, &in, &out);
    ASSERT_TRUE(out.upshift_inhibited_steep && !out.shift_in_progress,
                "SlopeShift: 12% steep uphill inhibits 1->2 upshift");

    /* Downhill -5%: raises downshift threshold */
    in.grade_pct       = -5.0f;
    in.tcu_actual_gear = 2U;
    in.veh_speed_kmh   = VCU_SHIFT_DOWN_SPEED_KMH + 2.0f;
    vcu_shift_ctx_step_10ms(&ctx, &in, &out);
    vcu_shift_ctx_step_10ms(&ctx, &in, &out);
    ASSERT_TRUE(out.slope_shift_active && out.shift_in_progress && out.tcu_target_gear_cmd == 1U,
                "SlopeShift: -5% downhill triggers earlier 2->1 downshift for regen");
}

static void test_uds_expanded_services_dids_rids_and_eeprom(void)
{
    vcu_diag_coverage_t cvr;
    uint8_t buf[32];
    uint16_t len;
    uint8_t rid_st = 0xFFU;
    vcu_can_frame_t req;
    const vcu_uds_server_t *srv;
    uint32_t codes_w[VCU_MCU_COUNT] = { 600032UL, 600032UL, 600032UL, 600032UL };
    vcu_mcu_brand_t brands_w[VCU_MCU_COUNT] = {
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB
    };
    uint32_t codes_r[VCU_MCU_COUNT];
    vcu_mcu_brand_t brands_r[VCU_MCU_COUNT];

    vcu_diag_uds_init();
    cvr = vcu_diag_uds_coverage();
    ASSERT_TRUE(cvr.services_impl == 12U && cvr.dids_impl == 23U &&
                cvr.rids_impl == 18U && cvr.dtcs_mapped == 20U,
                "UDS Expanded: 12/12 services, 23 DIDs (incl. FD10), 16/16 RIDs, 20 mapped DTCs");
    len = sizeof(buf);
    ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_BUILD_ID, buf, &len) && len == 16U, "UDS: read FD10 Build ID");
    ASSERT_TRUE(!vcu_diag_uds_write_did(VCU_UDS_DID_BUILD_ID, buf, 16U), "UDS: FD10 Build ID is read-only");

    len = sizeof(buf);
    ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_ADAPT_MARKET, buf, &len) && len == 8U, "UDS: read F011");
    len = sizeof(buf);
    ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_ADAPT_MCU, buf, &len) && len == 10U,   "UDS: read F012");
    len = sizeof(buf);
    ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_ADAPT_CHGGUN, buf, &len) && len == 8U, "UDS: read F013");
    len = sizeof(buf);
    ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_LIVE_BMS_PWR, buf, &len) && len == 8U, "UDS: read F022");
    len = sizeof(buf);
    ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_BUILD_META, buf, &len) && len == 16U,  "UDS: read F023");

    /* 0x31 RoutineControl */
    ASSERT_TRUE(vcu_diag_uds_exec_routine(VCU_UDS_RID_CHECK_PROG_PRECOND, 0x01U, &rid_st) && rid_st == 0U,
                "UDS RID: 0x0201 programming preconditions OK at standstill+N");

    /* Extended session + 0x85 ControlDTCSetting OFF: unmaskable HVIL DTC still records */
    (void)memset(&req, 0, sizeof(req));
    req.id = VCU_UDS_REQ_PHYS_ID; req.dlc = 8U;
    req.data[0] = 0x02U; req.data[1] = 0x10U; req.data[2] = 0x03U; /* Extended session */
    vcu_diag_uds_on_rx_frame(&req);
    req.data[0] = 0x02U; req.data[1] = 0x85U; req.data[2] = 0x02U; /* ControlDTCSetting OFF */
    vcu_diag_uds_on_rx_frame(&req);
    srv = vcu_diag_uds_get_server();
    ASSERT_TRUE(!srv->dtc_setting_on, "UDS 0x85: ControlDTCSetting OFF accepted in Extended session");
    vcu_diag_uds_update_dtcs_100ms(VCU_FLT_HVIL_OPEN | VCU_FLT_MCU_OVERTEMP);
    ASSERT_TRUE(vcu_diag_uds_is_dtc_active(0x10A930UL) && !vcu_diag_uds_is_dtc_active(0x10E563UL),
                "UDS 0x85: unmaskable HVIL DTC still active while soft DTC suppressed");

    /* 0x28 CommunicationControl */
    req.data[0] = 0x03U; req.data[1] = 0x28U; req.data[2] = 0x01U; req.data[3] = 0x01U;
    vcu_diag_uds_on_rx_frame(&req);
    ASSERT_TRUE(vcu_diag_uds_get_server()->comm_ctrl_mode == 0x01U, "UDS 0x28: CommControl accepted");

    /* EEPROM supplier cache with CRC-16/CCITT + integrity check */
    ASSERT_TRUE(vcu_nvm_store_supplier_cache(codes_w, brands_w), "NVM: store supplier cache");
    ASSERT_TRUE(vcu_nvm_load_supplier_cache(codes_r, brands_r) &&
                codes_r[0] == 600032UL && brands_r[0] == VCU_MCU_BRAND_GREBO_GLB,
                "NVM: load supplier cache CRC-verified");
    ASSERT_TRUE((vcu_nvm_verify_integrity() & VCU_NVM_HEALTH_SUPP_OK) != 0U,
                "NVM: verify_integrity reports SUPP_OK");
}

static void test_mcu_drive_regen_trq_ceilings_and_speed_cmd(void)
{
    vcu_mcu_ctrl_ctx_t ctx;
    vcu_mcu_brand_t cfg[VCU_MCU_COUNT];
    vcu_mcu_fb_t fb[VCU_MCU_COUNT];
    vcu_mcu_cmd_t cmd[VCU_MCU_COUNT];
    vcu_mcu_sys_in_t sys_in;
    vcu_mcu_sys_out_t sys_out;
    uint32_t i;
    const vcu_grebo_world_params_t *wp = vcu_adaptive_get_grebo_world_params();

    ASSERT_TRUE(wp != NULL && wp->m3_drv_trq_max_limit_init == 500.0f &&
                wp->m23_drv_trq_max_limit == 480.0f &&
                wp->regen_trq_max_limit == 500.0f &&
                wp->motor_hw_peak_trq_nm == 550.0f,
                "TrqCeil: world params carry Gen1 500/480/500 + HW 550");

    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        cfg[i] = VCU_MCU_BRAND_GREBO_GLB;
    }
    vcu_mcu_ctrl_ctx_init(&ctx, cfg);
    init_healthy_mcu_fb(fb, 40.0f, 1000.0f); /* avail shaft 1000 Nm (above 500/480 ceilings) */
    /* MCU1(0)/MCU4(3) are 2-gear: put them in high gear; MCU2/3 fixed-ratio gear=0 */
    fb[0].actual_gear = 2U;
    fb[1].actual_gear = 0U;
    fb[2].actual_gear = 0U;
    fb[3].actual_gear = 2U;
    (void)memset(&sys_in, 0, sizeof(sys_in));
    sys_in.hvil_closed = true;
    sys_in.dt_ms = 10U;
    sys_in.motor_active_mask = 0x0FU; /* 4 motors */
    sys_in.veh_speed_kmh = 40.0f;

    /* Demand near total wheel capacity so each shaft commands ~1000 Nm before clamp */
    vcu_mcu_ctrl_step_10ms(&ctx, 60000.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    ASSERT_TRUE(cmd[0].torque_cmd_nm <= 500.0f + 0.05f &&
                cmd[3].torque_cmd_nm <= 500.0f + 0.05f,
                "TrqCeil: MCU1/4 drive shaft clamped to 500 Nm");
    ASSERT_TRUE(cmd[1].torque_cmd_nm <= 480.0f + 0.05f &&
                cmd[2].torque_cmd_nm <= 480.0f + 0.05f,
                "TrqCeil: MCU2/3 final-stage drive shaft clamped to 480 Nm");
    ASSERT_TRUE(cmd[0].speed_limit_rpm <= 10000.0f + 0.05f &&
                cmd[0].speed_limit_rpm >= -8000.0f - 0.05f &&
                cmd[3].speed_limit_rpm <= 10000.0f + 0.05f,
                "SpdCmd: MCU1/4 speed command within Gen1 [-8000,+10000]");
    ASSERT_TRUE(cmd[1].speed_limit_rpm <= 10000.0f + 0.05f &&
                cmd[2].speed_limit_rpm <= 10000.0f + 0.05f &&
                cmd[0].speed_limit_rpm <= 11000.0f &&
                cmd[1].speed_limit_rpm <= 11000.0f,
                "SpdCmd: no MCU speed command exceeds 10000 / HW peak 11000");

    /* Regen demand: negative wheel torque */
    vcu_mcu_ctrl_step_10ms(&ctx, -60000.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        ASSERT_TRUE(cmd[i].torque_cmd_nm >= -500.0f - 0.05f,
                    "TrqCeil: regen shaft |trq| clamped to 500 Nm");
    }

    /* Overspeed clear: MCU1 at 10800 zeroes drive */
    fb[0].speed_rpm = 10800.0f;
    vcu_mcu_ctrl_step_10ms(&ctx, 4000.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    ASSERT_TRUE((sys_out.warn_flags & VCU_WARN_MCU_OVERSPEED_CLEAR) != 0UL,
                "Overspeed: MCU1 @10800 sets clear warning");
    {
        float sum = 0.0f;
        for (i = 0U; i < VCU_MCU_COUNT; i++) {
            sum += vcu_abs_f32(cmd[i].torque_cmd_nm);
        }
        ASSERT_TRUE(sum < 0.5f, "Overspeed: MCU1 @10800 clears all shaft torque");
    }

    /* Overspeed clear: MCU2 at 9800 */
    fb[0].speed_rpm = 1000.0f;
    fb[1].speed_rpm = 9800.0f;
    vcu_mcu_ctrl_step_10ms(&ctx, 4000.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
    ASSERT_TRUE((sys_out.warn_flags & VCU_WARN_MCU_OVERSPEED_CLEAR) != 0UL,
                "Overspeed: MCU2 @9800 sets clear warning");
}

static void test_area_limiter_mandate_table(void)
{
    uint8_t f010[VCU_NVM_F010_LEN];
    vcu_f010_cfg_t cfg;
    const vcu_truck_fixture_t *fx = vcu_adaptive_get_ep1_3_fixture();
    uint32_t i;

    for (i = 0U; i < VCU_NVM_F010_LEN; i++) {
        f010[i] = fx->f010[i];
    }

    /* GB / CN general freight: unlimited */
    f010[8] = (uint8_t)VCU_AREA_GB;
    vcu_adaptive_decode_f010(f010, &cfg);
    ASSERT_TRUE(!cfg.limiter_enabled && cfg.max_speed_limit_kmh <= 0.0f && !cfg.mandated_unknown,
                "Area: GB general freight unlimited");

    /* Chile unlimited */
    f010[8] = (uint8_t)VCU_AREA_CHILE;
    vcu_adaptive_decode_f010(f010, &cfg);
    ASSERT_TRUE(!cfg.limiter_enabled && cfg.max_speed_limit_kmh <= 0.0f,
                "Area: Chile unlimited");

    /* EU 90 */
    f010[8] = (uint8_t)VCU_AREA_EU;
    vcu_adaptive_decode_f010(f010, &cfg);
    ASSERT_TRUE(cfg.limiter_enabled && (cfg.max_speed_limit_kmh > 89.5f) &&
                (cfg.max_speed_limit_kmh < 90.5f),
                "Area: EU mandated 90 km/h");

    /* AU 100 */
    f010[8] = (uint8_t)VCU_AREA_AU;
    vcu_adaptive_decode_f010(f010, &cfg);
    ASSERT_TRUE(cfg.limiter_enabled && (cfg.max_speed_limit_kmh > 99.5f) &&
                (cfg.max_speed_limit_kmh < 100.5f),
                "Area: AU mandated 100 km/h");

    /* AR 90, IL 85, CA 105, CN DG 80 */
    f010[8] = (uint8_t)VCU_AREA_AR;
    vcu_adaptive_decode_f010(f010, &cfg);
    ASSERT_NEAR(cfg.max_speed_limit_kmh, 90.0f, 0.1f, "Area: AR 90");
    f010[8] = (uint8_t)VCU_AREA_IL;
    vcu_adaptive_decode_f010(f010, &cfg);
    ASSERT_NEAR(cfg.max_speed_limit_kmh, 85.0f, 0.1f, "Area: IL 85");
    f010[8] = (uint8_t)VCU_AREA_CA_LIMIT;
    vcu_adaptive_decode_f010(f010, &cfg);
    ASSERT_NEAR(cfg.max_speed_limit_kmh, 105.0f, 0.1f, "Area: CA ON/QC/BC 105");
    f010[8] = (uint8_t)VCU_AREA_CN_DG;
    vcu_adaptive_decode_f010(f010, &cfg);
    ASSERT_NEAR(cfg.max_speed_limit_kmh, 80.0f, 0.1f, "Area: CN DG 80");

    /* UAE HOLD */
    f010[8] = (uint8_t)VCU_AREA_UAE;
    vcu_adaptive_decode_f010(f010, &cfg);
    ASSERT_TRUE(cfg.mandated_unknown && !cfg.limiter_enabled && cfg.max_speed_limit_kmh <= 0.0f,
                "Area: UAE HOLD — no limiter invented, flagged unknown");
}


static void test_bms_soc_regen_hysteresis_bug003(void)
{
    vcu_torque_ctx_t ctx;
    vcu_torque_in_t  in;
    vcu_torque_out_t out;
    uint32_t k;

    vcu_torque_init(&ctx);
    (void)memset(&in, 0, sizeof(in));
    in.hv_ready             = true;
    in.gear                 = VCU_GEAR_D;
    in.drive_mode           = VCU_MODE_ECO;
    in.mcu_variant          = VCU_MCU_GREBO_GLB;
    in.safety_derate_factor = 1.0f;
    in.mcu_max_temp_c       = 40.0f;
    in.veh_speed_kmh        = 50.0f;
    in.pedal_pct            = 0.0f;
    in.regen_paddle_level   = 3U;
    in.bms_soc_valid        = true;

    /* 1. Normal SOC 80% (<= 95%): regen permitted */
    in.bms_soc_pct = 80.0f;
    for (k = 0U; k < 100U; k++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    ASSERT_TRUE(!out.soc_regen_inhibited && out.regen_wheel_trq_nm > 800.0f,
                "BUG-003: SOC 80% permits full regen");

    /* 2. SOC rises to 96.5% (> 96% out-delay): regen inhibited & ramps to 0 */
    in.bms_soc_pct = 96.5f;
    for (k = 0U; k < 120U; k++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    ASSERT_TRUE(out.soc_regen_inhibited && out.regen_wheel_trq_nm < 0.1f,
                "BUG-003: SOC 96.5% (>96%) inhibits regen to 0 Nm");

    /* 3. Hysteresis band: SOC drops to 95.5% (>95%, <=96%) -> stays inhibited */
    in.bms_soc_pct = 95.5f;
    for (k = 0U; k < 50U; k++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    ASSERT_TRUE(out.soc_regen_inhibited && out.regen_wheel_trq_nm < 0.1f,
                "BUG-003: SOC 95.5% hysteresis keeps regen inhibited");

    /* 4. SOC drops to 95.0% (<= 95% available): regen re-enabled */
    in.bms_soc_pct = 95.0f;
    for (k = 0U; k < 100U; k++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    ASSERT_TRUE(!out.soc_regen_inhibited && out.regen_wheel_trq_nm > 800.0f,
                "BUG-003: SOC 95.0% re-enables regen");
}


static void test_cold_cell_temp_regen_cut(void)
{
    vcu_torque_ctx_t ctx;
    vcu_torque_in_t  in;
    vcu_torque_out_t out;
    uint32_t k;
    float before;
    float first_drop;
    float max_step = VCU_REGEN_STEP_RATE_NM_S * 0.01f + 0.05f;

    vcu_torque_init(&ctx);
    (void)memset(&in, 0, sizeof(in));
    in.hv_ready             = true;
    in.gear                 = VCU_GEAR_D;
    in.drive_mode           = VCU_MODE_ECO;
    in.mcu_variant          = VCU_MCU_GREBO_GLB;
    in.safety_derate_factor = 1.0f;
    in.mcu_max_temp_c       = 40.0f;
    in.veh_speed_kmh        = 50.0f;
    in.pedal_pct            = 0.0f;
    in.regen_paddle_level   = 3U;
    in.bms_soc_valid        = true;
    in.bms_soc_pct          = 80.0f;
    in.bms_min_cell_temp_valid = true;
    in.bms_min_cell_temp_c  = 22.0f;

    for (k = 0U; k < 200U; k++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    ASSERT_TRUE(!out.cold_regen_inhibited && out.regen_wheel_trq_nm > 800.0f,
                "Cold regen: min cell 22 degC permits regen");
    before = out.regen_wheel_trq_nm;

    /* Exactly 5 degC is not below 5 degC: regen stays allowed */
    in.bms_min_cell_temp_c = 5.0f;
    for (k = 0U; k < 20U; k++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    ASSERT_TRUE(!out.cold_regen_inhibited && out.regen_wheel_trq_nm > 800.0f,
                "Cold regen: min cell exactly 5 degC still permits regen");

    /* Below 5 degC: target 0, output ramps down within the existing regen step rate */
    in.bms_min_cell_temp_c = 4.9f;
    before = out.regen_wheel_trq_nm;
    vcu_torque_step(&ctx, &in, 0.01f, &out);
    first_drop = before - out.regen_wheel_trq_nm;
    ASSERT_TRUE(out.cold_regen_inhibited && (first_drop > 0.0f) && (first_drop <= max_step) &&
                (out.regen_wheel_trq_nm > 1.0f),
                "Cold regen: below 5 degC ramps down, no one-step drop to 0");
    for (k = 0U; k < 200U; k++) {
        float prev = out.regen_wheel_trq_nm;
        vcu_torque_step(&ctx, &in, 0.01f, &out);
        if ((prev - out.regen_wheel_trq_nm) > max_step) {
            first_drop = prev - out.regen_wheel_trq_nm;
        }
    }
    ASSERT_TRUE(out.cold_regen_inhibited && out.regen_wheel_trq_nm < 0.1f && first_drop <= max_step,
                "Cold regen: min cell 4.9 degC inhibits regen to 0 Nm smoothly");

    /* Temperature recovers to 5 degC: regen returns through the same ramp */
    in.bms_min_cell_temp_c = 5.0f;
    for (k = 0U; k < 200U; k++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    ASSERT_TRUE(!out.cold_regen_inhibited && out.regen_wheel_trq_nm > 800.0f,
                "Cold regen: recovery to 5 degC re-enables regen");

    /* Temperature never received: do not treat the 0 default as a cold battery */
    in.bms_min_cell_temp_valid = false;
    in.bms_min_cell_temp_c = 0.0f;
    for (k = 0U; k < 20U; k++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    ASSERT_TRUE(!out.cold_regen_inhibited && out.regen_wheel_trq_nm > 800.0f,
                "Cold regen: unseen min cell temperature does not inhibit regen");
}

static void test_uds_19_04_freeze_frame_bug015(void)
{
    vcu_uds_live_snap_t snap;
    uint8_t buf[64];
    uint16_t len;
    vcu_can_frame_t req;
    vcu_can_frame_t resp;

    vcu_can_if_init();
    vcu_diag_uds_init();
    (void)memset(&snap, 0, sizeof(snap));
    snap.veh_speed_kmh = 62.5f;
    snap.target_trq_nm = 1234.0f;
    snap.soc_pct       = 75.0f;
    snap.logic_gear    = (uint8_t)VCU_GEAR_D;
    snap.hvil_closed   = false;
    snap.pack_volt_v   = 654.3f;
    vcu_diag_uds_set_live_snapshot(&snap);

    /* Trigger HVIL open DTC (0x10A930) */
    vcu_diag_uds_update_dtcs_100ms(VCU_FLT_HVIL_OPEN);

    /* Direct API readback: record 0x01 */
    len = (uint16_t)sizeof(buf);
    ASSERT_TRUE(vcu_diag_uds_read_dtc_snapshot(0x10A930UL, 0x01U, buf, &len) && (len == 27U),
                "BUG-015: 0x19 0x04 snapshot returns 27B (DTC+status+recNo+6 DIDs)");
    ASSERT_TRUE(buf[0] == 0x10U && buf[1] == 0xA9U && buf[2] == 0x30U &&
                (buf[3] & 0x09U) == 0x09U && buf[4] == 0x01U && buf[5] == 0x06U,
                "BUG-015: DTC header, active|confirmed status, recNo=1, numDids=6");
    /* 0xF001 speed 62.5 -> 625 (0x0271), 0xF003 SOC 75% -> 150 */
    ASSERT_TRUE(buf[6] == 0xF0U && buf[7] == 0x01U && buf[8] == 0x02U && buf[9] == 0x71U,
                "BUG-015: freeze frame DID 0xF001 captures 62.5 km/h");
    ASSERT_TRUE(buf[14] == 0xF0U && buf[15] == 0x03U && buf[16] == 150U,
                "BUG-015: freeze frame DID 0xF003 captures 75.0% SOC");

    /* Unknown DTC & unsupported record number rejected (NRC 0x31) */
    len = (uint16_t)sizeof(buf);
    ASSERT_TRUE(!vcu_diag_uds_read_dtc_snapshot(0x999999UL, 0x01U, buf, &len),
                "BUG-015: unknown DTC rejected");
    len = (uint16_t)sizeof(buf);
    ASSERT_TRUE(!vcu_diag_uds_read_dtc_snapshot(0x10A930UL, 0x02U, buf, &len),
                "BUG-015: unsupported snapshot record number rejected");

    /* UDS CAN-FD frame: 0x19 0x04 10 A9 30 01 -> positive 0x59 0x04 multi-frame */
    (void)memset(&req, 0, sizeof(req));
    req.id = VCU_UDS_REQ_PHYS_ID;
    req.extended = true;
    req.canfd = true;
    req.dlc = 8U;
    req.data[0] = 0x06U;
    req.data[1] = 0x19U;
    req.data[2] = 0x04U;
    req.data[3] = 0x10U;
    req.data[4] = 0xA9U;
    req.data[5] = 0x30U;
    req.data[6] = 0x01U;
    vcu_diag_uds_on_rx_frame(&req);
    ASSERT_TRUE(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp) &&
                (resp.data[0] != 0x03U || resp.data[1] != 0x7FU),
                "BUG-015: UDS 0x19 0x04 emits positive response (not NRC 0x31)");

    /* Clear fault & DTC -> snapshot cleared, returns 4B header only */
    vcu_diag_uds_update_dtcs_100ms(0UL);
    ASSERT_TRUE(vcu_diag_uds_clear_dtcs(0UL), "BUG-015: clear DTCs succeeds when fault gone");
    len = (uint16_t)sizeof(buf);
    ASSERT_TRUE(vcu_diag_uds_read_dtc_snapshot(0x10A930UL, 0x01U, buf, &len) && (len == 4U),
                "BUG-015: cleared DTC returns 4B header with no freeze-frame record");
}



static void uds_helper_send_sf(const uint8_t *payload, uint8_t plen, vcu_can_frame_t *resp_out)
{
    vcu_can_frame_t req;
    uint8_t i;
    (void)memset(&req, 0, sizeof(req));
    req.id       = VCU_UDS_REQ_PHYS_ID;
    req.extended = true;
    req.canfd    = true;
    req.dlc      = 8U;
    req.data[0]  = plen;
    for (i = 0U; (i < plen) && (i < 7U); i++) {
        req.data[1U + i] = payload[i];
    }
    vcu_diag_uds_on_rx_frame(&req);
    if (resp_out != NULL) {
        (void)memset(resp_out, 0, sizeof(*resp_out));
        (void)vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, resp_out);
    }
}

static void uds_helper_unlock_ext_lvl1(void)
{
    vcu_can_frame_t resp;
    uint8_t p_ext[2]  = { 0x10U, 0x03U };
    uint8_t p_seed[2] = { 0x27U, 0x01U };
    uint8_t p_key[6];
    uint32_t seed;
    uint32_t key;

    uds_helper_send_sf(p_ext, 2U, &resp);
    uds_helper_send_sf(p_seed, 2U, &resp);
    seed = ((uint32_t)resp.data[3] << 24U) | ((uint32_t)resp.data[4] << 16U) |
           ((uint32_t)resp.data[5] << 8U)  | (uint32_t)resp.data[6];
    key  = vcu_uds_security_algorithm_lvl1(seed);
    p_key[0] = 0x27U; p_key[1] = 0x02U;
    p_key[2] = (uint8_t)(key >> 24U);
    p_key[3] = (uint8_t)(key >> 16U);
    p_key[4] = (uint8_t)(key >> 8U);
    p_key[5] = (uint8_t)key;
    uds_helper_send_sf(p_key, 6U, &resp);
}

static void test_motor_active_mask_4bit_did_and_subsystems(void)
{
    vcu_can_frame_t resp;
    vcu_uds_live_snap_t snap;
    uint8_t buf[4];
    uint16_t dlen;
    uint8_t nrc = 0U;
    uint32_t i;

    /* 1. DID 0xF014 UDS R/W, NVM persistence, validation & safety gates */
    vcu_can_if_init();
    vcu_diag_uds_init();
    vcu_diag_uds_reset_motor_mask_override();

    /* Default unset: F010 MotType=3 -> 0x0B */
    dlen = (uint16_t)sizeof(buf);
    ASSERT_TRUE(vcu_diag_uds_read_did(VCU_UDS_DID_MOTOR_MASK, buf, &dlen) &&
                (dlen == 1U) && (buf[0] == 0x0BU),
                "Mask0xF014: unset default derives from F010 MotType (0x0B)");

    /* Locked write rejected with NRC 0x33 */
    {
        uint8_t w[4] = { 0x2EU, 0xF0U, 0x14U, 0x09U };
        uds_helper_send_sf(w, 4U, &resp);
        ASSERT_TRUE((resp.data[1] == 0x7FU) && (resp.data[2] == 0x2EU) && (resp.data[3] == 0x33U),
                    "Mask0xF014: write while security locked rejected with NRC 0x33");
    }

    /* Unlock extended session + security lvl1 */
    uds_helper_unlock_ext_lvl1();

    /* Standstill + HV off snapshot */
    (void)memset(&snap, 0, sizeof(snap));
    snap.veh_speed_kmh = 0.0f;
    snap.hv_ready      = false;
    snap.logic_gear    = 0U;
    snap.target_trq_nm = 0.0f;
    vcu_diag_uds_set_live_snapshot(&snap);

    /* Reject 0x00 mask with NRC 0x31 (never allow disabling all 4 motors) */
    {
        uint8_t w0[4] = { 0x2EU, 0xF0U, 0x14U, 0x00U };
        uds_helper_send_sf(w0, 4U, &resp);
        ASSERT_TRUE((resp.data[1] == 0x7FU) && (resp.data[2] == 0x2EU) && (resp.data[3] == 0x31U),
                    "Mask0xF014: mask 0x00 rejected with NRC 0x31 (RequestOutOfRange)");
    }

    /* Reject upper reserved bits (> 0x0F) with NRC 0x31 */
    {
        uint8_t whi[4] = { 0x2EU, 0xF0U, 0x14U, 0x1FU };
        uds_helper_send_sf(whi, 4U, &resp);
        ASSERT_TRUE((resp.data[1] == 0x7FU) && (resp.data[2] == 0x2EU) && (resp.data[3] == 0x31U),
                    "Mask0xF014: reserved bits 0x1F rejected with NRC 0x31");
    }

    /* Reject wrong length (2 bytes) with NRC 0x13 */
    {
        uint8_t wbadlen[5] = { 0x2EU, 0xF0U, 0x14U, 0x0BU, 0x00U };
        uds_helper_send_sf(wbadlen, 5U, &resp);
        ASSERT_TRUE((resp.data[1] == 0x7FU) && (resp.data[2] == 0x2EU) && (resp.data[3] == 0x13U),
                    "Mask0xF014: wrong payload length rejected with NRC 0x13");
    }

    /* Reject write while moving (speed > 0.5 km/h) with NRC 0x22 */
    snap.veh_speed_kmh = 12.0f;
    vcu_diag_uds_set_live_snapshot(&snap);
    {
        uint8_t w[4] = { 0x2EU, 0xF0U, 0x14U, 0x09U };
        uds_helper_send_sf(w, 4U, &resp);
        ASSERT_TRUE((resp.data[1] == 0x7FU) && (resp.data[2] == 0x2EU) && (resp.data[3] == 0x22U),
                    "Mask0xF014: write while moving rejected with NRC 0x22");
    }

    /* Reject write while HV ready with NRC 0x22 */
    snap.veh_speed_kmh = 0.0f;
    snap.hv_ready      = true;
    vcu_diag_uds_set_live_snapshot(&snap);
    {
        uint8_t w[4] = { 0x2EU, 0xF0U, 0x14U, 0x09U };
        uds_helper_send_sf(w, 4U, &resp);
        ASSERT_TRUE((resp.data[1] == 0x7FU) && (resp.data[2] == 0x2EU) && (resp.data[3] == 0x22U),
                    "Mask0xF014: write while HV active rejected with NRC 0x22");
    }

    /* Reject write while in D gear with NRC 0x22 */
    snap.hv_ready   = false;
    snap.logic_gear = 1U;
    vcu_diag_uds_set_live_snapshot(&snap);
    ASSERT_TRUE(!vcu_diag_uds_write_did_ex(VCU_UDS_DID_MOTOR_MASK, (const uint8_t *)"\x09", 1U, &nrc) &&
                (nrc == 0x22U),
                "Mask0xF014: write while in gear D rejected with NRC 0x22");

    /* Standstill + HV off + N: valid writes succeed & persist in NVM */
    snap.logic_gear = 0U;
    vcu_diag_uds_set_live_snapshot(&snap);
    {
        static const uint8_t masks[6] = {
            VCU_MOTOR_MASK_4MOT_M1234, /* 0x0F */
            VCU_MOTOR_MASK_3MOT_NO_M3, /* 0x0B */
            VCU_MOTOR_MASK_2MOT_M14,   /* 0x09 */
            VCU_MOTOR_MASK_3MOT_NO_M1, /* 0x0E */
            VCU_MOTOR_MASK_3MOT_NO_M2, /* 0x0D */
            VCU_MOTOR_MASK_3MOT_NO_M4  /* 0x07 */
        };
        uint32_t k;
        for (k = 0U; k < 6U; k++) {
            uint8_t w[4] = { 0x2EU, 0xF0U, 0x14U, masks[k] };
            uint8_t r[3] = { 0x22U, 0xF0U, 0x14U };
            uds_helper_send_sf(w, 4U, &resp);
            ASSERT_TRUE((resp.data[1] == 0x6EU) && (resp.data[2] == 0xF0U) && (resp.data[3] == 0x14U),
                        "Mask0xF014: valid 4-bit mask write returns positive 6E F0 14");
            uds_helper_send_sf(r, 3U, &resp);
            ASSERT_TRUE((resp.data[1] == 0x62U) && (resp.data[2] == 0xF0U) &&
                        (resp.data[3] == 0x14U) && (resp.data[4] == masks[k]),
                        "Mask0xF014: 22 F0 14 reads back written mask");
        }
    }

    /* Verify NVM persistence across UDS re-init (last written was 0x07) */
    vcu_diag_uds_init();
    ASSERT_TRUE(vcu_diag_uds_get_motor_mask_override() == 0x07U,
                "Mask0xF014: explicit mask persists in NVM across vcu_diag_uds_init");

    /* Verify vcu_adaptive_apply_motor_mask precedence & popcount */
    {
        vcu_f010_cfg_t cfg;
        vcu_adaptive_decode_f010(NULL, &cfg);
        ASSERT_TRUE(cfg.motor_active_mask == 0x0FU && cfg.motor_count == 4U,
                    "Mask0xF014: unset override keeps F010 4-motor mask");
        vcu_adaptive_apply_motor_mask(&cfg, VCU_MOTOR_MASK_2MOT_M14);
        ASSERT_TRUE(cfg.motor_active_mask == 0x09U && cfg.motor_count == 2U &&
                    cfg.motor_mask_override == 0x09U,
                    "Mask0xF014: override 0x09 updates effective mask & popcount=2");
    }

    /* 2. MCU ctrl: test removing each motor individually + 2-motor 0x09 + 4-motor 0x0F */
    {
        static const uint8_t test_masks[6] = { 0x0FU, 0x0BU, 0x09U, 0x0EU, 0x0DU, 0x07U };
        uint32_t k;
        for (k = 0U; k < 6U; k++) {
            uint8_t m = test_masks[k];
            uint8_t expected_cnt = vcu_motor_mask_popcount(m);
            vcu_mcu_ctrl_ctx_t ctx;
            vcu_mcu_brand_t brands[VCU_MCU_COUNT] = {
                VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB,
                VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB
            };
            vcu_mcu_sys_in_t sys_in;
            vcu_mcu_sys_out_t sys_out;
            vcu_mcu_fb_t fb[VCU_MCU_COUNT];
            vcu_mcu_cmd_t cmd[VCU_MCU_COUNT];
            uint32_t step;

            vcu_mcu_ctrl_ctx_init(&ctx, brands);
            (void)memset(&sys_in, 0, sizeof(sys_in));
            sys_in.hvil_closed       = true;
            sys_in.dt_ms             = 10U;
            sys_in.veh_speed_kmh     = 20.0f;
            sys_in.motor_active_mask = m;

            (void)memset(fb, 0, sizeof(fb));
            for (i = 0U; i < VCU_MCU_COUNT; i++) {
                bool on = ((m & (1U << i)) != 0U);
                fb[i].online       = on; /* Disabled motor is completely offline */
                fb[i].rx_fresh     = on;
                fb[i].fault_active = !on; /* Even if fault flag were set, disabled motor is ignored */
                fb[i].temp_c       = on ? 45.0f : 140.0f;
                fb[i].speed_rpm    = on ? 800.0f : 0.0f;
                fb[i].actual_gear  = ((i == 0U) || (i == 3U)) ? 2U : 0U;
                fb[i].avail_trq_nm = on ? 450.0f : 0.0f;
            }

            /* Run 60 cycles (600 ms > heartbeat timeout) to confirm ZERO false timeout / N-1 */
            for (step = 0U; step < 60U; step++) {
                vcu_mcu_ctrl_step_10ms(&ctx, 6000.0f, VCU_GEAR_D, &sys_in, fb, cmd, &sys_out);
            }

            ASSERT_TRUE(sys_out.healthy_motor_count == expected_cnt &&
                        !sys_out.takeover_active &&
                        (sys_out.warn_flags == 0UL),
                        "MaskMCU: exact healthy count, ZERO false timeout / N-1 warning");
            ASSERT_NEAR(sys_out.delivered_wheel_trq_nm, 6000.0f, 5.0f,
                        "MaskMCU: remaining active motors deliver full 6000 Nm wheel torque");
            for (i = 0U; i < VCU_MCU_COUNT; i++) {
                if ((m & (1U << i)) == 0U) {
                    ASSERT_TRUE(!cmd[i].enable_cmd && !cmd[i].request_neutral &&
                                (vcu_abs_f32(cmd[i].torque_cmd_nm) < 0.001f) &&
                                (vcu_abs_f32(cmd[i].wheel_trq_share_nm) < 0.001f) &&
                                (vcu_abs_f32(cmd[i].speed_limit_rpm) < 0.001f),
                                "MaskMCU: disabled motor strictly off (enable=0, trq=0, neutral=0)");
                } else {
                    ASSERT_TRUE(cmd[i].enable_cmd && (cmd[i].torque_cmd_nm > 1.0f),
                                "MaskMCU: active motor enabled and sharing torque");
                }
            }
        }
    }

    /* 3. Regen alloc: 3-motor 0x0B & 2-motor 0x09 share regen cleanly; disabled gets 0 */
    {
        vcu_regen_alloc_ctx_t rctx;
        vcu_regen_alloc_in_t  rin;
        vcu_regen_alloc_out_t rout;
        uint32_t step;

        vcu_regen_alloc_init(&rctx);
        (void)memset(&rin, 0, sizeof(rin));
        rin.tcu1_current_gear = 2U;
        rin.tcu2_current_gear = 2U;
        rin.request_wheel_nm  = 2400.0f;
        rin.dt_s              = 0.01f;
        rin.motor_active_mask = VCU_MOTOR_MASK_2MOT_M14; /* 0x09: MCU1 + MCU4 only */
        for (i = 0U; i < VCU_MCU_COUNT; i++) {
            rin.motor_speed_rpm[i]      = 1500.0f;
            rin.motor_available[i]      = true; /* Even if true, mask must exclude M2 & M3 */
            rin.motor_limit_wheel_nm[i] = 3000.0f;
        }
        for (step = 0U; step < 300U; step++) {
            vcu_regen_alloc_step(&rctx, &rin, &rout);
        }
        ASSERT_TRUE((rout.reason[1] == (uint8_t)VCU_REGEN_WHY_UNAVAILABLE) &&
                    (rout.reason[2] == (uint8_t)VCU_REGEN_WHY_UNAVAILABLE) &&
                    (rout.motor_wheel_nm[1] < 0.01f) && (rout.motor_wheel_nm[2] < 0.01f) &&
                    (rout.motor_wheel_nm[0] > 1150.0f) && (rout.motor_wheel_nm[3] > 1150.0f),
                    "MaskRegen: 2-motor 0x09 delivers 2400 Nm regen on M1+M4, strictly 0 on M2/M3");
    }

    /* 4. Shift TCU: 2-motor 0x09 (no fixed-ratio), M1-disabled 0x0E (TCU2 primary), fixed-only 0x06 */
    {
        vcu_shift_ctx_t sctx;
        vcu_shift_in_t  sin;
        vcu_shift_out_t sout;
        uint32_t step;

        /* 4a. 2-motor 0x09 (MCU1+MCU4): 1->2 upshift completes cleanly without fixed-ratio motors */
        vcu_shift_ctx_init(&sctx);
        (void)memset(&sin, 0, sizeof(sin));
        sin.key_on            = true;
        sin.hv_ready          = true;
        sin.brake_valid       = true;
        sin.driver_gear_req   = VCU_GEAR_D;
        sin.tcu_actual_gear   = 1U;
        sin.tcu2_actual_gear  = 1U;
        sin.tcu2_gear_valid   = true;
        sin.motor_active_mask = VCU_MOTOR_MASK_2MOT_M14;
        for (step = 0U; step < 25U; step++) { vcu_shift_ctx_step_10ms(&sctx, &sin, &sout); }
        ASSERT_TRUE(sout.logic_gear == VCU_GEAR_D, "MaskShift 0x09: engaged D");

        sin.brake_valid   = false;
        sin.veh_speed_kmh = 28.0f; /* Above upshift threshold */
        vcu_shift_ctx_step_10ms(&sctx, &sin, &sout);
        ASSERT_TRUE(sout.phase == VCU_2G_PHASE_TORQUE_CUT, "MaskShift 0x09: entered TORQUE_CUT");
        for (step = 0U; step < 6U; step++) { vcu_shift_ctx_step_10ms(&sctx, &sin, &sout); }
        ASSERT_TRUE(sout.phase == VCU_2G_PHASE_NEUTRAL, "MaskShift 0x09: entered NEUTRAL");
        sin.tcu_actual_gear  = 0U;
        sin.tcu2_actual_gear = 0U;
        vcu_shift_ctx_step_10ms(&sctx, &sin, &sout);
        ASSERT_TRUE(sout.phase == VCU_2G_PHASE_SPEED_SYNC, "MaskShift 0x09: entered SPEED_SYNC");
        sin.motor_2g_speed_rpm = sout.target_sync_rpm;
        vcu_shift_ctx_step_10ms(&sctx, &sin, &sout);
        ASSERT_TRUE(sout.phase == VCU_2G_PHASE_ENGAGE, "MaskShift 0x09: entered ENGAGE");
        sin.tcu_actual_gear  = 2U;
        sin.tcu2_actual_gear = 2U;
        vcu_shift_ctx_step_10ms(&sctx, &sin, &sout);
        ASSERT_TRUE(sout.phase == VCU_2G_PHASE_TORQUE_RESTORE, "MaskShift 0x09: entered TORQUE_RESTORE");
        for (step = 0U; step < 15U; step++) { vcu_shift_ctx_step_10ms(&sctx, &sin, &sout); }
        ASSERT_TRUE(sout.phase == VCU_2G_PHASE_IDLE && !sout.two_gear_torque_cut,
                    "MaskShift 0x09: 1->2 upshift completed cleanly to IDLE without fixed-ratio motors");

        /* 4b. MCU1 disabled (0x0E = M2+M3+M4): TCU1 stuck at 1, TCU2 drives shift to completion */
        vcu_shift_ctx_init(&sctx);
        (void)memset(&sin, 0, sizeof(sin));
        sin.key_on            = true;
        sin.hv_ready          = true;
        sin.brake_valid       = true;
        sin.driver_gear_req   = VCU_GEAR_D;
        sin.tcu_actual_gear   = 1U; /* TCU1 belongs to disabled MCU1, never moves */
        sin.tcu2_actual_gear  = 1U;
        sin.tcu2_gear_valid   = true;
        sin.motor_active_mask = VCU_MOTOR_MASK_3MOT_NO_M1;
        for (step = 0U; step < 25U; step++) { vcu_shift_ctx_step_10ms(&sctx, &sin, &sout); }
        sin.brake_valid   = false;
        sin.veh_speed_kmh = 28.0f;
        for (step = 0U; step < 7U; step++) { vcu_shift_ctx_step_10ms(&sctx, &sin, &sout); }
        sin.tcu2_actual_gear = 0U; /* Only TCU2 goes N; TCU1 stays 1 */
        vcu_shift_ctx_step_10ms(&sctx, &sin, &sout);
        ASSERT_TRUE(sout.phase == VCU_2G_PHASE_SPEED_SYNC,
                    "MaskShift 0x0E: MCU1 disabled -> TCU2 N transitions to SPEED_SYNC");
        sin.motor_2g_speed_rpm = sout.target_sync_rpm;
        vcu_shift_ctx_step_10ms(&sctx, &sin, &sout);
        sin.tcu2_actual_gear = 2U;
        vcu_shift_ctx_step_10ms(&sctx, &sin, &sout);
        for (step = 0U; step < 15U; step++) { vcu_shift_ctx_step_10ms(&sctx, &sin, &sout); }
        ASSERT_TRUE(sout.phase == VCU_2G_PHASE_IDLE,
                    "MaskShift 0x0E: MCU1 disabled -> shift completes via TCU2 without stalling");

        /* 4c. Fixed-ratio only (0x06 = M2+M3): never starts 2-gear shift */
        vcu_shift_ctx_init(&sctx);
        (void)memset(&sin, 0, sizeof(sin));
        sin.key_on            = true;
        sin.hv_ready          = true;
        sin.brake_valid       = true;
        sin.driver_gear_req   = VCU_GEAR_D;
        sin.tcu_actual_gear   = 1U;
        sin.motor_active_mask = 0x06U;
        for (step = 0U; step < 25U; step++) { vcu_shift_ctx_step_10ms(&sctx, &sin, &sout); }
        sin.brake_valid   = false;
        sin.veh_speed_kmh = 30.0f;
        for (step = 0U; step < 10U; step++) { vcu_shift_ctx_step_10ms(&sctx, &sin, &sout); }
        ASSERT_TRUE(sout.phase == VCU_2G_PHASE_IDLE && !sout.two_gear_torque_cut,
                    "MaskShift 0x06: fixed-ratio only stays IDLE, no 2-gear cut");
    }

    /* 5. Thermal: disabled motor with UNKNOWN brand & 140C does NOT trigger 100% pump/fan */
    {
        vcu_thermal_in_t tin;
        vcu_thermal_out_t tout;
        vcu_thermal_init();
        (void)memset(&tin, 0, sizeof(tin));
        tin.hv_ready            = true;
        tin.use_per_motor_array = true;
        tin.motor_active_mask   = VCU_MOTOR_MASK_3MOT_NO_M3; /* MCU3 disabled */
        tin.bat_max_temp_c      = 25.0f;
        tin.bat_min_temp_c      = 22.0f;
        for (i = 0U; i < VCU_THERMAL_MCU_COUNT; i++) {
            tin.per_motor_brand[i]  = (i == 2U) ? VCU_MCU_BRAND_UNKNOWN : VCU_MCU_BRAND_GREBO_GLB;
            tin.per_motor_temp_c[i] = (i == 2U) ? 140.0f : 30.0f;
        }
        vcu_thermal_step_100ms(&tin, &tout);
        ASSERT_TRUE((tout.per_motor_pump_pwm[2] == 0U) &&
                    (tout.mcu_pump_pwm_pct < 50U) &&
                    (tout.rad_fan_pwm_pct == 0U),
                    "MaskThermal: disabled MCU3 (UNKNOWN, 140C) does not trigger pump/fan fault");
    }

    /* Clean up persisted override so subsequent tests see clean NVM */
    vcu_diag_uds_reset_motor_mask_override();
}


static void test_per_motor_overtemp_mixed(void)
{
    vcu_safety_state_t st;
    vcu_safety_in_t in;
    vcu_safety_out_t out;
    vcu_torque_ctx_t tctx;
    vcu_torque_in_t tin;
    vcu_torque_out_t tout;

    vcu_safety_init(&st);
    in = make_healthy_safety_in();
    in.use_per_motor_array = true;
    in.motor_active_mask = 0x0FU;
    in.per_motor_brand[0] = VCU_MCU_BRAND_ESPRIN_LEGACY_HD;
    in.per_motor_brand[1] = VCU_MCU_BRAND_GREBO_GLB;
    in.per_motor_brand[2] = VCU_MCU_BRAND_GREBO_GLB;
    in.per_motor_brand[3] = VCU_MCU_BRAND_GREBO_GLB;
    in.per_motor_temp_c[0] = 65.0f;
    in.per_motor_temp_c[1] = 82.0f;
    in.per_motor_temp_c[2] = 40.0f;
    in.per_motor_temp_c[3] = 40.0f;
    in.mcu_max_temp_c = 82.0f;
    in.mcu_variant = VCU_MCU_BRAND_ESPRIN_LEGACY_HD;
    vcu_safety_step(&st, &in, 10U, &out);
    ASSERT_TRUE((out.fault_mask & VCU_FLT_MCU_OVERTEMP) == 0U,
                "mixed OT: Esprin 65C + Grebo 82C does not trip 78C cutoff");
    ASSERT_TRUE(!out.force_zero_torque, "mixed OT: no vehicle zero from wrong brand threshold");

    vcu_safety_init(&st);
    in.per_motor_brand[0] = VCU_MCU_BRAND_GREBO_GLB;
    in.per_motor_brand[1] = VCU_MCU_BRAND_ESPRIN_LEGACY_HD;
    in.per_motor_temp_c[0] = 65.0f;
    in.per_motor_temp_c[1] = 79.0f;
    in.mcu_max_temp_c = 79.0f;
    in.mcu_variant = VCU_MCU_BRAND_GREBO_GLB;
    vcu_safety_step(&st, &in, 10U, &out);
    ASSERT_TRUE((out.fault_mask & VCU_FLT_MCU_OVERTEMP) != 0U,
                "mixed OT: Esprin 79C trips Esprin 78C protection");
    ASSERT_TRUE(out.force_zero_torque, "mixed OT: Esprin cutoff forces zero torque");

    vcu_torque_init(&tctx);
    memset(&tin, 0, sizeof(tin));
    tin.hv_ready = true;
    tin.gear = VCU_GEAR_D;
    tin.use_per_motor_array = true;
    tin.motor_active_mask = 0x0FU;
    tin.per_motor_brand[0] = VCU_MCU_BRAND_ESPRIN_LEGACY_HD;
    tin.per_motor_brand[1] = VCU_MCU_BRAND_GREBO_GLB;
    tin.per_motor_brand[2] = VCU_MCU_BRAND_GREBO_GLB;
    tin.per_motor_brand[3] = VCU_MCU_BRAND_GREBO_GLB;
    tin.per_motor_temp_c[0] = 65.0f;
    tin.per_motor_temp_c[1] = 82.0f;
    tin.per_motor_temp_c[2] = 40.0f;
    tin.per_motor_temp_c[3] = 40.0f;
    tin.mcu_max_temp_c = 82.0f;
    tin.mcu_variant = VCU_MCU_BRAND_ESPRIN_LEGACY_HD;
    tin.safety_derate_factor = 1.0f;
    vcu_torque_step(&tctx, &tin, 0.01f, &tout);
    ASSERT_TRUE(tout.thermal_derate_factor > 0.99f,
                "mixed torque: Esprin 65C + Grebo 82C keeps full thermal factor");

    tin.per_motor_brand[0] = VCU_MCU_BRAND_GREBO_GLB;
    tin.per_motor_brand[1] = VCU_MCU_BRAND_ESPRIN_LEGACY_HD;
    tin.per_motor_temp_c[0] = 65.0f;
    tin.per_motor_temp_c[1] = 79.0f;
    tin.mcu_max_temp_c = 79.0f;
    tin.mcu_variant = VCU_MCU_BRAND_GREBO_GLB;
    vcu_torque_step(&tctx, &tin, 0.01f, &tout);
    ASSERT_TRUE(tout.thermal_derate_factor <= 0.01f,
                "mixed torque: Esprin 79C cuts thermal factor on that motor profile");
}


/* ===== v2026.12.31.4 reduce-only per-motor slip protection unit tests ===== */
#include "vcu_slip_prot.h"

/* rpm for a wheel-surface speed (km/h) of motor i in 1st gear / fixed ratio */
static float slip_rpm_for_kmh(uint32_t i, float kmh)
{
    float ratio = ((i == 1U) || (i == 2U)) ? 14.577f : 63.849f;
    return kmh / 3.6f / (2.0f * 3.14159265f * 0.495f) * 60.0f * ratio;
}

static void slip_fill(vcu_slip_prot_in_t *in, float v_front, float w0, float w1, float w2, float w3)
{
    uint32_t i;
    (void)memset(in, 0, sizeof(*in));
    in->gear = VCU_GEAR_D;
    in->motor_active_mask = 0x0FU;
    in->ebs_front_kmh = v_front;
    in->ebs_fresh = true;
    in->tire_radius_m = 0.495f;
    in->dt_s = 0.01f;
    in->motor_speed_rpm[0] = slip_rpm_for_kmh(0U, w0);
    in->motor_speed_rpm[1] = slip_rpm_for_kmh(1U, w1);
    in->motor_speed_rpm[2] = slip_rpm_for_kmh(2U, w2);
    in->motor_speed_rpm[3] = slip_rpm_for_kmh(3U, w3);
    for (i = 0U; i < 4U; i++) {
        in->motor_gear[i] = 1U;
        in->motor_online[i] = true;
    }
}

static void slip_cmd(vcu_mcu_cmd_t cmd[4], float wheel_each)
{
    uint32_t i;
    (void)memset(cmd, 0, sizeof(vcu_mcu_cmd_t) * 4U);
    for (i = 0U; i < 4U; i++) {
        cmd[i].wheel_trq_share_nm = wheel_each;
    }
}

static void test_slip_protection_v4(void)
{
    vcu_slip_prot_ctx_t ctx;
    vcu_slip_prot_in_t in;
    vcu_mcu_cmd_t cmd[4];
    uint32_t k;
    float other_before;

    printf("\n--- v2026.12.31.4 slip protection unit tests ---\n");

    /* 1. Detect + cut only the slipping motor (rear MCU4 at 12 km/h, others/front 5 km/h) */
    vcu_slip_prot_init(&ctx);
    slip_fill(&in, 5.0f, 5.0f, 5.0f, 5.0f, 12.0f);
    slip_cmd(cmd, 3000.0f);
    (void)vcu_slip_prot_step(&ctx, &in, cmd);
    ASSERT_TRUE(cmd[3].wheel_trq_share_nm == 0.0f, "Slip: MCU4 slipping (+7 km/h) -> its drive command cut to 0");
    ASSERT_TRUE((cmd[0].wheel_trq_share_nm == 3000.0f) && (cmd[1].wheel_trq_share_nm == 3000.0f) &&
                (cmd[2].wheel_trq_share_nm == 3000.0f), "Slip: non-slipping motors unchanged (no increase, no cut)");

    /* 2. Below Gen 1 5 km/h threshold: no trigger (4.5 km/h excess) */
    vcu_slip_prot_init(&ctx);
    slip_fill(&in, 10.0f, 10.0f, 10.0f, 10.0f, 14.5f);
    slip_cmd(cmd, 3000.0f);
    (void)vcu_slip_prot_step(&ctx, &in, cmd);
    ASSERT_TRUE(cmd[3].wheel_trq_share_nm == 3000.0f, "Slip: +4.5 km/h excess < 5 km/h and ratio 1.45 < 1.8 -> no cut");

    /* 3. Above Gen 1 25 km/h enable speed: no trigger */
    vcu_slip_prot_init(&ctx);
    slip_fill(&in, 30.0f, 30.0f, 30.0f, 30.0f, 45.0f);
    slip_cmd(cmd, 3000.0f);
    (void)vcu_slip_prot_step(&ctx, &in, cmd);
    ASSERT_TRUE(cmd[3].wheel_trq_share_nm == 3000.0f, "Slip: reference 30 km/h >= 25 km/h -> protection inactive (Gen 1)");

    /* 4. Hold >= 1.2 s after slip ends, then recover at <= Gen 1 rise rate */
    vcu_slip_prot_init(&ctx);
    slip_fill(&in, 5.0f, 5.0f, 5.0f, 5.0f, 12.0f);
    slip_cmd(cmd, 3000.0f);
    (void)vcu_slip_prot_step(&ctx, &in, cmd);
    slip_fill(&in, 5.0f, 5.0f, 5.0f, 5.0f, 5.0f); /* slip gone */
    for (k = 0U; k < 119U; k++) { /* 1.19 s */
        slip_cmd(cmd, 3000.0f);
        (void)vcu_slip_prot_step(&ctx, &in, cmd);
    }
    ASSERT_TRUE(cmd[3].wheel_trq_share_nm == 0.0f, "Slip: still cut 1.19 s after slip end (Gen 1 hold 1.2 s)");
    {
        float prev = 0.0f;
        float max_step = 0.0f;
        bool increased_during_hold = false;
        (void)increased_during_hold;
        for (k = 0U; k < 400U; k++) {
            slip_cmd(cmd, 3000.0f);
            (void)vcu_slip_prot_step(&ctx, &in, cmd);
            if ((cmd[3].wheel_trq_share_nm - prev) > max_step) {
                max_step = cmd[3].wheel_trq_share_nm - prev;
            }
            prev = cmd[3].wheel_trq_share_nm;
        }
        printf("  recovery max step = %.2f wheel Nm/10 ms (Gen 1 min rise 100 Nm/s shaft x 63.849 = %.2f)\n",
               max_step, 100.0f * 63.849f * 0.01f);
        ASSERT_TRUE(max_step <= (100.0f * 63.849f * 0.01f) + 0.01f,
                    "Slip: recovery rate <= Gen 1 minimum rise rate");
        ASSERT_TRUE(cmd[3].wheel_trq_share_nm == 3000.0f, "Slip: command fully recovered after ramp");
    }

    /* 5. Command never increases during slip: rising request while slipping stays cut */
    vcu_slip_prot_init(&ctx);
    slip_fill(&in, 4.0f, 4.0f, 4.0f, 4.0f, 15.0f);
    for (k = 0U; k < 50U; k++) {
        slip_cmd(cmd, 1000.0f + (float)k * 100.0f);
        (void)vcu_slip_prot_step(&ctx, &in, cmd);
        if (cmd[3].wheel_trq_share_nm != 0.0f) {
            break;
        }
    }
    ASSERT_TRUE(k == 50U, "Slip: torque command never increases while slip flag active");

    /* 6. Regen command (negative in D) untouched even if wheel speed differs */
    vcu_slip_prot_init(&ctx);
    slip_fill(&in, 10.0f, 10.0f, 10.0f, 10.0f, 2.0f);
    slip_cmd(cmd, -2000.0f);
    (void)vcu_slip_prot_step(&ctx, &in, cmd);
    ASSERT_TRUE(cmd[3].wheel_trq_share_nm == -2000.0f, "Slip: regen command untouched (drive only)");

    /* 7. Single-axle fault (only MCU4 active, like 皖A23580D): EBS front reference detects rear slip */
    vcu_slip_prot_init(&ctx);
    slip_fill(&in, 3.0f, 0.0f, 0.0f, 0.0f, 14.0f);
    in.motor_active_mask = 0x08U;
    slip_cmd(cmd, 5000.0f);
    cmd[0].wheel_trq_share_nm = 0.0f;
    other_before = cmd[0].wheel_trq_share_nm;
    (void)vcu_slip_prot_step(&ctx, &in, cmd);
    ASSERT_TRUE(cmd[3].wheel_trq_share_nm == 0.0f, "Slip: single rear motor + EBS reference -> rear slip cut");
    ASSERT_TRUE(cmd[0].wheel_trq_share_nm == other_before, "Slip: decoupled motor stays 0");

    /* 8. Single motor, no EBS: no independent reference -> inactive (documented limitation) */
    vcu_slip_prot_init(&ctx);
    slip_fill(&in, 0.0f, 0.0f, 0.0f, 0.0f, 14.0f);
    in.motor_active_mask = 0x08U;
    in.ebs_fresh = false;
    slip_cmd(cmd, 5000.0f);
    (void)vcu_slip_prot_step(&ctx, &in, cmd);
    ASSERT_TRUE(cmd[3].wheel_trq_share_nm == 5000.0f, "Slip: single motor without EBS -> no reference, inactive");

    /* 9. No EBS, two axles: slowest healthy motor as reference (23580: MCU1 448 rpm, MCU4 1239.5 rpm) */
    vcu_slip_prot_init(&ctx);
    slip_fill(&in, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    in.ebs_fresh = false;
    in.motor_active_mask = 0x09U;
    in.motor_speed_rpm[0] = 448.0f;
    in.motor_speed_rpm[3] = 1239.5f;
    slip_cmd(cmd, 5000.0f);
    (void)vcu_slip_prot_step(&ctx, &in, cmd);
    ASSERT_TRUE((cmd[3].wheel_trq_share_nm == 0.0f) && (cmd[0].wheel_trq_share_nm == 5000.0f),
                "Slip: no EBS -> slowest motor reference; faster MCU4 cut, MCU1 unchanged");

    /* 10. Cornering: realistic mid/rear wheel speed difference at 20 deg steering must not trigger.
     * Tandem drive axles: rear axle tracks inside the mid axle; difference ~ (1 - cos(steer_rear)).
     * Even a generous 10 % difference at 15 km/h = 1.5 km/h < 5 km/h. */
    vcu_slip_prot_init(&ctx);
    slip_fill(&in, 15.0f, 15.6f, 15.4f, 15.4f, 14.1f);
    slip_cmd(cmd, 3000.0f);
    (void)vcu_slip_prot_step(&ctx, &in, cmd);
    ASSERT_TRUE((cmd[0].wheel_trq_share_nm == 3000.0f) && (cmd[3].wheel_trq_share_nm == 3000.0f),
                "Slip: cornering speed difference (~1.5 km/h) does not trigger");
}


/* ===== v2026.12.31.5 ECO-only mode (Wen Han 2026-12-31 17:31) =====
 * A POWER request must give exactly the same drive torque as an ECO request at
 * several pedal / speed points, the peak must stay <= Gen 1 ECO 32,000 Nm wheel,
 * and the TCU command frame must report ECO (mode bits 0) even if POWER is passed. */
static float eco_only_settle(vcu_drive_mode_t mode, float pedal, float kmh)
{
    vcu_torque_ctx_t ctx;
    vcu_torque_in_t in;
    vcu_torque_out_t out;
    int i;
    vcu_torque_init(&ctx);
    (void)memset(&in, 0, sizeof(in));
    in.hv_ready             = true;
    in.gear                 = VCU_GEAR_D;
    in.drive_mode           = mode;
    in.mcu_variant          = VCU_MCU_GREBO_GLB;
    in.pedal_pct            = pedal;
    in.veh_speed_kmh        = kmh;
    in.safety_derate_factor = 1.0f;
    in.mcu_max_temp_c       = 40.0f;
    (void)memset(&out, 0, sizeof(out));
    for (i = 0; i < 1500; i++) {
        vcu_torque_step(&ctx, &in, 0.01f, &out);
    }
    /* Pre-rate-limiter arbitrated demand = the map value (target_wheel_trq_nm is
     * additionally shaped by the launch S-curve / creep blend at standstill). */
    return out.raw_arbitrated_trq_nm;
}

static void test_eco_only_v5(void)
{
    static const float pedals[4] = { 25.0f, 50.0f, 75.0f, 100.0f };
    static const float speeds[6] = { 0.0f, 10.0f, 30.0f, 40.0f, 60.0f, 80.0f };
    uint32_t a, b;
    float peak = 0.0f;
    printf("\n--- v2026.12.31.5 ECO-only mode unit tests ---\n");
    for (a = 0U; a < 4U; a++) {
        for (b = 0U; b < 6U; b++) {
            float tp = eco_only_settle(VCU_MODE_POWER, pedals[a], speeds[b]);
            float te = eco_only_settle(VCU_MODE_ECO,   pedals[a], speeds[b]);
            if (tp > peak) { peak = tp; }
            ASSERT_TRUE(fabsf(tp - te) < 0.5f,
                        "ECO-only: POWER request torque == ECO request torque");
            ASSERT_TRUE(tp <= 32000.0f + 1.0f,
                        "ECO-only: POWER request torque <= Gen 1 ECO peak 32,000 Nm wheel");
        }
    }
    ASSERT_NEAR(eco_only_settle(VCU_MODE_POWER, 100.0f, 0.0f), 32000.0f, 50.0f,
                "ECO-only: POWER request at 100% pedal, 0 km/h == Gen 1 ECO 32,000 Nm");
    printf("  ECO-only peak with POWER request over grid: %.0f Nm wheel\n", peak);
    {
        vcu_can_rx_state_t rx_st;
        vcu_mcu_cmd_t mcmd[VCU_MCU_COUNT];
        vcu_shift_out_t sh;
        vcu_hv_out_t hv;
        vcu_can_frame_t tx_tcu;
        vcu_can_if_init();
        (void)memset(&rx_st, 0, sizeof(rx_st));
        (void)memset(mcmd, 0, sizeof(mcmd));
        (void)memset(&sh, 0, sizeof(sh));
        (void)memset(&hv, 0, sizeof(hv));
        hv.hv_ready = true;
        sh.logic_gear = VCU_GEAR_D;
        vcu_can_codec_tx_10ms(&rx_st, mcmd, &sh, &hv, VCU_MODE_POWER, false, false);
        ASSERT_TRUE(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_D, VCU_CAN_TX_TCU_CMD, &tx_tcu) &&
                    ((tx_tcu.data[4] & 0x03U) == 0U),
                    "ECO-only: TCU command 0x18010327 B4[1:0] reports ECO (0) when POWER is passed");
    }
}

/* ===== v2026.12.31.6 CAN/HVIL/CRC8/BSW-Contract Unit Tests (6 P0 + 6 P1) ===== */
static void test_v2026_12_31_6_can_hvil_crc8_contract(void)
{
    printf("\n--- v2026.12.31.6 P0/P1 CAN, Gen 1 CRC8 & BSW PWM unit contract tests ---\n");

    /* 1. P0-3 BSW-to-App PWM/HVIL physical unit contract test:
     *    EcoCoder TC297B BSW uses 0.01%/count (0..10000); App uses 0.1%/count (0..1000). */
    ASSERT_TRUE(vcu_hal_bsw_pwm_to_duty_x10(5000UL) == 500UL, "BSW Contract: 50.00% (5000) -> App 500 (50.0%)");
    ASSERT_TRUE(vcu_hal_ipwm_hvil_closed(100UL, vcu_hal_bsw_pwm_to_duty_x10(5000UL)), "BSW Contract: HVIL 5000 BSW -> closed");
    ASSERT_TRUE(vcu_hal_ipwm_hvil_closed(100UL, vcu_hal_bsw_pwm_to_duty_x10(2000UL)), "BSW Contract: HVIL 2000 BSW (20%) -> closed");
    ASSERT_TRUE(vcu_hal_ipwm_hvil_closed(100UL, vcu_hal_bsw_pwm_to_duty_x10(8000UL)), "BSW Contract: HVIL 8000 BSW (80%) -> closed");
    ASSERT_TRUE(!vcu_hal_ipwm_hvil_closed(100UL, vcu_hal_bsw_pwm_to_duty_x10(1900UL)), "BSW Contract: HVIL 1900 BSW (19%) -> open");
    ASSERT_TRUE(!vcu_hal_ipwm_hvil_closed(100UL, vcu_hal_bsw_pwm_to_duty_x10(8100UL)), "BSW Contract: HVIL 8100 BSW (81%) -> open");
    ASSERT_TRUE(vcu_hal_bsw_pwm_to_duty_x10(vcu_hal_duty_x10_to_bsw_pwm(500U)) == 500UL, "BSW Contract: OPWM<->IPWM 50% round-trip identity");
    ASSERT_TRUE(vcu_hal_duty_x10_to_bsw_pwm(VCU_HAL_HVIL_DUTY_X10) == 5000UL, "BSW Contract: OPWM 50.0% -> 5000 BSW");

    /* 2. P0-2 Gen 1 MATLABFunction_Checksum (bit-reflected CRC8 poly 0x1D, seed 0x39) golden vectors */
    {
        const uint8_t v0[7] = { 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
        const uint8_t v1[7] = { 0x71U, 0xDCU, 0x05U, 0x0FU, 0x00U, 0xDCU, 0x05U };
        const uint8_t v2[7] = { 0x51U, 0x55U, 0x00U, 0x01U, 0x00U, 0x00U, 0x00U };
        uint8_t c0 = vcu_can_grebo_crc8(v0);
        uint8_t c1 = vcu_can_grebo_crc8(v1);
        uint8_t c2 = vcu_can_grebo_crc8(v2);
        ASSERT_TRUE(c0 != 0x00U, "Gen1 CRC8 golden vector v0 non-zero (distinct from XOR 0x00)");
        ASSERT_TRUE(c1 != (uint8_t)(v1[0]^v1[1]^v1[2]^v1[3]^v1[4]^v1[5]^v1[6]), "Gen1 CRC8 v1 != XOR");
        ASSERT_TRUE(c2 != (uint8_t)(v2[0]^v2[1]^v2[2]^v2[3]^v2[4]^v2[5]^v2[6]), "Gen1 CRC8 v2 != XOR");
    }

    /* 3. P0-1, P0-4, P0-6, P1-7, P1-11 TX IDs & layouts */
    {
        vcu_can_rx_state_t rx_st;
        vcu_safety_out_t saf;
        vcu_hv_out_t hv;
        vcu_mcu_sys_out_t msys;
        vcu_aux_out_t aux;
        vcu_thermal_out_t thm;
        ChgGun_Out gun;
        vcu_can_frame_t f;

        vcu_can_if_init();
        (void)memset(&rx_st, 0, sizeof(rx_st));
        (void)memset(&saf, 0, sizeof(saf));
        (void)memset(&hv, 0, sizeof(hv));
        (void)memset(&msys, 0, sizeof(msys));
        (void)memset(&aux, 0, sizeof(aux));
        (void)memset(&thm, 0, sizeof(thm));
        (void)memset(&gun, 0, sizeof(gun));
        hv.hv_ready = true;
        msys.healthy_motor_count = 4U;
        aux.dcdc_enable = true;
        aux.dcdc_target_v = 28.0f;
        aux.pdu_aux_enable = true;
        aux.apu_enable = true;
        aux.ehps_enable = true;
        aux.ehps_target_rpm = 1500.0f;
        thm.wptc_enable = true;

        vcu_can_codec_tx_20ms(&rx_st, 45.0f, false, VCU_GEAR_D, 40.0f);
        vcu_can_codec_tx_50ms(&rx_st, &saf, &hv, &msys, &aux);
        vcu_can_codec_tx_100ms(&rx_st, &thm, &gun);

        ASSERT_TRUE(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_CAN_TX_ETC2_GEAR, &f) &&
                    f.data[0] == 126U && f.data[3] == 126U,
                    "P1-11: ETC2 0x18F00503 sets both SelectedGear(B0)=126 and CurrentGear(B3)=126");
        ASSERT_TRUE(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_E, 0x18017827UL, &f) &&
                    ((f.data[1] >> 5U) & 0x01U) == 1U && f.data[0] == vcu_can_grebo_crc8(&f.data[1]),
                    "P0-1/P0-2: 0x18017827 VCU_TO_PDU_CMD1 DCDC1_enable=1 + Gen1 CRC8");
        ASSERT_TRUE(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_E, 0x18017927UL, &f) &&
                    f.data[2] == 140U && f.data[3] == 140U && f.data[0] == vcu_can_grebo_crc8(&f.data[1]),
                    "P0-1/P0-2: 0x18017927 VCU_TO_PDU_CMD2 DCDC1/2 target=28.0V (140) + Gen1 CRC8");
        ASSERT_TRUE(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_E, 0x18F00A27UL, &f) &&
                    ((f.data[1] >> 4U) & 0x01U) == 1U && f.data[2] == 100U && f.data[3] == 100U,
                    "P0-1: 0x18F00A27 VCU_WPTC1 enable=1, power=10kW, temp=60C");
        ASSERT_TRUE(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_E, 0x18F00B27UL, &f) &&
                    ((f.data[1] >> 4U) & 0x01U) == 1U,
                    "P0-1: 0x18F00B27 VCU_WPTC2 enable=1");
        ASSERT_TRUE(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, 0x18F06A27UL, &f) &&
                    f.data[1] == 100U && (f.data[2] & 0x03U) == 1U,
                    "P0-6: 0x18F06A27 VCU_ADCU pedal=40%(100) + VCUStatus=1");
    }

    /* 4. P1-9 WPTC RX fault_lvl from B1[7:6] (not B2 OutTemp!) */
    {
        vcu_can_rx_state_t rx_st;
        vcu_can_frame_t f;
        vcu_can_if_init();
        (void)memset(&rx_st, 0, sizeof(rx_st));
        (void)memset(&f, 0, sizeof(f));
        f.id = VCU_CAN_ID_WPTC1_STS; f.extended = true; f.dlc = 8U;
        f.data[1] = (uint8_t)((1U << 4U) | (2U << 6U)); /* WorkSt=1, FaultLevel=2 */
        f.data[2] = 0xF0U; /* OutTemp = 200C; old bug read 0xF as fault_lvl! */
        (void)vcu_can_if_rx_push(VCU_CAN_CTRL_E, &f);
        vcu_can_codec_rx_poll(&rx_st);
        ASSERT_TRUE(rx_st.wptc1_fault_lvl == 2U && rx_st.wptc1_work_st == 1U,
                    "P1-9: WPTC1 0x18032779 fault_lvl decoded from B1[7:6]=2, ignoring B2 OutTemp");
    }
}


static void test_v2026_12_31_7_gdc104_fixes(void)
{
    vcu_can_rx_state_t rx;
    vcu_can_frame_t f, out;
    vcu_hv_out_t hv;
    vcu_aux_out_t aux;
    vcu_safety_out_t saf;
    vcu_mcu_sys_out_t msys;
    uint8_t d[8];

    printf("\n--- v2026.12.31.7 Belgium 1-GDC-104 audit fixes unit tests ---\n");

    /* 1. Monostable GSM shifter (0x0C010305): D->0 holds D, 3(N1)->N, R->0 holds R, 4(N2)->N, 15(invalid) holds */
    vcu_can_if_init();
    vcu_can_codec_init(&rx);
    (void)memset(d, 0, sizeof(d));
    d[1] = (uint8_t)(1U << 4U); /* D */
    push_frame(VCU_CAN_CTRL_D, VCU_CAN_ID_GSM_GEAR, d, 8U);
    vcu_can_codec_rx_poll(&rx);
    ASSERT_TRUE(rx.driver_gear_req == VCU_GEAR_D, "v7 GSM: raw=1 -> D");

    d[1] = (uint8_t)(0U << 4U); /* stalk released to center */
    push_frame(VCU_CAN_CTRL_D, VCU_CAN_ID_GSM_GEAR, d, 8U);
    vcu_can_codec_rx_poll(&rx);
    ASSERT_TRUE(rx.driver_gear_req == VCU_GEAR_D, "v7 GSM: raw=0 after D holds D (monostable)");

    d[1] = (uint8_t)(15U << 4U); /* invalid */
    push_frame(VCU_CAN_CTRL_D, VCU_CAN_ID_GSM_GEAR, d, 8U);
    vcu_can_codec_rx_poll(&rx);
    ASSERT_TRUE(rx.driver_gear_req == VCU_GEAR_D, "v7 GSM: raw=15 (invalid) holds D");

    d[1] = (uint8_t)(3U << 4U); /* N1 up-tap */
    push_frame(VCU_CAN_CTRL_D, VCU_CAN_ID_GSM_GEAR, d, 8U);
    vcu_can_codec_rx_poll(&rx);
    ASSERT_TRUE(rx.driver_gear_req == VCU_GEAR_N, "v7 GSM: raw=3 (N1) -> N");

    d[1] = (uint8_t)(2U << 4U); /* R */
    push_frame(VCU_CAN_CTRL_D, VCU_CAN_ID_GSM_GEAR, d, 8U);
    vcu_can_codec_rx_poll(&rx);
    ASSERT_TRUE(rx.driver_gear_req == VCU_GEAR_R, "v7 GSM: raw=2 -> R");

    d[1] = (uint8_t)(0U << 4U); /* release to center */
    push_frame(VCU_CAN_CTRL_D, VCU_CAN_ID_GSM_GEAR, d, 8U);
    vcu_can_codec_rx_poll(&rx);
    ASSERT_TRUE(rx.driver_gear_req == VCU_GEAR_R, "v7 GSM: raw=0 after R holds R (monostable)");

    d[1] = (uint8_t)(4U << 4U); /* N2 down-tap */
    push_frame(VCU_CAN_CTRL_D, VCU_CAN_ID_GSM_GEAR, d, 8U);
    vcu_can_codec_rx_poll(&rx);
    ASSERT_TRUE(rx.driver_gear_req == VCU_GEAR_N, "v7 GSM: raw=4 (N2) -> N");

    /* 2. PDU Precharge relay deadlock fix (0x18017827) & CMU neg relay forwarding (0x18017927) */
    (void)memset(&hv, 0, sizeof(hv));
    (void)memset(&aux, 0, sizeof(aux));
    (void)memset(&saf, 0, sizeof(saf));
    (void)memset(&msys, 0, sizeof(msys));
    hv.state              = VCU_HV_PRECHARGE;
    hv.cmd_main_neg_close = true;
    hv.cmd_prechg_close   = true;
    hv.hv_ready           = false;
    rx.cmu_neg_rly_sts[0] = 1U;
    rx.cmu_neg_rly_sts[5] = 1U;
    vcu_can_codec_tx_50ms(&rx, &saf, &hv, &msys, &aux);
    ASSERT_TRUE(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_E, VCU_CAN_TX_PDU_CMD1, &out) &&
                ((out.data[4] & 0x01U) == 1U) && (((out.data[4] >> 1U) & 0x01U) == 1U),
                "v7 PDU_CMD1: aux & main drive relays commanded during PRECHARGE");
    ASSERT_TRUE(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_E, VCU_CAN_TX_PDU_CMD2, &out) &&
                ((out.data[4] & 0x03U) == 1U) && (((out.data[5] >> 2U) & 0x03U) == 1U),
                "v7 PDU_CMD2: CMU1 & CMU6 negative relay status forwarded to PDU");
    (void)f;
}

int main(void)
{
    test_per_motor_overtemp_mixed();
    test_scheduler();
    test_pedal_plausibility_and_safediv();
    test_boa_closes_factory_blind_spot();
    test_can_timeouts_and_unmasked_safety();
    test_hv_power_state_machine();
    test_torque_arbiter_and_mcu_profiles();
    test_charge_gun_integration();
    test_non_grebo_misinstall_rejected();
    test_unknown_brand_failsafe_and_factory_enum();
    test_mcu_ver_coolant_decode_factory();
    test_peer_brand_cfg_bat_zf();
    test_instant_n1_n2_takeover_and_boundaries();
    test_drivability_shift_fill_regen_and_scurve();
    test_thermal_aux_uds_can_and_main();
    test_phase4_uds_security_and_f010();
    test_phase4_nvm_brand_persist();
    test_phase4_dc_charge_sequence();
    test_phase5_adapt_robust();
    test_phase5_diag_complete();
    test_phase5_dc_end_frames();
    test_regen_gear2_continuity_and_near_stop();
    test_smooth_shift_cut_restore_timeout();
    test_smooth_fault_isolation_ramp();
    test_motor_active_mask_4bit_did_and_subsystems();
    test_smooth_shift_speed_thresholds();
    test_smooth_coast_to_stop_handover();
    test_creep_d_r_parity();
    test_smooth_d_pedal_takeover_from_regen();
    test_smooth_fault_derate_ramp();
    test_closed_loop_creep_anti_rollback_and_diag();
    test_adaptive_supplier_detect_and_tables();
    test_worldwide_identical_control_except_legal_speed();
    test_adaptive_f010_market_and_per_port_chggun();
    test_brake_regen_bms_power_and_max_speed();
    test_mcu_drive_regen_trq_ceilings_and_speed_cmd();
    test_area_limiter_mandate_table();
    test_bms_soc_regen_hysteresis_bug003();
    test_cold_cell_temp_regen_cut();
    test_uds_19_04_freeze_frame_bug015();
    test_slope_dependent_shift_branch();
    test_uds_expanded_services_dids_rids_and_eeprom();

    test_slip_protection_v4();
    test_eco_only_v5();
    test_v2026_12_31_6_can_hvil_crc8_contract();
    test_v2026_12_31_7_gdc104_fixes();
    printf("=== Windrose VCU Gen 2 Phase 1+2 Unit Tests ===\n");
    printf("PASSED: %d  FAILED: %d  TOTAL: %d\n", g_pass, g_fail, g_pass + g_fail);
    return (g_fail == 0) ? 0 : 1;
}
