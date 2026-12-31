/**
 * @file    test_safety_monitor.c
 * @brief   Unit tests for Independent EGAS Level 2 Torque Safety Monitor (vcu_safety_monitor.c)
 * @details Verifies REQ-SAFE-001, REQ-SAFE-002, REQ-SAFE-003, REQ-SAFE-004:
 *          normal driving pass-through, dual-channel pedal plausibility & debounce,
 *          unconditional brake-override, speed/gear/HV/NaN physical envelopes,
 *          and single-motor fault derating + 1-cycle (10 ms) zero-torque cut.
 */
#include "vcu_safety_monitor.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, msg) do {     if (cond) { g_pass++; }     else { g_fail++; printf("[FAIL] %s (line %d)\n", (msg), __LINE__); } } while (0)

static vcu_l2_mon_in_t make_nominal_drive_in(void)
{
    vcu_l2_mon_in_t in;
    uint32_t i;
    (void)memset(&in, 0, sizeof(in));
    in.l1_drive_trq_nm         = 12000.0f;
    in.l1_regen_trq_nm         = 0.0f;
    in.pedal_dual_ch_valid     = true;
    in.pedal_ch1_pct           = 45.0f;
    in.pedal_ch2_pct           = 45.5f;
    in.pedal_pct               = 45.0f;
    in.brake_sw_active         = false;
    in.brake_pedal_pct         = 0.0f;
    in.logic_gear              = VCU_GEAR_D;
    in.veh_speed_kmh           = 40.0f;
    in.max_speed_limit_kmh     = 89.0f;
    in.hv_ready                = true;
    in.hvil_closed             = true;
    in.chg_gun_connected       = false;
    in.motor_status_valid      = true;
    in.motor_active_mask       = 0x0FU;
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        in.motor_online[i] = true;
        in.motor_fault[i]  = false;
    }
    in.cut_on_derate_violation = true;
    in.dt_ms                   = 10U;
    return in;
}

/* [REQ-SAFE-001] [REQ-SAFE-002] [REQ-SAFE-003] [REQ-SAFE-004] */
static void test_normal_drive_passthrough(void)
{
    vcu_l2_mon_ctx_t ctx;
    vcu_l2_mon_in_t  in = make_nominal_drive_in();
    vcu_l2_mon_out_t out;
    vcu_l2_mon_init(&ctx);
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(!out.l2_fault_active && !out.force_zero_torque, "Nominal drive: no L2 fault");
    CHECK(fabsf(out.safe_drive_trq_nm - 12000.0f) < 0.01f, "Nominal drive: L1 torque passed unmodified");
    CHECK(out.healthy_motor_count == 4U && out.active_motor_count == 4U, "Nominal drive: 4/4 healthy motors");
}

/* [REQ-SAFE-001] */
static void test_pedal_plausibility(void)
{
    vcu_l2_mon_ctx_t ctx;
    vcu_l2_mon_in_t  in = make_nominal_drive_in();
    vcu_l2_mon_out_t out;

    /* Short-to-ground -> immediate 1-cycle zero cut */
    vcu_l2_mon_init(&ctx);
    in.pedal_ch1_pct = -10.0f;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(out.force_zero_torque && (out.safe_drive_trq_nm == 0.0f), "Pedal short-to-ground -> 0 Nm in 10 ms");
    CHECK((out.violation_mask & VCU_L2_VIOL_PEDAL_PLAUS) != 0U, "Pedal short-to-ground sets PEDAL_PLAUS");

    /* Short-to-supply -> immediate 1-cycle zero cut */
    vcu_l2_mon_init(&ctx);
    in = make_nominal_drive_in();
    in.pedal_ch2_pct = 115.0f;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(out.force_zero_torque && (out.safe_drive_trq_nm == 0.0f), "Pedal short-to-supply -> 0 Nm in 10 ms");

    /* Cross-channel mismatch > 12% debounces at 30 ms (3 cycles) */
    vcu_l2_mon_init(&ctx);
    in = make_nominal_drive_in();
    in.pedal_ch1_pct = 50.0f;
    in.pedal_ch2_pct = 30.0f;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(!out.force_zero_torque, "Pedal mismatch 10 ms: still debouncing");
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(!out.force_zero_torque, "Pedal mismatch 20 ms: still debouncing");
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(out.force_zero_torque && (out.safe_drive_trq_nm == 0.0f), "Pedal mismatch 30 ms: L2 cuts to 0 Nm");
    CHECK((out.violation_mask & VCU_L2_VIOL_PEDAL_PLAUS) != 0U, "Pedal mismatch sets PEDAL_PLAUS");
}

/* [REQ-SAFE-002] */
static void test_brake_override(void)
{
    vcu_l2_mon_ctx_t ctx;
    vcu_l2_mon_in_t  in = make_nominal_drive_in();
    vcu_l2_mon_out_t out;

    /* Brake switch + accelerator -> immediate zero cut */
    vcu_l2_mon_init(&ctx);
    in.brake_sw_active = true;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(out.force_zero_torque && (out.safe_drive_trq_nm == 0.0f), "BOA switch + pedal -> 0 Nm in 10 ms");
    CHECK((out.violation_mask & VCU_L2_VIOL_BRAKE_OVERRIDE) != 0U, "BOA sets BRAKE_OVERRIDE");

    /* Analog EBS brake >= 5% at 20 km/h with pedal 0% -> immediate zero cut */
    vcu_l2_mon_init(&ctx);
    in = make_nominal_drive_in();
    in.pedal_pct = 0.0f;
    in.pedal_ch1_pct = 0.0f;
    in.pedal_ch2_pct = 0.0f;
    in.brake_pedal_pct = 15.0f;
    in.veh_speed_kmh = 20.0f;
    in.l1_drive_trq_nm = 500.0f;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(out.force_zero_torque && (out.safe_drive_trq_nm == 0.0f), "BOA analog brake at 20 km/h -> 0 Nm");

    /* Low-speed (<5 km/h) hill-hold creep handover with pedal released is allowed up to cap */
    vcu_l2_mon_init(&ctx);
    in.veh_speed_kmh = 1.0f;
    in.l1_drive_trq_nm = 2000.0f;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(!out.force_zero_torque && (fabsf(out.safe_drive_trq_nm - 2000.0f) < 0.01f),
          "Low-speed hill-hold creep handover allowed");
}

/* [REQ-SAFE-003] */
static void test_physical_envelopes(void)
{
    vcu_l2_mon_ctx_t ctx;
    vcu_l2_mon_in_t  in;
    vcu_l2_mon_out_t out;

    /* Gear N with non-zero drive torque -> 0 Nm */
    vcu_l2_mon_init(&ctx);
    in = make_nominal_drive_in();
    in.logic_gear = VCU_GEAR_N;
    in.l1_drive_trq_nm = 100.0f;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(out.force_zero_torque && ((out.violation_mask & VCU_L2_VIOL_GEAR_N_TRQ) != 0U),
          "Neutral non-zero torque -> 0 Nm");

    /* Gear R overspeed (> 13 km/h) -> 0 Nm */
    vcu_l2_mon_init(&ctx);
    in = make_nominal_drive_in();
    in.logic_gear = VCU_GEAR_R;
    in.veh_speed_kmh = 16.0f;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(out.force_zero_torque && ((out.violation_mask & VCU_L2_VIOL_SPEED_ENV) != 0U),
          "Reverse overspeed -> 0 Nm");

    /* Gear D overspeed (> Vmax + 5 km/h) -> 0 Nm */
    vcu_l2_mon_init(&ctx);
    in = make_nominal_drive_in();
    in.veh_speed_kmh = 98.0f;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(out.force_zero_torque && ((out.violation_mask & VCU_L2_VIOL_SPEED_ENV) != 0U),
          "Forward overspeed -> 0 Nm");

    /* Runaway physical torque (> 36,000 Nm wheel) -> 0 Nm */
    vcu_l2_mon_init(&ctx);
    in = make_nominal_drive_in();
    in.l1_drive_trq_nm = 45000.0f;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(out.force_zero_torque && ((out.violation_mask & VCU_L2_VIOL_TRQ_ENV) != 0U),
          "Runaway wheel torque > 36000 Nm -> 0 Nm");

    /* NaN injection -> 0 Nm */
    vcu_l2_mon_init(&ctx);
    in = make_nominal_drive_in();
    in.l1_drive_trq_nm = NAN;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(out.force_zero_torque && ((out.violation_mask & VCU_L2_VIOL_NAN_INF) != 0U),
          "NaN torque injection -> 0 Nm");

    /* HVIL open / charge gun connected -> 0 Nm */
    vcu_l2_mon_init(&ctx);
    in = make_nominal_drive_in();
    in.hvil_closed = false;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(out.force_zero_torque && ((out.violation_mask & VCU_L2_VIOL_HV_INTERLOCK) != 0U),
          "HVIL open -> 0 Nm");

    vcu_l2_mon_init(&ctx);
    in = make_nominal_drive_in();
    in.chg_gun_connected = true;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(out.force_zero_torque && ((out.violation_mask & VCU_L2_VIOL_HV_INTERLOCK) != 0U),
          "Charge gun plugged -> 0 Nm");
}

/* [REQ-SAFE-004] */
static void test_motor_fault_derating(void)
{
    vcu_l2_mon_ctx_t ctx;
    vcu_l2_mon_in_t  in = make_nominal_drive_in();
    vcu_l2_mon_out_t out;
    float motor_trq[VCU_MCU_COUNT] = { 8000.0f, 8000.0f, 8000.0f, 0.0f };

    /* 1 motor faulted -> derated ceiling = 36000 * 3/4 = 27000 Nm */
    vcu_l2_mon_init(&ctx);
    in.motor_fault[3] = true;
    in.l1_drive_trq_nm = 30000.0f;
    in.cut_on_derate_violation = true;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(out.force_zero_torque && ((out.violation_mask & VCU_L2_VIOL_MOTOR_DERATE) != 0U),
          "Single-motor fault: 30000 Nm > 27000 Nm ceiling triggers L2 zero cut");

    /* Clamp mode clamps cleanly to 27000 Nm */
    vcu_l2_mon_init(&ctx);
    in.cut_on_derate_violation = false;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(!out.force_zero_torque && out.derate_clamped &&
          (fabsf(out.safe_drive_trq_nm - 27000.0f) < 1.0f),
          "Single-motor fault clamp mode limits to 27000 Nm");

    /* Post-allocation motor sum verifier */
    CHECK(vcu_l2_mon_verify_motor_sum(27000.0f, motor_trq, VCU_MCU_COUNT),
          "Motor sum 24000 Nm <= 27000 Nm passes");
    motor_trq[3] = 5000.0f;
    CHECK(!vcu_l2_mon_verify_motor_sum(27000.0f, motor_trq, VCU_MCU_COUNT),
          "Motor sum 29000 Nm > 27000 Nm fails verifier");

    /* All 4 motors offline -> immediate zero cut */
    vcu_l2_mon_init(&ctx);
    in = make_nominal_drive_in();
    in.motor_online[0] = false;
    in.motor_online[1] = false;
    in.motor_online[2] = false;
    in.motor_online[3] = false;
    vcu_l2_mon_step_10ms(&ctx, &in, &out);
    CHECK(out.force_zero_torque && (out.safe_drive_trq_nm == 0.0f),
          "0/4 healthy motors -> 0 Nm");
}

int main(void)
{
    test_normal_drive_passthrough();
    test_pedal_plausibility();
    test_brake_override();
    test_physical_envelopes();
    test_motor_fault_derating();
    printf("=== EGAS Level 2 Torque Safety Monitor Tests: %d PASS, %d FAIL ===\n",
           g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
