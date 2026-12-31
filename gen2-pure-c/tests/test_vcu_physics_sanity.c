/**
 * @file    test_vcu_physics_sanity.c
 * @brief   Independent Physical-Reasonableness, Gen 1 Reference & P0 Safety Gate Tests
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-31
 *
 * STANDING RULE (Wen Han 2026-12-31):
 *   ZERO reliance on vcu_config.h torque/regen/slew macros for expected values.
 *   Every pass/fail bound below is derived independently from 49-ton heavy-truck
 *   physics (mass, g=9.81, tire radius 0.495 m, gear ratios, road-load / grade
 *   equations) and hard-coded Gen 1 V01.01.03L factory map numbers extracted from
 *   WH11_12_15_VDC_V1_1_03L_GLB_BW.c + const_params.c.
 */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "vcu_types.h"
#include "vcu_torque_arb.h"
#include "vcu_mcu_ctrl.h"
#include "vcu_regen_alloc.h"
#include "vcu_diag_uds.h"
#include "vcu_can_if.h"

/* ===== Independent Physical Constants (NOT imported from vcu_config.h) ===== */
#define PHYS_GVW_KG               (49000.0f)
#define PHYS_G_MPS2               (9.81f)
#define PHYS_TIRE_RADIUS_M        (0.495f)
#define PHYS_CRR                  (0.006f)
#define PHYS_CDA_M2               (6.0f)
#define PHYS_AIR_RHO              (1.2f)
#define PHYS_RATIO_2G_LOW         (63.849f)
#define PHYS_RATIO_2G_HIGH        (16.566f)
#define PHYS_RATIO_FIXED          (14.577f)
#define PHYS_MOTOR_NOM_SHAFT_NM   (450.0f)
#define PHYS_MOTOR_PEAK_SHAFT_NM  (500.0f)

/* Hard-coded Gen 1 V01.01.03L factory reference wheel-torque values (Nm)
 * Source: WH11_12_15_VDC_V1_1_03L_GLB_BW.c + const_params.c
 *   - Sport/POWER (rtCP_MCU1_4MapD_Torque6_35_Spor): 0 km/h=35000, 20=31000, 40=22500, 60=15700, 80=11500
 *   - ECO active  (rtCP_MCU1_4_D_TRQ_0520_ECO_1220): 0 km/h=32000, 20=31600, 40=19500, 60=14000, 80=10400
 *   - Coast Regen (rtCP_Slid_New_Map_0205B, Val=2) : peak=18600 (30..45 km/h), 80 km/h=9500
 */
#define GEN1_SPORT_0KMH_WHEEL_NM    (35000.0f)
#define GEN1_SPORT_20KMH_WHEEL_NM   (31000.0f)
#define GEN1_SPORT_40KMH_WHEEL_NM   (22500.0f)
#define GEN1_ECO_0KMH_WHEEL_NM      (32000.0f)
#define GEN1_REGEN_PEAK_WHEEL_NM    (18600.0f)

static int g_pass = 0;
static int g_fail = 0;

#define PHYS_ASSERT(cond, msg) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("[PHYS FAIL] %s (line %d)\n", (msg), __LINE__); } \
} while (0)

static void init_4motor_fb(vcu_mcu_fb_t fb[VCU_MCU_COUNT], uint8_t gear_2spd, float speed_kmh)
{
    uint32_t i;
    float v_mps = speed_kmh / 3.6f;
    float wheel_rpm = (v_mps / PHYS_TIRE_RADIUS_M) * (60.0f / (2.0f * 3.14159265f));
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        float r = ((i == 0U) || (i == 3U))
                      ? ((gear_2spd == 1U) ? PHYS_RATIO_2G_LOW : PHYS_RATIO_2G_HIGH)
                      : PHYS_RATIO_FIXED;
        (void)memset(&fb[i], 0, sizeof(fb[i]));
        fb[i].online       = true;
        fb[i].rx_fresh     = true;
        fb[i].speed_rpm    = wheel_rpm * r;
        fb[i].current_a    = 10.0f;
        fb[i].avail_trq_nm = PHYS_MOTOR_NOM_SHAFT_NM;
        fb[i].temp_c       = 40.0f;
        fb[i].actual_gear  = ((i == 0U) || (i == 3U)) ? gear_2spd : 0U;
    }
}

static vcu_torque_in_t make_drive_in(vcu_drive_mode_t mode, float pedal_pct, float speed_kmh)
{
    vcu_torque_in_t in;
    (void)memset(&in, 0, sizeof(in));
    in.hv_ready             = true;
    in.gear                 = VCU_GEAR_D;
    in.drive_mode           = mode;
    in.mcu_variant          = VCU_MCU_GREBO_GLB;
    in.pedal_pct            = pedal_pct;
    in.veh_speed_kmh        = speed_kmh;
    in.signed_veh_speed_kmh = speed_kmh;
    in.signed_speed_valid   = true;
    in.safety_derate_factor = 1.0f;
    in.mcu_max_temp_c       = 40.0f;
    in.veh_mass_kg          = PHYS_GVW_KG;
    in.tire_radius_m        = PHYS_TIRE_RADIUS_M;
    return in;
}

static void run_drive_steady(vcu_drive_mode_t mode, float pedal_pct, float speed_kmh,
                             uint8_t gear_2spd, float *out_wheel_nm, float out_shaft_nm[4])
{
    vcu_torque_ctx_t   tctx;
    vcu_torque_in_t    tin = make_drive_in(mode, pedal_pct, speed_kmh);
    vcu_torque_out_t   tout;
    vcu_mcu_ctrl_ctx_t mctx;
    vcu_mcu_brand_t    brands[4] = {
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB
    };
    vcu_mcu_fb_t       fb[4];
    vcu_mcu_cmd_t      cmd[4];
    vcu_mcu_sys_in_t   sys_in;
    vcu_mcu_sys_out_t  sys_out;
    uint32_t k;

    vcu_torque_init(&tctx);
    vcu_mcu_ctrl_ctx_init(&mctx, brands);
    init_4motor_fb(fb, gear_2spd, speed_kmh);
    (void)memset(&sys_in, 0, sizeof(sys_in));
    sys_in.hvil_closed       = true;
    sys_in.veh_speed_kmh     = speed_kmh;
    sys_in.dt_ms             = 10U;
    sys_in.motor_active_mask = 0x0FU;

    /* Run 4.0 s (400 x 10 ms) to reach steady-state torque */
    for (k = 0U; k < 4000U; k++) {
        vcu_torque_step(&tctx, &tin, 0.01f, &tout);
        vcu_mcu_ctrl_step_10ms(&mctx, tout.target_wheel_trq_nm, VCU_GEAR_D,
                               &sys_in, fb, cmd, &sys_out);
    }
    *out_wheel_nm = sys_out.delivered_wheel_trq_nm;
    for (k = 0U; k < 4U; k++) {
        out_shaft_nm[k] = cmd[k].torque_cmd_nm;
    }
}

static void test_1st_2nd_gear_power_eco_and_gen1_ref(void)
{
    /* Independent physics: 49 t GVW on 15% grade (sin(atan(0.15)) = 0.14834) + Crr=0.006 */
    float sin_15pct = 0.15f / sqrtf(1.0f + 0.15f * 0.15f);
    float f_grade_15 = PHYS_GVW_KG * PHYS_G_MPS2 * sin_15pct;
    float f_roll = PHYS_GVW_KG * PHYS_G_MPS2 * PHYS_CRR;
    float req_15pct_wheel_nm = (f_grade_15 + f_roll) * PHYS_TIRE_RADIUS_M; /* ~36,721 Nm */
    float cap_1st_wheel_nm = (2.0f * PHYS_RATIO_2G_LOW + 2.0f * PHYS_RATIO_FIXED) * PHYS_MOTOR_NOM_SHAFT_NM;  /* 70,583 Nm */
    float cap_2nd_wheel_nm = (2.0f * PHYS_RATIO_2G_HIGH + 2.0f * PHYS_RATIO_FIXED) * PHYS_MOTOR_NOM_SHAFT_NM; /* 28,029 Nm */

    float pwr_1st_w = 0.0f, pwr_2nd_w = 0.0f, pwr_2nd_40_w = 0.0f;
    float eco_1st_w = 0.0f, eco_2nd_40_w = 0.0f;
    float pwr_1st_s[4], pwr_2nd_s[4], pwr_2nd_40_s[4], eco_1st_s[4], eco_2nd_40_s[4];
    float creep_max_w = 0.0f;
    uint32_t i;

    run_drive_steady(VCU_MODE_POWER, 100.0f, 0.0f,  1U, &pwr_1st_w,    pwr_1st_s);
    run_drive_steady(VCU_MODE_POWER, 100.0f, 0.0f,  2U, &pwr_2nd_w,    pwr_2nd_s);
    run_drive_steady(VCU_MODE_POWER, 100.0f, 40.0f, 2U, &pwr_2nd_40_w, pwr_2nd_40_s);
    run_drive_steady(VCU_MODE_ECO,   100.0f, 0.0f,  1U, &eco_1st_w,    eco_1st_s);
    run_drive_steady(VCU_MODE_ECO,   100.0f, 40.0f, 2U, &eco_2nd_40_w, eco_2nd_40_s);

    /* Measure max creep/hill-hold torque at 49 t on 15% grade (0% pedal) */
    {
        vcu_torque_ctx_t tctx;
        vcu_torque_in_t  tin = make_drive_in(VCU_MODE_POWER, 0.0f, 0.0f);
        vcu_torque_out_t tout;
        tin.ext_grade_pct   = 15.0f;
        tin.ext_grade_valid = true;
        vcu_torque_init(&tctx);
        for (i = 0U; i < 300U; i++) {
            vcu_torque_step(&tctx, &tin, 0.01f, &tout);
            if (tout.creep_trq_nm > creep_max_w) {
                creep_max_w = tout.creep_trq_nm;
            }
        }
    }

    printf("\n=== Physical Reasonableness & Gen 1 Reference Summary ===\n");
    printf("  49t 15%% grade physics demand : %7.0f Nm wheel (F=%.1f kN)\n",
           req_15pct_wheel_nm, (f_grade_15 + f_roll) * 0.001f);
    printf("  1st gear 4-motor capability  : %7.0f Nm wheel (ratio sum=156.852)\n", cap_1st_wheel_nm);
    printf("  2nd gear 4-motor capability  : %7.0f Nm wheel (ratio sum= 62.286)\n", cap_2nd_wheel_nm);
    printf("  POWER 1st gear 100%% pedal    : %7.0f Nm wheel | shaft M0=%.1f M1=%.1f M2=%.1f M3=%.1f Nm (%.1f%% of 450)\n",
           pwr_1st_w, pwr_1st_s[0], pwr_1st_s[1], pwr_1st_s[2], pwr_1st_s[3],
           (pwr_1st_s[0] / PHYS_MOTOR_NOM_SHAFT_NM) * 100.0f);
    printf("  POWER 2nd gear 100%% @40 km/h : %7.0f Nm wheel | shaft M0=%.1f M1=%.1f Nm\n",
           pwr_2nd_40_w, pwr_2nd_40_s[0], pwr_2nd_40_s[1]);
    printf("  ECO   1st gear 100%% pedal    : %7.0f Nm wheel | shaft M0=%.1f Nm\n", eco_1st_w, eco_1st_s[0]);
    printf("  ECO   2nd gear 100%% @40 km/h : %7.0f Nm wheel | shaft M0=%.1f Nm\n", eco_2nd_40_w, eco_2nd_40_s[0]);
    printf("  Creep/hill-hold max (49t 15%%): %7.0f Nm wheel (must be <= POWER 1st gear)\n", creep_max_w);
    printf("  Gen2/Gen1 ratio @0-5 km/h    : POWER=%.2fx (Gen1=%.0f) | ECO=%.2fx (Gen1=%.0f)\n",
           pwr_1st_w / GEN1_SPORT_0KMH_WHEEL_NM, GEN1_SPORT_0KMH_WHEEL_NM,
           eco_1st_w / GEN1_ECO_0KMH_WHEEL_NM, GEN1_ECO_0KMH_WHEEL_NM);
    printf("  Gen2/Gen1 ratio @40 km/h     : POWER=%.2fx (Gen1=%.0f)\n",
           pwr_2nd_40_w / GEN1_SPORT_40KMH_WHEEL_NM, GEN1_SPORT_40KMH_WHEEL_NM);

    /* 1. v2026.12.31.2: full-pedal POWER must MATCH Gen 1 Sport (35,000 Nm at 0 km/h),
     * never exceed it. 49 t / 15% needs ~36,724 Nm, which is ABOVE Gen 1: reported, not forced. */
    printf("  NOTE: Gen 1 Sport 35,000 Nm vs 49t 15%% demand %.0f Nm -> Gen 1 itself short by %.0f Nm\n",
           req_15pct_wheel_nm, req_15pct_wheel_nm - GEN1_SPORT_0KMH_WHEEL_NM);
    PHYS_ASSERT(pwr_1st_w <= GEN1_SPORT_0KMH_WHEEL_NM * 1.005f,
                "1st gear POWER 100% never exceeds Gen 1 Sport 35,000 Nm");
    /* v2026.12.31.5 (Wen Han 2026-12-31 17:31: ECO only): a POWER request must now
     * deliver the Gen 1 ECO map (32,000 Nm at 0 km/h), not the Sport map. */
    PHYS_ASSERT(pwr_1st_w >= 0.98f * GEN1_ECO_0KMH_WHEEL_NM && pwr_1st_w <= GEN1_ECO_0KMH_WHEEL_NM * 1.005f &&
                pwr_1st_w <= cap_1st_wheel_nm,
                "v2026.12.31.5: 1st gear POWER request 100% matches Gen 1 ECO 32,000 Nm (within 2%)");
    PHYS_ASSERT(pwr_1st_w <= 32000.0f * 1.005f, "v2026.12.31.5: peak with POWER request <= 32,000 Nm wheel");
    for (i = 0U; i < 4U; i++) {
        PHYS_ASSERT(pwr_1st_s[i] >= 150.0f && pwr_1st_s[i] <= PHYS_MOTOR_PEAK_SHAFT_NM,
                    "1st gear POWER per-motor shaft torque is real motor torque (hundreds of Nm, NOT 14-31 Nm)");
    }

    /* 2. 2nd gear 100% POWER: matches 2nd-gear capability (25,000..30,560 Nm), shaft <= 480 Nm */
    /* Gen 1 Sport 100% at 0 km/h = 35,000 (2nd gear, motor-limited to 28,029); at 40 km/h = 22,500. */
    PHYS_ASSERT(pwr_2nd_w <= GEN1_SPORT_0KMH_WHEEL_NM * 1.005f && pwr_2nd_w <= cap_2nd_wheel_nm + 10.0f,
                "2nd gear POWER 100% @0 km/h <= Gen 1 Sport and <= 2nd-gear capability");
    /* v2026.12.31.5: POWER request -> Gen 1 ECO 19,500 Nm at 40 km/h. */
    PHYS_ASSERT(pwr_2nd_40_w >= 0.98f * 19500.0f && pwr_2nd_40_w <= 19500.0f * 1.005f,
                "v2026.12.31.5: 2nd gear POWER request 100% @40 km/h matches Gen 1 ECO 19,500 Nm");
    for (i = 0U; i < 4U; i++) {
        PHYS_ASSERT(pwr_2nd_40_s[i] >= 300.0f && pwr_2nd_40_s[i] <= 480.0f,
                    "2nd gear POWER @40 km/h per-motor shaft torque is real motor torque (<= 480 Nm)");
    }

    /* 3. ECO < POWER and zero creep-vs-throttle inversion */
    /* v2026.12.31.5: POWER request == ECO request (was: ECO < POWER before ECO-only). */
    PHYS_ASSERT(fabsf(eco_1st_w - pwr_1st_w) < 1.0f, "v2026.12.31.5: 1st gear POWER request == ECO");
    PHYS_ASSERT(fabsf(eco_2nd_40_w - pwr_2nd_40_w) < 1.0f, "v2026.12.31.5: 2nd gear @40 km/h POWER request == ECO");
    PHYS_ASSERT(pwr_1st_w + 1.0f >= creep_max_w, "Zero inversion: POWER @0 km/h >= max creep/hill-hold");
    /* v2026.12.31.3: hard-coded Gen 1 creep level, independent of vcu_config.h:
     * 2 x (Creep_MaxACrpTrq_Const_val 90 / 2) x Gear1Ratio 63.85 = 5,746.5 Nm wheel. */
    printf("  Creep/hill-hold max vs Gen 1 creep level: %.0f / 5746.5 Nm (ratio %.3f)\n",
           creep_max_w, creep_max_w / 5746.5f);
    PHYS_ASSERT(creep_max_w <= 5746.5f * 1.005f,
                "Creep/hill-hold max <= Gen 1 creep level 5,746.5 Nm wheel");

    /* 4. Gen 1 order-of-magnitude parity (no 10x scale collapse) */
    PHYS_ASSERT((pwr_1st_w / GEN1_SPORT_0KMH_WHEEL_NM) <= 1.005f,
                "Gen2/Gen1 POWER @0 km/h ratio <= 1.00 (+0.5%)");
    PHYS_ASSERT((eco_1st_w / GEN1_ECO_0KMH_WHEEL_NM) <= 1.005f,
                "Gen2/Gen1 ECO @0 km/h ratio <= 1.00 (+0.5%)");
    PHYS_ASSERT((pwr_2nd_40_w / GEN1_SPORT_40KMH_WHEEL_NM) <= 1.005f,
                "Gen2/Gen1 POWER @40 km/h ratio <= 1.00 (+0.5%)");

    /* Sweep: every key speed, 100% and 50% pedal, POWER and ECO, ratio <= 1.005.
     * Hard-coded Gen 1 references (100% pedal rows of the factory maps). */
    {
        static const float ks[12]  = { 0, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100 };
        static const float g1p[12] = { 35000, 34000, 33000, 31000, 25000, 22500, 18800, 15700, 13500, 11500, 10200, 9000 };
        static const float g1e[12] = { 32000, 32000, 32000, 31600, 27000, 19500, 16000, 14000, 12000, 10400, 9100, 7550 };
        static const float g1p50[12] = { 18900, 17910, 17550, 16740, 13050, 11230, 9610, 8010, 6700, 5730, 5350, 4460 };
        static const float g1e50[12] = { 16560, 16560, 16560, 16200, 13500, 10080, 8000, 6900, 6200, 5300, 5000, 4000 };
        float w, s4[4], worst_p = 0.0f, worst_e = 0.0f;
        uint32_t j;
        printf("  --- Gen2/Gen1 ratio sweep (100%% and 50%% pedal) ---\n");
        for (j = 0U; j < 12U; j++) {
            uint8_t gg = (ks[j] < 18.0f) ? 1U : 2U;
            float rp, re, rp50, re50;
            /* v2026.12.31.6 (Wen Han 2026-12-31 17:54: "对，保守大于一切", "并且要统一"):
             * Single unified drive map = min(Gen 1 ECO, Gen 1 Sport) at every cell.
             * Gen2 must be <= BOTH Gen 1 ECO and Gen 1 Sport (ratio <= 1.000) everywhere! */
            {
                float g1m   = (g1e[j]   < g1p[j])   ? g1e[j]   : g1p[j];
                float g1m50 = (g1e50[j] < g1p50[j]) ? g1e50[j] : g1p50[j];
                float rp_sp, rp50_sp;
                run_drive_steady(VCU_MODE_POWER, 100.0f, ks[j], gg, &w, s4);
                rp = w / g1m; rp_sp = w / g1p[j];
                printf("   %3.0f km/h: Unified/Gen1-Sport100=%.3f Unified/Gen1-ECO100=%.3f\n", ks[j], rp_sp, w / g1e[j]);
                run_drive_steady(VCU_MODE_ECO,   100.0f, ks[j], gg, &w, s4); re = w / g1m;
                run_drive_steady(VCU_MODE_POWER, 50.0f,  ks[j], gg, &w, s4);
                rp50 = w / g1m50; rp50_sp = w / g1p50[j];
                printf("   %3.0f km/h: Unified/Gen1-Sport50=%.3f  Unified/Gen1-ECO50=%.3f\n", ks[j], rp50_sp, w / g1e50[j]);
                run_drive_steady(VCU_MODE_ECO,   50.0f,  ks[j], gg, &w, s4); re50 = w / g1m50;
                printf("   %3.0f km/h: POWER100=%.3f ECO100=%.3f POWER50=%.3f ECO50=%.3f\n", ks[j], rp, re, rp50, re50);
                PHYS_ASSERT(rp <= 1.0005f && rp_sp <= 1.0005f && rp50 <= 1.0005f && rp50_sp <= 1.0005f,
                            "v2026.12.31.6: Unified map <= min(Gen1_ECO, Gen1_Sport) (100% & 50% pedal)");
                PHYS_ASSERT(re <= 1.0005f && re50 <= 1.0005f,
                            "v2026.12.31.6: ECO <= min(Gen1_ECO, Gen1_Sport) (100% & 50% pedal)");
                {
                    /* Expected = min(min(Gen1_ECO, Gen1_Sport), physical e-axle capability) */
                    float cap = (gg == 1U) ? cap_1st_wheel_nm : cap_2nd_wheel_nm;
                    float ep = (g1m < cap) ? g1m : cap;
                    float ee = (g1m < cap) ? g1m : cap;
                    float w2, s42[4], r1;
                    run_drive_steady(VCU_MODE_POWER, 100.0f, ks[j], gg, &w2, s42);
                    r1 = w2 / ep;
                    if (ep < g1m) {
                        printf("      ^ %s gear physical cap %.0f Nm < min(ECO,Sport) %.0f Nm: POWER=%.0f (%.3f of cap)\n",
                               (gg == 1U) ? "1st" : "2nd", cap, g1m, w2, r1);
                    }
                    PHYS_ASSERT(r1 >= 0.97f && r1 <= 1.005f,
                                "Sweep: POWER request reaches min(Gen1_ECO, Gen1_Sport, gear capability) at full pedal");
                    run_drive_steady(VCU_MODE_ECO, 100.0f, ks[j], gg, &w2, s42);
                    PHYS_ASSERT(w2 / ee >= 0.97f && w2 / ee <= 1.005f,
                                "Sweep: ECO reaches min(Gen1_ECO, Gen1_Sport, gear capability) at full pedal");
                }
            }
            if (rp > worst_p) worst_p = rp;
            {
                /* v2026.12.31.5: POWER request must equal ECO request at this speed, 100% and 50%. */
                float wp, we, sp4[4];
                run_drive_steady(VCU_MODE_POWER, 100.0f, ks[j], gg, &wp, sp4);
                run_drive_steady(VCU_MODE_ECO,   100.0f, ks[j], gg, &we, sp4);
                PHYS_ASSERT(fabsf(wp - we) < 1.0f && wp <= 32000.0f * 1.005f,
                            "v2026.12.31.5: POWER request == ECO (100% pedal), <= 32,000 Nm");
                run_drive_steady(VCU_MODE_POWER, 50.0f, ks[j], gg, &wp, sp4);
                run_drive_steady(VCU_MODE_ECO,   50.0f, ks[j], gg, &we, sp4);
                PHYS_ASSERT(fabsf(wp - we) < 1.0f, "v2026.12.31.5: POWER request == ECO (50% pedal)");
                run_drive_steady(VCU_MODE_POWER, 25.0f, ks[j], gg, &wp, sp4);
                run_drive_steady(VCU_MODE_ECO,   25.0f, ks[j], gg, &we, sp4);
                PHYS_ASSERT(fabsf(wp - we) < 1.0f, "v2026.12.31.5: POWER request == ECO (25% pedal)");
            }
            if (re > worst_e) worst_e = re;
        }
        printf("  Worst Gen2/Gen1 ratio: POWER=%.3f ECO=%.3f (limit 1.005)\n", worst_p, worst_e);
    }

    /* No inversion across speeds: creep/hill-hold request on 15% grade <= POWER full pedal at same speed */
    {
        static const float cs[6] = { 0.0f, 1.0f, 2.0f, 3.0f, 4.0f, 5.0f };
        uint32_t j;
        for (j = 0U; j < 6U; j++) {
            vcu_torque_ctx_t tctx;
            vcu_torque_in_t  tin = make_drive_in(VCU_MODE_POWER, 0.0f, cs[j]);
            vcu_torque_out_t tout;
            float cmax = 0.0f, full_w, s4[4];
            tin.ext_grade_pct = 15.0f;
            tin.ext_grade_valid = true;
            tin.signed_veh_speed_kmh = cs[j];
            vcu_torque_init(&tctx);
            for (i = 0U; i < 3000U; i++) {
                vcu_torque_step(&tctx, &tin, 0.01f, &tout);
                if (tout.creep_trq_nm > cmax) cmax = tout.creep_trq_nm;
                if (tout.target_wheel_trq_nm > cmax) cmax = tout.target_wheel_trq_nm;
            }
            run_drive_steady(VCU_MODE_POWER, 100.0f, cs[j], 1U, &full_w, s4);
            printf("   inversion check @%.0f km/h: creep/hill-hold max=%.0f, POWER full pedal=%.0f\n", cs[j], cmax, full_w);
            PHYS_ASSERT(cmax <= full_w + 1.0f, "No inversion: creep/hill-hold <= POWER full pedal at same speed");
            PHYS_ASSERT(cmax <= 5746.5f * 1.005f, "Creep/hill-hold <= Gen 1 creep level 5,746.5 Nm at this speed");
        }
    }
}

static void test_regen_physics_sanity(void)
{
    vcu_torque_ctx_t tctx;
    vcu_torque_in_t  tin = make_drive_in(VCU_MODE_POWER, 0.0f, 80.0f);
    vcu_torque_out_t tout;
    uint32_t k;
    float v80_mps = 80.0f / 3.6f;
    float f_roll = PHYS_GVW_KG * PHYS_G_MPS2 * PHYS_CRR;
    float f_aero = 0.5f * PHYS_AIR_RHO * PHYS_CDA_M2 * v80_mps * v80_mps;
    float f_regen, decel_mps2, shaft_2nd_nm;

    tin.regen_paddle_level = 3U;
    vcu_torque_init(&tctx);
    for (k = 0U; k < 3000U; k++) {
        vcu_torque_step(&tctx, &tin, 0.01f, &tout);
    }

    f_regen = tout.regen_wheel_trq_nm / PHYS_TIRE_RADIUS_M;
    decel_mps2 = (f_regen + f_roll + f_aero) / PHYS_GVW_KG;
    shaft_2nd_nm = tout.regen_wheel_trq_nm / (2.0f * PHYS_RATIO_2G_HIGH + 2.0f * PHYS_RATIO_FIXED);

    printf("  Full regen @80 km/h (49t)    : %7.0f Nm wheel | decel=%.2f m/s^2 | shaft=%.1f Nm | Gen2/Gen1@80=%.2fx (Gen1 80 km/h = 9500)\n",
           tout.regen_wheel_trq_nm, decel_mps2, shaft_2nd_nm,
           tout.regen_wheel_trq_nm / 9500.0f);

    /* Gen 1 Slid_New_Map_0205B at 80 km/h = 9,500 Nm wheel -> ~0.49 m/s^2 on 49 t.
     * The former >= 0.50 requirement is NOT met by Gen 1 itself at 80 km/h; reported honestly. */
    PHYS_ASSERT(decel_mps2 >= 0.45f && decel_mps2 <= 0.55f,
                "80 km/h full regen decel on 49t matches Gen 1 (~0.49 m/s^2)");
    PHYS_ASSERT(shaft_2nd_nm >= 100.0f && shaft_2nd_nm <= PHYS_MOTOR_NOM_SHAFT_NM,
                "2nd gear per-motor shaft regen is real motor torque (<= 450 Nm)");
    PHYS_ASSERT(tout.regen_wheel_trq_nm <= 9500.0f * 1.005f && tout.regen_wheel_trq_nm >= 9500.0f * 0.98f,
                "Full regen @80 km/h matches Gen 1 map 9,500 Nm and ratio <= 1.00");

    /* Smooth low-speed fade below 5 km/h to 0 at standstill */
    tin.veh_speed_kmh = 2.5f;
    for (k = 0U; k < 3000U; k++) {
        vcu_torque_step(&tctx, &tin, 0.01f, &tout);
    }
    /* Gen 1 map at 2.5 km/h = 5,100 Nm, x 50% low-speed fade = 2,550 Nm */
    PHYS_ASSERT(tout.regen_low_speed_faded &&
                tout.regen_wheel_trq_nm > 2400.0f && tout.regen_wheel_trq_nm < 2700.0f,
                "Regen at 2.5 km/h ~ 2,550 Nm (Gen 1 map x fade)");

    tin.veh_speed_kmh = 0.0f;
    vcu_torque_step(&tctx, &tin, 0.01f, &tout);
    PHYS_ASSERT(fabsf(tout.regen_wheel_trq_nm) < 0.1f, "Regen strictly 0 Nm at standstill");
}

static void uds_send_sf(const uint8_t *payload, uint8_t len)
{
    vcu_can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.id       = VCU_UDS_REQ_PHYS_ID;
    f.extended = true;
    f.canfd    = true;
    f.dlc      = 8U;
    f.data[0]  = len;
    (void)memcpy(&f.data[1], payload, len);
    vcu_diag_uds_on_rx_frame(&f);
}

static void test_p0_uds_gates_and_null_safety(void)
{
    vcu_uds_live_snap_t snap;
    vcu_can_frame_t resp;
    uint8_t req_1002[2] = { 0x10U, 0x02U };
    uint8_t req_1003[2] = { 0x10U, 0x03U };
    uint8_t req_2701[2] = { 0x27U, 0x01U };
    uint8_t req_2702[6] = { 0x27U, 0x02U, 0xDEU, 0xADU, 0xBEU, 0xEFU };
    uint32_t s1, s2, s3, key;
    uint32_t k;

    vcu_can_if_init();
    vcu_diag_uds_init();

    /* 5. 0x10 02 Programming Session hard gate (WR-SUMS-VTA-01 ASIL D) */
    (void)memset(&snap, 0, sizeof(snap));
    snap.veh_speed_kmh = 5.0f; /* Moving -> MUST reject */
    snap.key_on        = true;
    snap.target_trq_nm = 0.0f;
    vcu_diag_uds_set_live_snapshot(&snap);
    uds_send_sf(req_1002, 2U);
    PHYS_ASSERT(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp) &&
                resp.data[1] == 0x7FU && resp.data[2] == 0x10U && resp.data[3] == 0x22U,
                "P0: 0x10 02 rejected with NRC 0x22 when speed >= 1 km/h");

    snap.veh_speed_kmh = 0.0f;
    snap.key_on        = false; /* KL15 OFF -> MUST reject */
    vcu_diag_uds_set_live_snapshot(&snap);
    uds_send_sf(req_1002, 2U);
    PHYS_ASSERT(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp) &&
                resp.data[1] == 0x7FU && resp.data[2] == 0x10U && resp.data[3] == 0x22U,
                "P0: 0x10 02 rejected with NRC 0x22 when KL15 OFF");

    snap.veh_speed_kmh = 0.0f;
    snap.key_on        = true;
    snap.target_trq_nm = 500.0f; /* Nonzero torque -> MUST reject */
    vcu_diag_uds_set_live_snapshot(&snap);
    uds_send_sf(req_1002, 2U);
    PHYS_ASSERT(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp) &&
                resp.data[1] == 0x7FU && resp.data[2] == 0x10U && resp.data[3] == 0x22U,
                "P0: 0x10 02 rejected with NRC 0x22 when target torque != 0");

    snap.veh_speed_kmh = 0.0f;
    snap.key_on        = true;
    snap.target_trq_nm = 0.0f;
    vcu_diag_uds_set_live_snapshot(&snap);
    uds_send_sf(req_1002, 2U);
    PHYS_ASSERT(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp) &&
                resp.data[1] == 0x50U && resp.data[2] == 0x02U,
                "P0: 0x10 02 accepted (0x50 02) at standstill + KL15 ON + 0 torque");

    /* 6. 0x27 Security Access: non-repeating seeds + 3-attempt lockout (0x36 / 0x37) */
    uds_send_sf(req_1003, 2U);
    uds_send_sf(req_2701, 2U);
    (void)vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp);
    s1 = ((uint32_t)resp.data[3] << 24) | ((uint32_t)resp.data[4] << 16) |
         ((uint32_t)resp.data[5] << 8)  | resp.data[6];
    uds_send_sf(req_2701, 2U);
    (void)vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp);
    s2 = ((uint32_t)resp.data[3] << 24) | ((uint32_t)resp.data[4] << 16) |
         ((uint32_t)resp.data[5] << 8)  | resp.data[6];
    uds_send_sf(req_2701, 2U);
    (void)vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp);
    s3 = ((uint32_t)resp.data[3] << 24) | ((uint32_t)resp.data[4] << 16) |
         ((uint32_t)resp.data[5] << 8)  | resp.data[6];
    PHYS_ASSERT(s1 != 0UL && s2 != 0UL && s3 != 0UL && s1 != s2 && s2 != s3 && s1 != s3,
                "P0: 0x27 back-to-back seeds are non-zero and non-repeating");

    /* 3 wrong keys -> 0x35, 0x35, 0x36 */
    uds_send_sf(req_2702, 6U);
    (void)vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp);
    PHYS_ASSERT(resp.data[1] == 0x7FU && resp.data[3] == 0x35U, "P0: 0x27 bad key #1 -> NRC 0x35");

    uds_send_sf(req_2701, 2U);
    uds_send_sf(req_2702, 6U);
    (void)vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp);
    PHYS_ASSERT(resp.data[1] == 0x7FU && resp.data[3] == 0x35U, "P0: 0x27 bad key #2 -> NRC 0x35");

    uds_send_sf(req_2701, 2U);
    uds_send_sf(req_2702, 6U);
    (void)vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp);
    PHYS_ASSERT(resp.data[1] == 0x7FU && resp.data[3] == 0x36U, "P0: 0x27 bad key #3 -> NRC 0x36 lockout");

    /* During cooldown -> NRC 0x37 */
    uds_send_sf(req_2701, 2U);
    (void)vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp);
    PHYS_ASSERT(resp.data[1] == 0x7FU && resp.data[3] == 0x37U, "P0: 0x27 during cooldown -> NRC 0x37");

    /* Advance 10.1 s (1010 x 10 ms) -> cooldown expires, valid L1 key unlocks */
    for (k = 0U; k < 1010U; k++) {
        vcu_diag_uds_can_poll_10ms();
    }
    uds_send_sf(req_1003, 2U);
    uds_send_sf(req_2701, 2U);
    (void)vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp);
    PHYS_ASSERT(resp.data[1] == 0x67U && resp.data[2] == 0x01U, "P0: 0x27 seed allowed after cooldown");
    s1 = ((uint32_t)resp.data[3] << 24) | ((uint32_t)resp.data[4] << 16) |
         ((uint32_t)resp.data[5] << 8)  | resp.data[6];
    key = vcu_uds_security_algorithm_lvl1(s1);
    req_2702[2] = (uint8_t)(key >> 24);
    req_2702[3] = (uint8_t)(key >> 16);
    req_2702[4] = (uint8_t)(key >> 8);
    req_2702[5] = (uint8_t)key;
    uds_send_sf(req_2702, 6U);
    (void)vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp);
    PHYS_ASSERT(resp.data[1] == 0x67U && resp.data[2] == 0x02U, "P0: 0x27 valid L1 key unlocks post-cooldown");

    /* 7. vcu_mcu_ctrl_step_10ms with sys_in == NULL must not crash (ASan/UBSan verified) */
    {
        vcu_mcu_ctrl_ctx_t mctx;
        vcu_mcu_brand_t    brands[4] = {
            VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB,
            VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB
        };
        vcu_mcu_fb_t      fb[4];
        vcu_mcu_cmd_t     cmd[4];
        vcu_mcu_sys_out_t sys_out;
        vcu_mcu_ctrl_ctx_init(&mctx, brands);
        init_4motor_fb(fb, 1U, 0.0f);
        vcu_mcu_ctrl_step_10ms(&mctx, 10000.0f, VCU_GEAR_D, NULL, fb, cmd, &sys_out);
        PHYS_ASSERT(true, "P0: vcu_mcu_ctrl_step_10ms(sys_in == NULL) returned safely without crash");
    }
}

static void test_v11_drivability_ramp_timing(void)
{
    vcu_torque_ctx_t ctx;
    vcu_torque_in_t  in;
    vcu_torque_out_t out;
    uint32_t         k;
    uint32_t         rise_ticks = 0U;
    uint32_t         fall_ticks = 0U;

    vcu_torque_init(&ctx);
    memset(&in, 0, sizeof(in));
    in.hv_ready           = true;
    in.gear               = VCU_GEAR_D;
    in.drive_mode         = VCU_MODE_ECO;
    in.pedal_pct          = 100.0f;
    in.veh_speed_kmh      = 5.0f;
    in.signed_veh_speed_kmh = 5.0f;
    in.veh_mass_kg        = 49000.0f;
    in.safety_derate_factor = 1.0f;
    in.motor_active_mask  = 0x0FU;
    
    /* 0 -> 32,000 Nm wheel torque build time: must reach >= 31,500 Nm in 1.2..1.8 s */
    for (k = 1U; k <= 250U; k++) {
        vcu_torque_step(&ctx, &in, VCU_DT_10MS_S, &out);
        if ((rise_ticks == 0U) && (out.target_wheel_trq_nm >= 31500.0f)) {
            rise_ticks = k;
        }
    }
    PHYS_ASSERT((rise_ticks >= 120U) && (rise_ticks <= 180U),
                "v2026.12.31.11: 0->32,000 Nm wheel torque builds in 1.2..1.8 s");

    /* Pedal release drop time: 32,000 Nm -> <= 100 Nm in <= 1.5 s (150 ticks) */
    in.pedal_pct       = 0.0f;
    in.veh_speed_kmh   = 20.0f;
    in.signed_veh_speed_kmh = 20.0f;
    for (k = 1U; k <= 200U; k++) {
        vcu_torque_step(&ctx, &in, VCU_DT_10MS_S, &out);
        if ((fall_ticks == 0U) && (out.target_wheel_trq_nm <= 100.0f)) {
            fall_ticks = k;
        }
    }
    PHYS_ASSERT((fall_ticks > 0U) && (fall_ticks <= 150U),
                "v2026.12.31.11: pedal release drops 32,000 Nm -> <=100 Nm in <= 1.5 s");
    printf("  [v2026.12.31.11 RAMP] 0->31,500 Nm = %.2f s (%u ticks) | release->0 = %.2f s (%u ticks)\n",
           (double)rise_ticks * 0.01, (unsigned)rise_ticks,
           (double)fall_ticks * 0.01, (unsigned)fall_ticks);
}

int main(void)
{
    printf("=== Windrose VCU Gen 2 Independent Physical-Sanity & P0 Gate Suite ===\n");
    test_1st_2nd_gear_power_eco_and_gen1_ref();
    test_regen_physics_sanity();
    test_p0_uds_gates_and_null_safety();
    test_v11_drivability_ramp_timing();
    printf("\nPHYSICS SANITY PASSED: %d  FAILED: %d  TOTAL: %d\n",
           g_pass, g_fail, g_pass + g_fail);
    return (g_fail == 0) ? 0 : 1;
}
