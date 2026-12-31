/**
 * @file    vcu_torque_arb.c
 * @brief   Level 1 Longitudinal Torque Arbitrator, S-Curve Limiter, Creep & Anti-Rollback
 * @details Execution cadence: 10 ms closed-loop longitudinal torque control
 *          Arbitrates driver accelerator demand through the conservative unified ECO-only Gen 1
 *          2D wheel-torque lookup tables (32,000 Nm peak wheel torque), applies thermal/BMS/ASR
 *          and Vmax envelopes, shapes transitions with an S-curve jerk limiter, and runs closed-loop
 *          grade-aware creep and anti-rollback hold for 40-ton heavy-duty tractor launches.
 *          Safety rationale: strictly wheel-Nm typed; immediate zero bypass on BOA or L4+ fault.
 *          Requirements: [REQ-TRQ-001] [REQ-TRQ-002] [REQ-TRQ-003]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_torque_arb.c
 * @brief   Windrose VCU Gen 2 Torque Arbiter (S-Curve, Closed-Loop Creep, Anti-Rollback, Regen Fade, 10 km/h Rev Cap)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Implements:
 * - S-curve (jerk-limited) torque rate limiter to eliminate acceleration/deceleration spikes
 * - Closed-loop PI creep speed control for D (2.5/5.0 km/h) and R (1.8/4.0 km/h) with anti-windup
 * - Anti-rollback / hill-hold with load & grade scaled torque caps and brake-release torque handover
 * - Online grade estimation (wheel torque vs longitudinal acceleration) when no grade sensor exists
 * - Linear low-speed electric regen fade-out below 5.0 km/h to 0 km/h
 * - Smooth regen paddle step transition (no braking jump)
 * - Global unbypassable reverse speed cap at 10.0 km/h
 * - ECO default progressive pedal curve vs POWER full torque
 * - ASR min-select, BOA & safety zero-torque immediate drop
 * - Grebo_GLB (85/95C) worldwide thermal derate & pump PWM (Esprin retired in Gen 2)
 */
#include "vcu_torque_arb.h"
#include "vcu_adaptive_cfg.h"

#define VCU_BRAKE_REGEN_DEADBAND_PCT   (2.0f)
#define VCU_BRAKE_REGEN_FULL_PCT       (60.0f)
#define VCU_MAX_SPD_DEFAULT_KMH        (89.0f)
#define VCU_MAX_SPD_TAPER_BAND_KMH     (3.0f)
#define VCU_PWR_LIM_MIN_OMEGA_RAD_S    (1.6835f) /* ~3.0 km/h wheel omega floor */
#define VCU_PWR_LIM_DISCHG_EFF         (0.92f)
#define VCU_PWR_LIM_REGEN_EFF          (1.08f)


/* ===== Gen 1 V01.01.03L factory pedal x vehicle-speed maps (wheel Nm) =====
 * Source: WH11_12_15_VDC_V1_1_03L_GLB_BW.c / const_params.c, lookup look2_iflf_linlca
 * with pedal axis AccArb_pedal (0..100 %, step 5, 21 points) and speed axis
 * Veh_TcuSpd (0..125 km/h, step 5, 26 points). Layout: index = speed_idx * 21 + pedal_idx.
 *   POWER  = Sport  MCU1_4MapD_Torque6_35_Spor (rtCP_pooled_jy4ltnCz65VB)
 *   NORMAL = MCU1_4_MapD (Vehicle_DrvNormal_Switch_Cal == 0), reference only
 *   ECO    = MCU1_4_D_TRQ_0520_ECO_1220 (rtCP_pooled_2V4xxT2n5mIg, Vehicle_DrvECO_Switch_Cal == 0)
 *   R      = MCU1_4MapR_Torq_0722 (rtCP_pooled_O6kKDBrWHLwj), speed axis Veh_SpdR 0..60 km/h (13 points)
 * Gen 2 has only ECO and POWER modes; NORMAL is kept for reference/traceability. */
#define G1_PEDAL_N (21U)
#define G1_SPD_N   (26U)
#define G1_RSPD_N  (13U)

static const float k_g1_sport[546] = {
    0,900,2900,4900,6900,8900,10900,12900,14900,16900,18900,20900,22900,24900,26900,28900,30900,32900,34300,35000,35000,
    0,900,2790,4680,6570,8460,10350,12240,14130,16020,17910,19800,21690,23580,25470,27360,29250,31140,33030,34000,34000,
    0,900,2750,4600,6450,8300,10150,12000,13850,15700,17550,19400,21250,23100,24950,26800,28650,30500,32350,33000,33000,
    0,900,2720,4540,6360,8180,10000,11820,13640,15460,17280,19100,20920,22740,24560,26380,28200,30020,31400,32000,32000,
    0,900,2660,4420,6180,7940,9700,11460,13220,14980,16740,18500,20260,22020,23780,25540,27300,29060,30591,31000,31000,
    0,900,2500,4100,5700,7300,8900,10500,12100,13700,15300,16900,18500,20100,21700,23300,24900,26500,27536,27943,28000,
    0,900,2250,3600,4950,6300,7650,9000,10350,11700,13050,14400,15750,17100,18450,19800,21150,22500,23850,24800,25000,
    0,800,2070,3340,4610,5880,7150,8420,9690,10960,12230,13500,14770,16040,17310,18580,19850,21120,22390,23600,23600,
    0,700,1870,3040,4210,5380,6550,7720,8890,10060,11230,12400,13570,14740,15910,17080,18250,19420,20590,21760,22500,
    0,700,1780,2860,3940,5020,6100,7180,8260,9340,10420,11500,12580,13660,14740,15820,16900,17980,19060,20140,20800,
    0,700,1690,2680,3670,4660,5650,6640,7630,8620,9610,10600,11590,12580,13570,14560,15550,16540,17530,18520,18800,
    0,660,1570,2480,3390,4300,5210,6120,7030,7940,8850,9760,10670,11580,12490,13400,14310,15220,16130,17040,17200,
    0,630,1450,2270,3090,3910,4730,5550,6370,7190,8010,8830,9650,10470,11290,12110,12930,13750,14570,15390,15700,
    0,600,1350,2100,2850,3600,4350,5100,5850,6600,7350,8100,8850,9600,10350,11100,11850,12600,13350,14100,14400,
    0,580,1260,1940,2620,3300,3980,4660,5340,6020,6700,7380,8060,8740,9420,10100,10780,11460,12140,12820,13500,
    0,570,1190,1810,2430,3050,3670,4290,4910,5530,6150,6770,7390,8010,8630,9250,9870,10490,11110,11730,12300,
    0,510,1090,1670,2250,2830,3410,3990,4570,5150,5730,6310,6890,7470,8050,8630,9210,9790,10370,10950,11500,
    0,460,1010,1560,2110,2660,3210,3760,4310,4860,5410,5960,6510,7060,7610,8160,8710,9260,9810,10360,10800,
    0,400,950,1500,2050,2600,3150,3700,4250,4800,5350,5900,6450,7000,7550,8100,8650,9200,9750,10100,10200,
    0,360,840,1320,1800,2280,2760,3240,3720,4200,4680,5160,5640,6120,6600,7080,7560,8040,8520,9000,9600,
    0,320,780,1240,1700,2160,2620,3080,3540,4000,4460,4920,5380,5840,6300,6760,7220,7680,8140,8600,9000,
    0,300,730,1160,1590,2020,2450,2880,3310,3740,4170,4600,5030,5460,5890,6320,6750,7180,7610,8040,8500,
    0,280,690,1100,1510,1920,2330,2740,3150,3560,3970,4380,4790,5200,5610,6020,6430,6840,7250,7660,8000,
    0,230,620,1010,1400,1790,2180,2570,2960,3350,3740,4130,4520,4910,5300,5690,6080,6470,6860,7250,7600,
    0,220,480,740,1000,1260,1520,1780,2040,2300,2560,2820,3080,3340,3600,3860,4120,4380,4640,4900,5160,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
};

static const float k_g1_normal[546] __attribute__((unused)) = {
    0,900,2800,4700,6600,8500,10400,12300,14200,16100,18000,19900,21800,23700,25900,28200,30200,31600,32500,32800,33000,
    0,900,2800,4700,6600,8500,10400,12300,14200,16100,18000,19900,21800,23700,25900,28200,30200,31600,32500,32800,33000,
    0,900,2800,4700,6600,8500,10400,12300,14200,16100,18000,19900,21800,23700,25900,28200,30200,31600,32500,32800,33000,
    0,900,2800,4700,6600,8500,10400,12300,14200,16100,18000,19900,21800,23700,25900,28200,30200,31600,32500,32800,33000,
    0,900,2800,4700,6600,8500,10400,12300,14200,16100,18000,19900,21800,23700,25900,28200,30200,31600,32500,32800,33000,
    0,900,2800,4700,6600,8500,10400,12300,14200,16100,18000,19900,21800,23700,25900,28200,30200,31600,32500,32800,33000,
    0,900,2300,3700,5100,6500,7900,9300,10700,12100,13500,14900,16300,17700,19100,20500,21900,23300,24700,26000,27000,
    0,800,1950,3100,4250,5400,6550,7700,8850,10000,11150,12300,13450,14600,15750,16900,18050,19200,20350,21800,22500,
    0,700,1720,2740,3760,4780,5800,6820,7840,8860,9880,10900,11920,12940,13960,14980,16000,17020,18040,19000,19500,
    0,700,1650,2600,3550,4500,5450,6400,7350,8300,9250,10200,11150,12100,13050,14000,14950,15900,16850,17000,17500,
    0,700,1620,2540,3460,4380,5300,6220,7140,8060,8980,9900,10820,11740,12660,13580,14500,15420,16000,16000,16000,
    0,660,1500,2340,3180,4020,4860,5700,6540,7380,8220,9060,9900,10740,11580,12420,13260,14100,14940,15000,15000,
    0,630,1420,2210,3000,3790,4580,5370,6160,6950,7740,8530,9320,10110,10900,11690,12480,13270,14000,14000,14000,
    0,600,1300,2000,2700,3400,4100,4800,5500,6200,6900,7600,8300,9000,9700,10400,11100,11800,12500,13000,13000,
    0,580,1240,1900,2560,3220,3880,4540,5200,5860,6520,7180,7840,8500,9160,9820,10480,11140,11800,12000,12000,
    0,570,1140,1710,2280,2850,3420,3990,4560,5130,5700,6270,6840,7410,7980,8550,9120,9690,10260,10830,11000,
    0,510,1020,1530,2040,2550,3060,3570,4080,4590,5100,5610,6120,6630,7140,7650,8160,8670,9180,9690,10000,
    0,460,920,1380,1840,2300,2760,3220,3680,4140,4600,5060,5520,5980,6440,6900,7360,7820,8280,8740,9000,
    0,400,800,1200,1600,2000,2400,2800,3200,3600,4000,4400,4800,5200,5600,6000,6400,6800,7200,7600,8000,
    0,360,720,1080,1440,1800,2160,2520,2880,3240,3600,3960,4320,4680,5040,5400,5760,6120,6480,6840,7000,
    0,320,640,960,1280,1600,1920,2240,2560,2880,3200,3520,3840,4160,4480,4800,5120,5440,5760,6000,6000,
    0,300,600,900,1200,1500,1800,2100,2400,2700,3000,3300,3600,3900,4200,4500,4800,5100,5400,5500,5500,
    0,280,560,840,1120,1400,1680,1960,2240,2520,2800,3080,3360,3640,3920,4200,4480,4760,5000,5000,5000,
    0,230,460,690,920,1150,1380,1610,1840,2070,2300,2530,2760,2990,3220,3450,3680,3910,4000,4000,4000,
    0,170,340,510,680,850,1020,1190,1360,1530,1700,1870,2040,2210,2380,2550,2720,2890,3000,3000,3000,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
};

static const float k_g1_eco[546] = {
    0,900,2640,4380,6120,7860,9600,11340,13080,14820,16560,18300,20040,21780,23520,25260,27000,28740,30480,32000,32000,
    0,900,2640,4380,6120,7860,9600,11340,13080,14820,16560,18300,20040,21780,23520,25260,27000,28740,30480,32000,32000,
    0,900,2640,4380,6120,7860,9600,11340,13080,14820,16560,18300,20040,21780,23520,25260,27000,28740,30480,32000,32000,
    0,900,2640,4380,6120,7860,9600,11340,13080,14820,16560,18300,20040,21780,23520,25260,27000,28740,30480,32000,32000,
    0,900,2600,4300,6000,7700,9400,11100,12800,14500,16200,17900,19600,21300,23000,24700,26400,28100,29800,31500,31600,
    0,900,2500,4100,5700,7300,8900,10500,12100,13700,15300,16900,18500,20100,21700,23300,24900,26500,28100,29700,30000,
    0,900,2300,3700,5100,6500,7900,9300,10700,12100,13500,14900,16300,17700,19100,20500,21900,23300,24700,26500,27000,
    0,900,2110,3320,4530,5740,6950,8160,9370,10580,11790,13000,14210,15420,16630,17840,19050,20260,21470,22500,22500,
    0,900,1920,2940,3960,4980,6000,7020,8040,9060,10080,11100,12120,13140,14160,15180,16200,17220,18240,19260,19500,
    0,870,1740,2610,3480,4350,5220,6090,6960,7830,8700,9570,10440,11310,12180,13050,13920,14790,15660,16530,17500,
    0,800,1600,2400,3200,4000,4800,5600,6400,7200,8000,8800,9600,10400,11200,12000,12800,13600,14400,15200,16000,
    0,740,1480,2220,2960,3700,4440,5180,5920,6660,7400,8140,8880,9620,10360,11100,11840,12580,13320,14060,15000,
    0,690,1380,2070,2760,3450,4140,4830,5520,6210,6900,7590,8280,8970,9660,10350,11040,11730,12420,13110,14000,
    0,650,1300,1950,2600,3250,3900,4550,5200,5850,6500,7150,7800,8450,9100,9750,10400,11050,11700,12350,13000,
    0,620,1240,1860,2480,3100,3720,4340,4960,5580,6200,6820,7440,8060,8680,9300,9920,10540,11160,11780,12000,
    0,570,1140,1710,2280,2850,3420,3990,4560,5130,5700,6270,6840,7410,7980,8550,9120,9690,10260,10830,11200,
    0,530,1060,1590,2120,2650,3180,3710,4240,4770,5300,5830,6360,6890,7420,7950,8480,9010,9540,9690,10400,
    0,510,1020,1530,2040,2550,3060,3570,4080,4590,5100,5610,6120,6630,7140,7650,8160,8670,9280,9600,9600,
    0,500,1000,1500,2000,2500,3000,3500,4000,4500,5000,5500,6000,6500,7000,7500,8000,8500,9000,9100,9100,
    0,450,900,1350,1800,2250,2700,3150,3600,4050,4500,4950,5400,5850,6300,6750,7200,7650,8100,8300,8300,
    0,400,800,1200,1600,2000,2400,2800,3200,3600,4000,4400,4800,5200,5600,6000,6400,6800,7200,7550,7550,
    0,360,720,1080,1440,1800,2160,2520,2880,3240,3600,3960,4320,4680,5040,5400,5760,6120,6480,6820,6820,
    0,320,640,960,1280,1600,1920,2240,2560,2880,3200,3520,3840,4160,4480,4800,5120,5440,5760,5900,6000,
    0,260,520,780,1040,1300,1560,1820,2080,2340,2600,2860,3120,3380,3640,3900,4160,4420,4680,4940,5000,
    0,225,450,675,900,1125,1350,1575,1800,2025,2250,2475,2700,2925,3150,3375,3600,3825,4050,4275,4500,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
};

static const float k_g1_rev[273] = {
    0,1800,3600,5400,7200,9000,10800,12600,14400,16200,18000,19800,21600,23400,25200,27000,28800,30600,32400,34200,36000,
    0,1550,3100,4650,6200,7750,9300,10850,12400,13950,15500,17050,18600,20150,21700,23250,24800,26350,27900,29450,31000,
    0,1150,2300,3450,4600,5750,6900,8050,9200,10350,11500,12650,13800,14950,16100,17250,18400,19550,20700,21850,23000,
    0,250,500,750,1000,1250,1500,1750,2000,2250,2500,2750,3000,3250,3500,3750,4000,4250,4500,4750,5000,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
};

/* Gen 1 coast regen map Slid_New_Map_0205B (Slid_Energy_Recovery_Val == 2), wheel Nm,
 * speed axis Veh_LineSpd 0..120 km/h step 5. */
static const float k_g1_regen[25] = {
    0.0f, 10200.0f, 14400.0f, 16300.0f, 17300.0f, 18000.0f, 18600.0f, 18600.0f, 18600.0f,
    18600.0f, 18200.0f, 17300.0f, 15600.0f, 14000.0f, 12500.0f, 11000.0f, 9500.0f, 7900.0f,
    6700.0f, 5800.0f, 5200.0f, 4500.0f, 3600.0f, 2300.0f, 0.0f
};

/* Bilinear interpolation, same as Gen 1 look2_iflf_linlca (linear, clamp at ends). */
static float gen1_interp_torque_map_2d(const float *tbl, uint32_t n_spd, float pedal_pct, float spd_kmh)
{
    float p = vcu_clamp_f32(pedal_pct, 0.0f, 100.0f) / 5.0f;
    float s = vcu_clamp_f32(spd_kmh, 0.0f, (float)(n_spd - 1U) * 5.0f) / 5.0f;
    uint32_t pi = (uint32_t)p;
    uint32_t si = (uint32_t)s;
    float fp, fs, v00, v01, v10, v11;
    if (pi >= (G1_PEDAL_N - 1U)) { pi = G1_PEDAL_N - 2U; }
    if (si >= (n_spd - 1U)) { si = n_spd - 2U; }
    fp = p - (float)pi;
    fs = s - (float)si;
    v00 = tbl[(si * G1_PEDAL_N) + pi];
    v01 = tbl[(si * G1_PEDAL_N) + pi + 1U];
    v10 = tbl[((si + 1U) * G1_PEDAL_N) + pi];
    v11 = tbl[((si + 1U) * G1_PEDAL_N) + pi + 1U];
    return ((v00 + fp * (v01 - v00)) * (1.0f - fs)) + ((v10 + fp * (v11 - v10)) * fs);
}

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in gen1_interp_regen_map_1d.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-TRQ-001] [REQ-TRQ-002] [REQ-TRQ-003]
 * @param   spd_kmh          Vehicle speed in km/h.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float gen1_interp_regen_map_1d(float spd_kmh)
{
    float s = vcu_clamp_f32(spd_kmh, 0.0f, 120.0f) / 5.0f;
    uint32_t si = (uint32_t)s;
    float fs;
    if (si >= 24U) { return k_g1_regen[24]; }
    fs = s - (float)si;
    return k_g1_regen[si] + fs * (k_g1_regen[si + 1U] - k_g1_regen[si]);
}

/* Unified conservative drive map (Wen Han 2026-12-31 17:54: "对，保守大于一切", "并且要统一"):
 * Every (speed, pedal) grid cell takes min(Gen1_ECO, Gen1_Sport) before bilinear
 * interpolation. Because bilinear interpolation is a convex combination, the output
 * is guaranteed <= min(Gen1_ECO, Gen1_Sport) at every speed and pedal position
 * (eliminates the 48 cells where Gen 1 ECO exceeded Gen 1 Sport, e.g. 30 km/h 100%:
 * ECO 27,000 Nm vs Sport 25,000 Nm -> unified 25,000 Nm). */
static float gen1_interp_unified_drive_map_2d(float pedal_pct, float spd_kmh)
{
    float p = vcu_clamp_f32(pedal_pct, 0.0f, 100.0f) / 5.0f;
    float s = vcu_clamp_f32(spd_kmh, 0.0f, (float)(G1_SPD_N - 1U) * 5.0f) / 5.0f;
    uint32_t pi = (uint32_t)p;
    uint32_t si = (uint32_t)s;
    uint32_t i00, i01, i10, i11;
    float fp, fs, v00, v01, v10, v11;
    if (pi >= (G1_PEDAL_N - 1U)) { pi = G1_PEDAL_N - 2U; }
    if (si >= (G1_SPD_N - 1U))   { si = G1_SPD_N - 2U; }
    fp  = p - (float)pi;
    fs  = s - (float)si;
    i00 = (si * G1_PEDAL_N) + pi;
    i01 = i00 + 1U;
    i10 = ((si + 1U) * G1_PEDAL_N) + pi;
    i11 = i10 + 1U;
    v00 = (k_g1_eco[i00] < k_g1_sport[i00]) ? k_g1_eco[i00] : k_g1_sport[i00];
    v01 = (k_g1_eco[i01] < k_g1_sport[i01]) ? k_g1_eco[i01] : k_g1_sport[i01];
    v10 = (k_g1_eco[i10] < k_g1_sport[i10]) ? k_g1_eco[i10] : k_g1_sport[i10];
    v11 = (k_g1_eco[i11] < k_g1_sport[i11]) ? k_g1_eco[i11] : k_g1_sport[i11];
    return ((v00 + fp * (v01 - v00)) * (1.0f - fs)) + ((v10 + fp * (v11 - v10)) * fs);
}

/* Full-pedal unified conservative envelope for the current gear at this speed (wheel Nm). */
static float gen1_calc_full_pedal_envelope_nm(vcu_gear_t gear, vcu_drive_mode_t mode, float spd_kmh)
{
    (void)mode;
    if (gear == VCU_GEAR_R) {
        return gen1_interp_torque_map_2d(k_g1_rev, G1_RSPD_N, 100.0f, spd_kmh);
    }
    return gen1_interp_unified_drive_map_2d(100.0f, spd_kmh);
}

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in calc_brake_pedal_regen_trq.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-TRQ-001] [REQ-TRQ-002] [REQ-TRQ-003]
 * @param   brake_pedal_pct  Normalized percentage [0.0 .. 100.0] %.
 * @param   pedal_pct        Normalized percentage [0.0 .. 100.0] %.
 * @param   spd_kmh          Vehicle speed in km/h.
 * @param   gear             Validated input/state parameter.
 * @param   abs_active       Electrical current in Amperes (A).
 * @param   faded_out        Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float calc_brake_pedal_regen_trq(float brake_pedal_pct, float pedal_pct,
                                        float spd_kmh, vcu_gear_t gear,
                                        bool abs_active, bool *faded_out)
{
    float brk;
    float frac;
    float base;
    if ((gear != VCU_GEAR_D) || abs_active || (pedal_pct > VCU_PEDAL_DEADBAND_PCT) ||
        (spd_kmh <= 0.01f) || !vcu_is_finite_f32(brake_pedal_pct)) {
        return 0.0f;
    }
    brk = vcu_clamp_f32(brake_pedal_pct, 0.0f, 100.0f);
    if (brk <= VCU_BRAKE_REGEN_DEADBAND_PCT) {
        return 0.0f;
    }
    frac = vcu_clamp_f32(
        vcu_safe_div_f32(brk - VCU_BRAKE_REGEN_DEADBAND_PCT,
                         VCU_BRAKE_REGEN_FULL_PCT - VCU_BRAKE_REGEN_DEADBAND_PCT, 0.0f),
        0.0f, 1.0f);
    /* v2026.12.31.2: full regen follows the Gen 1 speed-dependent coast map (9,500 Nm at 80 km/h). */
    base = gen1_interp_regen_map_1d(spd_kmh) * frac;
    if (spd_kmh < VCU_REGEN_FADE_START_KMH) {
        if (faded_out != NULL) {
            *faded_out = true;
        }
        base *= vcu_clamp_f32(vcu_safe_div_f32(spd_kmh, VCU_REGEN_FADE_START_KMH, 0.0f), 0.0f, 1.0f);
    }
    return base;
}

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in calc_thermal_derate.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-TRQ-001] [REQ-TRQ-002] [REQ-TRQ-003]
 * @param   temp_c           Temperature in degrees Celsius (degC).
 * @param   prof             Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float calc_thermal_derate(float temp_c, const vcu_mcu_profile_t *prof)
{
    if (!vcu_is_finite_f32(temp_c)) {
        return 0.0f;
    }
    if (temp_c <= prof->overtemp_derate_start_c) {
        return 1.0f;
    }
    if (temp_c >= prof->overtemp_cutoff_c) {
        return 0.0f;
    }
    return vcu_clamp_f32(
        vcu_safe_div_f32(prof->overtemp_cutoff_c - temp_c,
                         prof->overtemp_cutoff_c - prof->overtemp_derate_start_c, 0.0f),
        0.0f, 1.0f);
}

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in calc_pump_pwm.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-TRQ-001] [REQ-TRQ-002] [REQ-TRQ-003]
 * @param   temp_c           Temperature in degrees Celsius (degC).
 * @param   prof             Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint8_t calc_pump_pwm(float temp_c, const vcu_mcu_profile_t *prof)
{
    float frac;
    float pwm;
    if (!vcu_is_finite_f32(temp_c)) {
        return prof->pump_pwm_max_pct;
    }
    if (temp_c <= 35.0f) {
        return prof->pump_pwm_min_pct;
    }
    if (temp_c >= prof->pump_full_temp_c) {
        return prof->pump_pwm_max_pct;
    }
    frac = vcu_safe_div_f32(temp_c - 35.0f, prof->pump_full_temp_c - 35.0f, 1.0f);
    pwm  = (float)prof->pump_pwm_min_pct +
           frac * (float)(prof->pump_pwm_max_pct - prof->pump_pwm_min_pct);
    return (uint8_t)vcu_clamp_f32(pwm, (float)prof->pump_pwm_min_pct, (float)prof->pump_pwm_max_pct);
}

/**
 * @brief   Execute approx_sin_grade operation within Level 1 Longitudinal Torque Arbitrator, S-Curve Limiter, Creep & Anti-Rollback.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-001] [REQ-TRQ-002] [REQ-TRQ-003]
 * @param   grade_pct        Normalized percentage [0.0 .. 100.0] %.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float approx_sin_grade(float grade_pct)
{
    /* grade_pct = 100 * tan(theta); sin(theta) = g / sqrt(1 + g^2) */
    float g = vcu_clamp_f32(grade_pct * 0.01f, -0.35f, 0.35f);
    float g2 = g * g;
    /* 1 / sqrt(1 + g^2) ~= 1 - 0.5*g^2 + 0.375*g^4 (error < 0.05% for |grade| <= 30%) */
    float inv_hyp = 1.0f - (0.5f * g2) + (0.375f * g2 * g2);
    return g * inv_hyp;
}

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in calc_base_creep_cap_nm.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-TRQ-001] [REQ-TRQ-002] [REQ-TRQ-003]
 * @param   mass_kg          Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float calc_base_creep_cap_nm(float mass_kg)
{
    float m = vcu_clamp_f32(mass_kg, VCU_VEH_MASS_MIN_KG, VCU_VEH_MASS_MAX_KG);
    if (m <= VCU_VEH_MASS_LOW_TIER_KG) {
        return VCU_CREEP_CAP_LOW_MASS_NM;
    }
    if (m <= VCU_VEH_MASS_MID_TIER_KG) {
        float frac = vcu_safe_div_f32(m - VCU_VEH_MASS_LOW_TIER_KG,
                                      VCU_VEH_MASS_MID_TIER_KG - VCU_VEH_MASS_LOW_TIER_KG, 0.0f);
        return VCU_CREEP_CAP_LOW_MASS_NM +
               frac * (VCU_CREEP_CAP_MID_MASS_NM - VCU_CREEP_CAP_LOW_MASS_NM);
    }
    {
        float frac = vcu_safe_div_f32(m - VCU_VEH_MASS_MID_TIER_KG,
                                      VCU_VEH_MASS_FULL_GVW_KG - VCU_VEH_MASS_MID_TIER_KG, 1.0f);
        frac = vcu_clamp_f32(frac, 0.0f, 1.0f);
        return VCU_CREEP_CAP_MID_MASS_NM +
               frac * (VCU_CREEP_CAP_HIGH_MASS_NM - VCU_CREEP_CAP_MID_MASS_NM);
    }
}

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in calc_dynamic_creep_cap_nm.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-TRQ-001] [REQ-TRQ-002] [REQ-TRQ-003]
 * @param   mass_kg          Validated input/state parameter.
 * @param   opposing_grade_pct Normalized percentage [0.0 .. 100.0] %.
 * @param   rollback_active  Electrical current in Amperes (A).
 * @param   tire_r           Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float calc_dynamic_creep_cap_nm(float mass_kg, float opposing_grade_pct, bool rollback_active, float tire_r)
{
    float base_cap = calc_base_creep_cap_nm(mass_kg);
    float cap = base_cap;
    if (opposing_grade_pct > 0.5f) {
        float hold_trq = mass_kg * 9.81f * approx_sin_grade(opposing_grade_pct) * tire_r;
        float grade_cap = (hold_trq * 1.25f) + 1500.0f;
        if (grade_cap > cap) {
            cap = grade_cap;
        }
    }
    if (rollback_active) {
        /* Guarantee authority up to ~16% grade for current mass while estimator converges */
        float rb_cap = (mass_kg * 9.81f * 0.16f * tire_r) + 2000.0f;
        if (rb_cap > cap) {
            cap = rb_cap;
        }
    }
    return vcu_clamp_f32(cap, VCU_CREEP_CAP_LOW_MASS_NM, VCU_CREEP_ABS_MAX_WHEEL_NM);
}

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in update_grade_estimator.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-TRQ-001] [REQ-TRQ-002] [REQ-TRQ-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 * @param   in               Current-cycle physical input snapshot (must be non-NULL).
 * @param   signed_spd_kmh   Vehicle speed in km/h.
 * @param   mass_kg          Validated input/state parameter.
 * @param   tire_r           Validated input/state parameter.
 * @param   dt_s             Control step period in seconds (nominally 0.010 s).
 */
static void update_grade_estimator(vcu_torque_ctx_t *ctx, const vcu_torque_in_t *in,
                                   float signed_spd_kmh, float mass_kg, float tire_r, float dt_s)
{
    if (in->ext_grade_valid && vcu_is_finite_f32(in->ext_grade_pct)) {
        ctx->grade_est_signed_pct = vcu_clamp_f32(in->ext_grade_pct, -25.0f, 25.0f);
        ctx->prev_signed_spd_kmh  = signed_spd_kmh;
        ctx->signed_spd_seen      = true;
        return;
    }

    if (!ctx->signed_spd_seen) {
        ctx->prev_signed_spd_kmh = signed_spd_kmh;
        ctx->signed_spd_seen     = true;
        return;
    }

    /* Freeze grade estimator when brake or EPB is holding the truck (unknown brake force) */
    if (!in->brake_valid && !in->epb_applied && (ctx->prev_regen_nm <= 1.0f) && in->actual_trq_valid &&
        vcu_is_finite_f32(in->actual_wheel_trq_nm)) {
        float dv_mps = (signed_spd_kmh - ctx->prev_signed_spd_kmh) * (1.0f / 3.6f);
        float a_raw  = vcu_safe_div_f32(dv_mps, dt_s, 0.0f);
        float alpha_a = vcu_clamp_f32(dt_s / (0.12f + dt_s), 0.01f, 0.5f);
        float a_trq;
        float g_pct_raw;
        float alpha_g;

        a_raw = vcu_clamp_f32(a_raw, -6.0f, 6.0f);
        ctx->accel_filt_mps2 += alpha_a * (a_raw - ctx->accel_filt_mps2);

        a_trq = vcu_safe_div_f32(in->actual_wheel_trq_nm,
                                 mass_kg * tire_r, 0.0f);
        /* World-frame grade: a_meas = a_trq - g*sin(theta) => g*sin(theta) = a_trq - a_meas */
        g_pct_raw = vcu_clamp_f32(((a_trq - ctx->accel_filt_mps2) / 9.81f) * 100.0f,
                                  -25.0f, 25.0f);
        alpha_g = vcu_clamp_f32(dt_s / (0.20f + dt_s), 0.01f, 0.35f);
        ctx->grade_est_signed_pct += alpha_g * (g_pct_raw - ctx->grade_est_signed_pct);
    }

    ctx->prev_signed_spd_kmh = signed_spd_kmh;
}

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in calc_raw_regen_trq.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-TRQ-001] [REQ-TRQ-002] [REQ-TRQ-003]
 * @param   paddle_level     Validated input/state parameter.
 * @param   pedal_pct        Normalized percentage [0.0 .. 100.0] %.
 * @param   speed_kmh        Vehicle speed in km/h.
 * @param   gear             Validated input/state parameter.
 * @param   faded            Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float calc_raw_regen_trq(uint8_t paddle_level, float pedal_pct,
                                float speed_kmh, vcu_gear_t gear, bool *faded)
{
    static const float k_paddle_frac[4] = { 0.0f, 0.33f, 0.66f, 1.0f };
    uint8_t lvl;
    float   raw;
    *faded = false;
    if ((gear != VCU_GEAR_D) || (pedal_pct > VCU_PEDAL_DEADBAND_PCT) || (speed_kmh <= 0.01f)) {
        return 0.0f;
    }

    lvl = (paddle_level > 3U) ? 3U : paddle_level;
    /* v2026.12.31.2: full regen follows the Gen 1 speed-dependent coast map (9,500 Nm at 80 km/h). */
    raw = gen1_interp_regen_map_1d(speed_kmh) * k_paddle_frac[lvl];

    /* Linear low-speed electric regen fade-out below 5.0 km/h down to 0 km/h */
    if (speed_kmh < VCU_REGEN_FADE_START_KMH) {
        float fade_scale = vcu_safe_div_f32(speed_kmh, VCU_REGEN_FADE_START_KMH, 0.0f);
        raw *= vcu_clamp_f32(fade_scale, 0.0f, 1.0f);
        if (lvl > 0U) {
            *faded = true;
        }
    }
    return raw;
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vcu_torque_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-TRQ-001] [REQ-TRQ-002] [REQ-TRQ-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
void vcu_torque_init(vcu_torque_ctx_t *ctx)
{
    if (ctx != NULL) {
        ctx->prev_trq_nm           = 0.0f;
        ctx->prev_rate_nm_s        = 0.0f;
        ctx->prev_regen_nm         = 0.0f;
        ctx->prev_speed_kmh        = 0.0f;
        ctx->regen_fall_ceiling_nm = 0.0f;
        ctx->speed_seen            = false;
        ctx->regen_hold_no_rise    = false;
        ctx->regen_soc_inhibited   = false;

        ctx->creep_int_nm          = 0.0f;
        ctx->grade_est_signed_pct  = 0.0f;
        ctx->prev_signed_spd_kmh   = 0.0f;
        ctx->accel_filt_mps2       = 0.0f;
        ctx->signed_spd_seen       = false;
        ctx->hold_fail_ms          = 0U;
        ctx->hold_fail_latched     = false;
        ctx->prev_gear             = VCU_GEAR_N;
    }
}

/**
 * @brief   Run one periodic control/supervision cycle (10 ms closed-loop longitudinal torque control) in vcu_torque_step.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-TRQ-001] [REQ-TRQ-002] [REQ-TRQ-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 * @param   in               Current-cycle physical input snapshot (must be non-NULL).
 * @param   dt_s             Control step period in seconds (nominally 0.010 s).
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void vcu_torque_step(vcu_torque_ctx_t *ctx, const vcu_torque_in_t *in,
                     float dt_s, vcu_torque_out_t *out)
{
    /* v2026.12.31.5 (Wen Han 2026-12-31 17:31 Asia/Shanghai: 「赶紧改成止只有economy模式」):
     * Gen 2 VCU has ONLY ECO (economy) mode. Whatever drive-mode request arrived
     * (CDCU cockpit switch, CAN, configuration or stored value), the torque path
     * always uses the Gen 1 ECO map (peak 32,000 Nm wheel). A POWER request is
     * ignored. The request itself stays in in->drive_mode only for traceability.
     * Compared with a previous ECO request nothing changes. Compared with a previous
     * POWER request the torque is lower at most points, BUT the Gen 1 ECO map is
     * higher than the Gen 1 Sport map around 20-35 km/h (e.g. 30 km/h, 100 % pedal:
     * ECO 27,000 vs Sport 25,000 Nm wheel, ratio 1.080). This follows Wen's explicit
     * ECO-only instruction; it is reported for Wen's awareness.
     * No other calibration is changed. */
    const vcu_drive_mode_t mode_used = VCU_MODE_ECO;
    /* in->drive_mode (requested mode) is intentionally not read: traceability only. */
    vcu_mcu_profile_t prof;
    float spd;
    float dir_sign;
    float signed_spd_kmh;
    float v_dir_kmh;
    float mass_kg;
    float opposing_grade_pct;
    float static_hold_trq_nm;
    float creep_cap_nm;
    float pedal;
    float eff_pedal;
    float max_trq;
    float pedal_norm;
    float driver_trq;
    float creep_trq;
    float arb_trq;
    float therm_derate;
    float combined_derate;
    float dt_safe;
    float desired_rate;
    float max_rate_delta;
    float limited_rate;
    float next_trq;
    float raw_regen;
    float max_regen_step;
    bool  immediate_cut;
    bool  regen_faded;
    bool  falling;
    bool  rollback_now = false;
    bool  handover_now = false;
    bool  saturated_now = false;

    if ((ctx == NULL) || (in == NULL) || (out == NULL)) {
        return;
    }

    out->brake_regen_active = false;
    out->bms_dischg_limited = false;
    out->bms_regen_limited  = false;
    out->max_speed_limited   = false;
    out->soc_regen_inhibited = false;

    prof    = vcu_get_mcu_profile(in->mcu_variant);
    spd     = vcu_clamp_f32(in->veh_speed_kmh, 0.0f, 140.0f);
    dt_safe = vcu_clamp_f32(dt_s, 0.001f, 0.100f);
    dir_sign = (in->gear == VCU_GEAR_R) ? -1.0f : 1.0f;

    if (in->signed_speed_valid && vcu_is_finite_f32(in->signed_veh_speed_kmh)) {
        signed_spd_kmh = vcu_clamp_f32(in->signed_veh_speed_kmh, -140.0f, 140.0f);
    } else {
        signed_spd_kmh = dir_sign * spd;
    }
    v_dir_kmh = signed_spd_kmh * dir_sign;

    mass_kg = (vcu_is_finite_f32(in->veh_mass_kg) && (in->veh_mass_kg > 1000.0f))
                  ? vcu_clamp_f32(in->veh_mass_kg, VCU_VEH_MASS_MIN_KG, VCU_VEH_MASS_MAX_KG)
                  : VCU_VEH_MASS_DEFAULT_KG;

    therm_derate = calc_thermal_derate(in->mcu_max_temp_c, &prof);
    if (in->use_per_motor_array) {
        uint32_t mi;
        uint8_t mask = (in->motor_active_mask != 0U) ? (uint8_t)(in->motor_active_mask & 0x0FU) : 0x0FU;
        bool any = false;
        float worst = 1.0f;
        for (mi = 0U; mi < 4U; mi++) {
            vcu_mcu_profile_t mp;
            float d;
            if (((mask & (1U << mi)) == 0U) ||
                (in->per_motor_brand[mi] == VCU_MCU_BRAND_UNKNOWN)) {
                continue;
            }
            mp = vcu_get_mcu_profile(in->per_motor_brand[mi]);
            d = calc_thermal_derate(in->per_motor_temp_c[mi], &mp);
            if (!any || (d < worst)) {
                worst = d;
            }
            any = true;
        }
        if (any) {
            therm_derate = worst;
        }
    }
    out->thermal_derate_factor = therm_derate;
    out->mcu_pump_pwm_pct      = calc_pump_pwm(in->mcu_max_temp_c, &prof);
    out->rev_speed_capped      = false;
    out->asr_clamped           = false;
    out->regen_low_speed_faded = false;
    out->creep_trq_nm          = 0.0f;
    out->creep_trq_cap_nm      = 0.0f;
    out->grade_est_pct         = 0.0f;
    out->regen_wheel_trq_nm    = 0.0f;
    out->rollback_detected     = false;
    out->creep_saturated       = false;
    out->hill_hold_failed      = false;
    out->brake_handover_active = false;

    /* Reset creep integrator on gear change */
    if (in->gear != ctx->prev_gear) {
        ctx->creep_int_nm      = 0.0f;
        ctx->hold_fail_ms      = 0U;
        ctx->hold_fail_latched = false;
        ctx->prev_gear         = in->gear;
    }

    immediate_cut = (!in->hv_ready) ||
                    (in->gear == VCU_GEAR_N) ||
                    in->force_zero_torque ||
                    in->boa_latched;

    if (immediate_cut) {
        out->raw_arbitrated_trq_nm = 0.0f;
        out->target_wheel_trq_nm   = 0.0f;
        out->regen_wheel_trq_nm    = 0.0f;
        ctx->prev_trq_nm           = 0.0f;
        ctx->prev_rate_nm_s        = 0.0f;
        ctx->prev_regen_nm         = 0.0f;
        ctx->regen_hold_no_rise    = false;
        ctx->regen_fall_ceiling_nm = 0.0f;
        ctx->creep_int_nm          = 0.0f;
        ctx->hold_fail_ms          = 0U;
        ctx->hold_fail_latched     = false;
        ctx->prev_signed_spd_kmh   = signed_spd_kmh;
        ctx->signed_spd_seen       = true;
        return;
    }

    /* Update online grade estimator (world-frame) */
    float tire_r = (in->tire_radius_m > 0.1f) ? in->tire_radius_m : VCU_TIRE_ROLL_RADIUS_M;
    update_grade_estimator(ctx, in, signed_spd_kmh, mass_kg, tire_r, dt_safe);
    opposing_grade_pct = ctx->grade_est_signed_pct * dir_sign;
    out->grade_est_pct = opposing_grade_pct;

    static_hold_trq_nm = (opposing_grade_pct > 0.0f)
                             ? (mass_kg * 9.81f * approx_sin_grade(opposing_grade_pct) * tire_r)
                             : 0.0f;

    /* 1. Driver demand with smooth low-speed deadband + ECO progressive vs POWER linear */
    pedal = vcu_clamp_f32(in->pedal_pct, 0.0f, 100.0f);
    if (pedal <= VCU_PEDAL_DEADBAND_PCT) {
        eff_pedal = 0.0f;
    } else {
        eff_pedal = vcu_safe_div_f32(pedal - VCU_PEDAL_DEADBAND_PCT,
                                     100.0f - VCU_PEDAL_DEADBAND_PCT, 0.0f) * 100.0f;
    }
    /* v2026.12.31.2 (Wen Han 2026-12-31 13:39): driver demand = Gen 1 V01.01.03L
     * pedal x speed map (wheel Nm). POWER = Gen 1 Sport map, ECO = Gen 1 ECO map,
     * R = Gen 1 reverse map. The Gen 1 maps already contain the pedal shaping, so the
     * former linear / progressive pedal curves are not applied on top (they would
     * deviate from Gen 1). Deadband still zeroes pedal <= 1.5 %. Lookup uses the raw
     * pedal, exactly as Gen 1 does, so Gen 2 never exceeds Gen 1 at any pedal/speed. */
    if (pedal <= VCU_PEDAL_DEADBAND_PCT) {
        driver_trq = 0.0f;
    } else if (in->gear == VCU_GEAR_R) {
        driver_trq = gen1_interp_torque_map_2d(k_g1_rev, G1_RSPD_N, pedal, spd);
    } else {
        /* Single unified conservative ECO-only map: min(Gen 1 ECO, Gen 1 Sport) at every cell. */
        driver_trq = gen1_interp_unified_drive_map_2d(pedal, spd);
    }
    max_trq = gen1_calc_full_pedal_envelope_nm(in->gear, mode_used, spd);
    pedal_norm = vcu_clamp_f32(eff_pedal * 0.01f, 0.0f, 1.0f);
    (void)pedal_norm;

    /* 2. Closed-loop PI creep & anti-rollback (D: 2.5/5.0 km/h, R: 1.8/4.0 km/h) */
    rollback_now = (v_dir_kmh < VCU_CREEP_ROLLBACK_TRIG_KMH);
    creep_cap_nm = calc_dynamic_creep_cap_nm(mass_kg, opposing_grade_pct, rollback_now, tire_r);
    out->creep_trq_cap_nm = creep_cap_nm;

    {
        float target_kmh = (in->gear == VCU_GEAR_D) ? VCU_CREEP_D_TARGET_KMH : VCU_CREEP_R_TARGET_KMH;
        float zero_kmh   = (in->gear == VCU_GEAR_D) ? VCU_CREEP_D_ZERO_KMH   : VCU_CREEP_R_ZERO_KMH;
        float brk_pct    = vcu_clamp_f32(in->brake_pedal_pct, 0.0f, 100.0f);

        if (in->epb_applied) {
            creep_trq              = 0.0f;
            ctx->creep_int_nm      = 0.0f;
            ctx->hold_fail_ms      = 0U;
            ctx->hold_fail_latched = false;
        } else if (in->brake_valid) {
            /* Brake pressed: no creep acceleration on flat ground or under firm braking.
             * On a slope during brake release (0 < brk_pct < 25% or AutoHold handoff),
             * pre-load holding torque so release is smooth without rollback. */
            bool slope_present = (opposing_grade_pct >= VCU_CREEP_GRADE_HANDOVER_PCT) || rollback_now;
            bool in_release_zone = (brk_pct > 0.1f) && (brk_pct < VCU_CREEP_BRK_HANDOVER_PCT);
            bool autohold_handoff = in->autohold_active && (brk_pct < VCU_CREEP_BRK_HANDOVER_PCT);

            if (slope_present && (in_release_zone || autohold_handoff) && (v_dir_kmh < target_kmh)) {
                float blend = vcu_clamp_f32(
                    vcu_safe_div_f32(VCU_CREEP_BRK_HANDOVER_PCT - brk_pct,
                                     VCU_CREEP_BRK_HANDOVER_PCT, 0.0f),
                    0.0f, 1.0f);
                float hold_target = vcu_min_f32(creep_cap_nm, static_hold_trq_nm * 0.95f);
                creep_trq         = blend * hold_target;
                ctx->creep_int_nm = creep_trq;
                handover_now      = true;
            } else {
                creep_trq              = 0.0f;
                ctx->creep_int_nm      = 0.0f;
                ctx->hold_fail_ms      = 0U;
                ctx->hold_fail_latched = false;
            }
        } else if (v_dir_kmh >= zero_kmh) {
            creep_trq              = 0.0f;
            ctx->creep_int_nm      = 0.0f;
            ctx->hold_fail_ms      = 0U;
            ctx->hold_fail_latched = false;
        } else {
            float err_kmh = target_kmh - v_dir_kmh;
            float m_scale = vcu_clamp_f32(mass_kg / VCU_VEH_MASS_DEFAULT_KG, 0.8f, 5.0f);
            float kp      = rollback_now ? (3500.0f * m_scale) : (900.0f * m_scale);
            float ki      = rollback_now ? (1800.0f * m_scale) : (120.0f * m_scale);
            float trq_ff  = (opposing_grade_pct > 0.5f) ? static_hold_trq_nm : 0.0f;
            float exit_scale = 1.0f;
            float eff_cap;
            float unsat;

            if (v_dir_kmh > target_kmh) {
                exit_scale = vcu_clamp_f32(
                    vcu_safe_div_f32(zero_kmh - v_dir_kmh, zero_kmh - target_kmh, 0.0f),
                    0.0f, 1.0f);
            }
            eff_cap = creep_cap_nm * exit_scale;

            /* Conditional integration (anti-windup): integrate only if not pushing further into saturation */
            unsat = trq_ff + (kp * err_kmh) + ctx->creep_int_nm;
            if (!((unsat >= eff_cap) && (err_kmh > 0.0f)) &&
                !((unsat <= 0.0f) && (err_kmh < 0.0f))) {
                ctx->creep_int_nm += ((err_kmh < 0.0f) ? (2.5f * ki) : ki) * err_kmh * dt_safe;
            }
            ctx->creep_int_nm = vcu_clamp_f32(ctx->creep_int_nm, 0.0f, eff_cap);

            creep_trq = vcu_clamp_f32(trq_ff + (kp * err_kmh) + ctx->creep_int_nm,
                                      0.0f, eff_cap);

            if ((creep_trq >= (creep_cap_nm - 1.0f)) && (err_kmh > 0.2f)) {
                saturated_now = true;
            }

            if (saturated_now && (creep_cap_nm >= (VCU_CREEP_ABS_MAX_TRQ_NM - 10.0f)) && (v_dir_kmh < VCU_CREEP_HOLD_FAIL_SPD_KMH)) {
                uint32_t next_ms = (uint32_t)ctx->hold_fail_ms + (uint32_t)(dt_safe * 1000.0f + 0.5f);
                ctx->hold_fail_ms = (next_ms > 60000UL) ? 60000U : (uint16_t)next_ms;
                if (ctx->hold_fail_ms >= VCU_CREEP_HOLD_FAIL_MS) {
                    ctx->hold_fail_latched = true;
                }
            } else if (v_dir_kmh >= 0.0f) {
                ctx->hold_fail_ms      = 0U;
                ctx->hold_fail_latched = false;
            }
        }
    }

    /* v2026.12.31.2 no-inversion rule: creep / hill-hold never exceeds the Gen 1
     * full-pedal envelope of the current gear/mode at the current speed. */
    {
        float env_now = gen1_calc_full_pedal_envelope_nm(in->gear, mode_used, spd);
        if (creep_trq > env_now) {
            creep_trq = env_now;
        }
        if (creep_cap_nm > env_now) {
            creep_cap_nm = env_now;
            out->creep_trq_cap_nm = creep_cap_nm;
        }
        if (ctx->creep_int_nm > env_now) {
            ctx->creep_int_nm = env_now;
        }
    }

    out->creep_trq_nm          = creep_trq;
    out->rollback_detected     = rollback_now;
    out->creep_saturated       = saturated_now;
    out->hill_hold_failed      = ctx->hold_fail_latched;
    out->brake_handover_active = handover_now;

    /* 3. Arbitrate driver vs creep. Brake suppresses driver acceleration,
     *    while preserving slope brake-release handover holding torque. */
    if (in->brake_valid) {
        arb_trq = handover_now ? creep_trq : 0.0f;
    } else {
        arb_trq = vcu_max_f32(driver_trq, creep_trq);
    }

    /* 4. Global unbypassable reverse speed cap (10.0 km/h in reverse direction) + NaN fail-safe */
    if (!vcu_is_finite_f32(in->veh_speed_kmh)) {
        arb_trq = 0.0f;
        if (in->gear == VCU_GEAR_R) {
            out->rev_speed_capped = true;
        }
    } else if (in->gear == VCU_GEAR_R) {
        /* Cap applies to actual reverse travel speed (v_dir_kmh > 0 in R), not forward rollback */
        float rev_spd = (v_dir_kmh > 0.0f) ? v_dir_kmh : 0.0f;
        if (rev_spd >= VCU_REV_SPEED_CAP_KMH) {
            arb_trq = 0.0f;
            out->rev_speed_capped = true;
        } else if (rev_spd > VCU_REV_SPEED_TAPER_KMH) {
            float rev_scale = vcu_safe_div_f32(VCU_REV_SPEED_CAP_KMH - rev_spd,
                                               VCU_REV_SPEED_CAP_KMH - VCU_REV_SPEED_TAPER_KMH,
                                               0.0f);
            arb_trq *= vcu_clamp_f32(rev_scale, 0.0f, 1.0f);
            out->rev_speed_capped = true;
        }
    }

    /* 4b. Forward max-speed limiter (smooth 3 km/h linear taper before S-curve rate limiter).
     * Only active when max_speed_limit_kmh > 0 (mandated markets). <=0 / non-finite = NO limiter
     * (Wen 2026-12-29: no-mandate markets are unlimited; never fall back to 89 km/h). */
    if ((in->gear == VCU_GEAR_D) && vcu_is_finite_f32(in->veh_speed_kmh) &&
        vcu_is_finite_f32(in->max_speed_limit_kmh) && (in->max_speed_limit_kmh > 0.0f)) {
        float lim_kmh = vcu_clamp_f32(in->max_speed_limit_kmh, 40.0f, 120.0f);
        float taper_start = lim_kmh - VCU_MAX_SPD_TAPER_BAND_KMH;
        if (spd >= lim_kmh) {
            arb_trq = 0.0f;
            out->max_speed_limited = true;
        } else if (spd > taper_start) {
            float spd_scale = vcu_safe_div_f32(lim_kmh - spd, VCU_MAX_SPD_TAPER_BAND_KMH, 0.0f);
            spd_scale = vcu_clamp_f32(spd_scale, 0.0f, 1.0f);
            arb_trq *= spd_scale;
            out->max_speed_limited = true;
        }
    }

    /* 5. Apply combined safety + MCU thermal derate */
    combined_derate = vcu_min_f32(vcu_clamp_f32(in->safety_derate_factor, 0.0f, 1.0f),
                                  therm_derate);
    arb_trq *= combined_derate;

    /* 6. ASR min-select */
    if (in->asr_active) {
        /* ASR reference is the Gen 1 Sport peak (35,000 Nm wheel); also never above the
         * Gen 1 full-pedal envelope at the current speed. */
        float asr_cap = vcu_clamp_f32(in->asr_limit_trq_nm, 0.0f, VCU_MAX_WHEEL_TRQ_POWER_WHEEL_NM);
        if (asr_cap > max_trq) {
            asr_cap = max_trq;
        }
        if (asr_cap < arb_trq) {
            arb_trq = asr_cap;
            out->asr_clamped = true;
        }
    }

    /* 6b. BMS discharge power limit (kW -> wheel Nm cap, pre-S-curve for smooth limiting) */
    if (in->bms_power_limit_valid) {
        if (!vcu_is_finite_f32(in->bms_dischg_power_limit_kw) || (in->bms_dischg_power_limit_kw <= 0.0f)) {
            if (arb_trq > 0.0f) {
                arb_trq = 0.0f;
                out->bms_dischg_limited = true;
            }
        } else {
            float wheel_omega = vcu_max_f32((spd * (1.0f / 3.6f)) / tire_r,
                                            VCU_PWR_LIM_MIN_OMEGA_RAD_S);
            float dischg_cap_nm = (in->bms_dischg_power_limit_kw * 1000.0f * VCU_PWR_LIM_DISCHG_EFF) / wheel_omega;
            if (dischg_cap_nm < arb_trq) {
                arb_trq = dischg_cap_nm;
                out->bms_dischg_limited = true;
            }
        }
    }

        out->raw_arbitrated_trq_nm = arb_trq;

    /* 7. S-curve (jerk-limited) torque rate limiter.
     *    Anti-rollback / heavy-load creep may use up to VCU_CREEP_RISE_RATE_NM_S
     *    (2800 Nm/s total => <=1140 Nm/s on M0/M2, strictly within 1200 Nm/s per-motor slew). */
    {
        /* v2026.12.31.2: restore the pre-.1 hill-hold fast-path condition and jerk bound. */
        bool hillhold_fast = (creep_trq >= driver_trq) &&
                             (rollback_now || handover_now || (opposing_grade_pct >= VCU_CREEP_GRADE_HANDOVER_PCT));
        float jerk_lim = hillhold_fast ? VCU_TRQ_JERK_LIMIT_HILLHOLD_WHEEL_NM_S2 : VCU_TRQ_JERK_LIMIT_WHEEL_NM_S2;
        float rise_rate_cap = hillhold_fast ? VCU_CREEP_RISE_RATE_WHEEL_NM_S : VCU_TRQ_RISE_RATE_WHEEL_NM_S;
        desired_rate   = vcu_safe_div_f32(arb_trq - ctx->prev_trq_nm, dt_safe, 0.0f);
        desired_rate   = vcu_clamp_f32(desired_rate, -VCU_TRQ_FALL_RATE_WHEEL_NM_S, rise_rate_cap);
        max_rate_delta = jerk_lim * dt_safe;
    }

    if (desired_rate > (ctx->prev_rate_nm_s + max_rate_delta)) {
        limited_rate = ctx->prev_rate_nm_s + max_rate_delta;
    } else if (desired_rate < (ctx->prev_rate_nm_s - max_rate_delta)) {
        limited_rate = ctx->prev_rate_nm_s - max_rate_delta;
    } else {
        limited_rate = desired_rate;
    }

    next_trq = ctx->prev_trq_nm + (limited_rate * dt_safe);
    if ((arb_trq > ctx->prev_trq_nm) && (next_trq > arb_trq)) {
        next_trq     = arb_trq;
        limited_rate = 0.0f;
    } else if ((arb_trq < ctx->prev_trq_nm) && (next_trq < arb_trq)) {
        next_trq     = arb_trq;
        limited_rate = 0.0f;
    }
    next_trq = vcu_clamp_f32(next_trq, 0.0f, VCU_MAX_WHEEL_TRQ_REVERSE_WHEEL_NM);

    /* Unbypassable post-S-curve reverse speed cap: never let S-curve fall inertia
     * carry positive drive torque past 10.0 km/h in reverse. */
    if ((in->gear == VCU_GEAR_R) && out->rev_speed_capped) {
        if (next_trq > arb_trq) {
            next_trq     = arb_trq;
            limited_rate = 0.0f;
        }
    }

    ctx->prev_trq_nm         = next_trq;
    ctx->prev_rate_nm_s      = limited_rate;
    out->target_wheel_trq_nm = next_trq;

    /* 8. Smooth regen (paddle + brake-pedal blended) + BMS charge power limit + low-speed fade (<5 km/h -> 0) */
    {
        float paddle_regen = calc_raw_regen_trq(in->regen_paddle_level, pedal, spd, in->gear, &regen_faded);
        float brake_regen  = calc_brake_pedal_regen_trq(in->brake_pedal_pct, pedal, spd, in->gear,
                                                        in->abs_active, &regen_faded);
        out->brake_regen_active = (brake_regen > 0.5f);
        raw_regen = vcu_max_f32(paddle_regen, brake_regen);
    }
    raw_regen *= combined_derate;
    /* BUG-003: Worldwide BMS SOC full-charge regen gate (Gen1 OS:4162-4163, L130199):
     * SOC > ren_max_soc_out_delay_pct (96%) -> inhibit regen;
     * SOC <= ren_max_soc_available_pct (95%) -> re-enable regen; hysteresis in (95, 96]. */
    {
        const vcu_grebo_world_params_t *wp = vcu_adaptive_get_grebo_world_params();
        float soc_avail = (wp != NULL) ? wp->ren_max_soc_available_pct : 95.0f;
        float soc_cut   = (wp != NULL) ? wp->ren_max_soc_out_delay_pct : 96.0f;
        if (in->bms_soc_valid) {
            if (!vcu_is_finite_f32(in->bms_soc_pct) || (in->bms_soc_pct > soc_cut)) {
                ctx->regen_soc_inhibited = true;
            } else if (in->bms_soc_pct <= soc_avail) {
                ctx->regen_soc_inhibited = false;
            }
        }
        out->soc_regen_inhibited = ctx->regen_soc_inhibited;
        if (ctx->regen_soc_inhibited) {
            raw_regen = 0.0f;
        }
    }
    if (in->bms_power_limit_valid && (raw_regen > 0.0f)) {
        if (!vcu_is_finite_f32(in->bms_chg_power_limit_kw) || (in->bms_chg_power_limit_kw <= 0.0f)) {
            raw_regen = 0.0f;
            out->bms_regen_limited = true;
        } else {
            float wheel_omega = vcu_max_f32((spd * (1.0f / 3.6f)) / tire_r,
                                            VCU_PWR_LIM_MIN_OMEGA_RAD_S);
            float chg_cap_nm = (in->bms_chg_power_limit_kw * 1000.0f * VCU_PWR_LIM_REGEN_EFF) / wheel_omega;
            if (chg_cap_nm < raw_regen) {
                raw_regen = chg_cap_nm;
                out->bms_regen_limited = true;
            }
        }
    }
    out->regen_low_speed_faded = regen_faded;

    max_regen_step = VCU_REGEN_STEP_RATE_NM_S * dt_safe;
    if (raw_regen > (ctx->prev_regen_nm + max_regen_step)) {
        out->regen_wheel_trq_nm = ctx->prev_regen_nm + max_regen_step;
    } else if (raw_regen < (ctx->prev_regen_nm - max_regen_step)) {
        out->regen_wheel_trq_nm = ctx->prev_regen_nm - max_regen_step;
    } else {
        out->regen_wheel_trq_nm = raw_regen;
    }
    /* Hard guarantee: at 0 km/h regen is strictly 0 Nm */
    if (spd <= 0.01f) {
        out->regen_wheel_trq_nm = 0.0f;
    }

    falling = ctx->speed_seen && (spd + 0.05f < ctx->prev_speed_kmh) && (spd > 0.01f);
    /* v2026.12.31.2: with the slower Gen 1-conservative regen ramp (1,200 Nm/s) and the
     * speed-dependent Gen 1 regen map, a slow deceleration (< 0.05 km/h per 10 ms) below
     * the fade start may still be ramping up. Latch the no-rise hold on ANY speed
     * decrease below 5 km/h so regen never rises again while approaching standstill. */
    if (ctx->speed_seen && (spd < ctx->prev_speed_kmh) && (spd > 0.01f) &&
        (spd < VCU_REGEN_FADE_START_KMH)) {
        ctx->regen_hold_no_rise = true;
        if (ctx->prev_regen_nm < ctx->regen_fall_ceiling_nm || !falling) {
            ctx->regen_fall_ceiling_nm = ctx->prev_regen_nm;
        }
    }
    if (ctx->speed_seen && (spd > ctx->prev_speed_kmh + 0.05f)) {
        ctx->regen_hold_no_rise = false;
    }
    if (falling && (spd < VCU_REGEN_FADE_START_KMH)) {
        ctx->regen_hold_no_rise = true;
        ctx->regen_fall_ceiling_nm = ctx->prev_regen_nm;
    } else if (falling && (ctx->prev_regen_nm > 1.0f) &&
               (out->regen_wheel_trq_nm + 0.5f < ctx->prev_regen_nm)) {
        ctx->regen_hold_no_rise = true;
        ctx->regen_fall_ceiling_nm = out->regen_wheel_trq_nm;
    }
    if (ctx->regen_hold_no_rise && (spd > 0.01f)) {
        if (out->regen_wheel_trq_nm > ctx->prev_regen_nm) {
            out->regen_wheel_trq_nm = ctx->prev_regen_nm;
        }
    }
    if (spd <= 0.01f) {
        out->regen_wheel_trq_nm = 0.0f;
        ctx->regen_hold_no_rise = false;
        ctx->regen_fall_ceiling_nm = 0.0f;
    }
    ctx->prev_regen_nm  = out->regen_wheel_trq_nm;
    ctx->prev_speed_kmh = spd;
    ctx->speed_seen     = true;
}
