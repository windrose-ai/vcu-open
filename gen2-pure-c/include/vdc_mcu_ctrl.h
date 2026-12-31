/**
 * @file    vdc_mcu_ctrl.h
 * @brief   Per-Motor Multi-Brand MCU Driver Abstraction & Instant N-1/N-2 Fault Take-Over
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Windrose 4-motor dual e-axle topology:
 * - Motor 0 (Middle-Left)  & Motor 2 (Rear-Left):  2-gear units (63.849 / 16.566)
 * - Motor 1 (Middle-Right) & Motor 3 (Rear-Right): fixed-ratio units (14.577)
 *
 * Grebo-only. Non-Grebo identification (Esprin_legacyHD / Generic) is fail-safe rejected.
 * in ONE unified firmware binary, plus 10-20 ms fault isolation & torque redistribution.
 */
#ifndef VDC_MCU_CTRL_H
#define VDC_MCU_CTRL_H

#include "vdc_types.h"
#include "vdc_config.h"

#define VDC_MCU_COUNT (4U)

/* Brand identity comes from explicit per-motor config words / factory MCUType enum.
 * Invented CAN fingerprints (0x474C42.. / 0x455350..) are REMOVED — not in factory sources.
 */
#define VDC_WARN_UNKNOWN_MCU_BRAND          (1UL << 3U)

/* Dashboard warning flag for single/dual motor take-over */
#define VDC_WARN_LIMP_SINGLE_MOTOR_TAKEOVER (1UL << 0U)
#define VDC_WARN_MECH_LOCKUP_STOP           (1UL << 1U)
#define VDC_WARN_HV_SHUTDOWN_BOUNDARY       (1UL << 2U)
#define VDC_WARN_MCU_OVERSPEED_CLEAR        (1UL << 4U) /* Gen1 Veh_TRQ_Clear on MCU overspeed */

typedef enum {
    VDC_MOTOR_TOPO_2GEAR = 0U,
    VDC_MOTOR_TOPO_FIXED = 1U
} vdc_motor_topo_t;

typedef enum {
    VDC_MCU_HEALTH_OK = 0U,
    VDC_MCU_HEALTH_ISOLATING,
    VDC_MCU_HEALTH_ISOLATED,
    VDC_MCU_HEALTH_MECH_LOCKUP
} vdc_mcu_health_t;

typedef struct {
    bool     online;
    bool     rx_fresh;           /* True when CAN frame received in current 10 ms tick */
    bool     fault_active;       /* Generic MCU fault bit */
    bool     overcurrent_fault;
    bool     resolver_hw_fault;
    float    speed_rpm;
    float    current_a;
    float    torque_fb_nm;
    float    avail_trq_nm;       /* Real-time motor shaft torque envelope (<=0 uses nominal) */
    float    temp_c;
    uint8_t  software_version;   /* from 0x18042774 data[0] (factory) */
    uint8_t  hardware_version;   /* from 0x18042774 data[1] (factory) */
    uint8_t  actual_gear;        /* For 2-gear motors: 1=low(63.849), 2=high(16.566), 0=N */
} vdc_mcu_fb_t;

typedef struct {
    bool            enable_cmd;
    bool            request_neutral;  /* For 2-gear unit isolation */
    float           torque_cmd_nm;    /* Motor-shaft torque command (Nm) */
    float           wheel_trq_share_nm;
    float           speed_limit_rpm;
    uint8_t         pump_pwm_pct;
    vdc_mcu_brand_t active_brand;
    vdc_mcu_health_t health_state;
    uint8_t          ctrl_mode_override; /* 0=default torque(2); 3=speed mode during TCU ShiftStatus==3 sync */
} vdc_mcu_cmd_t;

typedef struct {
    bool     hvil_closed;
    bool     hv_bus_short;
    bool     contactor_tripped;
    bool     shift_2gear_cut_active; /* True during 2-gear shift: fixed-ratio motors torque-fill */
    bool     immediate_zero;         /* Not Ready / N / BOA / forced zero: faulted-motor ramp cleared at once */
    float    veh_speed_kmh;
    uint16_t dt_ms;
    uint8_t  motor_active_mask;      /* Bitmask bit0=M1..bit3=M4 from F010 MotType (0 -> 0x0F default) */
    bool     hill_hold_active;       /* True during active hill-hold / anti-rollback (suppresses 0-rpm lockup false trip) */
} vdc_mcu_sys_in_t;

typedef struct {
    uint8_t  healthy_motor_count;
    float    delivered_wheel_trq_nm;
    float    total_healthy_cap_nm;
    bool     takeover_active;
    bool     limp_home_capped;
    bool     request_hv_shutdown;
    bool     request_immediate_stop;
    uint32_t warn_flags;
    uint8_t  max_pump_pwm_pct;
} vdc_mcu_sys_out_t;

typedef struct {
    vdc_mcu_brand_t  cfg_brand[VDC_MCU_COUNT];
    vdc_mcu_brand_t  active_brand[VDC_MCU_COUNT];
    vdc_motor_topo_t topo[VDC_MCU_COUNT];
    vdc_mcu_health_t health[VDC_MCU_COUNT];
    uint16_t         hb_elapsed_ms[VDC_MCU_COUNT];
    uint16_t         lockup_ms[VDC_MCU_COUNT];
    uint16_t         isolate_ms[VDC_MCU_COUNT];
    float            prev_shaft_cmd_nm[VDC_MCU_COUNT];
    float            prev_wheel_cmd_nm[VDC_MCU_COUNT];   /* Last signed wheel share per motor */
    float            wheel_cap_phys_nm[VDC_MCU_COUNT];   /* Physical wheel capability per motor */
    float            shift_share_scale[VDC_MCU_COUNT];   /* 2-gear motors: 1=full share, 0=cut */
    float            iso_ramp_wheel_nm[VDC_MCU_COUNT];   /* Non-critical isolation ramp state */
    bool             iso_ramp_active[VDC_MCU_COUNT];
    float            prev_total_wheel_nm;
    vdc_mcu_profile_t generic_profile;
    bool             generic_profile_custom;
} vdc_mcu_ctrl_ctx_t;

/* Resolve brand from explicit config only; invalid -> UNKNOWN (never assume Grebo) */
vdc_mcu_brand_t vdc_mcu_resolve_brand(vdc_mcu_brand_t cfg_brand);

/* Extensible Generic MCU profile registration */
void vdc_mcu_ctrl_set_generic_profile(vdc_mcu_ctrl_ctx_t *ctx, const vdc_mcu_profile_t *prof);

/* Full Phase-2 stateful multi-brand & fault take-over API */
void vdc_mcu_ctrl_ctx_init(vdc_mcu_ctrl_ctx_t *ctx, const vdc_mcu_brand_t per_motor_cfg[VDC_MCU_COUNT]);
void vdc_mcu_ctrl_set_cfg_brand(vdc_mcu_ctrl_ctx_t *ctx, const vdc_mcu_brand_t per_motor_cfg[VDC_MCU_COUNT]);
void vdc_mcu_ctrl_step_10ms(vdc_mcu_ctrl_ctx_t *ctx,
                            float total_wheel_trq_nm,
                            vdc_gear_t gear,
                            const vdc_mcu_sys_in_t *sys_in,
                            const vdc_mcu_fb_t fb[VDC_MCU_COUNT],
                            vdc_mcu_cmd_t cmd[VDC_MCU_COUNT],
                            vdc_mcu_sys_out_t *sys_out);

/* Phase-1 compatible convenience wrappers */
void vdc_mcu_ctrl_init(vdc_mcu_variant_t variant);
void vdc_mcu_ctrl_distribute_10ms(float total_wheel_trq_nm, vdc_gear_t gear,
                                  const vdc_mcu_fb_t fb[VDC_MCU_COUNT],
                                  vdc_mcu_cmd_t cmd[VDC_MCU_COUNT]);

#endif /* VDC_MCU_CTRL_H */
