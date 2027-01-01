/**
 * @file    vcu_mcu_ctrl.h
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
#ifndef VCU_MCU_CTRL_H
#define VCU_MCU_CTRL_H

#include "vcu_types.h"
#include "vcu_config.h"

#define VCU_MCU_COUNT (4U) /* Number of drive motors / MCUs on the vehicle */

/* Brand identity comes from explicit per-motor config words / factory MCUType enum.
 * Invented CAN fingerprints (0x474C42.. / 0x455350..) are REMOVED — not in factory sources.
 */
#define VCU_WARN_UNKNOWN_MCU_BRAND          (1UL << 3U)

/* Dashboard warning flag for single/dual motor take-over */
#define VCU_WARN_LIMP_SINGLE_MOTOR_TAKEOVER (1UL << 0U)
#define VCU_WARN_MECH_LOCKUP_STOP           (1UL << 1U) /* Warning bit: mechanical lockup, stop */
#define VCU_WARN_HV_SHUTDOWN_BOUNDARY       (1UL << 2U) /* Warning bit: HV shutdown boundary reached */
#define VCU_WARN_MCU_OVERSPEED_CLEAR        (1UL << 4U) /* Gen1 Veh_TRQ_Clear on MCU overspeed */

typedef enum {
    VCU_MOTOR_TOPO_2GEAR = 0U,
    VCU_MOTOR_TOPO_FIXED = 1U
} vcu_motor_topo_t;

typedef enum {
    VCU_MCU_HEALTH_OK = 0U,
    VCU_MCU_HEALTH_ISOLATING,
    VCU_MCU_HEALTH_ISOLATED,
    VCU_MCU_HEALTH_MECH_LOCKUP
} vcu_mcu_health_t;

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
} vcu_mcu_fb_t;

typedef struct {
    bool            enable_cmd;
    bool            request_neutral;  /* For 2-gear unit isolation */
    float           torque_cmd_nm;    /* Motor-shaft torque command (Nm) */
    float           wheel_trq_share_nm;
    float           speed_limit_rpm;
    uint8_t         pump_pwm_pct;
    vcu_mcu_brand_t active_brand;
    vcu_mcu_health_t health_state;
    uint8_t          ctrl_mode_override; /* 0=default torque(2); 3=speed mode during TCU ShiftStatus==3 sync */
} vcu_mcu_cmd_t;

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
} vcu_mcu_sys_in_t;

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
} vcu_mcu_sys_out_t;

typedef struct {
    vcu_mcu_brand_t  cfg_brand[VCU_MCU_COUNT];
    vcu_mcu_brand_t  active_brand[VCU_MCU_COUNT];
    vcu_motor_topo_t topo[VCU_MCU_COUNT];
    vcu_mcu_health_t health[VCU_MCU_COUNT];
    uint16_t         hb_elapsed_ms[VCU_MCU_COUNT];
    uint16_t         lockup_ms[VCU_MCU_COUNT];
    uint16_t         isolate_ms[VCU_MCU_COUNT];
    float            prev_shaft_cmd_nm[VCU_MCU_COUNT];
    float            prev_wheel_cmd_nm[VCU_MCU_COUNT];   /* Last signed wheel share per motor */
    float            wheel_cap_phys_nm[VCU_MCU_COUNT];   /* Physical wheel capability per motor */
    float            shift_share_scale[VCU_MCU_COUNT];   /* 2-gear motors: 1=full share, 0=cut */
    float            iso_ramp_wheel_nm[VCU_MCU_COUNT];   /* Non-critical isolation ramp state */
    bool             iso_ramp_active[VCU_MCU_COUNT];
    float            prev_total_wheel_nm;
    vcu_mcu_profile_t generic_profile;
    bool             generic_profile_custom;
} vcu_mcu_ctrl_ctx_t;

/**
 * @brief Resolve the brand used for one motor; non-Grebo identification (Esprin legacy, Generic,
 *        illegal) resolves to UNKNOWN and the motor is isolated.
 * @param cfg_brand  Configured brand.
 * @return Resolved brand.
 */
vcu_mcu_brand_t vcu_mcu_resolve_brand(vcu_mcu_brand_t cfg_brand);

/**
 * @brief Set the profile returned for the Generic brand.
 * @param ctx  MCU controller context.
 * @param prof  Profile.
 */
void vcu_mcu_ctrl_set_generic_profile(vcu_mcu_ctrl_ctx_t *ctx, const vcu_mcu_profile_t *prof);

/**
 * @brief Initialise the MCU controller context: topology per motor (MCU1/MCU4 2-speed, MCU2/MCU3 fixed),
 *        configured brands, timers and isolation state.
 * @param ctx  Context.
 * @param per_motor_cfg  Brand per motor (NULL = default).
 */
void vcu_mcu_ctrl_ctx_init(vcu_mcu_ctrl_ctx_t *ctx, const vcu_mcu_brand_t per_motor_cfg[VCU_MCU_COUNT]);
/**
 * @brief Update the configured brand of each motor.
 * @param ctx  Context.
 * @param per_motor_cfg  Brand per motor.
 */
void vcu_mcu_ctrl_set_cfg_brand(vcu_mcu_ctrl_ctx_t *ctx, const vcu_mcu_brand_t per_motor_cfg[VCU_MCU_COUNT]);
/**
 * @brief 10 ms MCU allocation: immediate HV shutdown on HVIL open/HV short/contactor trip; per-motor
 *        brand resolution, thermal derate, heartbeat timeout isolation (> 50 ms), mechanical lockup
 *        detection, gear ratio conversion, shaft torque and speed clamps, and per-motor commands.
 * @param ctx  Context.
 * @param total_wheel_trq_nm  Total requested wheel torque in Nm.
 * @param gear  Logical gear.
 * @param sys_in  System inputs.
 * @param fb  Motor feedback array.
 * @param cmd  Motor command output array.
 * @param sys_out  System outputs.
 */
void vcu_mcu_ctrl_step_10ms(vcu_mcu_ctrl_ctx_t *ctx,
                            float total_wheel_trq_nm,
                            vcu_gear_t gear,
                            const vcu_mcu_sys_in_t *sys_in,
                            const vcu_mcu_fb_t fb[VCU_MCU_COUNT],
                            vcu_mcu_cmd_t cmd[VCU_MCU_COUNT],
                            vcu_mcu_sys_out_t *sys_out);

/**
 * @brief Initialise the default MCU controller context with one variant for all motors.
 * @param variant  MCU variant.
 */
void vcu_mcu_ctrl_init(vcu_mcu_variant_t variant);
/**
 * @brief Distribute torque using the default MCU controller context (wrapper of vcu_mcu_ctrl_step_10ms).
 * @param total_wheel_trq_nm  Total wheel torque in Nm.
 * @param gear  Logical gear.
 * @param fb  Motor feedback.
 * @param cmd  Motor commands.
 */
void vcu_mcu_ctrl_distribute_10ms(float total_wheel_trq_nm, vcu_gear_t gear,
                                  const vcu_mcu_fb_t fb[VCU_MCU_COUNT],
                                  vcu_mcu_cmd_t cmd[VCU_MCU_COUNT]);

#endif /* VCU_MCU_CTRL_H */
