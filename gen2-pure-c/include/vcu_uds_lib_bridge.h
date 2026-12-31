/**
 * @file    vcu_uds_lib_bridge.h
 * @brief   Factory libECOUDS registration bridge (F_Service_UDS_Init style)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-30
 *
 * Host builds: stubs only (bridge_lib_linked stays false).
 * TC297B BSW offline link with -DVCU_UDS_LIB_LINKED: calls F_Abstr_* from
 * libECOUDS_Libs_HightecTricore_v1_1_1.a using factory DID addresses and
 * factory security algorithms — no invented seed-key or DID layouts.
 */
#ifndef VCU_UDS_LIB_BRIDGE_H
#define VCU_UDS_LIB_BRIDGE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Returns true only after successful F_Abstr_Diagnostic_Init in linked build. */
bool vcu_uds_lib_bridge_is_linked(void);

/**
 * Target: register diagnostics like factory F_Service_UDS_Init (sessions incl.
 * 0x28/0x85, security Lvl1/2, boot-cached DIDs F187/F197/F802/F010/F190/F18A/F193,
 * live F195, and Gen 2 DIDs F014/F025/F026).
 * Host: no-op.
 */
void vcu_uds_lib_bridge_init(void);

/**
 * Sync boot-loaded EEPROM DIDs (F010/F190/F802) into Gen 2 ASW after vcu_main_init().
 * Host: no-op.
 */
void vcu_uds_lib_bridge_sync_asw_after_init(void);

/**
 * H1ms ISR tick: calls ONLY F_Abstr_DiagTimer_ISR_Proc() (matches Gen 1
 * Service_CAN.c F_Servece_CAN_Update_H1ms — never runs SPI/EEPROM I/O in ISR).
 * Host: no-op.
 */
void vcu_uds_lib_bridge_timer_h1ms(void);

/**
 * L1ms main-loop task tick: calls F_Abstr_Diagnostic_Proc() in TaskScheduller
 * context (matches Gen 1 Service_CAN.c F_Servece_CAN_Update_L1ms).
 * Host: no-op.
 */
void vcu_uds_lib_bridge_proc_l1ms(void);

/** Combined legacy helper (timer + proc). Prefer timer_h1ms + proc_l1ms. */
void vcu_uds_lib_bridge_proc_1ms(void);

/** Forward CAN-FD RX on CTRL_A into F_Abstr_Diagnostic_RxFrame. Host: no-op. */
void vcu_uds_lib_bridge_on_canfd_rx(uint32_t id, const uint8_t *data,
                                    uint8_t ide, uint8_t dlc, uint8_t rtr);

#ifdef __cplusplus
}
#endif

#endif /* VCU_UDS_LIB_BRIDGE_H */
