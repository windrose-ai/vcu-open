/**
 * @file    vcu_nvm_eeprom.h
 * @brief   EEPROM / NVM persistence for VIN, F010, F802, brand cfg, confirmed DTCs
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Address map mirrors factory Service_UDS_DID_Def.c EEaddr values.
 * On host: RAM-backed image for unit/E2E tests.
 * On TC297B target: wraps F_Abstr_EEPROM_ReadData / WriteData when linked.
 */
#ifndef VCU_NVM_EEPROM_H
#define VCU_NVM_EEPROM_H

#include "vcu_types.h"
#include "vcu_brand_cfg.h"

/* Factory DID EEPROM offsets (Service_UDS_DID_Def.c) */
#define VCU_NVM_EE_F187_PART     (0x00A0U) /* 20 B, read-only part number */
#define VCU_NVM_EE_F193_HW       (0x00B8U) /* 14 B */
#define VCU_NVM_EE_F195_SW       (0x00C6U) /* 14 B */
#define VCU_NVM_EE_F18A_SUP      (0x0088U) /* 10 B */
#define VCU_NVM_EE_F190_VIN      (0x00FCU) /* 17 B */
#define VCU_NVM_EE_F802_VIN      (0x00EBU) /* 17 B (factory: second VIN DID) */
#define VCU_NVM_EE_F010_EOL      (0x0148U) /* 20 B charging / EOL config */
#define VCU_NVM_EE_F197_SYS      (0x00E1U) /* 10 B */

/* Gen 2 owned blocks (outside factory DID offsets; within 0x800 UDS region unused gap) */
#define VCU_NVM_EE_BRAND_CFG     (0x0300U) /* 32 B: magic + 4x brand + bat/zf + crc */
#define VCU_NVM_EE_DTC_CONFIRM   (0x0320U) /* 64 B: confirmed DTC bit/occurrence mirror */
#define VCU_NVM_EE_ADAPT_CFG     (0x0360U) /* 32 B: magic + adaptive market/F010 mirror + CRC16 */
#define VCU_NVM_EE_SUPP_CACHE    (0x0380U) /* 32 B: magic + last verified MCU supplier codes + CRC16 */
#define VCU_NVM_EE_MOTOR_MASK    (0x03A0U) /* 16 B: magic + explicit 4-bit motor active mask (DID 0xF014) + CRC16 */

#define VCU_NVM_F010_LEN         (20U)
#define VCU_NVM_VIN_LEN          (17U)
#define VCU_NVM_SW_LEN           (14U)
#define VCU_NVM_HW_LEN           (14U)
#define VCU_NVM_PART_LEN         (20U)
#define VCU_NVM_BRAND_BLOB_LEN   (32U)
#define VCU_NVM_DTC_BLOB_LEN     (64U)
#define VCU_NVM_BRAND_MAGIC      (0x57424E44UL) /* 'WBND' */
#define VCU_NVM_ADAPT_MAGIC      (0x57414450UL) /* 'WADP' */
#define VCU_NVM_SUPP_MAGIC       (0x57535550UL) /* 'WSUP' */
#define VCU_NVM_ADAPT_BLOB_LEN   (32U)
#define VCU_NVM_SUPP_BLOB_LEN    (32U)
#define VCU_NVM_MOTOR_MASK_MAGIC (0x574D4F54UL) /* 'WMOT' */
#define VCU_NVM_MOTOR_MASK_LEN   (16U)

/* Integrity bitmask returned by vcu_nvm_verify_integrity() */
#define VCU_NVM_HEALTH_BRAND_OK  (1U << 0)
#define VCU_NVM_HEALTH_ADAPT_OK  (1U << 1)
#define VCU_NVM_HEALTH_SUPP_OK   (1U << 2)
#define VCU_NVM_HEALTH_F010_OK   (1U << 3)

#define VCU_NVM_F010_BYTE_DUAL_GUN (9U) /* factory EOL_did[9]; Chile dual-gun adaptive */

typedef struct {
    uint8_t  vin[VCU_NVM_VIN_LEN];
    uint8_t  vin_f802[VCU_NVM_VIN_LEN];
    uint8_t  f010[VCU_NVM_F010_LEN];
    uint8_t  sw_ver[VCU_NVM_SW_LEN];
    uint8_t  hw_ver[VCU_NVM_HW_LEN];
    uint8_t  part_no[VCU_NVM_PART_LEN];
    uint8_t  brand_blob[VCU_NVM_BRAND_BLOB_LEN];
    uint8_t  dtc_blob[VCU_NVM_DTC_BLOB_LEN];
    bool     loaded;
    bool     dirty;
} vcu_nvm_image_t;

void vcu_nvm_init(void);
bool vcu_nvm_load_all(vcu_nvm_image_t *img);
bool vcu_nvm_store_vin(const uint8_t vin[VCU_NVM_VIN_LEN]);
bool vcu_nvm_store_vin_f802(const uint8_t vin[VCU_NVM_VIN_LEN]);
bool vcu_nvm_store_f010(const uint8_t f010[VCU_NVM_F010_LEN]);
bool vcu_nvm_store_brand_cfg(const vcu_brand_cfg_t *cfg);
bool vcu_nvm_load_brand_cfg(vcu_brand_cfg_t *cfg);
bool vcu_nvm_store_dtc_blob(const uint8_t *blob, uint16_t len);
bool vcu_nvm_load_dtc_blob(uint8_t *blob, uint16_t len);
bool vcu_nvm_store_supplier_cache(const uint32_t codes[VCU_MCU_COUNT], const vcu_mcu_brand_t brands[VCU_MCU_COUNT]);
bool vcu_nvm_load_supplier_cache(uint32_t codes[VCU_MCU_COUNT], vcu_mcu_brand_t brands[VCU_MCU_COUNT]);
bool vcu_nvm_store_motor_mask(uint8_t mask);
bool vcu_nvm_load_motor_mask(uint8_t *out_mask);
uint16_t vcu_nvm_crc16_ccitt(const uint8_t *data, uint32_t len);
uint8_t vcu_nvm_verify_integrity(void);

/* Low-level EEPROM port (host RAM or target Abstr_EEPROM) */
uint8_t vcu_nvm_ee_read(uint32_t rom_addr, uint8_t *dst, uint32_t size);
uint8_t vcu_nvm_ee_write(uint32_t rom_addr, const uint8_t *src, uint32_t size);

const vcu_nvm_image_t *vcu_nvm_get_image(void);

/* First-power-on flag (partition 0x80228000-0x80228100; target calls Mem_GetFirstPowerOnFlag) */
bool vcu_nvm_is_first_power_on(void);
void vcu_nvm_set_first_power_on_flag_sim(uint8_t flag);

#endif /* VCU_NVM_EEPROM_H */
