/**
 * @file    vdc_nvm_eeprom.h
 * @brief   EEPROM / NVM persistence for VIN, F010, F802, brand cfg, confirmed DTCs
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Address map mirrors factory Service_UDS_DID_Def.c EEaddr values.
 * On host: RAM-backed image for unit/E2E tests.
 * On TC297B target: wraps F_Abstr_EEPROM_ReadData / WriteData when linked.
 */
#ifndef VDC_NVM_EEPROM_H
#define VDC_NVM_EEPROM_H

#include "vdc_types.h"
#include "vdc_brand_cfg.h"

/* Factory DID EEPROM offsets (Service_UDS_DID_Def.c) */
#define VDC_NVM_EE_F187_PART     (0x00A0U) /* 20 B, read-only part number */
#define VDC_NVM_EE_F193_HW       (0x00B8U) /* 14 B */
#define VDC_NVM_EE_F195_SW       (0x00C6U) /* 14 B */
#define VDC_NVM_EE_F18A_SUP      (0x0088U) /* 10 B */
#define VDC_NVM_EE_F190_VIN      (0x00FCU) /* 17 B */
#define VDC_NVM_EE_F802_VIN      (0x00EBU) /* 17 B (factory: second VIN DID) */
#define VDC_NVM_EE_F010_EOL      (0x0148U) /* 20 B charging / EOL config */
#define VDC_NVM_EE_F197_SYS      (0x00E1U) /* 10 B */

/* Gen 2 owned blocks (outside factory DID offsets; within 0x800 UDS region unused gap) */
#define VDC_NVM_EE_BRAND_CFG     (0x0300U) /* 32 B: magic + 4x brand + bat/zf + crc */
#define VDC_NVM_EE_DTC_CONFIRM   (0x0320U) /* 64 B: confirmed DTC bit/occurrence mirror */
#define VDC_NVM_EE_ADAPT_CFG     (0x0360U) /* 32 B: magic + adaptive market/F010 mirror + CRC16 */
#define VDC_NVM_EE_SUPP_CACHE    (0x0380U) /* 32 B: magic + last verified MCU supplier codes + CRC16 */
#define VDC_NVM_EE_MOTOR_MASK    (0x03A0U) /* 16 B: magic + explicit 4-bit motor active mask (DID 0xF014) + CRC16 */

#define VDC_NVM_F010_LEN         (20U)
#define VDC_NVM_VIN_LEN          (17U)
#define VDC_NVM_SW_LEN           (14U)
#define VDC_NVM_HW_LEN           (14U)
#define VDC_NVM_PART_LEN         (20U)
#define VDC_NVM_BRAND_BLOB_LEN   (32U)
#define VDC_NVM_DTC_BLOB_LEN     (64U)
#define VDC_NVM_BRAND_MAGIC      (0x57424E44UL) /* 'WBND' */
#define VDC_NVM_ADAPT_MAGIC      (0x57414450UL) /* 'WADP' */
#define VDC_NVM_SUPP_MAGIC       (0x57535550UL) /* 'WSUP' */
#define VDC_NVM_ADAPT_BLOB_LEN   (32U)
#define VDC_NVM_SUPP_BLOB_LEN    (32U)
#define VDC_NVM_MOTOR_MASK_MAGIC (0x574D4F54UL) /* 'WMOT' */
#define VDC_NVM_MOTOR_MASK_LEN   (16U)

/* Integrity bitmask returned by vdc_nvm_verify_integrity() */
#define VDC_NVM_HEALTH_BRAND_OK  (1U << 0)
#define VDC_NVM_HEALTH_ADAPT_OK  (1U << 1)
#define VDC_NVM_HEALTH_SUPP_OK   (1U << 2)
#define VDC_NVM_HEALTH_F010_OK   (1U << 3)

#define VDC_NVM_F010_BYTE_DUAL_GUN (9U) /* factory EOL_did[9]; Chile dual-gun adaptive */

typedef struct {
    uint8_t  vin[VDC_NVM_VIN_LEN];
    uint8_t  vin_f802[VDC_NVM_VIN_LEN];
    uint8_t  f010[VDC_NVM_F010_LEN];
    uint8_t  sw_ver[VDC_NVM_SW_LEN];
    uint8_t  hw_ver[VDC_NVM_HW_LEN];
    uint8_t  part_no[VDC_NVM_PART_LEN];
    uint8_t  brand_blob[VDC_NVM_BRAND_BLOB_LEN];
    uint8_t  dtc_blob[VDC_NVM_DTC_BLOB_LEN];
    bool     loaded;
    bool     dirty;
} vdc_nvm_image_t;

void vdc_nvm_init(void);
bool vdc_nvm_load_all(vdc_nvm_image_t *img);
bool vdc_nvm_store_vin(const uint8_t vin[VDC_NVM_VIN_LEN]);
bool vdc_nvm_store_vin_f802(const uint8_t vin[VDC_NVM_VIN_LEN]);
bool vdc_nvm_store_f010(const uint8_t f010[VDC_NVM_F010_LEN]);
bool vdc_nvm_store_brand_cfg(const vdc_brand_cfg_t *cfg);
bool vdc_nvm_load_brand_cfg(vdc_brand_cfg_t *cfg);
bool vdc_nvm_store_dtc_blob(const uint8_t *blob, uint16_t len);
bool vdc_nvm_load_dtc_blob(uint8_t *blob, uint16_t len);
bool vdc_nvm_store_supplier_cache(const uint32_t codes[VDC_MCU_COUNT], const vdc_mcu_brand_t brands[VDC_MCU_COUNT]);
bool vdc_nvm_load_supplier_cache(uint32_t codes[VDC_MCU_COUNT], vdc_mcu_brand_t brands[VDC_MCU_COUNT]);
bool vdc_nvm_store_motor_mask(uint8_t mask);
bool vdc_nvm_load_motor_mask(uint8_t *out_mask);
uint16_t vdc_nvm_crc16_ccitt(const uint8_t *data, uint32_t len);
uint8_t vdc_nvm_verify_integrity(void);

/* Low-level EEPROM port (host RAM or target Abstr_EEPROM) */
uint8_t vdc_nvm_ee_read(uint32_t rom_addr, uint8_t *dst, uint32_t size);
uint8_t vdc_nvm_ee_write(uint32_t rom_addr, const uint8_t *src, uint32_t size);

const vdc_nvm_image_t *vdc_nvm_get_image(void);

/* First-power-on flag (partition 0x80228000-0x80228100; target calls Mem_GetFirstPowerOnFlag) */
bool vdc_nvm_is_first_power_on(void);
void vdc_nvm_set_first_power_on_flag_sim(uint8_t flag);

#endif /* VDC_NVM_EEPROM_H */
