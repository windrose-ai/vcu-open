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

#define VCU_NVM_F010_LEN         (20U) /* NVM F010 block length, bytes */
#define VCU_NVM_VIN_LEN          (17U) /* NVM VIN length, bytes */
#define VCU_NVM_SW_LEN           (14U) /* NVM software version length, bytes */
#define VCU_NVM_HW_LEN           (14U) /* NVM hardware version length, bytes */
#define VCU_NVM_PART_LEN         (20U) /* NVM part number length, bytes */
#define VCU_NVM_BRAND_BLOB_LEN   (32U) /* NVM brand configuration blob length, bytes */
#define VCU_NVM_DTC_BLOB_LEN     (64U) /* NVM confirmed DTC blob length, bytes */
#define VCU_NVM_BRAND_MAGIC      (0x57424E44UL) /* 'WBND' */
#define VCU_NVM_ADAPT_MAGIC      (0x57414450UL) /* 'WADP' */
#define VCU_NVM_SUPP_MAGIC       (0x57535550UL) /* 'WSUP' */
#define VCU_NVM_ADAPT_BLOB_LEN   (32U) /* NVM adaptive configuration blob length, bytes */
#define VCU_NVM_SUPP_BLOB_LEN    (32U) /* NVM supplier cache blob length, bytes */
#define VCU_NVM_MOTOR_MASK_MAGIC (0x574D4F54UL) /* 'WMOT' */
#define VCU_NVM_MOTOR_MASK_LEN   (16U) /* NVM motor active mask blob length, bytes */

/* Integrity bitmask returned by vcu_nvm_verify_integrity() */
#define VCU_NVM_HEALTH_BRAND_OK  (1U << 0)
#define VCU_NVM_HEALTH_ADAPT_OK  (1U << 1) /* NVM health bit: adaptive configuration block valid */
#define VCU_NVM_HEALTH_SUPP_OK   (1U << 2) /* NVM health bit: supplier cache block valid */
#define VCU_NVM_HEALTH_F010_OK   (1U << 3) /* NVM health bit: F010 block valid */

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

/**
 * @brief Initialise the NVM module and the in-RAM image.
 */
void vcu_nvm_init(void);
/**
 * @brief Load VIN, F010 and other stored blocks from EEPROM into the RAM image; blank blocks (all
 *        0xFF or all 0x00) are rejected and replaced by safe defaults. The stored software version is
 *        ignored because the version belongs to the running application.
 * @param img  Output image (NULL uses the internal image).
 * @return true if loaded.
 */
bool vcu_nvm_load_all(vcu_nvm_image_t *img);
/**
 * @brief Store the 17-byte VIN (F190) to EEPROM.
 * @param vin  VIN bytes.
 * @return true on success.
 */
bool vcu_nvm_store_vin(const uint8_t vin[VCU_NVM_VIN_LEN]);
/**
 * @brief Store the 17-byte VIN copy (F802) to EEPROM.
 * @param vin  VIN bytes.
 * @return true on success.
 */
bool vcu_nvm_store_vin_f802(const uint8_t vin[VCU_NVM_VIN_LEN]);
/**
 * @brief Store the 20-byte F010 configuration to EEPROM.
 * @param f010  F010 bytes.
 * @return true on success.
 */
bool vcu_nvm_store_f010(const uint8_t f010[VCU_NVM_F010_LEN]);
/**
 * @brief Store the brand configuration blob to EEPROM.
 * @param cfg  Brand configuration.
 * @return true on success.
 */
bool vcu_nvm_store_brand_cfg(const vcu_brand_cfg_t *cfg);
/**
 * @brief Load the brand configuration blob from EEPROM if valid.
 * @param cfg  Output.
 * @return true if a valid blob was loaded.
 */
bool vcu_nvm_load_brand_cfg(vcu_brand_cfg_t *cfg);
/**
 * @brief Store the confirmed DTC blob; skips the EEPROM write when the blob is unchanged to avoid
 *        EEPROM wear.
 * @param blob  DTC blob.
 * @param len  Length.
 * @return true on success.
 */
bool vcu_nvm_store_dtc_blob(const uint8_t *blob, uint16_t len);
/**
 * @brief Load the confirmed DTC blob from EEPROM.
 * @param blob  Output.
 * @param len  Length.
 * @return true on success.
 */
bool vcu_nvm_load_dtc_blob(uint8_t *blob, uint16_t len);
/**
 * @brief Store the supplier-detection cache (codes and brands per motor) with magic and checksum.
 * @param codes  Supplier codes.
 * @param brands  Brands.
 * @return true on success.
 */
bool vcu_nvm_store_supplier_cache(const uint32_t codes[VCU_MCU_COUNT], const vcu_mcu_brand_t brands[VCU_MCU_COUNT]);
/**
 * @brief Load the supplier-detection cache if magic and checksum are valid.
 * @param codes  Output codes.
 * @param brands  Output brands.
 * @return true if valid.
 */
bool vcu_nvm_load_supplier_cache(uint32_t codes[VCU_MCU_COUNT], vcu_mcu_brand_t brands[VCU_MCU_COUNT]);
/**
 * @brief Store the motor-mask override with magic and checksum.
 * @param mask  Motor bitmask.
 * @return true on success.
 */
bool vcu_nvm_store_motor_mask(uint8_t mask);
/**
 * @brief Load the motor-mask override if valid.
 * @param out_mask  Output mask.
 * @return true if valid.
 */
bool vcu_nvm_load_motor_mask(uint8_t *out_mask);
/**
 * @brief Compute CRC-16/CCITT over a byte range for NVM integrity.
 * @param data  Data.
 * @param len  Length.
 * @return CRC.
 */
uint16_t vcu_nvm_crc16_ccitt(const uint8_t *data, uint32_t len);
/**
 * @brief Check integrity of stored NVM blocks and return a health bitmask (brand, adapt, supplier,
 *        F010 OK bits).
 * @return Health bitmask.
 */
uint8_t vcu_nvm_verify_integrity(void);

/**
 * @brief Read bytes from EEPROM (BSW EEPROM on target, waiting while busy; host RAM image on host).
 * @param rom_addr  EEPROM address.
 * @param dst  Destination.
 * @param size  Number of bytes.
 * @return 0 on success, non-zero on failure.
 */
uint8_t vcu_nvm_ee_read(uint32_t rom_addr, uint8_t *dst, uint32_t size);
/**
 * @brief Write bytes to EEPROM (BSW EEPROM on target; host RAM image on host).
 * @param rom_addr  EEPROM address.
 * @param src  Source.
 * @param size  Number of bytes.
 * @return 0 on success, non-zero on failure.
 */
uint8_t vcu_nvm_ee_write(uint32_t rom_addr, const uint8_t *src, uint32_t size);

/**
 * @brief Return the RAM image of stored NVM data.
 * @return Pointer to the image.
 */
const vcu_nvm_image_t *vcu_nvm_get_image(void);

/**
 * @brief Return whether this is the first power-on (BSW flag on target, simulated flag on host).
 * @return true if first power-on.
 */
bool vcu_nvm_is_first_power_on(void);
/**
 * @brief Host simulation: set the first-power-on flag.
 * @param flag  Flag value.
 */
void vcu_nvm_set_first_power_on_flag_sim(uint8_t flag);

#endif /* VCU_NVM_EEPROM_H */
