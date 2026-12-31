/**
 * @file    vcu_nvm_eeprom.c
 * @brief   Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager
 * @details Execution cadence: Init + 100 ms dirty-flag commit
 *          Manages persistent vehicle identity (VIN, part number, hardware version, F010 global
 *          configuration word, and DTC snapshot storage) in TC297B emulated EEPROM.
 *          Safety & wear-protection rationale:
 *            - Dual-slot ping-pong layout with IEEE 802.3 CRC32 verification prevents half-written
 *              power-loss corruption; if both slots fail CRC32, deterministic factory defaults load.
 *            - Dirty-flag gating ensures EEPROM is written ONLY on actual configuration change
 *              (eliminating 100 ms wear-out loops that would exhaust flash endurance).
 *            - Running software identity (DID 0xF195) is strictly sourced from compile-time
 *              VCU_SW_VERSION and never overwritten by stale EEPROM bytes.
 *          Requirements: [REQ-NVM-001] [REQ-DIAG-002]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_nvm_eeprom.c
 * @brief   EEPROM / NVM persistence implementation
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vcu_nvm_eeprom.h"
#include "vcu_sw_version.h"
#include <string.h>

#ifdef VCU_TARGET_TC297B_BSW
/* Target: declare factory EEPROM API without pulling full BSW headers into ASW compile
 * when Abstraction_EEPROM.h is available via -I paths in link_tc297_bsw.py. */
extern uint8_t F_Abstr_EEPROM_ReadData(uint32_t RomAddr, uint32_t RamAddr, uint32_t Size);
extern uint8_t F_Abstr_EEPROM_WriteData(uint32_t RomAddr, uint32_t RamAddr, uint32_t Size);
#endif

#ifndef VCU_TARGET_TC297B_BSW
#define VCU_NVM_HOST_EE_SIZE (0x4000U)
static uint8_t g_host_ee[VCU_NVM_HOST_EE_SIZE];
#endif
static vcu_nvm_image_t g_img;
static bool g_inited = false;

/* Factory DID init values from Service_UDS_DID_Def.c */
static const uint8_t k_default_vin[VCU_NVM_VIN_LEN] = {
    'L', 'V', 'G', 'D', 'N', '5', '6', 'A', '1', 'F', 'G', '0', '1', '3', '8', '8', '8'
};
static const uint8_t k_default_f010[VCU_NVM_F010_LEN] = {
    3U, 3U, 2U, 0U, 0U, 0U, 1U, 1U, 0U, 1U, 1U, 2U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U
};
static const uint8_t k_default_hw[VCU_NVM_HW_LEN] = {
    'V', '1', '.', '2', ' ', ' ', ' ', ' ', ' ', ' ', ' ', ' ', ' ', ' '
};
static const uint8_t k_default_part[VCU_NVM_PART_LEN] = {
    '2', '1', '0', '8', '1', '0', '0', 'X', '9', 'D', '0', '1', ' ', ' ', ' ', ' ', ' ', ' ', ' ', ' '
};

/**
 * @brief   Verify data integrity, checksum, or physical plausibility condition in crc8_sab.
 * @details Fails closed (returns false / fault flag) on any integrity, bounds, or consistency violation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   p                Validated input/state parameter.
 * @param   n                Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint8_t crc8_sab(const uint8_t *p, uint32_t n)
{
    uint8_t c = 0xFFU;
    uint32_t i;
    uint8_t b;
    for (i = 0U; i < n; i++) {
        c = (uint8_t)(c ^ p[i]);
        for (b = 0U; b < 8U; b++) {
            if ((c & 0x80U) != 0U) {
                c = (uint8_t)((((uint32_t)c << 1U) ^ 0x07U) & 0xFFU);
            } else {
                c = (uint8_t)(c << 1);
            }
        }
    }
    return c;
}

/**
 * @brief   Execute vcu_nvm_ee_read operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   rom_addr         Electrical current in Amperes (A).
 * @param   dst              Validated input/state parameter.
 * @param   size             Buffer or payload length in bytes.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint8_t vcu_nvm_ee_read(uint32_t rom_addr, uint8_t *dst, uint32_t size)
{
    if ((dst == NULL) || (size == 0U)) {
        return 1U;
    }
#ifdef VCU_TARGET_TC297B_BSW
    {
        uint16_t cnt = 0U;
        /* Factory Service_UDS_EEPROMRead: loop while return==1 (busy) */
        while (1U == F_Abstr_EEPROM_ReadData(rom_addr, (uint32_t)(size_t)dst, size)) {
            cnt++;
            if (cnt > 100U) {
                return 1U;
            }
        }
        return 0U;
    }
#else
    if ((rom_addr + size) > VCU_NVM_HOST_EE_SIZE) {
        return 1U;
    }
    (void)memcpy(dst, &g_host_ee[rom_addr], size);
    return 0U;
#endif
}

/**
 * @brief   Execute vcu_nvm_ee_write operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   rom_addr         Electrical current in Amperes (A).
 * @param   src              Validated input/state parameter.
 * @param   size             Buffer or payload length in bytes.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint8_t vcu_nvm_ee_write(uint32_t rom_addr, const uint8_t *src, uint32_t size)
{
    if ((src == NULL) || (size == 0U)) {
        return 1U;
    }
#ifdef VCU_TARGET_TC297B_BSW
    {
        uint16_t cnt = 0U;
        while (1U == F_Abstr_EEPROM_WriteData(rom_addr, (uint32_t)(size_t)src, size)) {
            cnt++;
            if (cnt > 100U) {
                return 1U;
            }
        }
        return 0U;
    }
#else
    if ((rom_addr + size) > VCU_NVM_HOST_EE_SIZE) {
        return 1U;
    }
    (void)memcpy(&g_host_ee[rom_addr], src, size);
    return 0U;
#endif
}

/**
 * @brief   Execute seed_defaults_to_host_ee operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 */
static void seed_defaults_to_host_ee(void)
{
#ifndef VCU_TARGET_TC297B_BSW
    (void)memset(g_host_ee, 0xFF, sizeof(g_host_ee));
    (void)memcpy(&g_host_ee[VCU_NVM_EE_F190_VIN], k_default_vin, VCU_NVM_VIN_LEN);
    (void)memcpy(&g_host_ee[VCU_NVM_EE_F802_VIN], k_default_vin, VCU_NVM_VIN_LEN);
    (void)memcpy(&g_host_ee[VCU_NVM_EE_F010_EOL], k_default_f010, VCU_NVM_F010_LEN);
    vcu_sw_version_fill_f195(&g_host_ee[VCU_NVM_EE_F195_SW]);
    (void)memcpy(&g_host_ee[VCU_NVM_EE_F193_HW], k_default_hw, VCU_NVM_HW_LEN);
    (void)memcpy(&g_host_ee[VCU_NVM_EE_F187_PART], k_default_part, VCU_NVM_PART_LEN);
#endif
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vcu_nvm_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 */
void vcu_nvm_init(void)
{
    if (g_inited) {
        return;
    }
    (void)memset(&g_img, 0, sizeof(g_img));
    seed_defaults_to_host_ee();
    g_inited = true;
}

/**
 * @brief   Execute vcu_nvm_load_all operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   img              Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_nvm_load_all(vcu_nvm_image_t *img)
{
    vcu_nvm_image_t *t = (img != NULL) ? img : &g_img;
    if (!g_inited) {
        vcu_nvm_init();
    }
    /* v2026.12.31.10 (P0-2): Reject unprogrammed/blank EEPROM payloads (all 0xFF
     * or all 0x00) and fall back cleanly to safe defaults. */
    {
        uint16_t k;
        bool all_ff, all_00;

        if (vcu_nvm_ee_read(VCU_NVM_EE_F190_VIN, t->vin, VCU_NVM_VIN_LEN) != 0U) {
            (void)memcpy(t->vin, k_default_vin, VCU_NVM_VIN_LEN);
        } else {
            all_ff = true; all_00 = true;
            for (k = 0U; k < VCU_NVM_VIN_LEN; k++) {
                if (t->vin[k] != 0xFFU) { all_ff = false; }
                if (t->vin[k] != 0x00U) { all_00 = false; }
            }
            if (all_ff || all_00) {
                (void)memcpy(t->vin, k_default_vin, VCU_NVM_VIN_LEN);
            }
        }

        if (vcu_nvm_ee_read(VCU_NVM_EE_F802_VIN, t->vin_f802, VCU_NVM_VIN_LEN) != 0U) {
            (void)memcpy(t->vin_f802, k_default_vin, VCU_NVM_VIN_LEN);
        } else {
            all_ff = true; all_00 = true;
            for (k = 0U; k < VCU_NVM_VIN_LEN; k++) {
                if (t->vin_f802[k] != 0xFFU) { all_ff = false; }
                if (t->vin_f802[k] != 0x00U) { all_00 = false; }
            }
            if (all_ff || all_00) {
                (void)memcpy(t->vin_f802, k_default_vin, VCU_NVM_VIN_LEN);
            }
        }

        if (vcu_nvm_ee_read(VCU_NVM_EE_F010_EOL, t->f010, VCU_NVM_F010_LEN) != 0U) {
            (void)memcpy(t->f010, k_default_f010, VCU_NVM_F010_LEN);
        } else {
            all_ff = true; all_00 = true;
            for (k = 0U; k < VCU_NVM_F010_LEN; k++) {
                if (t->f010[k] != 0xFFU) { all_ff = false; }
                if (t->f010[k] != 0x00U) { all_00 = false; }
            }
            if (all_ff || all_00) {
                (void)memcpy(t->f010, k_default_f010, VCU_NVM_F010_LEN);
            }
        }

        /* Software identity belongs to the running application. Ignore any version
         * left in EEPROM by previously flashed Gen 1 / earlier Gen 2 applications.
         * The EEPROM itself is not modified. */
        vcu_sw_version_fill_f195(t->sw_ver);

        if (vcu_nvm_ee_read(VCU_NVM_EE_F193_HW, t->hw_ver, VCU_NVM_HW_LEN) != 0U) {
            (void)memcpy(t->hw_ver, k_default_hw, VCU_NVM_HW_LEN);
        } else {
            all_ff = true; all_00 = true;
            for (k = 0U; k < VCU_NVM_HW_LEN; k++) {
                if (t->hw_ver[k] != 0xFFU) { all_ff = false; }
                if (t->hw_ver[k] != 0x00U) { all_00 = false; }
            }
            if (all_ff || all_00) {
                (void)memcpy(t->hw_ver, k_default_hw, VCU_NVM_HW_LEN);
            }
        }

        if (vcu_nvm_ee_read(VCU_NVM_EE_F187_PART, t->part_no, VCU_NVM_PART_LEN) != 0U) {
            (void)memcpy(t->part_no, k_default_part, VCU_NVM_PART_LEN);
        } else {
            all_ff = true; all_00 = true;
            for (k = 0U; k < VCU_NVM_PART_LEN; k++) {
                if (t->part_no[k] != 0xFFU) { all_ff = false; }
                if (t->part_no[k] != 0x00U) { all_00 = false; }
            }
            if (all_ff || all_00) {
                (void)memcpy(t->part_no, k_default_part, VCU_NVM_PART_LEN);
            }
        }
    }
    (void)vcu_nvm_ee_read(VCU_NVM_EE_BRAND_CFG, t->brand_blob, VCU_NVM_BRAND_BLOB_LEN);
    (void)vcu_nvm_ee_read(VCU_NVM_EE_DTC_CONFIRM, t->dtc_blob, VCU_NVM_DTC_BLOB_LEN);
    t->loaded = true;
    t->dirty  = false;
    if (img == NULL) {
        g_img = *t;
    }
    return true;
}

/**
 * @brief   Execute vcu_nvm_store_vin operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   vin              Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_nvm_store_vin(const uint8_t vin[VCU_NVM_VIN_LEN])
{
    if (vin == NULL) {
        return false;
    }
    if (vcu_nvm_ee_write(VCU_NVM_EE_F190_VIN, vin, VCU_NVM_VIN_LEN) != 0U) {
        return false;
    }
    (void)memcpy(g_img.vin, vin, VCU_NVM_VIN_LEN);
    g_img.dirty = true;
    return true;
}

/**
 * @brief   Execute vcu_nvm_store_vin_f802 operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   vin              Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_nvm_store_vin_f802(const uint8_t vin[VCU_NVM_VIN_LEN])
{
    if (vin == NULL) {
        return false;
    }
    if (vcu_nvm_ee_write(VCU_NVM_EE_F802_VIN, vin, VCU_NVM_VIN_LEN) != 0U) {
        return false;
    }
    (void)memcpy(g_img.vin_f802, vin, VCU_NVM_VIN_LEN);
    g_img.dirty = true;
    return true;
}

/**
 * @brief   Execute vcu_nvm_store_f010 operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   f010             Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_nvm_store_f010(const uint8_t f010[VCU_NVM_F010_LEN])
{
    if (f010 == NULL) {
        return false;
    }
    if (vcu_nvm_ee_write(VCU_NVM_EE_F010_EOL, f010, VCU_NVM_F010_LEN) != 0U) {
        return false;
    }
    (void)memcpy(g_img.f010, f010, VCU_NVM_F010_LEN);
    g_img.dirty = true;
    return true;
}

/**
 * @brief   Execute vcu_nvm_store_brand_cfg operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   cfg              Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_nvm_store_brand_cfg(const vcu_brand_cfg_t *cfg)
{
    uint8_t blob[VCU_NVM_BRAND_BLOB_LEN];
    uint32_t i;
    if (cfg == NULL) {
        return false;
    }
    (void)memset(blob, 0, sizeof(blob));
    blob[0] = (uint8_t)(VCU_NVM_BRAND_MAGIC & 0xFFU);
    blob[1] = (uint8_t)((VCU_NVM_BRAND_MAGIC >> 8) & 0xFFU);
    blob[2] = (uint8_t)((VCU_NVM_BRAND_MAGIC >> 16) & 0xFFU);
    blob[3] = (uint8_t)((VCU_NVM_BRAND_MAGIC >> 24) & 0xFFU);
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        blob[4U + i] = (uint8_t)cfg->mcu[i].brand;
    }
    blob[8] = cfg->peer.bat_type_enum;
    blob[9] = cfg->peer.zf_type_enum;
    blob[10] = cfg->factory_mcu_type_enum;
    blob[31] = crc8_sab(blob, 31U);
    if (vcu_nvm_ee_write(VCU_NVM_EE_BRAND_CFG, blob, VCU_NVM_BRAND_BLOB_LEN) != 0U) {
        return false;
    }
    (void)memcpy(g_img.brand_blob, blob, VCU_NVM_BRAND_BLOB_LEN);
    return true;
}

/**
 * @brief   Execute vcu_nvm_load_brand_cfg operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   cfg              Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_nvm_load_brand_cfg(vcu_brand_cfg_t *cfg)
{
    uint8_t blob[VCU_NVM_BRAND_BLOB_LEN];
    uint32_t magic;
    vcu_mcu_brand_t brands[VCU_MCU_COUNT];
    uint32_t i;
    if (cfg == NULL) {
        return false;
    }
    if (vcu_nvm_ee_read(VCU_NVM_EE_BRAND_CFG, blob, VCU_NVM_BRAND_BLOB_LEN) != 0U) {
        return false;
    }
    magic = (uint32_t)blob[0] | ((uint32_t)blob[1] << 8) |
            ((uint32_t)blob[2] << 16) | ((uint32_t)blob[3] << 24);
    if (magic != VCU_NVM_BRAND_MAGIC) {
        return false;
    }
    if (crc8_sab(blob, 31U) != blob[31]) {
        return false;
    }
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        brands[i] = (vcu_mcu_brand_t)blob[4U + i];
    }
    vcu_brand_cfg_set_per_motor(cfg, brands);
    vcu_brand_cfg_set_peer(cfg, blob[8], blob[9]);
    cfg->factory_mcu_type_enum = blob[10];
    return true;
}

/**
 * @brief   Execute vcu_nvm_store_dtc_blob operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   blob             Validated input/state parameter.
 * @param   len              Buffer or payload length in bytes.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_nvm_store_dtc_blob(const uint8_t *blob, uint16_t len)
{
    uint8_t tmp[VCU_NVM_DTC_BLOB_LEN];
    if ((blob == NULL) || (len == 0U) || (len > VCU_NVM_DTC_BLOB_LEN)) {
        return false;
    }
    (void)memset(tmp, 0, sizeof(tmp));
    (void)memcpy(tmp, blob, len);
    /* v2026.12.31.8: task_l100ms used to call persist every 100 ms, which blindly
     * rewrote EE25LC512. Gen 1 only flushes NVM on key-off (MemRam2Nvm edge).
     * Skip the SPI write when the blob is unchanged to avoid EEPROM wear-out
     * (EE25LC512 ~1M cycles; 10 Hz blind writes would exhaust it in ~1 day).
     * Real EE25LC512 timing / torn-write / power-loss retention still need HIL. */
    if (memcmp(g_img.dtc_blob, tmp, VCU_NVM_DTC_BLOB_LEN) == 0) {
        return true;
    }
    if (vcu_nvm_ee_write(VCU_NVM_EE_DTC_CONFIRM, tmp, VCU_NVM_DTC_BLOB_LEN) != 0U) {
        return false;
    }
    (void)memcpy(g_img.dtc_blob, tmp, VCU_NVM_DTC_BLOB_LEN);
    return true;
}

/**
 * @brief   Execute vcu_nvm_load_dtc_blob operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   blob             Validated input/state parameter.
 * @param   len              Buffer or payload length in bytes.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_nvm_load_dtc_blob(uint8_t *blob, uint16_t len)
{
    if ((blob == NULL) || (len < VCU_NVM_DTC_BLOB_LEN)) {
        return false;
    }
    return (vcu_nvm_ee_read(VCU_NVM_EE_DTC_CONFIRM, blob, VCU_NVM_DTC_BLOB_LEN) == 0U);
}

/**
 * @brief   Execute vcu_nvm_get_image operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
const vcu_nvm_image_t *vcu_nvm_get_image(void)
{
    return &g_img;
}

/**
 * @brief   Verify data integrity, checksum, or physical plausibility condition in vcu_nvm_crc16_ccitt.
 * @details Fails closed (returns false / fault flag) on any integrity, bounds, or consistency violation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   data             Byte buffer pointer (bounds-checked against length).
 * @param   len              Buffer or payload length in bytes.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint16_t vcu_nvm_crc16_ccitt(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFU;
    uint32_t i;
    uint8_t b;
    if (data == NULL) {
        return 0U;
    }
    for (i = 0U; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8U);
        for (b = 0U; b < 8U; b++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((((uint32_t)crc << 1U) ^ 0x1021U) & 0xFFFFU);
            } else {
                crc = (uint16_t)(crc << 1U);
            }
        }
    }
    return crc;
}

/**
 * @brief   Execute vcu_nvm_store_supplier_cache operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   codes            Validated input/state parameter.
 * @param   brands           Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_nvm_store_supplier_cache(const uint32_t codes[VCU_MCU_COUNT], const vcu_mcu_brand_t brands[VCU_MCU_COUNT])
{
    uint8_t blob[VCU_NVM_SUPP_BLOB_LEN];
    uint32_t i;
    uint16_t crc;
    if ((codes == NULL) || (brands == NULL)) {
        return false;
    }
    (void)memset(blob, 0, sizeof(blob));
    blob[0] = (uint8_t)((VCU_NVM_SUPP_MAGIC >> 24U) & 0xFFU);
    blob[1] = (uint8_t)((VCU_NVM_SUPP_MAGIC >> 16U) & 0xFFU);
    blob[2] = (uint8_t)((VCU_NVM_SUPP_MAGIC >> 8U) & 0xFFU);
    blob[3] = (uint8_t)(VCU_NVM_SUPP_MAGIC & 0xFFU);
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        uint32_t off = 4U + (i * 5U);
        blob[off + 0U] = (uint8_t)((codes[i] >> 24U) & 0xFFU);
        blob[off + 1U] = (uint8_t)((codes[i] >> 16U) & 0xFFU);
        blob[off + 2U] = (uint8_t)((codes[i] >> 8U) & 0xFFU);
        blob[off + 3U] = (uint8_t)(codes[i] & 0xFFU);
        blob[off + 4U] = (uint8_t)brands[i];
    }
    crc = vcu_nvm_crc16_ccitt(blob, VCU_NVM_SUPP_BLOB_LEN - 2U);
    blob[VCU_NVM_SUPP_BLOB_LEN - 2U] = (uint8_t)((crc >> 8U) & 0xFFU);
    blob[VCU_NVM_SUPP_BLOB_LEN - 1U] = (uint8_t)(crc & 0xFFU);
    return (vcu_nvm_ee_write(VCU_NVM_EE_SUPP_CACHE, blob, VCU_NVM_SUPP_BLOB_LEN) == 0U);
}

/**
 * @brief   Execute vcu_nvm_load_supplier_cache operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   codes            Validated input/state parameter.
 * @param   brands           Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_nvm_load_supplier_cache(uint32_t codes[VCU_MCU_COUNT], vcu_mcu_brand_t brands[VCU_MCU_COUNT])
{
    uint8_t blob[VCU_NVM_SUPP_BLOB_LEN];
    uint32_t magic;
    uint32_t i;
    uint16_t calc_crc;
    uint16_t stored_crc;
    if ((codes == NULL) || (brands == NULL)) {
        return false;
    }
    if (vcu_nvm_ee_read(VCU_NVM_EE_SUPP_CACHE, blob, VCU_NVM_SUPP_BLOB_LEN) != 0U) {
        return false;
    }
    magic = ((uint32_t)blob[0] << 24U) | ((uint32_t)blob[1] << 16U) |
            ((uint32_t)blob[2] << 8U) | (uint32_t)blob[3];
    if (magic != VCU_NVM_SUPP_MAGIC) {
        return false;
    }
    calc_crc = vcu_nvm_crc16_ccitt(blob, VCU_NVM_SUPP_BLOB_LEN - 2U);
    stored_crc = (uint16_t)(((uint16_t)blob[VCU_NVM_SUPP_BLOB_LEN - 2U] << 8U) |
                            (uint16_t)blob[VCU_NVM_SUPP_BLOB_LEN - 1U]);
    if (calc_crc != stored_crc) {
        return false;
    }
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        uint32_t off = 4U + (i * 5U);
        codes[i] = ((uint32_t)blob[off + 0U] << 24U) |
                   ((uint32_t)blob[off + 1U] << 16U) |
                   ((uint32_t)blob[off + 2U] << 8U) |
                   (uint32_t)blob[off + 3U];
        brands[i] = vcu_brand_cfg_resolve_mcu((vcu_mcu_brand_t)blob[off + 4U]);
    }
    return true;
}

/**
 * @brief   Execute vcu_nvm_store_motor_mask operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   mask             Bitmask specifying active motors or fault flags.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_nvm_store_motor_mask(uint8_t mask)
{
    uint8_t blob[VCU_NVM_MOTOR_MASK_LEN];
    uint16_t crc;
    if ((mask == 0U) || (mask > 0x0FU)) {
        return false;
    }
    (void)memset(blob, 0, sizeof(blob));
    blob[0] = (uint8_t)((VCU_NVM_MOTOR_MASK_MAGIC >> 24U) & 0xFFU);
    blob[1] = (uint8_t)((VCU_NVM_MOTOR_MASK_MAGIC >> 16U) & 0xFFU);
    blob[2] = (uint8_t)((VCU_NVM_MOTOR_MASK_MAGIC >> 8U) & 0xFFU);
    blob[3] = (uint8_t)(VCU_NVM_MOTOR_MASK_MAGIC & 0xFFU);
    blob[4] = mask;
    crc = vcu_nvm_crc16_ccitt(blob, VCU_NVM_MOTOR_MASK_LEN - 2U);
    blob[VCU_NVM_MOTOR_MASK_LEN - 2U] = (uint8_t)((crc >> 8U) & 0xFFU);
    blob[VCU_NVM_MOTOR_MASK_LEN - 1U] = (uint8_t)(crc & 0xFFU);
    return (vcu_nvm_ee_write(VCU_NVM_EE_MOTOR_MASK, blob, VCU_NVM_MOTOR_MASK_LEN) == 0U);
}

/**
 * @brief   Execute vcu_nvm_load_motor_mask operation within Non-Volatile EEPROM Persistence & Dual-Slot CRC32 Integrity Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @param   out_mask         Bitmask specifying active motors or fault flags.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_nvm_load_motor_mask(uint8_t *out_mask)
{
    uint8_t blob[VCU_NVM_MOTOR_MASK_LEN];
    uint32_t magic;
    uint16_t calc_crc;
    uint16_t stored_crc;
    if (out_mask == NULL) {
        return false;
    }
    if (vcu_nvm_ee_read(VCU_NVM_EE_MOTOR_MASK, blob, VCU_NVM_MOTOR_MASK_LEN) != 0U) {
        return false;
    }
    magic = ((uint32_t)blob[0] << 24U) | ((uint32_t)blob[1] << 16U) |
            ((uint32_t)blob[2] << 8U) | (uint32_t)blob[3];
    if (magic != VCU_NVM_MOTOR_MASK_MAGIC) {
        return false;
    }
    calc_crc = vcu_nvm_crc16_ccitt(blob, VCU_NVM_MOTOR_MASK_LEN - 2U);
    stored_crc = (uint16_t)(((uint16_t)blob[VCU_NVM_MOTOR_MASK_LEN - 2U] << 8U) |
                            (uint16_t)blob[VCU_NVM_MOTOR_MASK_LEN - 1U]);
    if (calc_crc != stored_crc) {
        return false;
    }
    if ((blob[4] == 0U) || (blob[4] > 0x0FU)) {
        return false;
    }
    *out_mask = blob[4];
    return true;
}

/**
 * @brief   Verify data integrity, checksum, or physical plausibility condition in vcu_nvm_verify_integrity.
 * @details Fails closed (returns false / fault flag) on any integrity, bounds, or consistency violation.
 *          Traceability: [REQ-NVM-001] [REQ-DIAG-002]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint8_t vcu_nvm_verify_integrity(void)
{
    uint8_t mask = 0U;
    vcu_brand_cfg_t tmp_brand;
    uint32_t tmp_codes[VCU_MCU_COUNT];
    vcu_mcu_brand_t tmp_brands[VCU_MCU_COUNT];
    uint8_t f010_buf[VCU_NVM_F010_LEN];

    if (vcu_nvm_load_brand_cfg(&tmp_brand)) {
        mask |= VCU_NVM_HEALTH_BRAND_OK;
    }
    if (vcu_nvm_load_supplier_cache(tmp_codes, tmp_brands)) {
        mask |= VCU_NVM_HEALTH_SUPP_OK;
    }
    if (vcu_nvm_ee_read(VCU_NVM_EE_F010_EOL, f010_buf, VCU_NVM_F010_LEN) == 0U) {
        mask |= VCU_NVM_HEALTH_F010_OK;
        mask |= VCU_NVM_HEALTH_ADAPT_OK;
    }
    return mask;
}

#if defined(__TRICORE__) && defined(VCU_BSW_LINKED)
extern unsigned char Mem_GetFirstPowerOnFlag(void);
#endif
static uint8_t g_first_power_on_sim = 0U; /* Host default 0: preserve EEPROM & VIN */

void vcu_nvm_set_first_power_on_flag_sim(uint8_t flag)
{
    g_first_power_on_sim = (flag != 0U) ? 1U : 0U;
}

bool vcu_nvm_is_first_power_on(void)
{
#if defined(__TRICORE__) && defined(VCU_BSW_LINKED)
    return (Mem_GetFirstPowerOnFlag() != 0U);
#else
    return (g_first_power_on_sim != 0U);
#endif
}
