/**
 * @file    vcu_memory_layout.h
 * @brief   Verified Gen 1-Matched TC297B Memory / Partition Layout (59 HEX Segments)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Verified against Gen 1 factory HEX (domestic/overseas Grebo & Esprin) and 2026-11-05
 * flash log (/workspace/gen2-retrofit-hw/REPORT.md). All end addresses are EXCLUSIVE.
 *
 * FORBIDDEN in emitted application HEX (MUST NEVER be emitted):
 *   - Bootloader: 0x80000000 - 0x80040000 (0x80000000..0x8003FFFF)
 *   - Boot cal:   0x80210000 - 0x80218000 (0x80210000..0x80217FFF)
 *   - DFlash:     0xAF000000 - 0xB0000000 (0xAF...)
 *
 * NOTE (Bootloader 0x31 FF01):
 *   Bootloader dependency-check (RID 0xFF01) internal content is UNKNOWN (no bootloader
 *   binary is archived). Do NOT fabricate FF01 signatures; verify on bench before vehicle flash.
 */
#ifndef VCU_MEMORY_LAYOUT_H
#define VCU_MEMORY_LAYOUT_H

#define VCU_MEM_LAYOUT_VERIFIED_VS_GEN1     (1U)
#define VCU_MEM_EXPECTED_HEX_SEGMENTS       (59U)

/* Verified Gen 1 application partitions (end addresses EXCLUSIVE) */
#define VCU_MEM_BMHD_START                  (0x80040000UL)
#define VCU_MEM_BMHD_END                    (0x8004002CUL) /* 44 B */
#define VCU_MEM_CODE_START                  (0x80040100UL)
#define VCU_MEM_CODE_END_MAX                (0x801F4000UL)
#define VCU_MEM_INTVEC_START                (0x801F40A0UL)
#define VCU_MEM_INTVEC_END                  (0x801F508EUL) /* 50 x 14 B */
#define VCU_MEM_CPU2_TRAP_START             (0x801F6000UL)
#define VCU_MEM_CPU2_TRAP_END               (0x801F6100UL) /* 256 B */
#define VCU_MEM_CPU1_TRAP_RODATA_START      (0x801F6200UL)
#define VCU_MEM_FNVM_FLAGS_START            (0x8021C000UL)
#define VCU_MEM_FNVM_FLAGS_END              (0x8021E000UL) /* 8192 B */
#define VCU_MEM_UFNVM_START                 (0x80220000UL)
#define VCU_MEM_UFNVM_END                   (0x80220100UL) /* 256 B */
#define VCU_MEM_FIRST_PWRON_FLAG_START      (0x80228000UL)
#define VCU_MEM_FIRST_PWRON_FLAG_END        (0x80228100UL) /* 256 B */
#define VCU_MEM_NVM_INIT_START              (0x80230000UL)
#define VCU_MEM_NVM_INIT_END                (0x80234000UL) /* 16384 B */
#define VCU_MEM_EPK_START                   (0x80234000UL)
#define VCU_MEM_EPK_END                     (0x80234100UL) /* 256 B (contiguous with NVM init) */
#define VCU_MEM_CAL_START                   (0x80238000UL)
#define VCU_MEM_CAL_END                     (0x80240002UL) /* 32770 B */

/* Forbidden ranges (must NEVER appear in emitted HEX) */
#define VCU_MEM_FORBID_BOOT_START           (0x80000000UL)
#define VCU_MEM_FORBID_BOOT_END             (0x80040000UL)
#define VCU_MEM_FORBID_BOOTCAL_START        (0x80210000UL)
#define VCU_MEM_FORBID_BOOTCAL_END          (0x80218000UL)
#define VCU_MEM_FORBID_DFLASH_PREFIX        (0xAF000000UL)

/* Gen 1 EEPROM DID slots (verified match) */
#define VCU_MEM_EE_SLOT_F195                (0x00C6U)
#define VCU_MEM_EE_SLOT_F802                (0x00EBU)
#define VCU_MEM_EE_SLOT_F190                (0x00FCU)
#define VCU_MEM_EE_SLOT_F010                (0x0148U)

#endif /* VCU_MEMORY_LAYOUT_H */
