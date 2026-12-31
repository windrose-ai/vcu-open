/**
 * @file    vdc_sw_version.h
 * @brief   Single source of truth for the Gen 2 VDC software identity
 */
#ifndef VDC_SW_VERSION_H
#define VDC_SW_VERSION_H

/* Wen Han 2026-12-29: date-based version vYYYY.MM.DD (Asia/Shanghai).
 * If different firmware is built on the same day, append a unique suffix
 * (.0, .1, .2, ...). F195 remains 14 bytes, padded with ASCII spaces.
 * Build script tools/link_tc297_bsw.py derives the HEX filename, BUILD_INFO
 * and config/vdc_sw_identity.json from this single definition. */
#define VDC_SW_VERSION "v2026.12.31.11"

typedef char vdc_sw_version_fits_f195[((sizeof(VDC_SW_VERSION) - 1U) <= 14U) ? 1 : -1];

static inline void vdc_sw_version_fill_f195(void *dst)
{
    static const char version[] = VDC_SW_VERSION;
    unsigned char *out = (unsigned char *)dst;
    unsigned int i;
    for (i = 0U; i < 14U; i++) {
        out[i] = (i < (sizeof(version) - 1U)) ? (unsigned char)version[i] : (unsigned char)' ';
    }
}

#endif /* VDC_SW_VERSION_H */
