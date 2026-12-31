/**
 * @file    vdc_uds_security_stub.inc
 * @brief   Open-source placeholder for ISO 14229 UDS $27 SecurityAccess
 * @author  Wen Han (韩文), Windrose Technology
 *
 * NOTICE:
 * Production OEM UDS $27 seed-key algorithms and secret constants are
 * intentionally omitted from this public open-source release.
 *
 * - For host unit tests (-DVDC_OPEN_SOURCE_TEST_STUB), a non-secret,
 *   deterministic demo transform is provided so the full UDS state machine
 *   and diagnostic test suite can be verified on any host machine.
 * - For production ECU integration, supply a private security implementation
 *   outside the public repository.
 */
#ifndef VDC_UDS_SECURITY_STUB_INC
#define VDC_UDS_SECURITY_STUB_INC

#include <stdint.h>

#ifdef VDC_OPEN_SOURCE_TEST_STUB
static uint32_t vdc_uds_security_algorithm_lvl1_impl(uint32_t seed)
{
    /* Non-secret placeholder transform for open-source host unit tests only */
    return (seed ^ 0x5A5A5A5AU) + 0x13572468U;
}

static uint32_t vdc_uds_security_algorithm_lvl2_impl(uint32_t seed)
{
    /* Non-secret placeholder transform for open-source host unit tests only */
    return (seed ^ 0xA5A5A5A5U) + 0x24681357U;
}
#else
static uint32_t vdc_uds_security_algorithm_lvl1_impl(uint32_t seed)
{
    /* Fail-closed stub in non-test builds without private OEM security module */
    (void)seed;
    return 0xFFFFFFFFU;
}

static uint32_t vdc_uds_security_algorithm_lvl2_impl(uint32_t seed)
{
    /* Fail-closed stub in non-test builds without private OEM security module */
    (void)seed;
    return 0xFFFFFFFFU;
}
#endif

uint32_t vdc_uds_security_algorithm_lvl1(uint32_t seed)
{
    return vdc_uds_security_algorithm_lvl1_impl(seed);
}

uint32_t vdc_uds_security_algorithm_lvl2(uint32_t seed)
{
    return vdc_uds_security_algorithm_lvl2_impl(seed);
}

#endif /* VDC_UDS_SECURITY_STUB_INC */
