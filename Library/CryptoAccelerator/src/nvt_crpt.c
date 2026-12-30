/**************************************************************************//**
 * @file     nvt_crpt.c
 * @version  V1.00
 * @brief    NVT CRPT shared services source file
 * @details  Shared CRPT interrupt, ownership guard, and random services.
 *
 * @copyright SPDX-License-Identifier: Apache-2.0 OR GPL-2.0-or-later
 * @copyright Copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

#include "nvt_crpt.h"

#include "NuMicro.h"
#include "mbedtls/platform_util.h"
#include "mbedtls/private/ctr_drbg.h"

/// @cond HIDDEN_SYMBOLS
volatile int g_SHA_done;
volatile uint32_t g_SHA_error;
volatile uint32_t g_SHA_irq_status;
volatile uint32_t g_SHA_error_status;

#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)
    volatile uint32_t nvt_psa_test_force_hardware_failure;
#endif

static volatile uint8_t s_crpt_busy;
static uint32_t s_secret_kinds;
static uint8_t s_drbg_seeded;

/* A CRPT reset clears the PRNG key size, which marks a seeded PRNG. */
#define NVT_PRNG_SEEDED_KEYSZ  ((uint32_t) PRNG_KEY_SIZE_256 << CRPT_PRNG_CTL_KEYSZ_Pos)
/// @endcond HIDDEN_SYMBOLS

/**
 * @brief Dispatch pending crypto-peripheral interrupts to enabled drivers.
 *
 * The application CRPT interrupt handler calls this shared dispatcher.
 */
void nvt_crpt_irq_handler(void)
{
    uint32_t sha_int_status = CRPT->INTSTS;

    if ((sha_int_status & (CRPT_INTSTS_HMACIF_Msk |
                           CRPT_INTSTS_HMACEIF_Msk)) != 0U)
    {
        g_SHA_irq_status = sha_int_status;

        if ((sha_int_status & CRPT_INTSTS_HMACEIF_Msk) != 0U)
        {
            g_SHA_error = 1U;
            g_SHA_error_status = CRPT->HMAC_STS;
        }

        if ((sha_int_status & CRPT_INTSTS_HMACIF_Msk) != 0U)
        {
            g_SHA_done = 1;
        }

        SHA_CLR_INT_FLAG(CRPT);
    }

    ECC_DriverISR(CRPT);

    /* AES/RSA are polled; only drain their flags if someone enabled their IRQ,
     * otherwise the NVIC would re-enter this handler forever. */
    if (((CRPT->INTEN & (CRPT_INTEN_AESIEN_Msk | CRPT_INTEN_AESEIEN_Msk)) != 0U) &&
            AES_GET_INT_FLAG(CRPT))
    {
        AES_CLR_INT_FLAG(CRPT);
    }

    if (((CRPT->INTEN & (CRPT_INTEN_RSAIEN_Msk | CRPT_INTEN_RSAEIEN_Msk)) != 0U) &&
            RSA_GET_INT_FLAG(CRPT))
    {
        RSA_CLR_INT_FLAG(CRPT);
    }
}

/// @cond HIDDEN_SYMBOLS
static void wipe_registers(volatile uint32_t *registers, size_t words)
{
    size_t index;

    for (index = 0U; index < words; index++)
    {
        registers[index] = 0U;
    }
}

/**
 * @brief Acquire exclusive access to the shared CRPT engine.
 * @return PSA_SUCCESS if acquired, or PSA_ERROR_BAD_STATE if already in use.
 */
psa_status_t nvt_crpt_acquire(void)
{
    psa_status_t status = PSA_SUCCESS;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    if (s_crpt_busy != 0U)
    {
        status = PSA_ERROR_BAD_STATE;
    }
    else
    {
        s_crpt_busy = 1U;
    }

    __set_PRIMASK(primask);

    return status;
}

/** @brief Record which secrets the current guard holder has loaded into the CRPT registers. */
void nvt_crpt_note_secrets(uint32_t kinds)
{
    s_secret_kinds |= kinds;
}

/** @brief Release exclusive access to the shared CRPT engine and clear the secrets noted since it was taken. */
void nvt_crpt_release(void)
{
    /* Each register write costs about 0.3 us, so only what was used is cleared. */
    if ((s_secret_kinds & NVT_CRPT_SECRET_AES) != 0U)
    {
        wipe_registers(CRPT->AES_KEY, (sizeof(CRPT->AES_KEY) / sizeof(CRPT->AES_KEY[0])));
        wipe_registers(CRPT->AES_IV, (sizeof(CRPT->AES_IV) / sizeof(CRPT->AES_IV[0])));
    }

    if ((s_secret_kinds & NVT_CRPT_SECRET_ECC) != 0U)
    {
        wipe_registers(CRPT->ECC_K, (sizeof(CRPT->ECC_K) / sizeof(CRPT->ECC_K[0])));
        wipe_registers(CRPT->ECC_X1, (sizeof(CRPT->ECC_X1) / sizeof(CRPT->ECC_X1[0])));
        wipe_registers(CRPT->ECC_Y1, (sizeof(CRPT->ECC_Y1) / sizeof(CRPT->ECC_Y1[0])));
        wipe_registers(CRPT->ECC_X2, (sizeof(CRPT->ECC_X2) / sizeof(CRPT->ECC_X2[0])));
        wipe_registers(CRPT->ECC_Y2, (sizeof(CRPT->ECC_Y2) / sizeof(CRPT->ECC_Y2[0])));
    }

    s_secret_kinds = 0U;
    s_crpt_busy = 0U;
}

/* Clocks the TRNG from LIRC32K and waits until it is ready. */
static int trng_activate(void)
{
    CLK->AHBCLK |= CLK_AHBCLK_CRPTCKEN_Msk;
    CLK->APBCLK1 |= CLK_APBCLK1_TRNGCKEN_Msk;
    CLK->APBCLK0 |= CLK_APBCLK0_RTCCKEN_Msk;

    if ((TRNG->CTL & TRNG_CTL_READY_Msk) == 0U)
    {
        int32_t timeout = 0x1000;

        RTC->LXTCTL |= RTC_LXTCTL_C32KSEL_Msk | RTC_LXTCTL_LIRC32KEN_Msk;
        TRNG->ACT |= TRNG_ACT_ACT_Msk;

        while ((TRNG->CTL & TRNG_CTL_READY_Msk) == 0U)
        {
            if (timeout-- <= 0)
            {
                return -1;
            }
        }

        TRNG->CTL = (0U << TRNG_CTL_CLKPSC_Pos);
    }

    return 0;
}

/* Raw TRNG output: ~8 ms per byte (the TRNG runs from the 32 kHz clock), so it
 * only seeds the DRBG below. */
static int trng_read(void *context, unsigned char *output, size_t output_size)
{
    size_t index;
    uint32_t base_ctl;

    (void) context;

    if (trng_activate() != 0)
    {
        return -1;
    }

    base_ctl = TRNG->CTL;

    for (index = 0U; index < output_size; index++)
    {
        int32_t timeout = 0x100000;

        TRNG->CTL = TRNG_CTL_TRNGEN_Msk | base_ctl;

        while ((TRNG->CTL & TRNG_CTL_DVIF_Msk) == 0U)
        {
            if (timeout-- <= 0)
            {
                return -1;
            }
        }

        output[index] = (uint8_t) TRNG->DATA;
    }

    return 0;
}

static int wait_bits(const volatile uint32_t *reg, uint32_t mask, uint32_t value)
{
    int32_t timeout = 0x1000000;

    while ((*reg & mask) != value)
    {
        if (timeout-- <= 0)
        {
            return -1;
        }
    }

    return 0;
}

/**
 * @brief Seed the CRPT PRNG (DTS: needed for the ECC and RSA side-channel protection).
 * @details A CRPT reset, as every one-shot GCM does, discards the seed, so the state is read
 *          from the hardware. Once the DRBG below runs, a 32-bit seed from it replaces the
 *          ~35 ms TRNG seed generation. The caller holds the CRPT guard.
 * @return PSA_SUCCESS, or PSA_ERROR_HARDWARE_FAILURE on a TRNG/PRNG timeout.
 */
psa_status_t nvt_crpt_seed_prng(void)
{
    int ret;

    if ((CRPT->PRNG_CTL & CRPT_PRNG_CTL_KEYSZ_Msk) == NVT_PRNG_SEEDED_KEYSZ)
    {
        return PSA_SUCCESS;
    }

    if (s_drbg_seeded != 0U)
    {
        uint8_t bytes[4];
        size_t length = 0U;

        if (nvt_crpt_get_random(bytes, sizeof(bytes), &length) == PSA_SUCCESS)
        {
            ret = wait_bits(&CRPT->PRNG_CTL, CRPT_PRNG_CTL_BUSY_Msk, 0U);

            if (ret == 0)
            {
                CRPT->PRNG_SEED = ((uint32_t) bytes[0]) | ((uint32_t) bytes[1] << 8U) |
                                  ((uint32_t) bytes[2] << 16U) | ((uint32_t) bytes[3] << 24U);
                CRPT->PRNG_CTL = NVT_PRNG_SEEDED_KEYSZ | CRPT_PRNG_CTL_START_Msk | CRPT_PRNG_CTL_SEEDRLD_Msk;
                ret = wait_bits(&CRPT->PRNG_CTL, CRPT_PRNG_CTL_BUSY_Msk, 0U);
            }

            mbedtls_platform_zeroize(bytes, sizeof(bytes));

            if (ret == 0)
            {
                return PSA_SUCCESS;
            }
        }
    }

    ret = trng_activate();

    if (ret == 0)
    {
        CRPT->PRNG_CTL = 0U;
        TRNG->CTL = TRNG_CTL_SEEDGEN_Msk;
        ret = wait_bits(&TRNG->CTL, TRNG_CTL_SEEDRDY_Msk, TRNG_CTL_SEEDRDY_Msk);
    }

    ret = (ret != 0) ? ret : wait_bits(&CRPT->PRNG_CTL, CRPT_PRNG_CTL_BUSY_Msk, 0U);

    if (ret == 0)
    {
        CRPT->PRNG_CTL = CRPT_PRNG_CTL_SEEDSEL_Msk;
        ret = wait_bits(&CRPT->PRNG_CTL, CRPT_PRNG_CTL_SEEDSRC_Msk, CRPT_PRNG_CTL_SEEDSRC_Msk);
    }

    if (ret == 0)
    {
        CRPT->PRNG_CTL |= (PRNG_KEY_SIZE_256 << CRPT_PRNG_CTL_KEYSZ_Pos) |
                          CRPT_PRNG_CTL_START_Msk | CRPT_PRNG_CTL_SEEDRLD_Msk;
        ret = wait_bits(&CRPT->PRNG_CTL, CRPT_PRNG_CTL_BUSY_Msk, 0U);
    }

    /* TRNG DATA cannot be read while SEEDGEN is set, and trng_read() needs it. */
    TRNG->CTL = (0U << TRNG_CTL_CLKPSC_Pos);

    if (ret != 0)
    {
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    return PSA_SUCCESS;
}

/**
 * @brief Read random bytes from a TRNG-seeded CTR_DRBG (NIST SP 800-90A, AES-256).
 * @details Seeded once with 48 TRNG bytes on first use and reseeded from the TRNG
 *          every MBEDTLS_PSA_RNG_RESEED_INTERVAL requests. The DRBG uses software
 *          AES, so it is safe to call while the CRPT guard is held.
 * @param output         Buffer to receive random bytes.
 * @param output_size    Number of bytes requested.
 * @param output_length  Receives the number of bytes written.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_crpt_get_random(uint8_t *output, size_t output_size,
                                 size_t *output_length)
{
    static const unsigned char personalization[] = "nvt-crpt-ctr-drbg";
    static mbedtls_ctr_drbg_context s_drbg;
    size_t offset = 0U;

    if (output_length == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    *output_length = 0U;

    if (output_size == 0U)
    {
        return PSA_SUCCESS;
    }

    if (output == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (s_drbg_seeded == 0U)
    {
        mbedtls_ctr_drbg_init(&s_drbg);

        if (mbedtls_ctr_drbg_seed(&s_drbg, trng_read, NULL, personalization,
                                  sizeof(personalization) - 1U) != 0)
        {
            mbedtls_ctr_drbg_free(&s_drbg);
            mbedtls_platform_zeroize(output, output_size);
            return PSA_ERROR_INSUFFICIENT_ENTROPY;
        }

        s_drbg_seeded = 1U;
    }

    while (offset < output_size)
    {
        size_t chunk = output_size - offset;

        if (chunk > (size_t) MBEDTLS_CTR_DRBG_MAX_REQUEST)
        {
            chunk = (size_t) MBEDTLS_CTR_DRBG_MAX_REQUEST;
        }

        if (mbedtls_ctr_drbg_random(&s_drbg, &output[offset], chunk) != 0)
        {
            mbedtls_platform_zeroize(output, output_size);
            return PSA_ERROR_INSUFFICIENT_ENTROPY;
        }

        offset += chunk;
    }

    *output_length = output_size;
    return PSA_SUCCESS;
}
/// @endcond HIDDEN_SYMBOLS
