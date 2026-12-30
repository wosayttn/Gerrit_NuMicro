/**************************************************************************//**
 * @file     nvt_crpt.h
 * @version  V1.00
 * @brief    NVT CRPT shared services header file
 * @details  Shared CRPT interrupt, ownership-guard, and random-service API.
 *
 * @copyright SPDX-License-Identifier: Apache-2.0 OR GPL-2.0-or-later
 * @copyright Copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 ******************************************************************************/

#ifndef NVT_CRPT_H
#define NVT_CRPT_H

#include <psa/crypto.h>

/// @cond HIDDEN_SYMBOLS
#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)
    extern volatile uint32_t nvt_psa_test_force_hardware_failure;
#endif

#if defined(MBEDTLS_THREADING_C) && \
    (defined(MBEDTLS_PSA_NVT_HASH_DRIVER_ENABLED) || \
     defined(MBEDTLS_PSA_NVT_CIPHER_DRIVER_ENABLED) || \
     defined(MBEDTLS_PSA_NVT_AEAD_DRIVER_ENABLED) || \
     defined(MBEDTLS_PSA_NVT_ECC_DRIVER_ENABLED) || \
     defined(MBEDTLS_PSA_NVT_RSA_DRIVER_ENABLED))
#error "Nuvoton CRPT drivers support one caller at a time only: disable MBEDTLS_THREADING_C or the MBEDTLS_PSA_NVT_*_DRIVER_ENABLED drivers"
#endif

/* Set by nvt_crpt_irq_handler() when the SHA engine completes. */
extern volatile int g_SHA_done;
extern volatile uint32_t g_SHA_error;
extern volatile uint32_t g_SHA_irq_status;
extern volatile uint32_t g_SHA_error_status;
/// @endcond HIDDEN_SYMBOLS

/* The application's CRPT_IRQHandler() must call this and nothing else. */
void nvt_crpt_irq_handler(void);

/// @cond HIDDEN_SYMBOLS
/* Returns PSA_ERROR_BAD_STATE if another call is already using the CRPT engine. */
psa_status_t nvt_crpt_acquire(void);

/* Kinds of secret a driver loads into the CRPT registers. */
#define NVT_CRPT_SECRET_AES  1U
#define NVT_CRPT_SECRET_ECC  2U

/* Tells the release below to clear that kind of secret; the caller holds the CRPT guard. */
void nvt_crpt_note_secrets(uint32_t kinds);

/* Releases the guard and clears the registers noted since the guard was taken. */
void nvt_crpt_release(void);

psa_status_t nvt_crpt_get_random(uint8_t *output, size_t output_size,
                                 size_t *output_length);

/* Once per reset, before ECC/RSA private-key operations; the caller holds the CRPT guard. */
psa_status_t nvt_crpt_seed_prng(void);
/// @endcond HIDDEN_SYMBOLS

#endif /* NVT_CRPT_H */
