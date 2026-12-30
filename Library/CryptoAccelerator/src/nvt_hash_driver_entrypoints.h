/**************************************************************************//**
 * @file     nvt_hash_driver_entrypoints.h
 * @version  V1.00
 * @brief    NVT hash driver entrypoints header file
 * @details  Internal PSA transparent hash-driver declarations for Nuvoton.
 *
 * @copyright SPDX-License-Identifier: Apache-2.0 OR GPL-2.0-or-later
 * @copyright Copyright The Mbed TLS Contributors
 * @copyright Copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 ******************************************************************************/

/*
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef TF_PSA_CRYPTO_NVT_HASH_DRIVER_ENTRYPOINTS_H
#define TF_PSA_CRYPTO_NVT_HASH_DRIVER_ENTRYPOINTS_H

#include <psa/crypto_types.h>
#include <stddef.h>
#include <stdint.h>


/// @cond HIDDEN_SYMBOLS

/** @brief SHA DMA input buffer capacity in bytes. */
#define NVT_PSA_SHA_BLOCK_SIZE 256U

/** @brief SHA-1/SHA-2 cascade feedback size in 32-bit words (CRPT_HMAC_FDBCK0~53). */
#define NVT_PSA_SHA_FEEDBACK_WORDS 54U

/** @brief State retained by an NVT multipart hash operation. */
typedef struct
{
    psa_algorithm_t alg;                       /*!< Selected PSA hash algorithm. */
    uint8_t is224;                             /*!< Non-zero for SHA-224. */
    uint8_t active;                            /*!< Non-zero while the operation is active. */
    uint8_t docascade;                         /*!< Non-zero when hardware cascade mode is used. */
    int32_t isfirst;                           /*!< First-block state for hardware processing. */
    uint32_t ctl;                              /*!< Cached HMAC control configuration. */
    uint32_t buffer_len;                       /*!< Bytes currently held in buffer. */
    uint32_t feedback[NVT_PSA_SHA_FEEDBACK_WORDS]; /*!< Engine state saved between cascade blocks. */
    uint8_t buffer[NVT_PSA_SHA_BLOCK_SIZE];    /*!< Buffered partial hash block. */
} nvt_hash_operation_t;

/// @endcond HIDDEN_SYMBOLS

/// @cond HIDDEN_SYMBOLS

psa_status_t nvt_hash_transparent_hash_compute(
    psa_algorithm_t alg,
    const uint8_t *input,
    size_t input_length,
    uint8_t *hash,
    size_t hash_size,
    size_t *hash_length);

psa_status_t nvt_hash_transparent_mac_compute(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer,
    size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *input,
    size_t input_length,
    uint8_t *mac,
    size_t mac_size,
    size_t *mac_length);

psa_status_t nvt_hash_transparent_hash_setup(
    nvt_hash_operation_t *operation,
    psa_algorithm_t alg);

psa_status_t nvt_hash_transparent_hash_clone(
    const nvt_hash_operation_t *source_operation,
    nvt_hash_operation_t *target_operation);

psa_status_t nvt_hash_transparent_hash_update(
    nvt_hash_operation_t *operation,
    const uint8_t *input,
    size_t input_length);

psa_status_t nvt_hash_transparent_hash_finish(
    nvt_hash_operation_t *operation,
    uint8_t *hash,
    size_t hash_size,
    size_t *hash_length);

psa_status_t nvt_hash_transparent_hash_abort(
    nvt_hash_operation_t *operation);

psa_status_t nvt_hash_driver_init(void);
void nvt_hash_driver_free(void);

/// @endcond HIDDEN_SYMBOLS

#endif /* TF_PSA_CRYPTO_NVT_HASH_DRIVER_ENTRYPOINTS_H */
