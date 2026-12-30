/**************************************************************************//**
 * @file     nvt_cipher_driver_entrypoints.h
 * @version  V1.00
 * @brief    NVT cipher driver entrypoints header file
 * @details  Internal PSA transparent cipher-driver declarations for Nuvoton.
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

#ifndef TF_PSA_CRYPTO_NVT_CIPHER_DRIVER_ENTRYPOINTS_H
#define TF_PSA_CRYPTO_NVT_CIPHER_DRIVER_ENTRYPOINTS_H

#include <psa/crypto_types.h>
#include <stddef.h>
#include <stdint.h>


/// @cond HIDDEN_SYMBOLS

/** @brief AES block size in bytes used by the internal cipher operation. */
#define NVT_PSA_AES_BLOCK_SIZE 16u

/** @brief Nonce length of PSA_ALG_CCM_STAR_NO_TAG, which fixes a 2-byte block counter. */
#define NVT_PSA_AES_CCM_STAR_NONCE_SIZE 13u

/** @brief State retained by an NVT multipart cipher operation. */
typedef struct
{
    psa_algorithm_t alg;                       /*!< Selected PSA cipher algorithm. */
    uint32_t key_bits;                         /*!< AES key size in bits. */
    uint32_t key_length;                       /*!< Active AES key length in bytes. */
    uint8_t key[32];                           /*!< Raw AES key material. */
    uint8_t iv[NVT_PSA_AES_BLOCK_SIZE];        /*!< IV or current CTR counter. */
    uint8_t stream_block[NVT_PSA_AES_BLOCK_SIZE]; /*!< Cached stream-mode keystream. */
    uint8_t unprocessed[NVT_PSA_AES_BLOCK_SIZE];  /*!< CBC-PKCS7 partial or held-back last block. */
    size_t unprocessed_len;                    /*!< Bytes held in unprocessed. */
    size_t iv_off;                             /*!< Offset in the cached stream block. */
    uint8_t is_encrypt;                        /*!< Non-zero for encryption. */
    uint8_t ctr_exhausted;                     /*!< Non-zero after the CTR counter wraps. */
    uint8_t iv_set;                            /*!< Non-zero when the IV is initialized. */
    uint8_t active;                            /*!< Non-zero while the operation is active. */
} nvt_cipher_operation_t;

/// @endcond HIDDEN_SYMBOLS


/// @cond HIDDEN_SYMBOLS

psa_status_t nvt_cipher_transparent_cipher_encrypt(
    const psa_key_attributes_t *attributes,
    const uint8_t *key, size_t key_length,
    psa_algorithm_t alg,
    const uint8_t *iv, size_t iv_length,
    const uint8_t *input, size_t input_length,
    uint8_t *output, size_t output_size, size_t *output_length);

psa_status_t nvt_cipher_transparent_cipher_decrypt(
    const psa_key_attributes_t *attributes,
    const uint8_t *key, size_t key_length,
    psa_algorithm_t alg,
    const uint8_t *input, size_t input_length,
    uint8_t *output, size_t output_size, size_t *output_length);

psa_status_t nvt_cipher_transparent_mac_compute(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer,
    size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *input,
    size_t input_length,
    uint8_t *mac,
    size_t mac_size,
    size_t *mac_length);

psa_status_t nvt_cipher_transparent_cipher_encrypt_setup(
    nvt_cipher_operation_t *operation,
    const psa_key_attributes_t *attributes,
    const uint8_t *key, size_t key_length,
    psa_algorithm_t alg);

psa_status_t nvt_cipher_transparent_cipher_decrypt_setup(
    nvt_cipher_operation_t *operation,
    const psa_key_attributes_t *attributes,
    const uint8_t *key, size_t key_length,
    psa_algorithm_t alg);

psa_status_t nvt_cipher_transparent_cipher_set_iv(
    nvt_cipher_operation_t *operation,
    const uint8_t *iv, size_t iv_length);

psa_status_t nvt_cipher_transparent_cipher_update(
    nvt_cipher_operation_t *operation,
    const uint8_t *input, size_t input_length,
    uint8_t *output, size_t output_size, size_t *output_length);

psa_status_t nvt_cipher_transparent_cipher_finish(
    const nvt_cipher_operation_t *operation,
    uint8_t *output, size_t output_size, size_t *output_length);

psa_status_t nvt_cipher_transparent_cipher_abort(
    nvt_cipher_operation_t *operation);

psa_status_t nvt_cipher_driver_init(void);
void nvt_cipher_driver_free(void);

/// @endcond HIDDEN_SYMBOLS

#endif /* TF_PSA_CRYPTO_NVT_CIPHER_DRIVER_ENTRYPOINTS_H */
