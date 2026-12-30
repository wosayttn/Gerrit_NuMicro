/**************************************************************************//**
 * @file     nvt_aead_driver_entrypoints.h
 * @version  V1.00
 * @brief    NVT AEAD driver entrypoints header file
 * @details  PSA transparent-driver entrypoints for AES-CCM and AES-GCM.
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

#ifndef TF_PSA_CRYPTO_NVT_AEAD_DRIVER_ENTRYPOINTS_H
#define TF_PSA_CRYPTO_NVT_AEAD_DRIVER_ENTRYPOINTS_H

#include <psa/crypto_types.h>
#include <stddef.h>
#include <stdint.h>
#include "mbedtls/private/ccm.h"

/// @cond HIDDEN_SYMBOLS

/** @brief Maximum payload size processed by a multipart AEAD operation. */
#define NVT_PSA_AEAD_MAX_MULTIPART_SIZE  256u
/** @brief Maximum CCM DMA input size in bytes. */
#define NVT_PSA_CCM_MAX_DMA_SIZE         NVT_PSA_AEAD_MAX_MULTIPART_SIZE
/** @brief GCM DMA buffer capacity in bytes. */
#define MAX_GCM_BUF                      NVT_PSA_AEAD_MAX_MULTIPART_SIZE
/** @brief CCM DMA buffer capacity in bytes. */
#define MAX_CCM_BUF                      NVT_PSA_CCM_MAX_DMA_SIZE
/** @brief GCM payload block size; must be 16-byte aligned and larger than AAD. */
#define GCM_PBLOCK_SIZE  MAX_GCM_BUF

/** @brief State shared by the NVT multipart CCM and GCM driver operations. */
typedef struct
{
    /* CCM state. */
    unsigned char y[16];                    /*!< CBC-MAC accumulator. */
    unsigned char ctr[16];                  /*!< CCM counter block. */
    mbedtls_cipher_context_t cipher_ctx;    /*!< Cipher context for CCM processing. */
    size_t plaintext_len;                   /*!< Total plaintext length in bytes. */
    size_t add_len;                         /*!< Total additional-data length in bytes. */
    size_t tag_len;                         /*!< Authentication tag length in bytes. */
    size_t processed;                       /*!< Number of payload bytes processed. */
    unsigned char q;                        /*!< CCM payload length-field size. */
    unsigned char mode;                     /*!< CCM encrypt/decrypt mode. */
    uint32_t state;                         /*!< CCM operation state flags. */

    uint8_t ccm_buf[MAX_CCM_BUF];           /*!< CCM DMA/input staging buffer. */
    uint8_t key[32];                        /*!< AES key material. */
    uint32_t key_bits;                      /*!< AES key size in bits. */

    psa_algorithm_t alg;                    /*!< Selected PSA AEAD algorithm. */
    psa_key_type_t key_type;                /*!< PSA key type for the operation. */
    uint8_t is_encrypt;                     /*!< Non-zero for encryption. */
    uint8_t tag_length;                     /*!< AEAD tag length in bytes. */
    uint8_t active;                         /*!< Non-zero while the operation is active. */

    /* GCM hardware state. */
    size_t keySize;                         /*!< AES key size in bits. */
    uint32_t basicOpt;                      /*!< Base AES controller options. */
    uint8_t gcm_buf[MAX_GCM_BUF + 16u];     /*!< GCM DMA input buffer. */

    uint8_t fb_buf[72];                     /*!< GCM DMA feedback buffer. */
    uint8_t fb_buf2[72];                    /*!< Secondary GCM DMA feedback buffer. */
    uint8_t tag[16];                        /*!< GCM authentication tag. */
    uint32_t gcm_buf_bytes;                 /*!< Number of valid bytes in gcm_buf. */
    uint32_t firstFlag;                     /*!< Non-zero for the first data block. */
    uint32_t endFlag;                       /*!< Non-zero after the final block. */
    uint64_t len;                           /*!< Total encrypted-data length in bits. */

    /* CCM/GCM shared output and multipart state. */
    uint8_t out_buf[MAX_GCM_BUF + 32u];     /*!< AEAD DMA output buffer. */

    /* Keep multipart fields after the DMA buffers to preserve their offsets. */
    uint8_t multipart_nonce[16];             /*!< Multipart operation nonce. */
    size_t multipart_nonce_length;           /*!< Nonce length in bytes. */
    uint64_t multipart_aad_length;           /*!< AAD bytes accepted so far. */
    uint64_t multipart_data_length;          /*!< Payload bytes accepted so far. */
    size_t multipart_aad_expected;           /*!< Declared total AAD length. */
    size_t multipart_data_expected;          /*!< Declared total payload length. */
    uint8_t multipart_nonce_set;             /*!< Non-zero after setting the nonce. */
    uint8_t multipart_lengths_set;           /*!< Non-zero after declaring total lengths. */
    uint8_t multipart_body_started;          /*!< Non-zero after payload processing begins. */
    struct
    {
        uint8_t counter[16];                 /*!< Current counter block. */
        uint8_t mask[16];                    /*!< Initial counter mask. */
        uint8_t auth[16];                    /*!< Running authentication value. */
        uint8_t block[16];                   /*!< Partial authentication block. */
        uint8_t keystream[16];               /*!< Current payload keystream block. */
        size_t used;                         /*!< Bytes currently used in block. */
        size_t keystream_used;               /*!< Bytes consumed from keystream. */
        uint8_t initialized;                 /*!< Non-zero after stream initialization. */
        uint8_t aad_finished;                /*!< Non-zero after finalizing AAD. */
    } stream;
} nvt_aead_operation_t;

/// @endcond HIDDEN_SYMBOLS


/// @cond HIDDEN_SYMBOLS

psa_status_t nvt_aead_transparent_encrypt(const psa_key_attributes_t *attributes,
                                          const uint8_t *key,
                                          size_t key_length,
                                          psa_algorithm_t alg,
                                          const uint8_t *nonce,
                                          size_t nonce_length,
                                          const uint8_t *additional_data,
                                          size_t additional_data_length,
                                          const uint8_t *plaintext,
                                          size_t plaintext_length,
                                          uint8_t *ciphertext,
                                          size_t ciphertext_size,
                                          size_t *ciphertext_length);

psa_status_t nvt_aead_transparent_decrypt(const psa_key_attributes_t *attributes,
                                          const uint8_t *key,
                                          size_t key_length,
                                          psa_algorithm_t alg,
                                          const uint8_t *nonce,
                                          size_t nonce_length,
                                          const uint8_t *additional_data,
                                          size_t additional_data_length,
                                          const uint8_t *ciphertext,
                                          size_t ciphertext_length,
                                          uint8_t *plaintext,
                                          size_t plaintext_size,
                                          size_t *plaintext_length);

psa_status_t nvt_aead_transparent_encrypt_setup(nvt_aead_operation_t *operation,
                                                const psa_key_attributes_t *attributes,
                                                const uint8_t *key,
                                                size_t key_length,
                                                psa_algorithm_t alg);

psa_status_t nvt_aead_transparent_decrypt_setup(nvt_aead_operation_t *operation,
                                                const psa_key_attributes_t *attributes,
                                                const uint8_t *key,
                                                size_t key_length,
                                                psa_algorithm_t alg);

psa_status_t nvt_aead_transparent_set_nonce(nvt_aead_operation_t *operation,
                                            const uint8_t *nonce,
                                            size_t nonce_length);

psa_status_t nvt_aead_transparent_set_lengths(nvt_aead_operation_t *operation,
                                              size_t additional_data_length,
                                              size_t plaintext_length);

psa_status_t nvt_aead_transparent_update_ad(nvt_aead_operation_t *operation,
                                            const uint8_t *input,
                                            size_t input_length);

psa_status_t nvt_aead_transparent_update(nvt_aead_operation_t *operation,
                                         const uint8_t *input,
                                         size_t input_length,
                                         uint8_t *output,
                                         size_t output_size,
                                         size_t *output_length);

psa_status_t nvt_aead_transparent_finish(nvt_aead_operation_t *operation,
                                         uint8_t *ciphertext,
                                         size_t ciphertext_size,
                                         size_t *ciphertext_length,
                                         uint8_t *tag,
                                         size_t tag_size,
                                         size_t *tag_length);

psa_status_t nvt_aead_transparent_verify(nvt_aead_operation_t *operation,
                                         uint8_t *plaintext,
                                         size_t plaintext_size,
                                         size_t *plaintext_length,
                                         const uint8_t *tag,
                                         size_t tag_length);

psa_status_t nvt_aead_transparent_abort(nvt_aead_operation_t *operation);

psa_status_t nvt_aead_driver_init(void);
void nvt_aead_driver_free(void);

/// @endcond HIDDEN_SYMBOLS

#endif /* TF_PSA_CRYPTO_NVT_AEAD_DRIVER_ENTRYPOINTS_H */