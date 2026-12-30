/**************************************************************************//**
 * @file     nvt_psa_gcm.h
 * @version  V1.00
 * @brief    NVT AES-GCM helper header file
 * @details  Internal GCM helper declarations for the NVT AEAD driver.
 *           Implements the Galois/Counter Mode (GCM) construction defined by
 *           NIST SP 800-38D for 128-bit block ciphers.
 *
 * @copyright SPDX-License-Identifier: Apache-2.0 OR GPL-2.0-or-later
 * @copyright Copyright The Mbed TLS Contributors
 * @copyright Copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 ******************************************************************************/
/*
 * Licensed under the Apache License, Version 2.0 (the "License"); you may
 * not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef NVT_PSA_GCM_H
#define NVT_PSA_GCM_H

#include "nvt_aead_driver_entrypoints.h"
#include <stddef.h>
#include <stdint.h>
#include <psa/crypto.h>

/// @cond HIDDEN_SYMBOLS

/** @brief Internal alias for shared multipart AEAD operation state. */
typedef nvt_aead_operation_t nvt_psa_gcm_operation_t ;

#ifdef __cplusplus
extern "C" {
#endif


void nvt_psa_gcm_init(nvt_psa_gcm_operation_t *ctx);

int nvt_psa_gcm_setkey(nvt_psa_gcm_operation_t *ctx,
                       mbedtls_cipher_id_t cipher,
                       const unsigned char *key,
                       unsigned int keybits);

void nvt_psa_gcm_free(nvt_psa_gcm_operation_t *ctx);

int nvt_psa_gcm_starts(nvt_psa_gcm_operation_t *ctx,
                       int mode,
                       const unsigned char *iv,
                       size_t iv_len);

psa_status_t nvt_psa_gcm_update_ad(nvt_aead_operation_t *operation,
                                   const uint8_t *input,
                                   size_t input_length);

psa_status_t nvt_psa_gcm_update(nvt_aead_operation_t *operation,
                                const uint8_t *input,
                                size_t input_length,
                                uint8_t *output,
                                size_t output_size,
                                size_t *output_length);

psa_status_t nvt_psa_gcm_finish(nvt_aead_operation_t *operation,
                                uint8_t *ciphertext,
                                size_t ciphertext_size,
                                size_t *ciphertext_length,
                                uint8_t *tag,
                                size_t tag_size,
                                size_t *tag_length);

int nvt_psa_gcm_crypt_and_tag(nvt_psa_gcm_operation_t *ctx,
                              int mode,
                              size_t length,
                              const unsigned char *iv,
                              size_t iv_len,
                              const unsigned char *add,
                              size_t add_len,
                              const unsigned char *input,
                              unsigned char *output,
                              size_t tag_len,
                              unsigned char *tag);

psa_status_t nvt_psa_gcm_setup(nvt_aead_operation_t *operation,
                               const psa_key_attributes_t *attributes,
                               const uint8_t *key,
                               size_t key_length,
                               psa_algorithm_t alg,
                               uint8_t is_encrypt);

psa_status_t nvt_psa_gcm_encrypt(const psa_key_attributes_t *attributes,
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

psa_status_t nvt_psa_gcm_decrypt(const psa_key_attributes_t *attributes,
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

psa_status_t nvt_psa_gcm_set_nonce(nvt_aead_operation_t *operation,
                                   const uint8_t *nonce,
                                   size_t nonce_length);

psa_status_t nvt_psa_gcm_set_lengths(nvt_aead_operation_t *operation,
                                     size_t additional_data_length,
                                     size_t plaintext_length);

psa_status_t nvt_psa_gcm_verify(nvt_aead_operation_t *operation,
                                uint8_t *plaintext,
                                size_t plaintext_size,
                                size_t *plaintext_length,
                                const uint8_t *tag,
                                size_t tag_length);

psa_status_t nvt_psa_gcm_abort(nvt_aead_operation_t *operation);

#ifdef __cplusplus
}
#endif
/// @endcond HIDDEN_SYMBOLS
#endif /* NVT_PSA_GCM_H*/
