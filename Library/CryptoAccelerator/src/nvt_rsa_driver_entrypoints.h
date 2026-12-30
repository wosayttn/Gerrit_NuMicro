/**************************************************************************//**
 * @file     nvt_rsa_driver_entrypoints.h
 * @version  V1.00
 * @brief    NVT RSA driver entrypoints header file
 * @details  PSA transparent-driver entry points for Nuvoton RSA operations. The
 *           CRPT RSA engine handles PKCS#1 v1.5/PSS sign and verify, and OAEP
 *           encrypt/decrypt, with SHA-1/224/256/384/512, for
 *           1024/2048/3072/4096-bit keys. Unsupported algorithms and key sizes
 *           fall back to software.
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

#ifndef TF_PSA_CRYPTO_NVT_RSA_DRIVER_ENTRYPOINTS_H
#define TF_PSA_CRYPTO_NVT_RSA_DRIVER_ENTRYPOINTS_H

#include <psa/crypto.h>
#include <stddef.h>
#include <stdint.h>

/// @cond HIDDEN_SYMBOLS

psa_status_t nvt_rsa_driver_init(void);
void nvt_rsa_driver_free(void);

psa_status_t nvt_rsa_transparent_sign_hash(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *hash, size_t hash_length,
    uint8_t *signature, size_t signature_size, size_t *signature_length);

psa_status_t nvt_rsa_transparent_verify_hash(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *hash, size_t hash_length,
    const uint8_t *signature, size_t signature_length);

/* salt is the OAEP label. */
psa_status_t nvt_rsa_transparent_asymmetric_encrypt(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *input, size_t input_length,
    const uint8_t *salt, size_t salt_length,
    uint8_t *output, size_t output_size, size_t *output_length);

psa_status_t nvt_rsa_transparent_asymmetric_decrypt(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *input, size_t input_length,
    const uint8_t *salt, size_t salt_length,
    uint8_t *output, size_t output_size, size_t *output_length);

/// @endcond HIDDEN_SYMBOLS

#endif /* TF_PSA_CRYPTO_NVT_RSA_DRIVER_ENTRYPOINTS_H */
