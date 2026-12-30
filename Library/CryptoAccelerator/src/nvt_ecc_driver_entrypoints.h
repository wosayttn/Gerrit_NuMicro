/**************************************************************************//**
 * @file     nvt_ecc_driver_entrypoints.h
 * @version  V1.00
 * @brief    NVT ECC driver entrypoints header file
 * @details  PSA transparent-driver entry points for Nuvoton ECC operations.
 *           Thin adapters wrap native operations in nvt_psa_ecc.c using the PSA
 *           transparent-driver calling convention: key attributes,
 *           exported-key-format buffers, and PSA algorithms. The driver is
 *           registered when MBEDTLS_PSA_NVT_ECC_DRIVER_ENABLED is defined.
 *
 *           PSA sign, verify, key-agreement, key-generation, and public-key
 *           export requests reach these entry points and fall back to software
 *           when an operation returns PSA_ERROR_NOT_SUPPORTED.
 *
 *           Curves are selected from PSA key attributes. Supported curve
 *           families and hardware limitations are described in nvt_psa_ecc.h;
 *           Curve25519 supports X25519 key agreement and public-key export
 *           only, and SM2 is not handled by this driver.
 *
 *           Private keys use an n_bytes big-endian scalar. Public keys use the
 *           PSA SEC1 uncompressed representation: 0x04 || X(n_bytes) ||
 *           Y(n_bytes).
 *
 *           Hardware ECC operations require the IRQ path. psa_crypto_init()
 *           calls nvt_ecc_driver_init(); the application's CRPT_IRQHandler()
 *           must call nvt_crpt_irq_handler(). Peer-point validation for key
 *           agreement is limited to curves supported by mbedTLS; use
 *           nvt_ecdh_key_agreement() for hardware-only curves.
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

#ifndef TF_PSA_CRYPTO_NVT_ECC_DRIVER_ENTRYPOINTS_H
#define TF_PSA_CRYPTO_NVT_ECC_DRIVER_ENTRYPOINTS_H

#include <psa/crypto.h>
#include <stddef.h>
#include <stdint.h>

/// @cond HIDDEN_SYMBOLS

/* Enables the ECC interrupt (NVIC + CRPT). Called by psa_crypto_init(). */
psa_status_t nvt_ecc_driver_init(void);

/* Disables the ECC interrupt. */
void nvt_ecc_driver_free(void);

/* Superseded by nvt_crpt_irq_handler(), which also services SHA. */
void nvt_ecc_driver_isr(void);

psa_status_t nvt_ecc_transparent_sign_hash(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *hash, size_t hash_length,
    uint8_t *signature, size_t signature_size, size_t *signature_length);

psa_status_t nvt_ecc_transparent_verify_hash(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *hash, size_t hash_length,
    const uint8_t *signature, size_t signature_length);

psa_status_t nvt_ecc_transparent_key_agreement(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *peer_key, size_t peer_key_length,
    uint8_t *shared_secret, size_t shared_secret_size, size_t *shared_secret_length);

/*
 * Generate a fresh keypair for the curve named by `attributes` (PSA_KEY_TYPE_ECC_GET_FAMILY +
 * key bits, same mapping as the other nvt_ecc_transparent_* functions). key_buffer receives the
 * private scalar (n_bytes); pubkey_buffer receives 0x04 || X(n_bytes) || Y(n_bytes) (SEC1
 * uncompressed point, PSA's standard public-key export format).
 */
psa_status_t nvt_ecc_transparent_generate_key_pair(
    const psa_key_attributes_t *attributes,
    uint8_t *key_buffer, size_t key_buffer_size, size_t *key_buffer_length,
    uint8_t *pubkey_buffer, size_t pubkey_buffer_size, size_t *pubkey_buffer_length);

/* PSA generate_key entry point: key_buffer receives the private scalar only. */
psa_status_t nvt_ecc_transparent_generate_key(
    const psa_key_attributes_t *attributes,
    uint8_t *key_buffer, size_t key_buffer_size, size_t *key_buffer_length);

/* PSA export_public_key entry point for ECC key pairs (0x04 || X || Y). */
psa_status_t nvt_ecc_transparent_export_public_key(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    uint8_t *data, size_t data_size, size_t *data_length);

/// @endcond HIDDEN_SYMBOLS

#endif /* TF_PSA_CRYPTO_NVT_ECC_DRIVER_ENTRYPOINTS_H */
