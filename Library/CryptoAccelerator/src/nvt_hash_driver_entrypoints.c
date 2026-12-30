/**************************************************************************//**
 * @file     nvt_hash_driver_entrypoints.c
 * @version  V1.00
 * @brief    NVT hash driver entrypoints source file
 * @details  PSA transparent-driver entrypoints for NVT hash and MAC operations.
 *           Hash and MAC requests are dispatched to the NVT SHA/HMAC helpers.
 *           Operations requiring the shared crypto engine acquire the CRPT
 *           guard around processing.
 *
 * @copyright SPDX-License-Identifier: Apache-2.0 OR GPL-2.0-or-later
 * @copyright Copyright The Mbed TLS Contributors
 * @copyright Copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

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

#include "nvt_hash_driver_entrypoints.h"
#include "mbedtls/platform.h"
#include "mbedtls/private/crypto_builtin_primitives.h"
#include "tf_psa_crypto_common.h"
#include <psa/crypto.h>
#include "nvt_psa_sha.h"
#include "nvt_crpt.h"
#include "NuMicro.h"

#if defined(MBEDTLS_PSA_NVT_HASH_DRIVER_ENABLED)

/**
 * @brief Enable the NVT SHA interrupt and its NVIC line.
 * @return PSA_SUCCESS.
 */
psa_status_t nvt_hash_driver_init(void)
{
    PSA_DEBUG_LOG("nvt-hash",
                  "\r\n");
    SHA_ENABLE_INT(CRPT);
    NVIC_EnableIRQ(CRPT_IRQn);
    return PSA_SUCCESS;
}

/** @brief Release resources owned by the NVT hash driver. */
void nvt_hash_driver_free(void)
{
    PSA_DEBUG_LOG("nvt-hash",
                  "\r\n");
}

/**
 * @brief Compute a hash in one call through the NVT SHA helper.
 * @param alg           PSA hash algorithm.
 * @param input         Data to hash.
 * @param input_length  Input length in bytes.
 * @param hash          Output hash buffer.
 * @param hash_size     Hash buffer capacity in bytes.
 * @param hash_length   Receives the hash length.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_hash_transparent_hash_compute(
    psa_algorithm_t alg,
    const uint8_t *input,
    size_t input_length,
    uint8_t *hash,
    size_t hash_size,
    size_t *hash_length)
{
    psa_status_t status;

    PSA_DEBUG_LOG("nvt-hash",
                  "\r\n");
    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = nvt_psa_sha_compute(alg,
                                 input,
                                 input_length,
                                 hash,
                                 hash_size,
                                 hash_length);
    nvt_crpt_release();
    return status;
}

/**
 * @brief Compute a keyed MAC through the NVT HMAC helper.
 * @param attributes       PSA key attributes.
 * @param key_buffer       Key representation.
 * @param key_buffer_size  Key buffer size in bytes.
 * @param alg              PSA MAC algorithm.
 * @param input            Message to authenticate.
 * @param input_length     Message length in bytes.
 * @param mac              Output MAC buffer.
 * @param mac_size         MAC buffer capacity in bytes.
 * @param mac_length       Receives the MAC length.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_hash_transparent_mac_compute(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer,
    size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *input,
    size_t input_length,
    uint8_t *mac,
    size_t mac_size,
    size_t *mac_length)
{
    return nvt_psa_hmac_compute(attributes, key_buffer, key_buffer_size,
                                alg, input, input_length,
                                mac, mac_size, mac_length);
}

/**
 * @brief Initialize a multipart hash operation.
 * @param operation  Hash operation context.
 * @param alg        PSA hash algorithm.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_hash_transparent_hash_setup(
    nvt_hash_operation_t *operation,
    psa_algorithm_t alg)
{
    PSA_DEBUG_LOG("nvt-hash",
                  "\r\n");
    return nvt_psa_sha_starts(operation, alg);
}

/**
 * @brief Copy the state of a multipart hash operation.
 * @param source_operation  Source operation context.
 * @param target_operation  Destination operation context.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_hash_transparent_hash_clone(
    const nvt_hash_operation_t *source_operation,
    nvt_hash_operation_t *target_operation)
{
    PSA_DEBUG_LOG("nvt-hash",
                  "\r\n");
    return nvt_psa_sha_clone(source_operation, target_operation);
}

/**
 * @brief Add a data chunk to a multipart hash operation.
 * @param operation     Active hash operation context.
 * @param input         Input data chunk.
 * @param input_length  Input length in bytes.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_hash_transparent_hash_update(
    nvt_hash_operation_t *operation,
    const uint8_t *input,
    size_t input_length)
{
    psa_status_t status;

    PSA_DEBUG_LOG("nvt-hash",
                  "\r\n");
    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = nvt_psa_sha_update(operation, input, input_length);
    nvt_crpt_release();
    return status;
}

/**
 * @brief Finish a multipart hash operation and return its digest.
 * @param operation    Active hash operation context.
 * @param hash         Output digest buffer.
 * @param hash_size    Digest buffer capacity in bytes.
 * @param hash_length  Receives the digest length.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_hash_transparent_hash_finish(
    nvt_hash_operation_t *operation,
    uint8_t *hash,
    size_t hash_size,
    size_t *hash_length)
{
    psa_status_t status;

    PSA_DEBUG_LOG("nvt-hash",
                  "\r\n");
    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = nvt_psa_sha_finish(operation, hash, hash_size, hash_length);
    nvt_crpt_release();
    return status;
}

/**
 * @brief Abort and clear a multipart hash operation.
 * @param operation  Operation context to abort.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_hash_transparent_hash_abort(
    nvt_hash_operation_t *operation)
{
    PSA_DEBUG_LOG("nvt-hash",
                  "\r\n");
    return nvt_psa_sha_free(operation);
}

#endif /* MBEDTLS_PSA_NVT_HASH_DRIVER_ENABLED */
