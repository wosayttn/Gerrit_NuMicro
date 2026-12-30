/**************************************************************************//**
 * @file     nvt_cipher_driver_entrypoints.c
 * @version  V1.00
 * @brief    NVT cipher driver entrypoints source file
 * @details  PSA transparent-driver entrypoints for AES cipher and CMAC.
 *           Multipart and one-shot cipher requests are dispatched to the NVT
 *           AES helper. Hardware cipher operations use the shared CRPT guard.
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

#include "nvt_cipher_driver_entrypoints.h"
#include "mbedtls/platform.h"
#include "mbedtls/private/crypto_builtin_primitives.h"
#include "tf_psa_crypto_common.h"
#include <psa/crypto.h>
#include "nvt_psa_aes.h"
#include "nvt_crpt.h"

#if defined(MBEDTLS_PSA_NVT_CIPHER_DRIVER_ENABLED)

/* -------------------------------------------------------
 * Lifecycle
 * ------------------------------------------------------- */

/**
 * @brief Initialize the NVT cipher driver.
 * @return PSA_SUCCESS.
 */
psa_status_t nvt_cipher_driver_init(void)
{
    PSA_DEBUG_LOG("nvt-cipher", "\r\n");
    return PSA_SUCCESS;
}

/** @brief Release resources owned by the NVT cipher driver. */
void nvt_cipher_driver_free(void)
{
    PSA_DEBUG_LOG("nvt-cipher", "\r\n");
}

/* -------------------------------------------------------
 * Internal helpers
 * ------------------------------------------------------- */

static int is_alg_supported(psa_algorithm_t alg)
{
    return ((alg == PSA_ALG_ECB_NO_PADDING) ||
            (alg == PSA_ALG_CBC_NO_PADDING) ||
            (alg == PSA_ALG_CBC_PKCS7) ||
            (alg == PSA_ALG_CTR) ||
            (alg == PSA_ALG_CCM_STAR_NO_TAG) ||
            (alg == PSA_ALG_OFB) ||
            (alg == PSA_ALG_CFB));
}

/* -------------------------------------------------------
 * Multipart interface
 * ------------------------------------------------------- */

/**
 * @brief Set up multipart AES encryption for a supported cipher mode.
 * @param operation   Operation context to initialize.
 * @param attributes  AES key attributes.
 * @param key         Raw AES key.
 * @param key_length  Key length in bytes.
 * @param alg         Supported AES cipher algorithm.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_cipher_transparent_cipher_encrypt_setup(
    nvt_cipher_operation_t *operation,
    const psa_key_attributes_t *attributes,
    const uint8_t *key, size_t key_length,
    psa_algorithm_t alg)
{
    PSA_DEBUG_LOG("nvt-cipher", "\r\n");

    if (!is_alg_supported(alg))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    return nvt_psa_aes_setup(operation, attributes, key, key_length, alg, 1u);
}

/**
 * @brief Set up multipart AES decryption for a supported cipher mode.
 * @param operation   Operation context to initialize.
 * @param attributes  AES key attributes.
 * @param key         Raw AES key.
 * @param key_length  Key length in bytes.
 * @param alg         Supported AES cipher algorithm.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_cipher_transparent_cipher_decrypt_setup(
    nvt_cipher_operation_t *operation,
    const psa_key_attributes_t *attributes,
    const uint8_t *key, size_t key_length,
    psa_algorithm_t alg)
{
    PSA_DEBUG_LOG("nvt-cipher", "\r\n");

    if (!is_alg_supported(alg))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    return nvt_psa_aes_setup(operation, attributes, key, key_length, alg, 0u);
}

/**
 * @brief Set the IV for an active multipart AES cipher operation.
 * @param operation  Active operation context.
 * @param iv         IV bytes.
 * @param iv_length  IV length in bytes.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_cipher_transparent_cipher_set_iv(
    nvt_cipher_operation_t *operation,
    const uint8_t *iv, size_t iv_length)
{
    PSA_DEBUG_LOG("nvt-cipher", "\r\n");
    return nvt_psa_aes_set_iv(operation, iv, iv_length);
}

/**
 * @brief Process one input chunk for an active multipart cipher operation.
 * @param operation      Active operation context.
 * @param input          Input data chunk.
 * @param input_length   Input length in bytes.
 * @param output         Output buffer.
 * @param output_size    Output buffer capacity in bytes.
 * @param output_length  Receives the number of bytes written.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_cipher_transparent_cipher_update(
    nvt_cipher_operation_t *operation,
    const uint8_t *input, size_t input_length,
    uint8_t *output, size_t output_size, size_t *output_length)
{
    PSA_DEBUG_LOG("nvt-cipher", "\r\n");
    psa_status_t status;

    if (operation == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = nvt_psa_aes_update(operation,
                                input,
                                input_length,
                                output,
                                output_size,
                                output_length);
    nvt_crpt_release();
    return status;
}

/**
 * @brief Finish an active multipart AES cipher operation.
 * @param operation      Active operation context.
 * @param output         Final output buffer, if required by the helper.
 * @param output_size    Output buffer capacity in bytes.
 * @param output_length  Receives the number of bytes written.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_cipher_transparent_cipher_finish(
    const nvt_cipher_operation_t *operation,
    uint8_t *output, size_t output_size, size_t *output_length)
{
    PSA_DEBUG_LOG("nvt-cipher", "\r\n");
    psa_status_t status;

    if (operation == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = nvt_psa_aes_finish(operation, output, output_size, output_length);
    nvt_crpt_release();
    return status;
}

/**
 * @brief Abort an active multipart AES cipher operation.
 * @param operation  Operation context to abort.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_cipher_transparent_cipher_abort(
    nvt_cipher_operation_t *operation)
{
    PSA_DEBUG_LOG("nvt-cipher", "\r\n");
    return nvt_psa_aes_abort(operation);
}

/* -------------------------------------------------------
 * Single-shot interface (composed from multipart)
 * ------------------------------------------------------- */

static psa_status_t cipher_encrypt_unlocked(
    const psa_key_attributes_t *attributes,
    const uint8_t *key, size_t key_length,
    psa_algorithm_t alg,
    const uint8_t *iv, size_t iv_length,
    const uint8_t *input, size_t input_length,
    uint8_t *output, size_t output_size, size_t *output_length)
{
    PSA_DEBUG_LOG("nvt-cipher", "\r\n");
    nvt_psa_aes_operation_t operation;
    psa_status_t status;
    size_t update_length = 0u;
    size_t finish_length = 0u;

    if (!is_alg_supported(alg))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    status = nvt_psa_aes_setup(&operation, attributes, key, key_length, alg, 1u);

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    if (alg != PSA_ALG_ECB_NO_PADDING)
    {
        status = nvt_psa_aes_set_iv(&operation, iv, iv_length);

        if (status != PSA_SUCCESS)
        {
            (void) nvt_psa_aes_abort(&operation);
            return status;
        }
    }

    status = nvt_psa_aes_update(&operation,
                                input,
                                input_length,
                                output,
                                output_size,
                                &update_length);

    if (status != PSA_SUCCESS)
    {
        (void) nvt_psa_aes_abort(&operation);
        return status;
    }

    status = nvt_psa_aes_finish(&operation,
                                &output[update_length],
                                output_size - update_length,
                                &finish_length);

    if (status == PSA_SUCCESS)
    {
        *output_length = update_length + finish_length;
    }

    (void) nvt_psa_aes_abort(&operation);
    return status;
}

static psa_status_t cipher_decrypt_unlocked(
    const psa_key_attributes_t *attributes,
    const uint8_t *key, size_t key_length,
    psa_algorithm_t alg,
    const uint8_t *input, size_t input_length,
    uint8_t *output, size_t output_size, size_t *output_length)
{
    PSA_DEBUG_LOG("nvt-cipher", "\r\n");
    nvt_psa_aes_operation_t operation;
    psa_status_t status;
    size_t update_length = 0u;
    size_t finish_length = 0u;
    const uint8_t *ciphertext = input;
    size_t ciphertext_length = input_length;

    if (!is_alg_supported(alg))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    status = nvt_psa_aes_setup(&operation, attributes, key, key_length, alg, 0u);

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    if (alg != PSA_ALG_ECB_NO_PADDING)
    {
        const size_t iv_size = (alg == PSA_ALG_CCM_STAR_NO_TAG) ?
                               NVT_PSA_AES_CCM_STAR_NONCE_SIZE : NVT_PSA_AES_BLOCK_SIZE;

        if ((input == NULL) || (input_length < iv_size))
        {
            (void) nvt_psa_aes_abort(&operation);
            return PSA_ERROR_INVALID_ARGUMENT;
        }

        status = nvt_psa_aes_set_iv(&operation, input, iv_size);

        if (status != PSA_SUCCESS)
        {
            (void) nvt_psa_aes_abort(&operation);
            return status;
        }

        ciphertext = &input[iv_size];
        ciphertext_length = input_length - iv_size;
    }

    status = nvt_psa_aes_update(&operation,
                                ciphertext,
                                ciphertext_length,
                                output,
                                output_size,
                                &update_length);

    if (status != PSA_SUCCESS)
    {
        (void) nvt_psa_aes_abort(&operation);
        return status;
    }

    status = nvt_psa_aes_finish(&operation,
                                &output[update_length],
                                output_size - update_length,
                                &finish_length);

    if (status == PSA_SUCCESS)
    {
        *output_length = update_length + finish_length;
    }

    (void) nvt_psa_aes_abort(&operation);
    return status;
}

/**
 * @brief Encrypt data in one call using a supported AES cipher mode.
 * @param attributes     AES key attributes.
 * @param key            Raw AES key.
 * @param key_length     Key length in bytes.
 * @param alg            Supported AES cipher algorithm.
 * @param iv             IV bytes and length, when required by the algorithm.
 * @param iv_length      IV length in bytes.
 * @param input          Input data.
 * @param input_length   Input length in bytes.
 * @param output         Output buffer.
 * @param output_size    Output buffer capacity in bytes.
 * @param output_length  Receives the number of bytes written.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_cipher_transparent_cipher_encrypt(
    const psa_key_attributes_t *attributes,
    const uint8_t *key, size_t key_length,
    psa_algorithm_t alg,
    const uint8_t *iv, size_t iv_length,
    const uint8_t *input, size_t input_length,
    uint8_t *output, size_t output_size, size_t *output_length)
{
    psa_status_t status;

    if (!is_alg_supported(alg))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = cipher_encrypt_unlocked(attributes, key, key_length, alg, iv, iv_length,
                                     input, input_length, output, output_size, output_length);
    nvt_crpt_release();
    return status;
}

/**
 * @brief Compute an AES-CMAC value through the NVT AES helper.
 * @param attributes       Key attributes.
 * @param key_buffer       Raw key representation.
 * @param key_buffer_size  Key buffer size in bytes.
 * @param alg              MAC algorithm.
 * @param input            Message to authenticate.
 * @param input_length     Message length in bytes.
 * @param mac              Output MAC buffer.
 * @param mac_size         MAC buffer capacity in bytes.
 * @param mac_length       Receives the number of bytes written.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_cipher_transparent_mac_compute(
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
    return nvt_psa_cmac_compute(attributes, key_buffer, key_buffer_size,
                                alg, input, input_length,
                                mac, mac_size, mac_length);
}

/**
 * @brief Decrypt data in one call using a supported AES cipher mode.
 * @param attributes     AES key attributes.
 * @param key            Raw AES key.
 * @param key_length     Key length in bytes.
 * @param alg            Supported AES cipher algorithm.
 * @param input          Input ciphertext with an IV prefix for non-ECB modes.
 * @param input_length   Input length in bytes.
 * @param output         Output plaintext buffer.
 * @param output_size    Output buffer capacity in bytes.
 * @param output_length  Receives the number of bytes written.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_cipher_transparent_cipher_decrypt(
    const psa_key_attributes_t *attributes,
    const uint8_t *key, size_t key_length,
    psa_algorithm_t alg,
    const uint8_t *input, size_t input_length,
    uint8_t *output, size_t output_size, size_t *output_length)
{
    psa_status_t status;

    if (!is_alg_supported(alg))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = cipher_decrypt_unlocked(attributes, key, key_length, alg,
                                     input, input_length, output, output_size, output_length);
    nvt_crpt_release();
    return status;
}

#endif /* MBEDTLS_PSA_NVT_CIPHER_DRIVER_ENABLED */
