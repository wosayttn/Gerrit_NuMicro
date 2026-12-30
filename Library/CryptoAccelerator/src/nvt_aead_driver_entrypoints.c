/**************************************************************************//**
 * @file     nvt_aead_driver_entrypoints.c
 * @version  V1.00
 * @brief    NVT AEAD driver entrypoints source file
 * @details  PSA transparent-driver entrypoints for AES-CCM and AES-GCM.
 *           One-shot operations acquire the shared CRPT guard for the complete
 *           operation. Multipart calls dispatch to the CCM or GCM
 *           implementation selected by the operation algorithm.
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

#include "nvt_aead_driver_entrypoints.h"
#include "mbedtls/platform.h"
#include "mbedtls/platform_util.h"
#include "mbedtls/private/crypto_builtin_primitives.h"
#include "tf_psa_crypto_common.h"
#include <psa/crypto.h>
#include "nvt_psa_ccm.h"
#include "nvt_psa_gcm.h"
#include "nvt_crpt.h"

#if defined(MBEDTLS_PSA_NVT_AEAD_DRIVER_ENABLED)

/**
 * @brief Initialize the NVT AEAD driver.
 * @return PSA_SUCCESS.
 */
psa_status_t nvt_aead_driver_init(void)
{
    PSA_DEBUG_LOG("nvt-aead", "\r\n");
    return PSA_SUCCESS;
}

/** @brief Release resources owned by the NVT AEAD driver. */
void nvt_aead_driver_free(void)
{
    PSA_DEBUG_LOG("nvt-aead", "\r\n");
}

static psa_algorithm_t nvt_aead_base_algorithm(psa_algorithm_t alg)
{
    return alg & ~(PSA_ALG_AEAD_TAG_LENGTH_MASK |
                   PSA_ALG_AEAD_AT_LEAST_THIS_LENGTH_FLAG);
}

static psa_algorithm_t nvt_aead_get_tag_length(psa_algorithm_t alg)
{
    return ((alg & PSA_ALG_AEAD_TAG_LENGTH_MASK) >>
            (uint32_t) PSA_AEAD_TAG_LENGTH_OFFSET);
}

static int nvt_aead_is_ccm(psa_algorithm_t alg)
{
    return nvt_aead_base_algorithm(alg) ==
           nvt_aead_base_algorithm(PSA_ALG_CCM);
}

static int nvt_aead_is_gcm(psa_algorithm_t alg)
{
    return nvt_aead_base_algorithm(alg) ==
           nvt_aead_base_algorithm(PSA_ALG_GCM);
}

static int nvt_aead_is_alg_supported(psa_algorithm_t alg)
{
    PSA_DEBUG_LOG("nvt-aead", "\r\n");
    return nvt_aead_is_ccm(alg) || nvt_aead_is_gcm(alg);
}

static psa_status_t nvt_aead_encrypt_locked(const psa_key_attributes_t *attributes,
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
                                            size_t *ciphertext_length)
{
    PSA_DEBUG_LOG("nvt-aead", "\r\n");

    if (!nvt_aead_is_alg_supported(alg))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (nvt_aead_is_gcm(alg))
    {
        return nvt_psa_gcm_encrypt(attributes,
                                   key,
                                   key_length,
                                   alg,
                                   nonce,
                                   nonce_length,
                                   additional_data,
                                   additional_data_length,
                                   plaintext,
                                   plaintext_length,
                                   ciphertext,
                                   ciphertext_size,
                                   ciphertext_length);
    }

    return nvt_psa_ccm_encrypt(attributes,
                               key,
                               key_length,
                               alg,
                               nonce,
                               nonce_length,
                               additional_data,
                               additional_data_length,
                               plaintext,
                               plaintext_length,
                               ciphertext,
                               ciphertext_size,
                               ciphertext_length);
}

static psa_status_t nvt_aead_decrypt_locked(const psa_key_attributes_t *attributes,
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
                                            size_t *plaintext_length)
{
    PSA_DEBUG_LOG("nvt-aead", "\r\n");

    if (!nvt_aead_is_alg_supported(alg))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (nvt_aead_is_gcm(alg))
    {
        return nvt_psa_gcm_decrypt(attributes,
                                   key,
                                   key_length,
                                   alg,
                                   nonce,
                                   nonce_length,
                                   additional_data,
                                   additional_data_length,
                                   ciphertext,
                                   ciphertext_length,
                                   plaintext,
                                   plaintext_size,
                                   plaintext_length);
    }

    return nvt_psa_ccm_decrypt(attributes,
                               key,
                               key_length,
                               alg,
                               nonce,
                               nonce_length,
                               additional_data,
                               additional_data_length,
                               ciphertext,
                               ciphertext_length,
                               plaintext,
                               plaintext_size,
                               plaintext_length);
}

static psa_status_t nvt_aead_validate(const psa_key_attributes_t *attributes,
                                      const uint8_t *key, size_t key_length,
                                      psa_algorithm_t alg,
                                      const uint8_t *nonce, size_t nonce_length,
                                      const uint8_t *additional_data,
                                      size_t additional_data_length,
                                      size_t payload_length)
{
    size_t key_bits;
    psa_algorithm_t tag_length;

    if ((attributes == NULL) || (key == NULL) || (nonce == NULL) ||
            ((additional_data == NULL) && (additional_data_length != 0U)))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if ((!nvt_aead_is_alg_supported(alg)) ||
            (psa_get_key_type(attributes) != PSA_KEY_TYPE_AES))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    key_bits = psa_get_key_bits(attributes);

    if (((key_bits != 128U) && (key_bits != 192U) && (key_bits != 256U)) ||
            (key_length != (key_bits / 8U)))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    tag_length = nvt_aead_get_tag_length(alg);

    if (nvt_aead_is_ccm(alg))
    {
        size_t aad_blocks = 0U;
        size_t length_field_bytes;

        if ((nonce_length < 7U) || (nonce_length > 13U) ||
                (tag_length < 4U) || (tag_length > 16U) ||
                ((tag_length & 1U) != 0U))
        {
            return PSA_ERROR_INVALID_ARGUMENT;
        }

        if (additional_data_length > ((size_t) MAX_CCM_BUF - 2U))
        {
            return PSA_ERROR_NOT_SUPPORTED;
        }

        if (additional_data_length > 0U)
        {
            aad_blocks = (additional_data_length + 2U + 15U) / 16U;
        }

        /* B0 and the AAD, and the payload, must each fit the staging buffer; the engine cannot resume a
         * cascade after a payload round, so there is no more than one round for the payload. */
        if ((1U + aad_blocks) > ((size_t) MAX_CCM_BUF / 16U) ||
                (payload_length > (size_t) MAX_CCM_BUF))
        {
            return PSA_ERROR_NOT_SUPPORTED;
        }

        /* A payload too long for the nonce's length field is rejected by the builtin with its own error. */
        length_field_bytes = 15U - nonce_length;

        if ((length_field_bytes < sizeof(size_t)) &&
                ((payload_length >> (8U * length_field_bytes)) != 0U))
        {
            return PSA_ERROR_NOT_SUPPORTED;
        }
    }
    else
    {
        if ((nonce_length == 0U) ||
                ((tag_length != 4U) && (tag_length != 8U) &&
                 ((tag_length < 12U) || (tag_length > 16U))))
        {
            return PSA_ERROR_INVALID_ARGUMENT;
        }

        /* Payloads beyond the staging buffer run in DMA cascade blocks; only the AAD must fit. */
        if ((nonce_length != 12U) ||
                (additional_data_length > (size_t) MAX_GCM_BUF))
        {
            return PSA_ERROR_NOT_SUPPORTED;
        }
    }

    return PSA_SUCCESS;
}

/**
 * @brief Encrypt a message with the supported NVT AEAD implementation.
 * @param attributes              AES key attributes.
 * @param key                     Raw AES key and its length.
 * @param key_length              Key length in bytes.
 * @param alg                     CCM or GCM algorithm, including tag length.
 * @param nonce                   Nonce and its length.
 * @param nonce_length            Nonce length in bytes.
 * @param additional_data         Additional authenticated data; may be NULL when empty.
 * @param additional_data_length  Additional data length in bytes.
 * @param plaintext               Input message; may be NULL when empty.
 * @param plaintext_length        Input message length in bytes.
 * @param ciphertext              Output buffer for ciphertext followed by the tag.
 * @param ciphertext_size         Capacity of \p ciphertext in bytes.
 * @param ciphertext_length       Receives the number of bytes written.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 *
 * @static_deviation
 * <b>Rule:</b>          MISRA C:2012 Rule 17.3<br>
 * <b>Justification:</b> The canonical platform_util.h is included. The
 *                       --force configuration MBEDTLS_TEST_DEFINES_ZEROIZE
 *                       intentionally omits this function prototype.
 */
psa_status_t nvt_aead_transparent_encrypt(const psa_key_attributes_t *attributes,
                                          const uint8_t *key, size_t key_length,
                                          psa_algorithm_t alg,
                                          const uint8_t *nonce, size_t nonce_length,
                                          const uint8_t *additional_data,
                                          size_t additional_data_length,
                                          const uint8_t *plaintext, size_t plaintext_length,
                                          uint8_t *ciphertext, size_t ciphertext_size,
                                          size_t *ciphertext_length)
{
    static const uint8_t empty_input = 0;
    psa_status_t status;
    psa_algorithm_t tag_length;

    if (ciphertext_length == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    *ciphertext_length = 0U;

    if ((ciphertext == NULL) ||
            ((plaintext == NULL) && (plaintext_length != 0U)))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    status = nvt_aead_validate(attributes, key, key_length, alg, nonce, nonce_length,
                               additional_data, additional_data_length, plaintext_length);

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    tag_length = nvt_aead_get_tag_length(alg);

    if ((plaintext_length > ciphertext_size) ||
            (tag_length > (ciphertext_size - plaintext_length)))
    {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = nvt_aead_encrypt_locked(attributes, key, key_length, alg, nonce, nonce_length,
                                     ((additional_data != NULL) ? additional_data : &empty_input),
                                     additional_data_length,
                                     ((plaintext != NULL) ? plaintext : &empty_input), plaintext_length,
                                     ciphertext, ciphertext_size, ciphertext_length);
    nvt_crpt_release();

    if (status != PSA_SUCCESS)
    {
        /* cppcheck-suppress misra-c2012-17.3 */
        mbedtls_platform_zeroize(ciphertext, plaintext_length + tag_length);
        *ciphertext_length = 0U;
    }

    return status;
}

/**
 * @brief Authenticate and decrypt a CCM or GCM message.
 * @param attributes              AES key attributes.
 * @param key                     Raw AES key and its length.
 * @param key_length              Key length in bytes.
 * @param alg                     CCM or GCM algorithm, including tag length.
 * @param nonce                   Nonce and its length.
 * @param nonce_length            Nonce length in bytes.
 * @param additional_data         Additional authenticated data; may be NULL when empty.
 * @param additional_data_length  Additional data length in bytes.
 * @param ciphertext              Input ciphertext followed by the authentication tag.
 * @param ciphertext_length       Ciphertext and tag length in bytes.
 * @param plaintext               Output buffer for the authenticated plaintext.
 * @param plaintext_size          Capacity of \p plaintext in bytes.
 * @param plaintext_length        Receives the plaintext length on success.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 *
 * @static_deviation
 * <b>Rule:</b>          MISRA C:2012 Rule 17.3<br>
 * <b>Justification:</b> The canonical platform_util.h is included. The
 *                       --force configuration MBEDTLS_TEST_DEFINES_ZEROIZE
 *                       intentionally omits this function prototype.
 */
psa_status_t nvt_aead_transparent_decrypt(const psa_key_attributes_t *attributes,
                                          const uint8_t *key, size_t key_length,
                                          psa_algorithm_t alg,
                                          const uint8_t *nonce, size_t nonce_length,
                                          const uint8_t *additional_data,
                                          size_t additional_data_length,
                                          const uint8_t *ciphertext, size_t ciphertext_length,
                                          uint8_t *plaintext, size_t plaintext_size,
                                          size_t *plaintext_length)
{
    static const uint8_t empty_input = 0;
    uint8_t empty_output = 0;
    psa_status_t status;
    psa_algorithm_t tag_length;
    size_t payload_length;

    if (plaintext_length == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    *plaintext_length = 0U;

    if (ciphertext == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (!nvt_aead_is_alg_supported(alg))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    tag_length = nvt_aead_get_tag_length(alg);

    if (ciphertext_length < tag_length)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    payload_length = ciphertext_length - tag_length;

    if ((plaintext == NULL) && (payload_length != 0U))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    status = nvt_aead_validate(attributes, key, key_length, alg, nonce, nonce_length,
                               additional_data, additional_data_length, payload_length);

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    if (payload_length > plaintext_size)
    {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = nvt_aead_decrypt_locked(attributes, key, key_length, alg, nonce, nonce_length,
                                     ((additional_data != NULL) ? additional_data : &empty_input),
                                     additional_data_length, ciphertext, ciphertext_length,
                                     ((plaintext != NULL) ? plaintext : &empty_output),
                                     plaintext_size, plaintext_length);
    nvt_crpt_release();

    if (status != PSA_SUCCESS)
    {
        if (payload_length != 0U)
        {
            /* cppcheck-suppress misra-c2012-17.3 */
            mbedtls_platform_zeroize(plaintext, payload_length);
        }

        *plaintext_length = 0U;
    }

    return status;
}

/**
 * @brief Initialize a multipart AEAD encryption operation.
 * @param operation   Operation context to initialize.
 * @param attributes  AES key attributes.
 * @param key         Raw AES key.
 * @param key_length  Key length in bytes.
 * @param alg         CCM or GCM algorithm, including tag length.
 * @return PSA_SUCCESS on success, PSA_ERROR_NOT_SUPPORTED for an unsupported algorithm,
 *         or another PSA error status.
 */
psa_status_t nvt_aead_transparent_encrypt_setup(nvt_aead_operation_t *operation,
                                                const psa_key_attributes_t *attributes,
                                                const uint8_t *key,
                                                size_t key_length,
                                                psa_algorithm_t alg)
{
    PSA_DEBUG_LOG("nvt-aead", "\r\n");

    if (!nvt_aead_is_alg_supported(alg))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (nvt_aead_is_gcm(alg))
    {
        return nvt_psa_gcm_setup(operation, attributes, key, key_length, alg, 1u);
    }

    return nvt_psa_ccm_setup(operation, attributes, key, key_length, alg, 1u);
}

/**
 * @brief Initialize a multipart AEAD decryption operation.
 * @param operation   Operation context to initialize.
 * @param attributes  AES key attributes.
 * @param key         Raw AES key.
 * @param key_length  Key length in bytes.
 * @param alg         CCM or GCM algorithm, including tag length.
 * @return PSA_SUCCESS on success, PSA_ERROR_NOT_SUPPORTED for an unsupported algorithm,
 *         or another PSA error status.
 */
psa_status_t nvt_aead_transparent_decrypt_setup(nvt_aead_operation_t *operation,
                                                const psa_key_attributes_t *attributes,
                                                const uint8_t *key,
                                                size_t key_length,
                                                psa_algorithm_t alg)
{
    PSA_DEBUG_LOG("nvt-aead", "\r\n");

    if (!nvt_aead_is_alg_supported(alg))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (nvt_aead_is_gcm(alg))
    {
        return nvt_psa_gcm_setup(operation, attributes, key, key_length, alg, 0u);
    }

    return nvt_psa_ccm_setup(operation, attributes, key, key_length, alg, 0u);
}

/**
 * @brief Set the nonce for an initialized multipart operation.
 * @param operation     Active operation context.
 * @param nonce         Nonce bytes.
 * @param nonce_length  Nonce length in bytes.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_aead_transparent_set_nonce(nvt_aead_operation_t *operation,
                                            const uint8_t *nonce,
                                            size_t nonce_length)
{
    PSA_DEBUG_LOG("nvt-aead", "\r\n");

    if (operation == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (nvt_aead_is_gcm(operation->alg))
    {
        return nvt_psa_gcm_set_nonce(operation, nonce, nonce_length);
    }

    return nvt_psa_ccm_set_nonce(operation, nonce, nonce_length);
}

/**
 * @brief Declare the expected AAD and payload lengths for multipart processing.
 * @param operation               Active operation context.
 * @param additional_data_length  Total AAD length in bytes.
 * @param plaintext_length        Total payload length in bytes.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_aead_transparent_set_lengths(nvt_aead_operation_t *operation,
                                              size_t additional_data_length,
                                              size_t plaintext_length)
{
    PSA_DEBUG_LOG("nvt-aead", "\r\n");

    if (operation == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (nvt_aead_is_gcm(operation->alg))
    {
        return nvt_psa_gcm_set_lengths(operation, additional_data_length, plaintext_length);
    }

    return nvt_psa_ccm_set_lengths(operation, additional_data_length,
                                   plaintext_length);
}

/**
 * @brief Supply a chunk of additional authenticated data.
 * @param operation     Active operation context.
 * @param input         AAD chunk; may be NULL when the chunk is empty.
 * @param input_length  AAD chunk length in bytes.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_aead_transparent_update_ad(nvt_aead_operation_t *operation,
                                            const uint8_t *input,
                                            size_t input_length)
{
    PSA_DEBUG_LOG("nvt-aead", "\r\n");

    if (operation == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (nvt_aead_is_gcm(operation->alg))
    {
        return nvt_psa_gcm_update_ad(operation, input, input_length);
    }

    return nvt_psa_ccm_update_ad(operation, input, input_length);
}

/**
 * @brief Process a chunk of plaintext or ciphertext in a multipart operation.
 * @param operation      Active operation context.
 * @param input          Input data chunk.
 * @param input_length   Input chunk length in bytes.
 * @param output         Output data buffer.
 * @param output_size    Capacity of \p output in bytes.
 * @param output_length  Receives the number of bytes written.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_aead_transparent_update(nvt_aead_operation_t *operation,
                                         const uint8_t *input,
                                         size_t input_length,
                                         uint8_t *output,
                                         size_t output_size,
                                         size_t *output_length)
{
    PSA_DEBUG_LOG("nvt-aead", "\r\n");

    if (operation == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (nvt_aead_is_gcm(operation->alg))
    {
        return nvt_psa_gcm_update(operation,
                                  input,
                                  input_length,
                                  output,
                                  output_size,
                                  output_length);
    }

    return nvt_psa_ccm_update(operation,
                              input,
                              input_length,
                              output,
                              output_size,
                              output_length);
}

/**
 * @brief Finish multipart encryption and produce any final ciphertext and tag.
 * @param operation          Active encryption context.
 * @param ciphertext         Buffer for final ciphertext bytes, if any.
 * @param ciphertext_size    Capacity of \p ciphertext in bytes.
 * @param ciphertext_length  Receives the final ciphertext length.
 * @param tag                Buffer for the generated authentication tag.
 * @param tag_size           Capacity of \p tag in bytes.
 * @param tag_length         Receives the tag length.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_aead_transparent_finish(nvt_aead_operation_t *operation,
                                         uint8_t *ciphertext,
                                         size_t ciphertext_size,
                                         size_t *ciphertext_length,
                                         uint8_t *tag,
                                         size_t tag_size,
                                         size_t *tag_length)
{
    PSA_DEBUG_LOG("nvt-aead", "\r\n");

    if (operation == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (nvt_aead_is_gcm(operation->alg))
    {
        return nvt_psa_gcm_finish(operation,
                                  ciphertext,
                                  ciphertext_size,
                                  ciphertext_length,
                                  tag,
                                  tag_size,
                                  tag_length);
    }

    return nvt_psa_ccm_finish(operation,
                              ciphertext,
                              ciphertext_size,
                              ciphertext_length,
                              tag,
                              tag_size,
                              tag_length);
}

/**
 * @brief Verify the tag and finish multipart decryption.
 * @param operation         Active decryption context.
 * @param plaintext         Buffer for final authenticated plaintext, if any.
 * @param plaintext_size    Capacity of \p plaintext in bytes.
 * @param plaintext_length  Receives the final plaintext length.
 * @param tag               Authentication tag supplied by the caller.
 * @param tag_length        Tag length in bytes.
 * @return PSA_SUCCESS on successful authentication, otherwise a PSA error status.
 */
psa_status_t nvt_aead_transparent_verify(nvt_aead_operation_t *operation,
                                         uint8_t *plaintext,
                                         size_t plaintext_size,
                                         size_t *plaintext_length,
                                         const uint8_t *tag,
                                         size_t tag_length)
{
    PSA_DEBUG_LOG("nvt-aead", "\r\n");

    if (operation == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (nvt_aead_is_gcm(operation->alg))
    {
        return nvt_psa_gcm_verify(operation,
                                  plaintext,
                                  plaintext_size,
                                  plaintext_length,
                                  tag,
                                  tag_length);
    }

    return nvt_psa_ccm_verify(operation,
                              plaintext,
                              plaintext_size,
                              plaintext_length,
                              tag,
                              tag_length);
}

/**
 * @brief Abort and clear a multipart AEAD operation.
 * @param operation  Operation context to abort.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_aead_transparent_abort(nvt_aead_operation_t *operation)
{
    PSA_DEBUG_LOG("nvt-aead", "\r\n");

    if (operation == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (nvt_aead_is_gcm(operation->alg))
    {
        return nvt_psa_gcm_abort(operation);
    }

    return nvt_psa_ccm_abort(operation);
}

#endif /* MBEDTLS_PSA_NVT_AEAD_DRIVER_ENABLED */