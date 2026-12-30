/**************************************************************************//**
 * @file     nvt_psa_ccm.c
 * @version  V1.00
 * @brief    NVT AES-CCM helper source file
 * @details  CCM primitives and PSA operation helpers for the NVT AEAD driver.
 *           Implements the NIST SP 800-38C CCM construction for one-shot and
 *           multipart operations using the shared NVT AES/CRPT services. See
 *           also RFC 3610 and RFC 5116.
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

#include "tf_psa_crypto_common.h"

#include "nvt_psa_ccm.h"
#include "nvt_psa_aes.h"

#include <string.h>

#include <psa/crypto.h>

#include "mbedtls/private/error_common.h"
#include "mbedtls/platform.h"
#include "mbedtls/platform_util.h"
#include "psa_crypto_core.h"
#include "mbedtls/constant_time.h"
#include "nvt_crpt.h"
#include "NuMicro.h"

/// @cond HIDDEN_SYMBOLS
#define CCM_STATE__CLEAR                0U
#define CCM_STATE__STARTED              (1U << 0U)
#define CCM_STATE__LENGHTS_SET          (1U << 1U)
#define CCM_STATE__AUTH_DATA_STARTED    (1U << 2U)
#define CCM_STATE__AUTH_DATA_FINISHED   (1U << 3U)
#define CCM_STATE__ERROR                (1U << 4U)
/// @endcond HIDDEN_SYMBOLS

static psa_algorithm_t nvt_psa_ccm_base_algorithm(psa_algorithm_t algorithm)
{
    const psa_algorithm_t tag_flags =
        PSA_ALG_AEAD_TAG_LENGTH_MASK | PSA_ALG_AEAD_AT_LEAST_THIS_LENGTH_FLAG;

    return (psa_algorithm_t)(algorithm & (~tag_flags));
}

static int nvt_psa_ccm_length_fits(size_t length, size_t nonce_length)
{
    size_t remaining_length = length;
    size_t remaining = 15u - nonce_length;

    while (remaining != 0u)
    {
        remaining_length >>= 8U;
        remaining--;
    }

    return remaining_length == 0u;
}

static psa_status_t nvt_psa_ccm_mac_block(nvt_aead_operation_t *operation)
{
    uint8_t mixed[16];
    size_t offset;
    psa_status_t status = PSA_SUCCESS;

    for (offset = 0u; offset < sizeof(mixed); offset++)
    {
        mixed[offset] = operation->stream.auth[offset] ^
                        operation->stream.block[offset];
    }

    status = nvt_psa_aes_encrypt_block(operation->key, operation->key_bits,
                                       mixed, operation->stream.auth);
    mbedtls_platform_zeroize(mixed, sizeof(mixed));

    if (status == PSA_SUCCESS)
    {
        (void) memset(operation->stream.block, 0, 16u);
        operation->stream.used = 0u;
    }

    return status;
}

static psa_status_t nvt_psa_ccm_stream_init(nvt_aead_operation_t *operation)
{
    size_t offset;
    size_t remaining = operation->multipart_data_expected;
    size_t length_bytes = 15u - operation->multipart_nonce_length;
    uint64_t aad_length = (uint64_t) operation->multipart_aad_expected;
    psa_status_t status = PSA_SUCCESS;

    if (operation->stream.initialized != 0u)
    {
        return PSA_SUCCESS;
    }

    if (!nvt_psa_ccm_length_fits(remaining, operation->multipart_nonce_length))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    operation->stream.block[0] = (uint8_t)((length_bytes - 1u) |
                                           (((operation->tag_length - 2u) / 2u) << 3) |
                                           ((aad_length != 0u) ? 0x40u : 0u));
    (void) memcpy(&operation->stream.block[1u], operation->multipart_nonce,
                  operation->multipart_nonce_length);

    for (offset = 0u; offset < length_bytes; offset++)
    {
        operation->stream.block[15u - offset] = (uint8_t) remaining;
        remaining >>= 8;
    }

    status = nvt_psa_ccm_mac_block(operation);

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    operation->stream.counter[0] = (uint8_t)(length_bytes - 1u);
    (void) memcpy(&operation->stream.counter[1u], operation->multipart_nonce,
                  operation->multipart_nonce_length);
    status = nvt_psa_aes_encrypt_block(operation->key, operation->key_bits,
                                       operation->stream.counter, operation->stream.mask);

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    operation->stream.counter[15] = 1u;
    operation->stream.keystream_used = 16u;

    if (aad_length != 0u)
    {
        size_t encoded_bytes;

        if (aad_length < 0xff00u)
        {
            encoded_bytes = 2u;
        }
        else
        {
            operation->stream.block[0] = 0xffu;
            operation->stream.block[1] = (aad_length <= UINT32_MAX) ? 0xfeu : 0xffu;
            operation->stream.used = 2u;
            encoded_bytes = (aad_length <= UINT32_MAX) ? 4u : 8u;
        }

        for (offset = encoded_bytes; offset != 0u; offset -= 1U)
        {
            size_t shift = (offset - 1U) * (size_t) 8U;

            operation->stream.block[operation->stream.used] =
                (uint8_t)(aad_length >> shift);
            operation->stream.used++;
        }
    }

    operation->stream.initialized = 1u;
    return PSA_SUCCESS;
}

static psa_status_t nvt_psa_ccm_end_aad(nvt_aead_operation_t *operation)
{
    psa_status_t status = PSA_SUCCESS;

    if (operation->stream.aad_finished == 0u)
    {
        if (operation->stream.used != 0u)
        {
            status = nvt_psa_ccm_mac_block(operation);
        }

        if (status == PSA_SUCCESS)
        {
            operation->stream.aad_finished = 1u;
        }
    }

    return status;
}

static psa_status_t nvt_psa_ccm_final_tag(nvt_aead_operation_t *operation,
                                          uint8_t tag[16])
{
    psa_status_t status = PSA_SUCCESS;

    if ((operation->multipart_nonce_set == 0u) ||
            (operation->multipart_lengths_set == 0u))
    {
        return PSA_ERROR_BAD_STATE;
    }

    if ((operation->multipart_aad_length != operation->multipart_aad_expected) ||
            (operation->multipart_data_length != operation->multipart_data_expected))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        operation->active = 0u;
        return status;
    }

    status = nvt_psa_ccm_stream_init(operation);

    if (status == PSA_SUCCESS)
    {
        status = nvt_psa_ccm_end_aad(operation);
    }

    if (status == PSA_SUCCESS && (operation->stream.used != 0u))
    {
        status = nvt_psa_ccm_mac_block(operation);
    }

    nvt_crpt_release();
    operation->active = 0u;

    if (status == PSA_SUCCESS)
    {
        size_t offset;

        for (offset = 0u; offset < operation->tag_length; offset++)
        {
            tag[offset] = operation->stream.auth[offset] ^
                          operation->stream.mask[offset];
        }
    }

    return status;
}

/*
 * Initialize context
 */
/**
 * @brief Initialize a CCM operation context to its empty state.
 * @param ctx  Context to initialize.
 */
void nvt_psa_ccm_init(nvt_psa_ccm_operation_t *ctx)
{
    mbedtls_platform_zeroize(ctx, sizeof(nvt_psa_ccm_operation_t));
}

/**
 * @brief Set the AES key used by a CCM operation context.
 * @param ctx      CCM context receiving the key.
 * @param cipher   Cipher identifier supplied by the caller.
 * @param key      Raw AES key bytes.
 * @param keybits  Key size in bits.
 * @return Zero after storing the key.
 */
int nvt_psa_ccm_setkey(nvt_psa_ccm_operation_t *ctx,
                       mbedtls_cipher_id_t cipher,
                       const unsigned char *key,
                       unsigned int keybits)
{
    size_t i;

    if (cipher != MBEDTLS_CIPHER_ID_AES)
    {
        return (MBEDTLS_ERR_CCM_BAD_INPUT);
    }

    /* Store the key to ctx */
    for (i = 0; i < (keybits / 8U); i++)
    {
        ctx->key[i] = key[i];
    }

    ctx->key_bits = keybits;

    return (0);
}

/*
 * Free context
 */
/**
 * @brief Release CCM context resources and clear its contents.
 * @param ctx  Context to release; NULL is accepted.
 */
void nvt_psa_ccm_free(nvt_psa_ccm_operation_t *ctx)
{
    if (ctx == NULL)
    {
        return;
    }

    mbedtls_cipher_free(&ctx->cipher_ctx);

    mbedtls_platform_zeroize(ctx, sizeof(nvt_psa_ccm_operation_t));
}



static void nvt_psa_ccm_clear_state(nvt_psa_ccm_operation_t *ctx)
{
    ctx->state = CCM_STATE__CLEAR;
    (void) memset(ctx->y, 0, 16);
    (void) memset(ctx->ctr, 0, 16);
}

static int ccm_calculate_first_block_if_ready(nvt_psa_ccm_operation_t *ctx)
{
    unsigned char i;
    size_t len_left;

    /* length calulcation can be done only after both
     * nvt_pas_ccm_starts() and nvt_pas_ccm_set_lengths() have been executed
     */
    if (!(ctx->state & CCM_STATE__STARTED) || !(ctx->state & CCM_STATE__LENGHTS_SET))
    {
        return 0;
    }

    /*
     * First block:
     * 0        .. 0        flags
     * 1        .. iv_len   nonce (aka iv)  - set by: nvt_pas_ccm_starts()
     * iv_len+1 .. 15       length
     *
     * With flags as (bits):
     * 7        0
     * 6        add present?
     * 5 .. 3   (t - 2) / 2
     * 2 .. 0   q - 1
     */
    ctx->y[0] |= (uint8_t)(((ctx->add_len > 0U) ? 1U : 0U) << 6U);
    ctx->y[0] |= ((ctx->tag_len - 2U) / 2U) << 3U;
    ctx->y[0] |= ctx->q - 1U;

    i = 0U;
    len_left = ctx->plaintext_len;

    for (; i < ctx->q; i++)
    {
        ctx->y[15U - i] = (uint8_t)(len_left & 0xFFU);
        len_left >>= 8U;
    }

    if (len_left > 0U)
    {
        ctx->state |= CCM_STATE__ERROR;
        return (MBEDTLS_ERR_CCM_BAD_INPUT);
    }

    return (0);
}

/**
 * @brief Start CCM processing with a mode and nonce.
 * @param ctx     Initialized CCM context.
 * @param mode    CCM operation mode.
 * @param iv      Nonce bytes.
 * @param iv_len  Nonce length in bytes; this implementation accepts 7 to 13.
 * @return Zero on success, otherwise a CCM error code.
 */
int nvt_psa_ccm_starts(nvt_psa_ccm_operation_t *ctx,
                       int mode,
                       const unsigned char *iv,
                       size_t iv_len)
{
    /* Also implies q is within bounds */
    if ((iv_len < 7U) || (iv_len > 13U))
    {
        return (MBEDTLS_ERR_CCM_BAD_INPUT);
    }

    ctx->mode = mode;
    ctx->q = 16U - 1U - (unsigned char) iv_len;

    /*
     * Prepare counter block for encryption:
     * 0        .. 0        flags
     * 1        .. iv_len   nonce (aka iv)
     * iv_len+1 .. 15       counter (initially 1)
     *
     * With flags as (bits):
     * 7 .. 3   0
     * 2 .. 0   q - 1
     */
    (void) memset(ctx->ctr, 0, 16);
    ctx->ctr[0] = ctx->q - 1U;
    (void) memcpy(&ctx->ctr[1u], iv, iv_len);
    (void) memset(&ctx->ctr[1u + iv_len], 0, ctx->q);
    ctx->ctr[15] = 1;

    /*
     * See ccm_calculate_first_block_if_ready() for block layout description
     */
    (void) memcpy(&ctx->y[1u], iv, iv_len);

    ctx->state |= CCM_STATE__STARTED;
    return ccm_calculate_first_block_if_ready(ctx);
}

/**
 * @brief Set the expected AAD, payload, and authentication-tag lengths.
 * @param ctx            CCM context.
 * @param total_ad_len   Total AAD length in bytes.
 * @param plaintext_len  Total payload length in bytes.
 * @param tag_len        Authentication-tag length in bytes.
 * @return Zero on success, otherwise a CCM error code.
 */
int nvt_psa_ccm_set_lengths_internal(nvt_psa_ccm_operation_t *ctx,
                                     size_t total_ad_len,
                                     size_t plaintext_len,
                                     size_t tag_len)
{
    /*
     * Check length requirements: SP800-38C A.1
     * Additional requirement: a < 2^16 - 2^8 to simplify the code.
     * 'length' checked later (when writing it to the first block)
     */
    if ((tag_len < 4U) || (tag_len > 16U) || ((tag_len % 2U) != 0U))
    {
        return (MBEDTLS_ERR_CCM_BAD_INPUT);
    }

    if (total_ad_len >= 0xFF00U)
    {
        return (MBEDTLS_ERR_CCM_BAD_INPUT);
    }

    ctx->plaintext_len = plaintext_len;
    ctx->add_len = total_ad_len;
    ctx->tag_len = tag_len;
    ctx->processed = 0;

    ctx->state |= CCM_STATE__LENGHTS_SET;
    return ccm_calculate_first_block_if_ready(ctx);
}

/**
 * @brief Add a chunk of additional authenticated data to a CCM operation.
 * @param ctx      Active CCM operation context.
 * @param add      AAD bytes; may be NULL when add_len is zero.
 * @param add_len  AAD chunk length in bytes.
 * @return Zero on success, otherwise a PSA or CCM error code.
 */
int nvt_psa_ccm_update_ad(nvt_psa_ccm_operation_t *ctx,
                          const unsigned char *add,
                          size_t add_len)
{
    nvt_aead_operation_t *operation = ctx;
    psa_status_t status;
    size_t offset;
    size_t amount;

    if ((operation == NULL) || (operation->active == 0u))
    {
        return PSA_ERROR_BAD_STATE;
    }

    if ((operation->multipart_nonce_set == 0u) ||
            (operation->multipart_lengths_set == 0u) ||
            (operation->multipart_body_started != 0u))
    {
        return PSA_ERROR_BAD_STATE;
    }

    if ((add == NULL) && (add_len != 0u))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if ((operation->multipart_aad_length > operation->multipart_aad_expected) ||
            (add_len > (operation->multipart_aad_expected -
                        operation->multipart_aad_length)))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        operation->active = 0u;
        return status;
    }

    status = nvt_psa_ccm_stream_init(operation);

    for (offset = 0u; status == PSA_SUCCESS && (offset < add_len); offset += amount)
    {
        amount = add_len - offset;

        if ((operation->stream.used == 0u) && (amount >= 32u))
        {
            if (amount > NVT_PSA_AES_BLOCK_BATCH_SIZE)
            {
                amount = NVT_PSA_AES_BLOCK_BATCH_SIZE;
            }

            amount -= amount % 16u;
            status = nvt_psa_aes_cbc_mac_blocks(operation->key,
                                                operation->key_bits, operation->stream.auth, &add[offset],
                                                amount, operation->stream.auth);
        }
        else
        {
            if (amount > (16u - operation->stream.used))
            {
                amount = 16u - operation->stream.used;
            }

            (void) memcpy(&operation->stream.block[operation->stream.used],
                          &add[offset], amount);
            operation->stream.used += amount;

            if (operation->stream.used == 16u)
            {
                status = nvt_psa_ccm_mac_block(operation);
            }
        }
    }

    nvt_crpt_release();

    if (status != PSA_SUCCESS)
    {
        operation->active = 0u;
        return status;
    }

    operation->multipart_aad_length += add_len;
    return PSA_SUCCESS;
}

static void nvt_psa_ccm_increment_counter(nvt_aead_operation_t *operation)
{
    size_t offset = 16u;

    while (offset > (1u + operation->multipart_nonce_length))
    {
        offset--;

        if (++operation->stream.counter[offset] != 0u)
        {
            break;
        }
    }
}

static psa_status_t nvt_psa_ccm_update_blocks(nvt_aead_operation_t *operation,
                                              const uint8_t *input,
                                              uint8_t *output, size_t length)
{
    uint8_t counters[NVT_PSA_AES_BLOCK_BATCH_SIZE];
    uint8_t keystream[NVT_PSA_AES_BLOCK_BATCH_SIZE];
    uint8_t plaintext[NVT_PSA_AES_BLOCK_BATCH_SIZE] = { 0 };
    size_t offset;
    psa_status_t status = PSA_SUCCESS;

    for (offset = 0u; offset < length; offset += 16u)
    {
        (void) memcpy(&counters[offset], operation->stream.counter, 16u);
        nvt_psa_ccm_increment_counter(operation);
    }

    if (operation->is_encrypt != 0u)
    {
        status = nvt_psa_aes_cbc_mac_blocks(operation->key, operation->key_bits,
                                            operation->stream.auth, input, length, operation->stream.auth);
    }

    if (status == PSA_SUCCESS)
    {
        status = nvt_psa_aes_encrypt_blocks(operation->key, operation->key_bits,
                                            counters, keystream, length);
    }

    if (status == PSA_SUCCESS)
    {
        if (operation->is_encrypt == 0u)
        {
            for (offset = 0u; offset < length; offset++)
            {
                plaintext[offset] = input[offset] ^ keystream[offset];
            }

            status = nvt_psa_aes_cbc_mac_blocks(operation->key, operation->key_bits,
                                                operation->stream.auth, plaintext, length, operation->stream.auth);

            if (status == PSA_SUCCESS)
            {
                (void) memcpy(output, plaintext, length);
            }
        }
        else
        {
            for (offset = 0u; offset < length; offset++)
            {
                output[offset] = input[offset] ^ keystream[offset];
            }
        }
    }

    mbedtls_platform_zeroize(counters, sizeof(counters));
    mbedtls_platform_zeroize(keystream, sizeof(keystream));
    mbedtls_platform_zeroize(plaintext, sizeof(plaintext));
    return status;
}

static psa_status_t nvt_psa_ccm_encrypt_full_block(nvt_aead_operation_t *operation,
                                                   const uint8_t *input,
                                                   uint8_t *output)
{
    uint8_t blocks[32];
    uint8_t encrypted[32];
    size_t offset;
    psa_status_t status;

    (void) memcpy(blocks, operation->stream.counter, 16u);

    for (offset = 0u; offset < 16u; offset++)
    {
        blocks[16u + offset] = operation->stream.auth[offset] ^ input[offset];
    }

    status = nvt_psa_aes_encrypt_blocks(operation->key, operation->key_bits,
                                        blocks, encrypted, sizeof(blocks));

    if (status == PSA_SUCCESS)
    {
        nvt_psa_ccm_increment_counter(operation);
        (void) memcpy(operation->stream.auth, &encrypted[16u], 16u);

        for (offset = 0u; offset < 16u; offset++)
        {
            output[offset] = input[offset] ^ encrypted[offset];
        }
    }

    mbedtls_platform_zeroize(blocks, sizeof(blocks));
    mbedtls_platform_zeroize(encrypted, sizeof(encrypted));
    return status;
}

/**
 * @brief Process a chunk of CCM plaintext or ciphertext.
 * @param ctx          Active CCM operation context.
 * @param input        Input data chunk.
 * @param input_len    Input length in bytes.
 * @param output       Output data buffer.
 * @param output_size  Output buffer capacity in bytes.
 * @param output_len   Receives the number of bytes written.
 * @return Zero on success, otherwise a PSA or CCM error code.
 */
int nvt_psa_ccm_update(nvt_psa_ccm_operation_t *ctx,
                       const unsigned char *input, size_t input_len,
                       unsigned char *output, size_t output_size,
                       size_t *output_len)
{
    nvt_aead_operation_t *operation = ctx;
    psa_status_t status;
    size_t produced = 0u;
    size_t amount;
    size_t offset;

    if (output_len == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    *output_len = 0u;

    if ((operation == NULL) || (operation->active == 0u))
    {
        return PSA_ERROR_BAD_STATE;
    }

    if ((operation->multipart_nonce_set == 0u) ||
            (operation->multipart_lengths_set == 0u) ||
            (operation->multipart_aad_length != operation->multipart_aad_expected))
    {
        return PSA_ERROR_BAD_STATE;
    }

    if (((input == NULL) || (output == NULL)) && (input_len != 0u))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (output_size < input_len)
    {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    if ((operation->multipart_data_length > operation->multipart_data_expected) ||
            (input_len > (operation->multipart_data_expected -
                          operation->multipart_data_length)))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        operation->active = 0u;
        return status;
    }

    status = nvt_psa_ccm_stream_init(operation);

    if (status == PSA_SUCCESS)
    {
        status = nvt_psa_ccm_end_aad(operation);
    }

    while (status == PSA_SUCCESS && (produced < input_len))
    {
        if ((operation->stream.keystream_used == 16u) &&
                (operation->stream.used == 0u) && ((input_len - produced) >= 32u))
        {
            size_t batch_length;

            batch_length = input_len - produced;

            if (batch_length > NVT_PSA_AES_BLOCK_BATCH_SIZE)
            {
                batch_length = NVT_PSA_AES_BLOCK_BATCH_SIZE;
            }

            batch_length -= batch_length % 16u;
            status = nvt_psa_ccm_update_blocks(operation, &input[produced],
                                               &output[produced], batch_length);

            if (status == PSA_SUCCESS)
            {
                produced += batch_length;
            }

            continue;
        }

        if ((operation->is_encrypt != 0u) && (operation->stream.keystream_used == 16u) &&
                (operation->stream.used == 0u) && ((input_len - produced) >= 16u))
        {
            status = nvt_psa_ccm_encrypt_full_block(operation, &input[produced],
                                                    &output[produced]);

            if (status == PSA_SUCCESS)
            {
                produced += 16u;
            }

            continue;
        }

        if (operation->stream.keystream_used == 16u)
        {
            status = nvt_psa_aes_encrypt_block(operation->key, operation->key_bits,
                                               operation->stream.counter, operation->stream.keystream);

            if (status != PSA_SUCCESS)
            {
                break;
            }

            nvt_psa_ccm_increment_counter(operation);
            operation->stream.keystream_used = 0u;
        }

        amount = input_len - produced;

        if (amount > (16u - operation->stream.keystream_used))
        {
            amount = 16u - operation->stream.keystream_used;
        }

        if (amount > (16u - operation->stream.used))
        {
            amount = 16u - operation->stream.used;
        }

        if (operation->is_encrypt != 0u)
        {
            (void) memcpy(&operation->stream.block[operation->stream.used],
                          &input[produced], amount);

            for (offset = 0u; offset < amount; offset++)
            {
                output[produced + offset] = input[produced + offset] ^
                                            operation->stream.keystream[operation->stream.keystream_used + offset];
            }
        }
        else
        {
            for (offset = 0u; offset < amount; offset++)
            {
                operation->stream.block[operation->stream.used + offset] =
                    input[produced + offset] ^
                    operation->stream.keystream[operation->stream.keystream_used + offset];
                output[produced + offset] =
                    operation->stream.block[operation->stream.used + offset];
            }
        }

        produced += amount;
        operation->stream.keystream_used += amount;
        operation->stream.used += amount;

        if (operation->stream.used == 16u)
        {
            status = nvt_psa_ccm_mac_block(operation);
        }
    }

    nvt_crpt_release();

    if (status != PSA_SUCCESS)
    {
        if (produced != 0u)
        {
            mbedtls_platform_zeroize(output, produced);
        }

        operation->active = 0u;
        return status;
    }

    operation->multipart_data_length += input_len;
    operation->multipart_body_started = 1u;
    *output_len = input_len;
    return PSA_SUCCESS;
}

/*
 * Authenticated encryption or decryption
 */
static int ccm_wait_done(void)
{
    int32_t timeout = (int32_t) SystemCoreClock;

    while ((CRPT->INTSTS & CRPT_INTSTS_AESIF_Msk) == 0U)
    {
        if (timeout-- <= 0)
        {
            /* A stuck engine would make every later operation time out as well. */
            CRPT->AES_CTL = CRPT_AES_CTL_STOP_Msk;
            return MBEDTLS_ERR_PLATFORM_HW_ACCEL_FAILED;
        }
    }

    return 0;
}

static int ccm_auth_crypt(nvt_psa_ccm_operation_t *ctx, int mode, size_t length,
                          const unsigned char *iv, size_t iv_len,
                          const unsigned char *add, size_t add_len,
                          const unsigned char *input, unsigned char *output,
                          unsigned char *tag, size_t tag_len)
{
    int ret = MBEDTLS_ERR_ERROR_CORRUPTION_DETECTED;

    size_t add_len_aligned;
    size_t length_aligned;
    uint32_t i;
    uint32_t j;
    uint32_t keySizeOp;
    uint32_t control;
    size_t header_len;
    size_t tag_offset;
    int cascade;

    /* The payload is staged in one buffer: the engine cannot resume a cascade after a payload round. */
    if (length > (size_t) MAX_CCM_BUF)
    {
        return MBEDTLS_ERR_CCM_BAD_INPUT;
    }

    ret = nvt_psa_ccm_starts(ctx, mode, iv, iv_len);

    if (ret != 0)
    {
        return (ret);
    }

    /* The default value is 1 in nvt_pas_ccm_starts but we need 0 */
    ctx->ctr[15] = 0;


    ret = nvt_psa_ccm_set_lengths_internal(ctx, add_len, length, tag_len);

    if (ret != 0)
    {
        return (ret);
    }

    /* Check size of input block */
    if (add_len > 0U)
    {
        add_len_aligned = ((add_len + 2U) & 0xfU) ? (((add_len + 2U) & (~0xfU)) + 16U) : (add_len + 2U);
    }
    else
    {
        /* No Adata: B0 is followed directly by the payload blocks. */
        add_len_aligned = 0U;
    }

    length_aligned = (length & 0xfU) ? ((length & (~0xfU)) + 16U) : (length);
    header_len = 16U + add_len_aligned;

    /* B0 with the AAD and the payload each need to fit the buffer; together they take one DMA round if they fit
     * or two (B0 and AAD, then the payload) when they do not. */
    if (header_len > MAX_CCM_BUF)
    {
        return MBEDTLS_ERR_CCM_BAD_INPUT;
    }

    cascade = ((header_len + length_aligned) > MAX_CCM_BUF) ? 1 : 0;

    /* Prepare input block for hardware CCM */
    (void) memset(ctx->ccm_buf, 0, MAX_CCM_BUF);
    (void) memcpy(ctx->ccm_buf, ctx->y, 16);

    if (add_len > 0U)
    {
        /* add len in big endian. and support only support 2^16 - 2^8 length */
        ctx->ccm_buf[16] = add_len >> 8;
        ctx->ccm_buf[17] = add_len & 0xffU;

        (void) memcpy(&ctx->ccm_buf[18U], add, add_len);
        (void) memset(&ctx->ccm_buf[18U + add_len], 0, add_len_aligned - add_len - 2U); // padding 0
    }

    if (cascade == 0)
    {
        (void) memcpy(&ctx->ccm_buf[header_len], input, length);
        (void) memset(&ctx->ccm_buf[header_len + length], 0, length_aligned - length); // padding 0
    }

    /* Init CCM Hardware */

    /* Polling on INTSTS below; do not enable the AES IRQ, or the shared
     * CRPT_IRQHandler (which only clears the SHA flag) re-triggers forever. */

    /* Basic AES CCM Option */
    keySizeOp = (ctx->key_bits == 256U) ? AES_KEY_SIZE_256 : (ctx->key_bits == 192U) ? AES_KEY_SIZE_192 : AES_KEY_SIZE_128;

    control = ((uint32_t) mode << CRPT_AES_CTL_ENCRPT_Pos) | (AES_MODE_CCM << CRPT_AES_CTL_OPMODE_Pos) |
              (keySizeOp << CRPT_AES_CTL_KEYSZ_Pos) | (AES_IN_OUT_SWAP << CRPT_AES_CTL_OUTSWAP_Pos) | CRPT_AES_CTL_KINSWAP_Msk;
    CRPT->AES_CTL = control;

    /* Set Key */
    nvt_crpt_note_secrets(NVT_CRPT_SECRET_AES);
    i = 0U;
    j = 0U;

    for (; i < (ctx->key_bits / 8U); i += 4U)
    {
        CRPT->AES_KEY[j] = ((uint32_t) ctx->key[i]) |
                           ((uint32_t) ctx->key[i + 1U] << 8U) |
                           ((uint32_t) ctx->key[i + 2U] << 16U) |
                           ((uint32_t) ctx->key[i + 3U] << 24U);
        j += 1U;
    }

    /* Set Ctr0 */
    i = 0U;
    j = 0U;

    for (; i < 16U; i += 4U)
    {
        CRPT->AES_IV[j] = ((uint32_t) ctx->ctr[i]) |
                          ((uint32_t) ctx->ctr[i + 1U] << 8U) |
                          ((uint32_t) ctx->ctr[i + 2U] << 16U) |
                          ((uint32_t) ctx->ctr[i + 3U] << 24U);
        j += 1U;
    }


    /* Length settings. we assume length < 2^32 here */
    CRPT->AES_GCM_ACNT[0] = 16U + add_len_aligned;
    CRPT->AES_GCM_ACNT[1] = 0;
    CRPT->AES_GCM_PCNT[0] = length;
    CRPT->AES_GCM_PCNT[1] = 0;

    /* Init DMA */
    CRPT->AES_SADDR = (uint32_t)ctx->ccm_buf;
    CRPT->AES_DADDR = (uint32_t)ctx->out_buf;
    CRPT->AES_CNT = header_len + ((cascade == 0) ? length_aligned : 0U);

    /* Clear flag */
    CRPT->INTSTS = CRPT_INTSTS_AESIF_Msk;

    if (cascade == 0)
    {
        /* Start AES CCM */
        CRPT->AES_CTL |= CRPT_AES_CTL_START_Msk | (CRYPTO_DMA_ONE_SHOT << CRPT_AES_CTL_DMALAST_Pos);
        ret = ccm_wait_done();
        tag_offset = length_aligned;
    }
    else
    {
        /* B0 and the AAD run first; the payload then continues from the feedback buffer (at least 18 words). */
        CRPT->AES_FBADDR = (uint32_t)ctx->fb_buf;
        (void) memset(ctx->fb_buf, 0, sizeof(ctx->fb_buf));
        CRPT->AES_CTL = control | CRPT_AES_CTL_KOUTSWAP_Msk | CRPT_AES_CTL_DMAEN_Msk | CRPT_AES_CTL_FBOUT_Msk |
                        CRPT_AES_CTL_START_Msk;
        ret = ccm_wait_done();

        if (ret == 0)
        {
            uint32_t word;

            /* The first round stores Ctr0 with the bytes of each word reversed from what FBIN reads back;
             * without this the tag is masked with the wrong S0. */
            for (word = 0U; word < 4U; word++)
            {
                uint8_t *word_bytes = &ctx->fb_buf[word * 4U];
                uint8_t swap = word_bytes[0];

                word_bytes[0] = word_bytes[3];
                word_bytes[3] = swap;
                swap = word_bytes[1];
                word_bytes[1] = word_bytes[2];
                word_bytes[2] = swap;
            }

            (void) memcpy(ctx->ccm_buf, input, length);
            (void) memset(&ctx->ccm_buf[length], 0, length_aligned - length);
            CRPT->AES_SADDR = (uint32_t)ctx->ccm_buf;
            CRPT->AES_DADDR = (uint32_t)ctx->out_buf;
            CRPT->AES_CNT = length_aligned;
            CRPT->INTSTS = CRPT_INTSTS_AESIF_Msk;
            CRPT->AES_CTL = control | CRPT_AES_CTL_KOUTSWAP_Msk | CRPT_AES_CTL_DMAEN_Msk | CRPT_AES_CTL_FBIN_Msk |
                            CRPT_AES_CTL_FBOUT_Msk | CRPT_AES_CTL_DMACSCAD_Msk | CRPT_AES_CTL_DMALAST_Msk |
                            CRPT_AES_CTL_START_Msk;
            ret = ccm_wait_done();
        }

        tag_offset = length_aligned;
    }

    if (ret != 0)
    {
        return ret;
    }

    if (output != NULL)
    {
        (void) memcpy(output, ctx->out_buf, length);
    }

    if (tag != NULL)
    {
        (void) memcpy(tag, &ctx->out_buf[tag_offset], tag_len);
    }

    nvt_psa_ccm_clear_state(ctx);

    return (0);
}

/*
 * Authenticated encryption
 */
/**
 * @brief Encrypt one CCM message and generate its authentication tag.
 * @param ctx      CCM context with a key configured.
 * @param length   Payload length in bytes.
 * @param iv       Nonce and its length.
 * @param iv_len   Nonce length in bytes.
 * @param add      Additional authenticated data.
 * @param add_len  AAD length in bytes.
 * @param input    Plaintext input.
 * @param output   Ciphertext output.
 * @param tag      Output authentication-tag buffer.
 * @param tag_len  Tag length in bytes.
 * @return Zero on success, otherwise a CCM error code.
 */
int nvt_psa_ccm_encrypt_and_tag(nvt_psa_ccm_operation_t *ctx, size_t length,
                                const unsigned char *iv, size_t iv_len,
                                const unsigned char *add, size_t add_len,
                                const unsigned char *input, unsigned char *output,
                                unsigned char *tag, size_t tag_len)
{
    return (ccm_auth_crypt(ctx, MBEDTLS_CCM_ENCRYPT, length, iv, iv_len,
                           add, add_len, input, output, tag, tag_len));
}

/*
 * Authenticated decryption
 */
static int nvt_psa_ccm_compare_tags(const unsigned char *tag1, const unsigned char *tag2, size_t tag_len)
{
    unsigned char i;
    int diff;

    /* Check tag in "constant-time" */
    diff = 0;
    i = 0U;

    for (; i < tag_len; i++)
    {
        diff |= tag1[i] ^ tag2[i];
    }

    if (diff != 0)
    {
        return (MBEDTLS_ERR_CCM_AUTH_FAILED);
    }

    return (0);
}

static int ccm_auth_decrypt(nvt_psa_ccm_operation_t *ctx, int mode, size_t length,
                            const unsigned char *iv, size_t iv_len,
                            const unsigned char *add, size_t add_len,
                            const unsigned char *input, unsigned char *output,
                            const unsigned char *tag, size_t tag_len)
{
    int ret = MBEDTLS_ERR_ERROR_CORRUPTION_DETECTED;
    unsigned char check_tag[16];

    ret = ccm_auth_crypt(ctx, mode, length,
                         iv, iv_len, add, add_len,
                         input, output, check_tag, tag_len);

    if (ret != 0)
    {
        return (ret);
    }

    ret = nvt_psa_ccm_compare_tags(tag, check_tag, tag_len);

    if (ret != 0)
    {
        mbedtls_platform_zeroize(output, length);
        return (ret);
    }

    return (0);
}

/**
 * @brief Authenticate and decrypt one CCM message.
 * @param ctx      CCM context with a key configured.
 * @param length   Payload length in bytes.
 * @param iv       Nonce and its length.
 * @param iv_len   Nonce length in bytes.
 * @param add      Additional authenticated data.
 * @param add_len  AAD length in bytes.
 * @param input    Ciphertext input.
 * @param output   Plaintext output buffer.
 * @param tag      Authentication tag.
 * @param tag_len  Tag length in bytes.
 * @return Zero on success, otherwise a CCM error code.
 */
int nvt_psa_ccm_auth_decrypt(nvt_psa_ccm_operation_t *ctx, size_t length,
                             const unsigned char *iv, size_t iv_len,
                             const unsigned char *add, size_t add_len,
                             const unsigned char *input, unsigned char *output,
                             const unsigned char *tag, size_t tag_len)
{
    return ccm_auth_decrypt(ctx, MBEDTLS_CCM_DECRYPT, length,
                            iv, iv_len, add, add_len,
                            input, output, tag, tag_len);
}


/* ===== PSA Wrapper Layer Functions ===== */

/**
 * @brief Initialize a PSA multipart CCM operation.
 * @param operation   AEAD operation context to initialize.
 * @param attributes  PSA key attributes.
 * @param key         Raw AES key.
 * @param key_length  Key length in bytes.
 * @param alg         PSA CCM algorithm, including tag length.
 * @param is_encrypt  Non-zero for encryption, zero for decryption.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_psa_ccm_setup(nvt_aead_operation_t *operation,
                               const psa_key_attributes_t *attributes,
                               const uint8_t *key,
                               size_t key_length,
                               psa_algorithm_t alg,
                               uint8_t is_encrypt)
{
    size_t key_bits;
    size_t tag_length;

    if (operation == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    mbedtls_platform_zeroize(operation, sizeof(*operation));

    if ((attributes == NULL) || (key == NULL))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    key_bits = psa_get_key_bits(attributes);
    tag_length = PSA_ALG_AEAD_GET_TAG_LENGTH(alg);

    if (nvt_psa_ccm_base_algorithm(alg) !=
            nvt_psa_ccm_base_algorithm(PSA_ALG_CCM) ||
            psa_get_key_type(attributes) != PSA_KEY_TYPE_AES ||
            ((key_bits != 128u) && (key_bits != 192u) && (key_bits != 256u)))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if ((key_length != (key_bits / 8u)) || (tag_length < 4u) ||
            (tag_length > 16u) || ((tag_length % 2u) != 0u))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    (void) memcpy(operation->key, key, key_length);
    operation->key_bits = (uint32_t) key_bits;
    operation->key_type = PSA_KEY_TYPE_AES;
    operation->alg = alg;
    operation->is_encrypt = is_encrypt != 0u;
    operation->tag_length = (uint8_t) tag_length;
    operation->active = 1u;
    return PSA_SUCCESS;
}

/**
 * @brief Encrypt one message with CCM and append its authentication tag.
 * @param attributes              PSA AES key attributes.
 * @param key                     Raw AES key.
 * @param key_length              Key length in bytes.
 * @param alg                     PSA CCM algorithm.
 * @param nonce                   Nonce bytes.
 * @param nonce_length            Nonce length in bytes.
 * @param additional_data         AAD bytes.
 * @param additional_data_length  AAD length in bytes.
 * @param plaintext               Input message.
 * @param plaintext_length        Input length in bytes.
 * @param ciphertext              Output buffer for ciphertext followed by tag.
 * @param ciphertext_size         Output capacity in bytes.
 * @param ciphertext_length       Receives the output length.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_psa_ccm_encrypt(const psa_key_attributes_t *attributes,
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
    int ret;
    nvt_aead_operation_t operation;
    uint8_t tag_length;
    uint8_t tag_buffer[16];

    /* Validate algorithm */
    if (nvt_psa_ccm_base_algorithm(alg) !=
            nvt_psa_ccm_base_algorithm(PSA_ALG_CCM))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (key_length != ((size_t) psa_get_key_bits(attributes) / 8U))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    /* Get tag length from algorithm */
    tag_length = (uint8_t)PSA_ALG_AEAD_GET_TAG_LENGTH(alg);

    /* Check output buffer size: ciphertext + tag */
    if ((ciphertext_size < plaintext_length) ||
            (tag_length > (ciphertext_size - plaintext_length)))
    {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    /* Initialize context */
    nvt_psa_ccm_init(&operation);

    /* Set key */
    ret = nvt_psa_ccm_setkey(&operation,
                             MBEDTLS_CIPHER_ID_AES,
                             key,
                             (unsigned int)psa_get_key_bits(attributes));

    if (ret != 0)
    {
        nvt_psa_ccm_free(&operation);
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    /* Perform encryption with tag generation */
    if (nvt_psa_ccm_base_algorithm(alg) ==
            nvt_psa_ccm_base_algorithm(PSA_ALG_CCM))
    {
        /* Standard CCM */
        ret = nvt_psa_ccm_encrypt_and_tag(&operation,
                                          plaintext_length,
                                          nonce,
                                          nonce_length,
                                          additional_data,
                                          additional_data_length,
                                          plaintext,
                                          ciphertext,
                                          tag_buffer,
                                          tag_length);
    }

    if (ret != 0)
    {
        nvt_psa_ccm_free(&operation);
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    /* Append tag to ciphertext */
    if (tag_length > 0U)
    {
        (void) memcpy(&ciphertext[plaintext_length], tag_buffer, tag_length);
    }

    /* Set output length (plaintext + tag) */
    *ciphertext_length = plaintext_length + tag_length;

    /* Clean up */
    nvt_psa_ccm_free(&operation);

    return PSA_SUCCESS;
}

/**
 * @brief Authenticate and decrypt one CCM message.
 * @param attributes              PSA AES key attributes.
 * @param key                     Raw AES key.
 * @param key_length              Key length in bytes.
 * @param alg                     PSA CCM algorithm.
 * @param nonce                   Nonce bytes.
 * @param nonce_length            Nonce length in bytes.
 * @param additional_data         AAD bytes.
 * @param additional_data_length  AAD length in bytes.
 * @param ciphertext              Input ciphertext followed by tag.
 * @param ciphertext_length       Input length in bytes.
 * @param plaintext               Output plaintext buffer.
 * @param plaintext_size          Output capacity in bytes.
 * @param plaintext_length        Receives the plaintext length.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_psa_ccm_decrypt(const psa_key_attributes_t *attributes,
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
    int ret;
    nvt_aead_operation_t operation;
    size_t tag_length;
    size_t payload_length;
    const uint8_t *tag;

    (void) key_length;

    /* Validate algorithm */
    if (nvt_psa_ccm_base_algorithm(alg) !=
            nvt_psa_ccm_base_algorithm(PSA_ALG_CCM))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    /* Extract tag length from algorithm */
    tag_length = (size_t) PSA_ALG_AEAD_GET_TAG_LENGTH(alg);

    /* Input must contain at least the authentication tag */
    if (ciphertext_length < tag_length)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    payload_length = ciphertext_length - tag_length;

    /* Output buffer must fit plaintext only (without tag) */
    if (plaintext_size < payload_length)
    {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    /* Initialize context */
    nvt_psa_ccm_init(&operation);

    /* Set key */
    ret = nvt_psa_ccm_setkey(&operation,
                             MBEDTLS_CIPHER_ID_AES,
                             key,
                             (unsigned int) psa_get_key_bits(attributes));

    if (ret != 0)
    {
        nvt_psa_ccm_free(&operation);
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    /* Split input into ciphertext body and trailing tag */
    tag = &ciphertext[payload_length];

    /* Authenticate and decrypt */
    ret = nvt_psa_ccm_auth_decrypt(&operation,
                                   payload_length,
                                   nonce,
                                   nonce_length,
                                   additional_data,
                                   additional_data_length,
                                   ciphertext,
                                   plaintext,
                                   tag,
                                   tag_length);

    if (ret != 0)
    {
        nvt_psa_ccm_free(&operation);

        if (ret == MBEDTLS_ERR_CCM_AUTH_FAILED)
        {
            return PSA_ERROR_INVALID_SIGNATURE;
        }

        return PSA_ERROR_HARDWARE_FAILURE;
    }

    *plaintext_length = payload_length;

    /* Clean up */
    nvt_psa_ccm_free(&operation);

    return PSA_SUCCESS;
}

/**
 * @brief Verify the tag and finish multipart CCM decryption.
 * @param operation         Active CCM operation context.
 * @param plaintext         Unused by this CCM finalization helper.
 * @param plaintext_size    Unused by this CCM finalization helper.
 * @param plaintext_length  Receives zero when verification succeeds.
 * @param tag               Authentication tag to verify.
 * @param tag_length        Tag length in bytes.
 * @return PSA_SUCCESS when the tag matches, otherwise a PSA error status.
 */
psa_status_t nvt_psa_ccm_verify(nvt_aead_operation_t *operation,
                                uint8_t *plaintext,
                                size_t plaintext_size,
                                size_t *plaintext_length,
                                const uint8_t *tag,
                                size_t tag_length)
{
    psa_status_t status;
    uint8_t expected_tag[16] = { 0 };

    (void) plaintext;
    (void) plaintext_size;

    if (plaintext_length == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    *plaintext_length = 0u;

    if ((operation == NULL) || (operation->active == 0u) ||
            (operation->is_encrypt != 0u) ||
            (operation->multipart_nonce_set == 0u))
    {
        return PSA_ERROR_BAD_STATE;
    }

    if ((tag == NULL) || (tag_length != operation->tag_length))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    status = nvt_psa_ccm_final_tag(operation, expected_tag);

    if (status == PSA_SUCCESS &&
            mbedtls_ct_memcmp(expected_tag, tag, tag_length) != 0)
    {
        status = PSA_ERROR_INVALID_SIGNATURE;
    }

    mbedtls_platform_zeroize(expected_tag, sizeof(expected_tag));
    return status;
}

/**
 * @brief Abort and clear a multipart CCM operation.
 * @param operation  Operation context to abort; NULL is accepted.
 * @return PSA_SUCCESS.
 */
psa_status_t nvt_psa_ccm_abort(nvt_aead_operation_t *operation)
{
    if (operation != NULL)
    {
        nvt_psa_ccm_free(operation);
    }

    return PSA_SUCCESS;
}

/**
 * @brief Set the nonce for an active multipart CCM operation.
 * @param operation     Active operation context.
 * @param nonce         Nonce bytes.
 * @param nonce_length  Nonce length in bytes; CCM accepts 7 to 13 bytes.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_psa_ccm_set_nonce(nvt_aead_operation_t *operation,
                                   const uint8_t *nonce,
                                   size_t nonce_length)
{
    if ((operation == NULL) || (operation->active == 0u))
    {
        return PSA_ERROR_BAD_STATE;
    }

    if (operation->multipart_nonce_set != 0u)
    {
        return PSA_ERROR_BAD_STATE;
    }

    if ((nonce == NULL) || (nonce_length < 7u) || (nonce_length > 13u))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if ((operation->multipart_lengths_set != 0u) &&
            !nvt_psa_ccm_length_fits(operation->multipart_data_expected, nonce_length))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    (void) memcpy(operation->multipart_nonce, nonce, nonce_length);
    operation->multipart_nonce_length = nonce_length;
    operation->multipart_nonce_set = 1u;
    return PSA_SUCCESS;
}

/**
 * @brief Declare expected AAD and payload lengths for multipart CCM.
 * @param operation               Active operation context.
 * @param additional_data_length  Total AAD length in bytes.
 * @param plaintext_length        Total payload length in bytes.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_psa_ccm_set_lengths(nvt_aead_operation_t *operation,
                                     size_t additional_data_length,
                                     size_t plaintext_length)
{
    if ((operation == NULL) || (operation->active == 0u))
    {
        return PSA_ERROR_BAD_STATE;
    }

    if ((operation->multipart_lengths_set != 0u) ||
            (operation->multipart_aad_length != 0u) ||
            (operation->multipart_data_length != 0u))
    {
        return PSA_ERROR_BAD_STATE;
    }

    if ((operation->multipart_nonce_set != 0u) &&
            !nvt_psa_ccm_length_fits(plaintext_length, operation->multipart_nonce_length))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    operation->multipart_aad_expected = additional_data_length;
    operation->multipart_data_expected = plaintext_length;
    operation->multipart_lengths_set = 1u;
    return PSA_SUCCESS;
}

/**
 * @brief Finish multipart CCM encryption and output the authentication tag.
 * @param operation          Active encryption context.
 * @param ciphertext         No final ciphertext is emitted by this helper.
 * @param ciphertext_size    Ciphertext buffer capacity.
 * @param ciphertext_length  Receives the final ciphertext length (zero here).
 * @param tag                Output authentication-tag buffer.
 * @param tag_size           Tag buffer capacity in bytes.
 * @param tag_length         Receives the tag length.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_psa_ccm_finish(nvt_aead_operation_t *operation,
                                uint8_t *ciphertext,
                                size_t ciphertext_size,
                                size_t *ciphertext_length,
                                uint8_t *tag,
                                size_t tag_size,
                                size_t *tag_length)
{
    psa_status_t status;

    (void) ciphertext;
    (void) ciphertext_size;

    if ((ciphertext_length == NULL) || (tag_length == NULL))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    *ciphertext_length = 0u;
    *tag_length = 0u;

    if ((operation == NULL) || (operation->active == 0u) ||
            (operation->is_encrypt == 0u) ||
            (operation->multipart_nonce_set == 0u))
    {
        return PSA_ERROR_BAD_STATE;
    }

    if (tag == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (tag_size < operation->tag_length)
    {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    status = nvt_psa_ccm_final_tag(operation, tag);

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    *tag_length = operation->tag_length;
    return PSA_SUCCESS;
}
