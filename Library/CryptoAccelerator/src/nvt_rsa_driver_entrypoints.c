/**************************************************************************//**
 * @file     nvt_rsa_driver_entrypoints.c
 * @version  V1.00
 * @brief    NVT RSA driver entrypoints source file
 * @details  PSA transparent-driver entrypoints for NVT RSA operations.
 *           Supported operations are dispatched to the NVT RSA helper;
 *           unsupported key sizes or algorithms are reported to the PSA driver
 *           framework.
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

#include "nvt_rsa_driver_entrypoints.h"

#if defined(MBEDTLS_PSA_NVT_RSA_DRIVER_ENABLED)

#include <string.h>

#include "nvt_crpt.h"
#include "nvt_psa_rsa.h"
#include "mbedtls/asn1.h"
#include "mbedtls/platform_util.h"

/**
 * @brief Raw RSA key material extracted from PSA's DER key buffer.
 * @details Integer components are stored in big-endian byte order. The
 * modulus and exponent lengths describe the active key material.
 */
typedef struct
{
    uint8_t n[NVT_RSA_MAX_BYTES];
    uint8_t e[NVT_RSA_MAX_BYTES];
    uint8_t d[NVT_RSA_MAX_BYTES];
    uint8_t p[NVT_RSA_MAX_BYTES / 2U];
    uint8_t q[NVT_RSA_MAX_BYTES / 2U];
    size_t n_len;
    size_t e_len;
} nvt_rsa_raw_key_t;

/* Only touched while the CRPT busy guard is held. */
static nvt_rsa_raw_key_t s_key;

/**
 * @brief Initialize the NVT RSA driver.
 * @return PSA_SUCCESS.
 */
psa_status_t nvt_rsa_driver_init(void)
{
    return PSA_SUCCESS;
}

/** @brief Release resources owned by the NVT RSA driver. */
void nvt_rsa_driver_free(void)
{
}

static int is_hw_key_size(size_t n_len)
{
    return (n_len == 128U) || (n_len == 256U) ||
           (n_len == 384U) || (n_len == 512U);
}

static int next_tag(const uint8_t *buffer, size_t buffer_size, size_t *offset,
                    size_t *len, uint8_t expected_tag)
{
    uint8_t first_length;

    if ((*offset >= buffer_size) || (buffer[*offset] != expected_tag))
    {
        return -1;
    }

    (*offset)++;

    if (*offset >= buffer_size)
    {
        return -1;
    }

    first_length = buffer[*offset];
    (*offset)++;

    if ((first_length & 0x80U) == 0U)
    {
        *len = first_length;
    }
    else
    {
        size_t length_bytes;
        size_t index;

        switch (first_length)
        {
            case 0x81U:
                length_bytes = 1U;
                break;

            case 0x82U:
                length_bytes = 2U;
                break;

            case 0x83U:
                length_bytes = 3U;
                break;

            case 0x84U:
                length_bytes = 4U;
                break;

            default:
                return -1;
        }

        if ((length_bytes > sizeof(size_t)) ||
                (length_bytes > (buffer_size - *offset)))
        {
            return -1;
        }

        *len = 0U;

        for (index = 0U; index < length_bytes; index++)
        {
            *len = (*len << 8) | buffer[*offset];
            (*offset)++;
        }
    }

    if (*len > (buffer_size - *offset))
    {
        return -1;
    }

    return 0;
}

/* Reads the next DER INTEGER as unsigned big-endian bytes (leading zeros dropped). */
static int next_integer(const uint8_t *buffer, size_t buffer_size,
                        size_t *offset, const uint8_t **value, size_t *len)
{
    size_t content_end;

    if (next_tag(buffer, buffer_size, offset, len,
                 (uint8_t) MBEDTLS_ASN1_INTEGER) != 0)
    {
        return -1;
    }

    content_end = *offset + *len;

    while ((*len > 0U) && (buffer[*offset] == 0U))
    {
        (*offset)++;
        (*len)--;
    }

    *value = &buffer[*offset];
    *offset = content_end;

    return ((*len == 0U) ? -1 : 0);
}

static int next_integer_value(const uint8_t *buffer, size_t buffer_size,
                              size_t *offset, int *value)
{
    size_t content_start;
    size_t content_end;
    size_t len;
    size_t index;
    int parsed_value = 0;

    if ((next_tag(buffer, buffer_size, offset, &len,
                  (uint8_t) MBEDTLS_ASN1_INTEGER) != 0) ||
            (len == 0U))
    {
        return -1;
    }

    content_start = *offset;
    content_end = content_start + len;

    if ((buffer[content_start] & 0x80U) != 0U)
    {
        return -1;
    }

    while ((len > 0U) && (buffer[*offset] == 0U))
    {
        (*offset)++;
        len--;
    }

    if ((len > sizeof(int)) ||
            ((len == sizeof(int)) && ((buffer[*offset] & 0x80U) != 0U)))
    {
        return -1;
    }

    for (index = *offset; index < content_end; index++)
    {
        uint8_t integer_byte = buffer[index];
        parsed_value = (parsed_value * 256) + (int) integer_byte;
    }

    *value = parsed_value;
    *offset = content_end;
    return 0;
}

static int copy_padded(const uint8_t *value, size_t len, uint8_t *out, size_t size)
{
    if (len > size)
    {
        return -1;
    }

    (void) memset(out, 0, size - len);
    (void) memcpy(&out[size - len], value, len);
    return 0;
}

/* Extracts raw n/e(/d/p/q) from PSA's PKCS#1 DER key buffer into s_key. The key
 * was already fully validated by psa_import_key(), so it is not re-checked here.
 * Unbalanced keys (|p| or |q| > n_len/2) and sizes the engine lacks return
 * NOT_SUPPORTED so software handles them. */
static psa_status_t load_key(const psa_key_attributes_t *attributes,
                             const uint8_t *key_buffer, size_t key_buffer_size,
                             int need_private)
{
    size_t offset = 0U;
    const uint8_t *value;
    size_t len;
    size_t half;
    int version;
    const uint8_t sequence_tag = (uint8_t) 0x30U;

    if (next_tag(key_buffer, key_buffer_size, &offset, &len, sequence_tag) != 0)
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if ((psa_get_key_type(attributes) == PSA_KEY_TYPE_RSA_KEY_PAIR) &&
            (next_integer_value(key_buffer, key_buffer_size, &offset, &version) != 0))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if ((next_integer(key_buffer, key_buffer_size, &offset, &value, &len) != 0) ||
            (!is_hw_key_size(len)))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    s_key.n_len = len;
    half = len / 2U;
    (void) memcpy(s_key.n, value, len);

    if ((next_integer(key_buffer, key_buffer_size, &offset, &value, &len) != 0) ||
            (len > s_key.n_len))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    s_key.e_len = len;
    (void) memcpy(s_key.e, value, len);

    if (!need_private)
    {
        return PSA_SUCCESS;
    }

    if ((next_integer(key_buffer, key_buffer_size, &offset, &value, &len) != 0) ||
            (copy_padded(value, len, s_key.d, s_key.n_len) != 0) ||
            (next_integer(key_buffer, key_buffer_size, &offset, &value, &len) != 0) ||
            (copy_padded(value, len, s_key.p, half) != 0) ||
            (next_integer(key_buffer, key_buffer_size, &offset, &value, &len) != 0) ||
            (copy_padded(value, len, s_key.q, half) != 0))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    return PSA_SUCCESS;
}

/**
 * @brief Zeroize the active RSA key material.
 * @return None.
 *
 * @static_deviation
 * <b>Rule:</b>          MISRA C:2012 Rule 17.3<br>
 * <b>Justification:</b> The canonical platform_util.h is included. The
 *                       --force configuration MBEDTLS_TEST_DEFINES_ZEROIZE
 *                       intentionally omits this function prototype.
 */
static void wipe_key(void)
{
    /* cppcheck-suppress misra-c2012-17.3 */
    mbedtls_platform_zeroize(&s_key, sizeof(s_key));
}

/* RFC 8017 standard salt: as long as the hash, shortened only if the key is too small. */
static size_t pss_standard_salt_len(size_t n_len, size_t hash_length)
{
    size_t room = n_len - 2U - hash_length;
    return (room > hash_length) ? hash_length : room;
}

static int is_hw_hash(psa_algorithm_t hash_alg)
{
    return nvt_rsa_hash_len(hash_alg) != 0U;
}

/* Hash carried by a hash-and-sign or OAEP algorithm (both keep it in the low byte). */
static psa_algorithm_t alg_hash(psa_algorithm_t alg)
{
    return (alg & PSA_ALG_HASH_MASK) | PSA_ALG_CATEGORY_HASH;
}

static int is_hw_sign_alg(psa_algorithm_t alg)
{
    return (PSA_ALG_IS_RSA_PSS_STANDARD_SALT(alg) ||
            (PSA_ALG_IS_RSA_PKCS1V15_SIGN(alg) && (alg != PSA_ALG_RSA_PKCS1V15_SIGN_RAW))) &&
           is_hw_hash(alg_hash(alg));
}

static int is_hw_crypt_alg(psa_algorithm_t alg)
{
    return PSA_ALG_IS_RSA_OAEP(alg) && is_hw_hash(alg_hash(alg));
}

static int is_rsa_key_type(psa_key_type_t key_type)
{
    return (key_type == PSA_KEY_TYPE_RSA_PUBLIC_KEY) ||
           (key_type == PSA_KEY_TYPE_RSA_KEY_PAIR);
}

static psa_status_t sign_hash_locked(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *hash,
    uint8_t *signature, size_t signature_size, size_t *signature_length)
{
    const psa_algorithm_t hash_alg = alg_hash(alg);
    const size_t hash_length = nvt_rsa_hash_len(hash_alg);
    size_t half;
    psa_status_t status = load_key(attributes, key_buffer, key_buffer_size, 1);

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    if (signature_size < s_key.n_len)
    {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    half = s_key.n_len / 2U;

    if (PSA_ALG_IS_RSA_PKCS1V15_SIGN(alg))
    {
        return nvt_rsa_sign_pkcs1v15_protected(s_key.n, s_key.n_len, s_key.p, half,
                                               s_key.q, half, s_key.d, s_key.n_len,
                                               hash_alg, hash, hash_length,
                                               signature, signature_size, signature_length);
    }

    return nvt_rsa_sign_pss_protected(s_key.n, s_key.n_len, s_key.p, half,
                                      s_key.q, half, s_key.d, s_key.n_len,
                                      hash_alg, hash, hash_length,
                                      pss_standard_salt_len(s_key.n_len, hash_length),
                                      signature, signature_size, signature_length);
}

/**
 * @brief Sign a precomputed SHA-1/224/256/384/512 hash with a supported RSA key pair.
 * @param attributes        PSA RSA key attributes.
 * @param key_buffer        PKCS#1 DER RSA private-key representation.
 * @param key_buffer_size   Private-key representation size in bytes.
 * @param alg               Supported RSA signature algorithm.
 * @param hash              Digest to sign.
 * @param hash_length       Digest length in bytes; must match the algorithm's hash.
 * @param signature         Output signature buffer.
 * @param signature_size    Signature buffer capacity in bytes.
 * @param signature_length  Receives the signature length.
 * @return PSA_SUCCESS on success, PSA_ERROR_NOT_SUPPORTED when this driver
 *         does not support the key or algorithm, or another PSA error status.
 */
psa_status_t nvt_rsa_transparent_sign_hash(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *hash, size_t hash_length,
    uint8_t *signature, size_t signature_size, size_t *signature_length)
{
    psa_status_t status;

    if ((psa_get_key_type(attributes) != PSA_KEY_TYPE_RSA_KEY_PAIR) ||
            (!is_hw_sign_alg(alg)))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (hash_length != nvt_rsa_hash_len(alg_hash(alg)))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = sign_hash_locked(attributes, key_buffer, key_buffer_size, alg, hash,
                              signature, signature_size, signature_length);
    wipe_key();
    nvt_crpt_release();
    return status;
}

static psa_status_t verify_hash_locked(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *hash,
    const uint8_t *signature, size_t signature_length)
{
    const psa_algorithm_t hash_alg = alg_hash(alg);
    const size_t hash_length = nvt_rsa_hash_len(hash_alg);
    psa_status_t status = load_key(attributes, key_buffer, key_buffer_size, 0);

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    if (signature_length != s_key.n_len)
    {
        return PSA_ERROR_INVALID_SIGNATURE;
    }

    if (PSA_ALG_IS_RSA_PKCS1V15_SIGN(alg))
    {
        return nvt_rsa_verify_pkcs1v15(s_key.n, s_key.n_len, s_key.e, s_key.e_len,
                                       hash_alg, hash, hash_length,
                                       signature, signature_length);
    }

    return nvt_rsa_verify_pss(s_key.n, s_key.n_len, s_key.e, s_key.e_len,
                              hash_alg, hash, hash_length,
                              pss_standard_salt_len(s_key.n_len, hash_length),
                              signature, signature_length);
}

/**
 * @brief Verify a precomputed SHA-1/224/256/384/512 hash with an RSA public key or key pair.
 * @param attributes        PSA RSA key attributes.
 * @param key_buffer        PKCS#1 DER RSA public-key or key-pair representation.
 * @param key_buffer_size   Key representation size in bytes.
 * @param alg               Supported RSA signature algorithm.
 * @param hash              Digest to verify.
 * @param hash_length       Digest length in bytes; must match the algorithm's hash.
 * @param signature         Signature to verify.
 * @param signature_length  Signature length in bytes.
 * @return PSA_SUCCESS for a valid signature, PSA_ERROR_NOT_SUPPORTED when this
 *         driver does not support the key or algorithm, or another PSA error.
 */
psa_status_t nvt_rsa_transparent_verify_hash(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *hash, size_t hash_length,
    const uint8_t *signature, size_t signature_length)
{
    psa_status_t status;

    if ((!is_rsa_key_type(psa_get_key_type(attributes))) ||
            (!is_hw_sign_alg(alg)))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (hash_length != nvt_rsa_hash_len(alg_hash(alg)))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = verify_hash_locked(attributes, key_buffer, key_buffer_size, alg, hash,
                                signature, signature_length);
    wipe_key();
    nvt_crpt_release();
    return status;
}

static psa_status_t encrypt_locked(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t hash_alg,
    const uint8_t *input, size_t input_length,
    const uint8_t *label, size_t label_length,
    uint8_t *output, size_t output_size, size_t *output_length)
{
    psa_status_t status = load_key(attributes, key_buffer, key_buffer_size, 0);

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    /* Keys too small for OAEP with this hash get builtin's canonical error. */
    if (s_key.n_len < ((2U * nvt_rsa_hash_len(hash_alg)) + 2U))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (output_size < s_key.n_len)
    {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    return nvt_rsa_oaep_encrypt(s_key.n, s_key.n_len, s_key.e, s_key.e_len, hash_alg,
                                label, label_length, input, input_length,
                                output, output_size, output_length);
}

/**
 * @brief Encrypt a short message with the supported RSA OAEP algorithm.
 * @param attributes       PSA RSA public-key or key-pair attributes.
 * @param key_buffer       PKCS#1 DER RSA key representation.
 * @param key_buffer_size  Key representation size in bytes.
 * @param alg              Supported RSA OAEP algorithm.
 * @param input            Plaintext input.
 * @param input_length     Plaintext length in bytes.
 * @param salt             OAEP label bytes.
 * @param salt_length      OAEP label length in bytes.
 * @param output           Ciphertext output buffer.
 * @param output_size      Output buffer capacity in bytes.
 * @param output_length    Receives the ciphertext length.
 * @return PSA_SUCCESS on success, PSA_ERROR_NOT_SUPPORTED for an unsupported
 *         key or algorithm, or another PSA error status.
 */
psa_status_t nvt_rsa_transparent_asymmetric_encrypt(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *input, size_t input_length,
    const uint8_t *salt, size_t salt_length,
    uint8_t *output, size_t output_size, size_t *output_length)
{
    psa_status_t status;

    if ((!is_rsa_key_type(psa_get_key_type(attributes))) ||
            (!is_hw_crypt_alg(alg)))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = encrypt_locked(attributes, key_buffer, key_buffer_size,
                            alg_hash(alg), input, input_length,
                            salt, salt_length, output, output_size, output_length);
    wipe_key();
    nvt_crpt_release();
    return status;
}

/**
 * @brief Decrypt an RSA OAEP ciphertext into the output buffer.
 * @param attributes       PSA RSA key-pair attributes.
 * @param key_buffer       PKCS#1 DER RSA private-key representation.
 * @param key_buffer_size  Private-key representation size in bytes.
 * @param input            RSA OAEP ciphertext.
 * @param input_length     Ciphertext size in bytes.
 * @param label            OAEP label bytes.
 * @param label_length     OAEP label size in bytes.
 * @param output           Receives the plaintext.
 * @param output_size      Capacity of \p output in bytes.
 * @param output_length    Receives the plaintext length on success.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 *
 * @static_deviation
 * <b>Rule:</b>          MISRA C:2012 Rule 17.3<br>
 * <b>Justification:</b> The canonical platform_util.h is included. The
 *                       --force configuration MBEDTLS_TEST_DEFINES_ZEROIZE
 *                       intentionally omits this function prototype.
 */
static psa_status_t decrypt_locked(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t hash_alg,
    const uint8_t *input, size_t input_length,
    const uint8_t *label, size_t label_length,
    uint8_t *output, size_t output_size, size_t *output_length)
{
    static uint8_t plain[NVT_RSA_MAX_BYTES];
    size_t half;
    size_t plain_length = 0;
    psa_status_t status = load_key(attributes, key_buffer, key_buffer_size, 1);

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    if (s_key.n_len < ((2U * nvt_rsa_hash_len(hash_alg)) + 2U))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (input_length != s_key.n_len)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    half = s_key.n_len / 2U;
    /* Decode into scratch first so a short output buffer reports BUFFER_TOO_SMALL, not bad padding. */
    status = nvt_rsa_oaep_decrypt_protected(s_key.n, s_key.n_len, s_key.p, half,
                                            s_key.q, half, s_key.d, s_key.n_len, hash_alg,
                                            label, label_length, input, input_length,
                                            plain, sizeof(plain), &plain_length);

    if (status == PSA_SUCCESS)
    {
        if (plain_length > output_size)
        {
            status = PSA_ERROR_BUFFER_TOO_SMALL;
        }
        else
        {
            (void) memcpy(output, plain, plain_length);
            *output_length = plain_length;
        }
    }

    /* cppcheck-suppress misra-c2012-17.3 */
    mbedtls_platform_zeroize(plain, sizeof(plain));
    return status;
}

/**
 * @brief Decrypt an RSA OAEP ciphertext and authenticate its padding.
 * @param attributes       PSA RSA key-pair attributes.
 * @param key_buffer       PKCS#1 DER RSA private-key representation.
 * @param key_buffer_size  Private-key representation size in bytes.
 * @param alg              Supported RSA OAEP algorithm.
 * @param input            Ciphertext input.
 * @param input_length     Ciphertext length in bytes.
 * @param salt             OAEP label bytes.
 * @param salt_length      OAEP label length in bytes.
 * @param output           Plaintext output buffer.
 * @param output_size      Output buffer capacity in bytes.
 * @param output_length    Receives the plaintext length.
 * @return PSA_SUCCESS on success, PSA_ERROR_NOT_SUPPORTED for an unsupported
 *         key or algorithm, or another PSA error status.
 */
psa_status_t nvt_rsa_transparent_asymmetric_decrypt(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *input, size_t input_length,
    const uint8_t *salt, size_t salt_length,
    uint8_t *output, size_t output_size, size_t *output_length)
{
    psa_status_t status;

    if ((psa_get_key_type(attributes) != PSA_KEY_TYPE_RSA_KEY_PAIR) ||
            (!is_hw_crypt_alg(alg)))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = decrypt_locked(attributes, key_buffer, key_buffer_size,
                            alg_hash(alg), input, input_length,
                            salt, salt_length, output, output_size, output_length);
    wipe_key();
    nvt_crpt_release();
    return status;
}

#endif /* MBEDTLS_PSA_NVT_RSA_DRIVER_ENABLED */
