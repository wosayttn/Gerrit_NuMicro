/**************************************************************************//**
 * @file     nvt_ecc_driver_entrypoints.c
 * @version  V1.00
 * @brief    NVT ECC driver entrypoints source file
 * @details  PSA transparent-driver entrypoints for NVT hardware ECC operations.
 *           This file maps PSA key representations to the NVT ECC helper and
 *           manages the shared CRPT lock and ECC interrupt lifecycle.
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

#include "nvt_ecc_driver_entrypoints.h"

#if defined(MBEDTLS_PSA_NVT_ECC_DRIVER_ENABLED)

#include <string.h>

#include "nvt_crpt.h"
#include "nvt_psa_ecc.h"
#include "NuMicro.h"
#include "mbedtls/private/ecp.h"
#include "psa_util_internal.h"

static psa_key_type_t nvt_ecc_public_key_type(psa_key_type_t key_type)
{
    const psa_key_type_t pair_mask =
        (psa_key_type_t) ~PSA_KEY_TYPE_CATEGORY_FLAG_PAIR;

    return key_type & pair_mask;
}

static psa_key_type_t nvt_ecc_base_key_type(psa_key_type_t key_type)
{
    const psa_key_type_t curve_mask =
        (psa_key_type_t) ~PSA_KEY_TYPE_ECC_CURVE_MASK;

    return key_type & curve_mask;
}

static psa_ecc_family_t nvt_ecc_family_from_key_type(psa_key_type_t key_type)
{
    const psa_key_type_t public_type = nvt_ecc_public_key_type(key_type);
    const psa_key_type_t base_type = nvt_ecc_base_key_type(public_type);

    if ((base_type == PSA_KEY_TYPE_ECC_PUBLIC_KEY_BASE) ||
            (base_type == PSA_KEY_TYPE_SPAKE2P_PUBLIC_KEY_BASE))
    {
        return (psa_ecc_family_t)(key_type & PSA_KEY_TYPE_ECC_CURVE_MASK);
    }

    return (psa_ecc_family_t) 0;
}

static int nvt_ecc_is_key_pair(psa_key_type_t key_type)
{
    return nvt_ecc_base_key_type(key_type) == PSA_KEY_TYPE_ECC_KEY_PAIR_BASE;
}

static int is_x25519_key(const psa_key_attributes_t *attributes)
{
    return (nvt_ecc_family_from_key_type(psa_get_key_type(attributes)) == PSA_ECC_FAMILY_MONTGOMERY) &&
           (psa_get_key_bits(attributes) == 255U);
}

/**
 * @brief Enable the NVT ECC interrupt and its NVIC line.
 * @return PSA_SUCCESS.
 */
psa_status_t nvt_ecc_driver_init(void)
{
    ECC_ENABLE_INT(CRPT);
    NVIC_EnableIRQ(CRPT_IRQn);
    return PSA_SUCCESS;
}

/** @brief Disable the NVT ECC interrupt. */
void nvt_ecc_driver_free(void)
{
    ECC_DISABLE_INT(CRPT);
}

/** @brief Dispatch the ECC interrupt to the NuMicro ECC driver ISR. */
void nvt_ecc_driver_isr(void)
{
    /* ECC_DriverISR() checks the ECC status bits itself, so it is safe to
     * call unconditionally from the shared CRPT_IRQHandler. */
    ECC_DriverISR(CRPT);
}

/* Maps a PSA ECC key (family + bits) to the matching StdDriver curve id.
 * Returns CURVE_UNDEF for families/sizes the HW doesn't expose (including
 * Montgomery, which goes through nvt_x25519() instead, and any family not in
 * the NIST/Koblitz/Brainpool set below - see nvt_psa_ecc.h). */
static E_ECC_CURVE curve_from_attributes(const psa_key_attributes_t *attributes)
{
    psa_ecc_family_t family = nvt_ecc_family_from_key_type(psa_get_key_type(attributes));
    size_t bits = psa_get_key_bits(attributes);

    if (family == PSA_ECC_FAMILY_SECP_R1)
    {
        switch (bits)
        {
            case 192:
                return CURVE_P_192;

            case 224:
                return CURVE_P_224;

            case 256:
                return CURVE_P_256;

            case 384:
                return CURVE_P_384;

            case 521:
                return CURVE_P_521;

            default:
                break;
        }
    }
    else if (family == PSA_ECC_FAMILY_SECP_K1)
    {
        switch (bits)
        {
            case 192:
                return CURVE_KO_192;

            case 224:
                return CURVE_KO_224;

            case 256:
                return CURVE_KO_256;

            default:
                break;
        }
    }
    else if (family == PSA_ECC_FAMILY_SECT_R1)
    {
        switch (bits)
        {
            case 163:
                return CURVE_B_163;

            case 233:
                return CURVE_B_233;

            case 283:
                return CURVE_B_283;

            case 409:
                return CURVE_B_409;

            case 571:
                return CURVE_B_571;

            default:
                break;
        }
    }
    else if (family == PSA_ECC_FAMILY_SECT_K1)
    {
        switch (bits)
        {
            case 163:
                return CURVE_K_163;

            case 233:
                return CURVE_K_233;

            case 283:
                return CURVE_K_283;

            case 409:
                return CURVE_K_409;

            case 571:
                return CURVE_K_571;

            default:
                break;
        }
    }
    else
    {
        if (family == PSA_ECC_FAMILY_BRAINPOOL_P_R1)
        {
            switch (bits)
            {
                case 256:
                    return CURVE_BP_256;

                case 384:
                    return CURVE_BP_384;

                case 512:
                    return CURVE_BP_512;

                default:
                    break;
            }
        }
    }

    return CURVE_UNDEF;
}

/* Rejects peer points that are not on the curve (invalid-curve attack).
 * Curves with no software group in this tree cannot be checked, so the
 * request is declined rather than computed on an unvalidated point. */
static psa_status_t check_peer_point(const psa_key_attributes_t *attributes,
                                     const uint8_t *point, size_t point_length)
{
    mbedtls_ecp_group_id id = mbedtls_ecc_group_from_psa(
                                  nvt_ecc_family_from_key_type(psa_get_key_type(attributes)),
                                  psa_get_key_bits(attributes));
    mbedtls_ecp_group group;
    mbedtls_ecp_point q;
    int ret;

    if (id == MBEDTLS_ECP_DP_NONE)
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    mbedtls_ecp_group_init(&group);
    mbedtls_ecp_point_init(&q);
    ret = mbedtls_ecp_group_load(&group, id);

    if (ret == 0)
    {
        ret = mbedtls_ecp_point_read_binary(&group, &q, point, point_length);
    }

    if (ret == 0)
    {
        ret = mbedtls_ecp_check_pubkey(&group, &q);
    }

    mbedtls_ecp_point_free(&q);
    mbedtls_ecp_group_free(&group);

    return (ret == 0) ? PSA_SUCCESS : PSA_ERROR_INVALID_ARGUMENT;
}

static psa_status_t sign_hash_unlocked(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *hash, size_t hash_length,
    uint8_t *signature, size_t signature_size, size_t *signature_length)
{
    E_ECC_CURVE curve = curve_from_attributes(attributes);
    size_t n_bytes = nvt_ecc_curve_bytes(curve);

    /* The HW draws k from the TRNG, so deterministic ECDSA (RFC 6979) falls back to software. */
    if (!PSA_ALG_IS_RANDOMIZED_ECDSA(alg) || (n_bytes == 0U) ||
            !nvt_ecc_is_key_pair(psa_get_key_type(attributes)))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if ((key_buffer_size != n_bytes) || (signature_size < (2U * n_bytes)))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    return nvt_ecc_sign_hash(curve, key_buffer, key_buffer_size, hash, hash_length,
                             signature, signature_size, signature_length);
}

/**
 * @brief Sign a precomputed hash with a supported randomized ECDSA algorithm.
 * @param attributes        PSA key attributes describing the ECC key pair.
 * @param key_buffer        Raw private-key representation.
 * @param key_buffer_size   Private-key buffer size in bytes.
 * @param alg               PSA signature algorithm.
 * @param hash              Hash bytes to sign.
 * @param hash_length       Hash length in bytes.
 * @param signature         Output signature buffer in raw r || s format.
 * @param signature_size    Signature buffer capacity in bytes.
 * @param signature_length  Receives the signature length.
 * @return PSA_SUCCESS on success, PSA_ERROR_NOT_SUPPORTED when this driver
 *         does not support the key or algorithm, or another PSA error status.
 */
psa_status_t nvt_ecc_transparent_sign_hash(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *hash, size_t hash_length,
    uint8_t *signature, size_t signature_size, size_t *signature_length)
{
    psa_status_t status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = sign_hash_unlocked(attributes, key_buffer, key_buffer_size, alg,
                                hash, hash_length,
                                signature, signature_size, signature_length);
    nvt_crpt_release();
    return status;
}

static psa_status_t verify_hash_unlocked(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *hash, size_t hash_length,
    const uint8_t *signature, size_t signature_length)
{
    E_ECC_CURVE curve = curve_from_attributes(attributes);
    size_t n_bytes = nvt_ecc_curve_bytes(curve);
    uint8_t qx[NVT_ECC_MAX_BYTES];
    uint8_t qy[NVT_ECC_MAX_BYTES];
    size_t qx_len;
    size_t qy_len;

    if (!PSA_ALG_IS_ECDSA(alg) || (n_bytes == 0U))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (signature_length != (2U * n_bytes))
    {
        return PSA_ERROR_INVALID_SIGNATURE;
    }

    if (nvt_ecc_is_key_pair(psa_get_key_type(attributes)))
    {
        psa_status_t status;

        if (key_buffer_size != n_bytes)
        {
            return PSA_ERROR_INVALID_ARGUMENT;
        }

        status = nvt_ecc_compute_public_key(curve, key_buffer, key_buffer_size,
                                            qx, sizeof(qx), &qx_len, qy, sizeof(qy), &qy_len);

        if (status != PSA_SUCCESS)
        {
            return status;
        }

        return nvt_ecc_verify_hash(curve, qx, qx_len, qy, qy_len,
                                   hash, hash_length, signature, signature_length);
    }

    if ((key_buffer_size != (1U + (2U * n_bytes))) || (key_buffer[0] != 0x04U))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    return nvt_ecc_verify_hash(curve, &key_buffer[1u], n_bytes,
                               &key_buffer[1u + n_bytes], n_bytes,
                               hash, hash_length, signature, signature_length);
}

/**
 * @brief Verify a precomputed hash and raw r || s ECDSA signature.
 * @param attributes        PSA key attributes describing the ECC public key or key pair.
 * @param key_buffer        Public-key or key-pair representation.
 * @param key_buffer_size   Key buffer size in bytes.
 * @param alg               PSA signature algorithm.
 * @param hash              Hash bytes to verify.
 * @param hash_length       Hash length in bytes.
 * @param signature         Signature in raw r || s format.
 * @param signature_length  Signature length in bytes.
 * @return PSA_SUCCESS for a valid signature, PSA_ERROR_NOT_SUPPORTED when the
 *         driver does not support the key or algorithm, or another PSA error.
 */
psa_status_t nvt_ecc_transparent_verify_hash(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *hash, size_t hash_length,
    const uint8_t *signature, size_t signature_length)
{
    psa_status_t status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = verify_hash_unlocked(attributes, key_buffer, key_buffer_size, alg,
                                  hash, hash_length, signature, signature_length);
    nvt_crpt_release();
    return status;
}

/* Anything nvt_x25519() can't take (other sizes, small-order or twist peers) goes
 * to the builtin, which owns those error codes. The caller holds the CRPT guard. */
static psa_status_t x25519_key_agreement(psa_algorithm_t alg,
                                         const uint8_t *key_buffer, size_t key_buffer_size,
                                         const uint8_t *peer_key, size_t peer_key_length,
                                         uint8_t *shared_secret, size_t shared_secret_size,
                                         size_t *shared_secret_length)
{
    psa_status_t status;

    if ((alg != PSA_ALG_ECDH) || (key_buffer_size != NVT_X25519_BYTES) ||
            (peer_key_length != NVT_X25519_BYTES) || (shared_secret_size < NVT_X25519_BYTES))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    status = nvt_x25519(key_buffer, peer_key, shared_secret);

    if (status == PSA_SUCCESS)
    {
        *shared_secret_length = NVT_X25519_BYTES;
    }

    return status;
}

static psa_status_t x25519_export_public_key(const uint8_t *key_buffer, size_t key_buffer_size,
                                             uint8_t *data, size_t data_size, size_t *data_length)
{
    uint8_t base_u[NVT_X25519_BYTES];
    psa_status_t status;

    if (key_buffer_size != NVT_X25519_BYTES)
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (data_size < NVT_X25519_BYTES)
    {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    (void) memset(base_u, 0, sizeof(base_u));
    base_u[0] = 9U;
    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = nvt_x25519(key_buffer, base_u, data);
    nvt_crpt_release();

    if (status == PSA_SUCCESS)
    {
        *data_length = NVT_X25519_BYTES;
    }

    return status;
}

/**
 * @brief Derive a shared secret after validating the peer ECC point.
 * @param attributes            PSA ECC key attributes.
 * @param key_buffer            Private scalar in big-endian form.
 * @param key_buffer_size       Private-scalar size in bytes.
 * @param alg                   PSA key-agreement algorithm.
 * @param peer_key              SEC1 uncompressed peer point.
 * @param peer_key_length       Peer-point size in bytes.
 * @param shared_secret         Output buffer for the derived secret.
 * @param shared_secret_size    Capacity of \p shared_secret in bytes.
 * @param shared_secret_length  Receives the shared-secret length.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 *
 * @static_deviation
 * <b>Rule:</b>          MISRA C:2012 Rule 7.2<br>
 * <b>Justification:</b> PSA_ALG_IS_ECDH expands an unsigned integer literal
 *                       from the pinned upstream PSA headers.
 */
static psa_status_t key_agreement_unlocked(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *peer_key, size_t peer_key_length,
    uint8_t *shared_secret, size_t shared_secret_size, size_t *shared_secret_length)
{
    E_ECC_CURVE curve = curve_from_attributes(attributes);
    size_t n_bytes = nvt_ecc_curve_bytes(curve);
    psa_status_t status;

    if (is_x25519_key(attributes))
    {
        return x25519_key_agreement(alg, key_buffer, key_buffer_size, peer_key, peer_key_length,
                                    shared_secret, shared_secret_size, shared_secret_length);
    }

    /* cppcheck-suppress misra-c2012-7.2 */
    if (!PSA_ALG_IS_ECDH(alg) || (n_bytes == 0U))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if ((key_buffer_size != n_bytes) ||
            (peer_key_length != (1U + (2U * n_bytes))) || (peer_key[0] != 0x04U) ||
            (shared_secret_size < n_bytes))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    status = check_peer_point(attributes, peer_key, peer_key_length);

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    return nvt_ecdh_key_agreement(curve, key_buffer, key_buffer_size,
                                  &peer_key[1u], n_bytes,
                                  &peer_key[1u + n_bytes], n_bytes,
                                  shared_secret, shared_secret_size, shared_secret_length);
}

/**
 * @brief Derive an ECDH shared secret from a private key and peer public point.
 * @param attributes            PSA attributes for the private ECC key.
 * @param key_buffer            Private-key representation.
 * @param key_buffer_size       Private-key buffer size in bytes.
 * @param alg                   PSA key-agreement algorithm.
 * @param peer_key              Peer public point in uncompressed format.
 * @param peer_key_length       Peer public-key length in bytes.
 * @param shared_secret         Output shared-secret buffer.
 * @param shared_secret_size    Shared-secret buffer capacity in bytes.
 * @param shared_secret_length  Receives the shared-secret length.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_ecc_transparent_key_agreement(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    psa_algorithm_t alg,
    const uint8_t *peer_key, size_t peer_key_length,
    uint8_t *shared_secret, size_t shared_secret_size, size_t *shared_secret_length)
{
    psa_status_t status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = key_agreement_unlocked(attributes, key_buffer, key_buffer_size, alg,
                                    peer_key, peer_key_length,
                                    shared_secret, shared_secret_size, shared_secret_length);
    nvt_crpt_release();
    return status;
}

/**
 * @brief Generate an ECC key pair and its uncompressed public point.
 * @param attributes            PSA attributes selecting the key curve.
 * @param key_buffer            Output private-key buffer.
 * @param key_buffer_size       Private-key buffer capacity in bytes.
 * @param key_buffer_length     Receives the private-key length.
 * @param pubkey_buffer         Output uncompressed public-key buffer.
 * @param pubkey_buffer_size    Public-key buffer capacity in bytes.
 * @param pubkey_buffer_length  Receives the public-key length.
 * @return PSA_SUCCESS on success, PSA_ERROR_NOT_SUPPORTED for an unsupported
 *         curve, or another PSA error status.
 */
psa_status_t nvt_ecc_transparent_generate_key_pair(
    const psa_key_attributes_t *attributes,
    uint8_t *key_buffer, size_t key_buffer_size, size_t *key_buffer_length,
    uint8_t *pubkey_buffer, size_t pubkey_buffer_size, size_t *pubkey_buffer_length)
{
    E_ECC_CURVE curve = curve_from_attributes(attributes);
    size_t n_bytes = nvt_ecc_curve_bytes(curve);
    size_t qx_len;
    size_t qy_len;
    psa_status_t status;

    if (n_bytes == 0U)
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if ((key_buffer_size < n_bytes) || (pubkey_buffer_size < (1U + (2U * n_bytes))))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = nvt_ecc_generate_keypair(curve, key_buffer, key_buffer_size, key_buffer_length,
                                      &pubkey_buffer[1u], n_bytes, &qx_len,
                                      &pubkey_buffer[1u + n_bytes], n_bytes, &qy_len);
    nvt_crpt_release();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    pubkey_buffer[0] = 0x04;
    *pubkey_buffer_length = 1U + qx_len + qy_len;
    return PSA_SUCCESS;
}

/**
 * @brief Generate an ECC key pair and retain its private-key representation.
 * @param attributes         PSA attributes selecting the ECC key-pair type and curve.
 * @param key_buffer         Output private-key buffer.
 * @param key_buffer_size    Private-key buffer capacity in bytes.
 * @param key_buffer_length  Receives the private-key length.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_ecc_transparent_generate_key(
    const psa_key_attributes_t *attributes,
    uint8_t *key_buffer, size_t key_buffer_size, size_t *key_buffer_length)
{
    uint8_t pubkey[1U + (2U * NVT_ECC_MAX_BYTES)];
    size_t pubkey_length;

    if (!nvt_ecc_is_key_pair(psa_get_key_type(attributes)))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    return nvt_ecc_transparent_generate_key_pair(attributes,
                                                 key_buffer, key_buffer_size, key_buffer_length,
                                                 pubkey, sizeof(pubkey), &pubkey_length);
}

/**
 * @brief Derive and export the public point associated with an ECC key pair.
 * @param attributes       PSA attributes describing the key pair and curve.
 * @param key_buffer       Private-key representation.
 * @param key_buffer_size  Private-key buffer size in bytes.
 * @param data             Output buffer for an uncompressed public point.
 * @param data_size        Output buffer capacity in bytes.
 * @param data_length      Receives the encoded public-key length.
 * @return PSA_SUCCESS on success, PSA_ERROR_BUFFER_TOO_SMALL if the output
 *         buffer is insufficient, or another PSA error status.
 */
psa_status_t nvt_ecc_transparent_export_public_key(
    const psa_key_attributes_t *attributes,
    const uint8_t *key_buffer, size_t key_buffer_size,
    uint8_t *data, size_t data_size, size_t *data_length)
{
    E_ECC_CURVE curve = curve_from_attributes(attributes);
    size_t n_bytes = nvt_ecc_curve_bytes(curve);
    size_t qx_len;
    size_t qy_len;
    psa_status_t status;

    if (is_x25519_key(attributes) && nvt_ecc_is_key_pair(psa_get_key_type(attributes)))
    {
        return x25519_export_public_key(key_buffer, key_buffer_size, data, data_size, data_length);
    }

    /* Public keys are already in export format; the core copies them itself. */
    if ((n_bytes == 0U) || !nvt_ecc_is_key_pair(psa_get_key_type(attributes)))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (key_buffer_size != n_bytes)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (data_size < (1U + (2U * n_bytes)))
    {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = nvt_ecc_compute_public_key(curve, key_buffer, key_buffer_size,
                                        &data[1u], n_bytes, &qx_len,
                                        &data[1u + n_bytes], n_bytes, &qy_len);
    nvt_crpt_release();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    data[0] = 0x04;
    *data_length = 1U + qx_len + qy_len;
    return PSA_SUCCESS;
}

#endif /* MBEDTLS_PSA_NVT_ECC_DRIVER_ENABLED */
