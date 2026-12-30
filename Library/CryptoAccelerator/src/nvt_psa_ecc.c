/**************************************************************************//**
 * @file     nvt_psa_ecc.c
 * @version  V1.00
 * @brief    NVT ECC helper source file
 * @details  Native ECC helpers for the M2354 CRPT accelerator. Implements
 *           native ECC operations using the M2354 hardware accelerator. See
 *           nvt_psa_ecc.h for API contracts and hardware preconditions.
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

#include "nvt_psa_ecc.h"
#include "nvt_crpt.h"

#include <string.h>

#include "NuMicro.h"
#include <psa/crypto.h>
#include "tf_psa_crypto_common.h"
#include "mbedtls/platform_util.h"

/* Exported by StdDriver crypto.c but not declared in crypto.h. */
int32_t ECC_Mutiply(CRPT_T *crpt, E_ECC_CURVE ecc_curve, char x1[], char y1[], char *k,
                    char x2[], char y2[]);

static void nvt_ecc_bin_to_hex(const uint8_t *bin, size_t len, char *hex)
{
    static const char nvt_ecc_hex_digits[] = "0123456789abcdef";
    size_t i;

    for (i = 0; i < len; i++)
    {
        hex[2U * i]     = nvt_ecc_hex_digits[bin[i] >> 4];
        hex[(2U * i) + 1U] = nvt_ecc_hex_digits[bin[i] & 0x0FU];
    }

    hex[2U * len] = '\0';
}

static int nvt_ecc_hex_nibble(char c)
{
    if ((c >= '0') && (c <= '9'))
    {
        return c - '0';
    }

    if ((c >= 'a') && (c <= 'f'))
    {
        return c - 'a' + 10;
    }

    if ((c >= 'A') && (c <= 'F'))
    {
        return c - 'A' + 10;
    }

    return -1;
}

/* Parses a hex string (any length <= 2*out_len, possibly odd) into a
 * big-endian buffer of out_len bytes, left-padding with zero bytes. Needed
 * because StdDriver's ECC_GetCurve()/ECC_*Signature/GeneratePublicKey/
 * GenerateSecretZ hex strings are not guaranteed to be a fixed 2*out_len
 * width for every curve (e.g. P-521's 521-bit order doesn't fill a whole
 * number of hex digits). */
static int hex_to_bin_leftpad(const char *hex, uint8_t *out, size_t out_len)
{
    const char *hex_ptr = hex;
    size_t hexlen = strlen(hex_ptr);
    size_t nbytes = (hexlen + 1U) / 2U;
    size_t pad;
    size_t i;

    if (nbytes > out_len)
    {
        return -1;
    }

    pad = out_len - nbytes;
    (void) memset(out, 0, pad);

    if ((hexlen & 1U) != 0U)
    {
        int v = nvt_ecc_hex_nibble(hex_ptr[0]);

        if (v < 0)
        {
            return -1;
        }

        out[pad] = (uint8_t) v;
        hex_ptr++;
        hexlen--;

        for (i = 0; i < (hexlen / 2U); i++)
        {
            int hi = nvt_ecc_hex_nibble(hex_ptr[2U * i]);
            int lo = nvt_ecc_hex_nibble(hex_ptr[(2U * i) + 1U]);

            if ((hi < 0) || (lo < 0))
            {
                return -1;
            }

            out[pad + 1U + i] = (uint8_t)(((uint32_t) hi << 4U) | (uint32_t) lo);
        }
    }
    else
    {
        for (i = 0; i < (hexlen / 2U); i++)
        {
            int hi = nvt_ecc_hex_nibble(hex_ptr[2U * i]);
            int lo = nvt_ecc_hex_nibble(hex_ptr[(2U * i) + 1U]);

            if ((hi < 0) || (lo < 0))
            {
                return -1;
            }

            out[pad + i] = (uint8_t)(((uint32_t) hi << 4U) | (uint32_t) lo);
        }
    }

    return 0;
}

/* Constant-time-ish big-endian unsigned compare: <0, 0, >0. Not
 * secret-independent timing critical here (order/curve constants are
 * public). */
static int compare_be(const uint8_t *a, const uint8_t *b, size_t len)
{
    size_t i;

    for (i = 0; i < len; i++)
    {
        if (a[i] != b[i])
        {
            return (a[i] < b[i]) ? -1 : 1;
        }
    }

    return 0;
}

static int is_all_zero(const uint8_t *a, size_t len)
{
    size_t i;
    uint8_t acc = 0;

    for (i = 0; i < len; i++)
    {
        acc |= a[i];
    }

    return acc == 0U;
}

/* big-endian subtract: a = a - b, a >= b required, len bytes each. */
static void sub_be(uint8_t *a, const uint8_t *b, size_t len)
{
    int borrow = 0;
    int i;

    for (i = (int) len - 1; i >= 0; i--)
    {
        int diff = (int) a[i] - (int) b[i] - borrow;

        if (diff < 0)
        {
            diff += 256;
            borrow = 1;
        }
        else
        {
            borrow = 0;
        }

        a[i] = (uint8_t) diff;
    }
}

/* Random bytes from the shared TRNG-seeded DRBG (safe under the CRPT guard). */
static int nvt_ecc_trng_random(uint8_t *out, size_t len)
{
    size_t out_len;

    return (nvt_crpt_get_random(out, len, &out_len) == PSA_SUCCESS) ? 0 : -1;
}

/* Rejection-sample a scalar in [1, n-1] from the TRNG (n = order, n_bytes wide).
 * Bits above the order's top bit are cleared first, so each try succeeds with
 * probability >= 1/2 even when the order is far below 2^(8*n_bytes). */
static psa_status_t random_scalar_in_range(const uint8_t *order, size_t n_bytes, uint8_t *out)
{
    size_t top = 0;
    uint8_t mask = (uint8_t) 0xFFU;
    int attempt;

    while ((top < n_bytes) && (order[top] == 0U))
    {
        top++;
    }

    if (top == n_bytes)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    while ((mask >> 1) >= order[top])
    {
        mask >>= 1;
    }

    for (attempt = 0; attempt < 64; attempt++)
    {
        if (nvt_ecc_trng_random(out, n_bytes) != 0)
        {
            return PSA_ERROR_HARDWARE_FAILURE;
        }

        (void) memset(out, 0, top);
        out[top] &= mask;

        if (is_all_zero(out, n_bytes))
        {
            continue;
        }

        if (compare_be(out, order, n_bytes) < 0)
        {
            return PSA_SUCCESS;
        }
    }

    return PSA_ERROR_INSUFFICIENT_ENTROPY;
}

/* Derive the SEC1 4.1.3-step-5 integer e from a hash: the leftmost
 * bitlen(n) bits of the hash, then reduced once modulo the group order. */
static void derive_e(const uint8_t *order, size_t n_bytes,
                     const uint8_t *hash, size_t hash_len, uint8_t *e)
{
    size_t use_len = (hash_len > n_bytes) ? n_bytes : hash_len;
    size_t pad = n_bytes - use_len;
    size_t order_bits = 8U * n_bytes;
    size_t i;

    (void) memset(e, 0, pad);
    (void) memcpy(&e[pad], hash, use_len);

    for (i = 0; (i < n_bytes) && (order[i] == 0U); i++)
    {
        order_bits -= 8U;
    }

    if (i < n_bytes)
    {
        uint8_t top = order[i];

        while ((top & 0x80U) == 0U)
        {
            order_bits--;
            top <<= 1;
        }
    }

    /* Only possible when use_len == n_bytes, so the shift is 0..7 bits. */
    if ((8U * use_len) > order_bits)
    {
        unsigned shift = (unsigned)((8U * use_len) - order_bits);
        uint8_t carry = 0U;

        for (i = 0; i < n_bytes; i++)
        {
            uint8_t b = e[i];
            e[i] = (uint8_t)((b >> shift) | carry);
            carry = (uint8_t)(b << (8U - shift));
        }
    }

    if (compare_be(e, order, n_bytes) >= 0)
    {
        sub_be(e, order, n_bytes);
    }
}

/* Curve25519 (Montgomery/X25519) and SM2 use different math/encodings than
 * ECDSA - see the header comment for why they are excluded here. */
static int curve_supported(E_ECC_CURVE curve)
{
    return (curve != CURVE_25519) && (curve != CURVE_SM2_256);
}

/* Bit length of a big-endian hex string, ignoring leading zeros. */
static size_t hex_bit_length(const char *hex)
{
    const char *hex_ptr = hex;
    int top;
    size_t bits;

    while (*hex_ptr == '0')
    {
        hex_ptr++;
    }

    if (*hex_ptr == '\0')
    {
        return 0U;
    }

    top = nvt_ecc_hex_nibble(*hex_ptr);
    bits = 4U * (strlen(hex_ptr) - 1U);

    while (top > 0)
    {
        bits++;
        top >>= 1;
    }

    return bits;
}

/* Reads the field/order width (bytes) and, if order != NULL, the group
 * order (left-padded to n_bytes) via StdDriver's own curve table. */
static int curve_info(E_ECC_CURVE curve, size_t *n_bytes, uint8_t *order)
{
    ECC_CURVE info;

    if (!curve_supported(curve))
    {
        return -1;
    }

    if (ECC_GetCurve(CRPT, curve, &info) != 0)
    {
        return -1;
    }

    *n_bytes = ((size_t) info.key_len + 7U) / 8U;

    if ((*n_bytes == 0U) || (*n_bytes > NVT_ECC_MAX_BYTES))
    {
        return -1;
    }

    /* Cofactor <= 4 puts the order within ~2 bits of the field size. A shorter
     * table order is corrupt (StdDriver's KO-224 entry is truncated to 113 bits)
     * and would yield weak keys and a non-invertible modulus. */
    if ((hex_bit_length(info.Eorder) + 3U) < (size_t) info.key_len)
    {
        return -1;
    }

    if ((order != NULL) && hex_to_bin_leftpad(info.Eorder, order, *n_bytes) != 0)
    {
        return -1;
    }

    return 0;
}

/**
 * @brief Return the byte width used by the hardware for an ECC curve.
 * @param curve  NuMicro ECC curve identifier.
 * @return Curve width in bytes, or zero when the curve is unsupported.
 */
size_t nvt_ecc_curve_bytes(E_ECC_CURVE curve)
{
    size_t n_bytes;

    if (curve_info(curve, &n_bytes, NULL) != 0)
    {
        return 0;
    }

    return n_bytes;
}

/**
 * @brief Derive the ECC public point from a private scalar.
 * @param curve     NuMicro ECC curve identifier.
 * @param priv      Big-endian private scalar.
 * @param priv_len  Private-scalar length in bytes.
 * @param qx        Output buffer for the big-endian x coordinate.
 * @param qx_size   Capacity of \p qx in bytes.
 * @param qx_len    Receives the x-coordinate length.
 * @param qy        Output buffer for the big-endian y coordinate.
 * @param qy_size   Capacity of \p qy in bytes.
 * @param qy_len    Receives the y-coordinate length.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_ecc_compute_public_key(E_ECC_CURVE curve,
                                        const uint8_t *priv, size_t priv_len,
                                        uint8_t *qx, size_t qx_size, size_t *qx_len,
                                        uint8_t *qy, size_t qy_size, size_t *qy_len)
{
    uint8_t order[NVT_ECC_MAX_BYTES];
    char d_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    char qx_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    char qy_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    size_t n_bytes;
    int32_t ret;

    if ((priv == NULL) || (qx == NULL) || (qy == NULL) || (qx_len == NULL) || (qy_len == NULL))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (curve_info(curve, &n_bytes, order) != 0)
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if ((priv_len != n_bytes) || (qx_size < n_bytes) || (qy_size < n_bytes))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (is_all_zero(priv, n_bytes) || compare_be(priv, order, n_bytes) >= 0)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    nvt_crpt_note_secrets(NVT_CRPT_SECRET_ECC);

    if (nvt_crpt_seed_prng() != PSA_SUCCESS)
    {
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    nvt_ecc_bin_to_hex(priv, n_bytes, d_hex);
    ret = ECC_GeneratePublicKey(CRPT, curve, d_hex, qx_hex, qy_hex);
    mbedtls_platform_zeroize(d_hex, sizeof(d_hex));

    if (ret < 0)
    {
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    if ((hex_to_bin_leftpad(qx_hex, qx, n_bytes) != 0) ||
            hex_to_bin_leftpad(qy_hex, qy, n_bytes) != 0)
    {
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    *qx_len = n_bytes;
    *qy_len = n_bytes;
    return PSA_SUCCESS;
}

/**
 * @brief Generate an ECC private scalar and corresponding public point.
 * @param curve      NuMicro ECC curve identifier.
 * @param priv       Output buffer for the private scalar.
 * @param priv_size  Private-scalar buffer capacity in bytes.
 * @param priv_len   Receives the generated private-scalar length.
 * @param qx         Output buffer for the public x coordinate.
 * @param qx_size    Capacity of \p qx in bytes.
 * @param qx_len     Receives the x-coordinate length.
 * @param qy         Output buffer for the public y coordinate.
 * @param qy_size    Capacity of \p qy in bytes.
 * @param qy_len     Receives the y-coordinate length.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_ecc_generate_keypair(E_ECC_CURVE curve,
                                      uint8_t *priv, size_t priv_size, size_t *priv_len,
                                      uint8_t *qx, size_t qx_size, size_t *qx_len,
                                      uint8_t *qy, size_t qy_size, size_t *qy_len)
{
    uint8_t order[NVT_ECC_MAX_BYTES];
    size_t n_bytes;
    psa_status_t status;

    if ((priv == NULL) || (priv_len == NULL))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (curve_info(curve, &n_bytes, order) != 0)
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (priv_size < n_bytes)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    status = random_scalar_in_range(order, n_bytes, priv);

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    *priv_len = n_bytes;

    return nvt_ecc_compute_public_key(curve, priv, n_bytes, qx, qx_size, qx_len, qy, qy_size, qy_len);
}

/* Randomized ECDSA attempts; the caller wipes k, k_hex and d_hex afterwards. */
static psa_status_t ecc_sign_with_random_nonce(E_ECC_CURVE curve,
                                               const uint8_t *order, size_t n_bytes,
                                               char *e_hex, char *d_hex,
                                               uint8_t *k, char *k_hex,
                                               uint8_t *sig, size_t *sig_len)
{
    char r_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    char s_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    int attempt;

    for (attempt = 0; attempt < 8; attempt++)
    {
        psa_status_t status = random_scalar_in_range(order, n_bytes, k);

        if (status != PSA_SUCCESS)
        {
            return status;
        }

        nvt_ecc_bin_to_hex(k, n_bytes, k_hex);

        if (ECC_GenerateSignature(CRPT, curve, e_hex, d_hex, k_hex, r_hex, s_hex) < 0)
        {
            return PSA_ERROR_HARDWARE_FAILURE;
        }

        if ((hex_to_bin_leftpad(r_hex, sig, n_bytes) != 0) ||
                hex_to_bin_leftpad(s_hex, &sig[n_bytes], n_bytes) != 0)
        {
            return PSA_ERROR_HARDWARE_FAILURE;
        }

        /* r == 0 or s == 0 is invalid per FIPS 186-4; retry with a new k
         * (astronomically unlikely for a properly random k). */
        if (!is_all_zero(sig, n_bytes) && !is_all_zero(&sig[n_bytes], n_bytes))
        {
            *sig_len = 2U * n_bytes;
            return PSA_SUCCESS;
        }
    }

    return PSA_ERROR_GENERIC_ERROR;
}

/**
 * @brief Sign a precomputed hash and return the raw ECDSA r || s signature.
 * @param curve     NuMicro ECC curve identifier.
 * @param priv      Big-endian private scalar.
 * @param priv_len  Private-scalar length in bytes.
 * @param hash      Hash bytes to sign.
 * @param hash_len  Hash length in bytes.
 * @param sig       Output buffer for r || s.
 * @param sig_size  Signature buffer capacity in bytes.
 * @param sig_len   Receives the signature length.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_ecc_sign_hash(E_ECC_CURVE curve,
                               const uint8_t *priv, size_t priv_len,
                               const uint8_t *hash, size_t hash_len,
                               uint8_t *sig, size_t sig_size, size_t *sig_len)
{
    uint8_t order[NVT_ECC_MAX_BYTES];
    uint8_t e[NVT_ECC_MAX_BYTES];
    uint8_t k[NVT_ECC_MAX_BYTES];
    char d_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    char e_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    char k_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    size_t n_bytes;
    psa_status_t status;

    if ((priv == NULL) || (hash == NULL) || (sig == NULL) || (sig_len == NULL) || (hash_len == 0U))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (curve_info(curve, &n_bytes, order) != 0)
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if ((priv_len != n_bytes) || (sig_size < (2U * n_bytes)))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (is_all_zero(priv, n_bytes) || compare_be(priv, order, n_bytes) >= 0)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    nvt_crpt_note_secrets(NVT_CRPT_SECRET_ECC);

    if (nvt_crpt_seed_prng() != PSA_SUCCESS)
    {
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    derive_e(order, n_bytes, hash, hash_len, e);
    nvt_ecc_bin_to_hex(priv, n_bytes, d_hex);
    nvt_ecc_bin_to_hex(e, n_bytes, e_hex);

    status = ecc_sign_with_random_nonce(curve, order, n_bytes, e_hex, d_hex,
                                        k, k_hex, sig, sig_len);

    mbedtls_platform_zeroize(k, sizeof(k));
    mbedtls_platform_zeroize(k_hex, sizeof(k_hex));
    mbedtls_platform_zeroize(d_hex, sizeof(d_hex));
    return status;
}

/**
 * @brief Verify a precomputed hash against a raw ECDSA r || s signature.
 * @param curve     NuMicro ECC curve identifier.
 * @param qx        Big-endian public-point x coordinate.
 * @param qx_len    X-coordinate length in bytes.
 * @param qy        Big-endian public-point y coordinate.
 * @param qy_len    Y-coordinate length in bytes.
 * @param hash      Hash bytes to verify.
 * @param hash_len  Hash length in bytes.
 * @param sig       Signature encoded as r || s.
 * @param sig_len   Signature length in bytes.
 * @return PSA_SUCCESS for a valid signature, otherwise a PSA error status.
 */
psa_status_t nvt_ecc_verify_hash(E_ECC_CURVE curve,
                                 const uint8_t *qx, size_t qx_len,
                                 const uint8_t *qy, size_t qy_len,
                                 const uint8_t *hash, size_t hash_len,
                                 const uint8_t *sig, size_t sig_len)
{
    uint8_t order[NVT_ECC_MAX_BYTES];
    uint8_t e[NVT_ECC_MAX_BYTES];
    char qx_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    char qy_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    char e_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    char r_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    char s_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    size_t n_bytes;

    if ((qx == NULL) || (qy == NULL) || (hash == NULL) || (sig == NULL) || (hash_len == 0U))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (curve_info(curve, &n_bytes, order) != 0)
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if ((qx_len != n_bytes) || (qy_len != n_bytes) || (sig_len != (2U * n_bytes)))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    /* SEC1 4.1.4 step 1: r and s must lie in [1, n-1]; the engine does not check. */
    if (is_all_zero(sig, n_bytes) || is_all_zero(&sig[n_bytes], n_bytes) ||
            (compare_be(sig, order, n_bytes) >= 0) ||
            (compare_be(&sig[n_bytes], order, n_bytes) >= 0))
    {
        return PSA_ERROR_INVALID_SIGNATURE;
    }

    derive_e(order, n_bytes, hash, hash_len, e);
    nvt_ecc_bin_to_hex(qx, n_bytes, qx_hex);
    nvt_ecc_bin_to_hex(qy, n_bytes, qy_hex);
    nvt_ecc_bin_to_hex(e, n_bytes, e_hex);
    nvt_ecc_bin_to_hex(sig, n_bytes, r_hex);
    nvt_ecc_bin_to_hex(&sig[n_bytes], n_bytes, s_hex);

    if (ECC_VerifySignature(CRPT, curve, e_hex, qx_hex, qy_hex, r_hex, s_hex) < 0)
    {
        return PSA_ERROR_INVALID_SIGNATURE;
    }

    return PSA_SUCCESS;
}

/**
 * @brief Compute the ECDH shared secret from a private scalar and peer point.
 * @param curve               NuMicro ECC curve identifier.
 * @param priv                Big-endian private scalar.
 * @param priv_len            Private-scalar length in bytes.
 * @param peer_qx             Peer public-point x coordinate.
 * @param peer_qx_len         Peer x-coordinate length in bytes.
 * @param peer_qy             Peer public-point y coordinate.
 * @param peer_qy_len         Peer y-coordinate length in bytes.
 * @param shared_secret       Output buffer for the shared secret.
 * @param shared_secret_size  Shared-secret buffer capacity in bytes.
 * @param shared_secret_len   Receives the shared-secret length.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_ecdh_key_agreement(E_ECC_CURVE curve,
                                    const uint8_t *priv, size_t priv_len,
                                    const uint8_t *peer_qx, size_t peer_qx_len,
                                    const uint8_t *peer_qy, size_t peer_qy_len,
                                    uint8_t *shared_secret, size_t shared_secret_size,
                                    size_t *shared_secret_len)
{
    uint8_t order[NVT_ECC_MAX_BYTES];
    char d_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    char qx_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    char qy_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    char z_hex[(2U * NVT_ECC_MAX_BYTES) + 1U];
    size_t n_bytes;
    int32_t ret;

    if ((priv == NULL) || (peer_qx == NULL) || (peer_qy == NULL) ||
            (shared_secret == NULL) || (shared_secret_len == NULL))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (curve_info(curve, &n_bytes, order) != 0)
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if ((priv_len != n_bytes) || (peer_qx_len != n_bytes) || (peer_qy_len != n_bytes) ||
            (shared_secret_size < n_bytes))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (is_all_zero(priv, n_bytes) || compare_be(priv, order, n_bytes) >= 0)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    nvt_crpt_note_secrets(NVT_CRPT_SECRET_ECC);

    if (nvt_crpt_seed_prng() != PSA_SUCCESS)
    {
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    nvt_ecc_bin_to_hex(priv, n_bytes, d_hex);
    nvt_ecc_bin_to_hex(peer_qx, n_bytes, qx_hex);
    nvt_ecc_bin_to_hex(peer_qy, n_bytes, qy_hex);

    ret = ECC_GenerateSecretZ(CRPT, curve, d_hex, qx_hex, qy_hex, z_hex);
    mbedtls_platform_zeroize(d_hex, sizeof(d_hex));

    if (ret >= 0)
    {
        ret = hex_to_bin_leftpad(z_hex, shared_secret, n_bytes);
    }

    mbedtls_platform_zeroize(z_hex, sizeof(z_hex));

    if (ret != 0)
    {
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    *shared_secret_len = n_bytes;
    return PSA_SUCCESS;
}

/* ------------------------------------------------------------------------
 * X25519. The peer point is prepared with GF(p) operations on the ECC engine
 * (public data only); the secret scalar only ever reaches the SCAP multiply.
 * Field elements are 8 words, least significant word first (register order).
 * ------------------------------------------------------------------------ */

#define FE_WORDS       8U
#define ECC_REG_WORDS  18U
#define ECC_OP_MODULE  (0x1UL << CRPT_ECC_CTL_ECCOP_Pos)
#define ECC_MODOP_DIV  (0x0UL << CRPT_ECC_CTL_MODOP_Pos)
#define ECC_MODOP_MUL  (0x1UL << CRPT_ECC_CTL_MODOP_Pos)
#define ECC_MODOP_ADD  (0x2UL << CRPT_ECC_CTL_MODOP_Pos)
#define ECC_MODOP_SUB  (0x3UL << CRPT_ECC_CTL_MODOP_Pos)

static const uint32_t s_fe_p[FE_WORDS] =
{
    0xffffffedU, 0xffffffffU, 0xffffffffU, 0xffffffffU,
    0xffffffffU, 0xffffffffU, 0xffffffffU, 0x7fffffffU
};

/* Load p into CURVEN and clear every operand word above 255 bits. */
static void fe_hw_begin(void)
{
    uint32_t i;

    for (i = 0U; i < ECC_REG_WORDS; i++)
    {
        CRPT->ECC_N[i] = (i < FE_WORDS) ? s_fe_p[i] : 0U;
        CRPT->ECC_X1[i] = 0U;
        CRPT->ECC_Y1[i] = 0U;
    }
}

/* out = a (op) b mod p on the engine; MOD_DIV computes b / a. */
static int fe_hw_op(uint32_t modop, const uint32_t a[FE_WORDS], const uint32_t b[FE_WORDS],
                    uint32_t out[FE_WORDS])
{
    int32_t timeout = 0x100000;
    uint32_t i;

    for (i = 0U; i < FE_WORDS; i++)
    {
        CRPT->ECC_X1[i] = a[i];
        CRPT->ECC_Y1[i] = b[i];
    }

    CRPT->ECC_X1[FE_WORDS] = 0U;
    CRPT->ECC_Y1[FE_WORDS] = 0U;
    CRPT->ECC_CTL = CRPT_ECC_CTL_FSEL_Msk | ECC_OP_MODULE | modop |
                    (255UL << CRPT_ECC_CTL_CURVEM_Pos) | CRPT_ECC_CTL_START_Msk;

    while ((CRPT->ECC_STS & CRPT_ECC_STS_BUSY_Msk) != 0U)
    {
        if (timeout-- <= 0)
        {
            CRPT->ECC_CTL = CRPT_ECC_CTL_STOP_Msk;
            return -1;
        }
    }

    for (i = 0U; i < FE_WORDS; i++)
    {
        out[i] = CRPT->ECC_X1[i];
    }

    return 0;
}

static int fe_mul(uint32_t out[FE_WORDS], const uint32_t a[FE_WORDS], const uint32_t b[FE_WORDS])
{
    return fe_hw_op(ECC_MODOP_MUL, a, b, out);
}

static int fe_add(uint32_t out[FE_WORDS], const uint32_t a[FE_WORDS], const uint32_t b[FE_WORDS])
{
    return fe_hw_op(ECC_MODOP_ADD, a, b, out);
}

static int fe_sub(uint32_t out[FE_WORDS], const uint32_t a[FE_WORDS], const uint32_t b[FE_WORDS])
{
    return fe_hw_op(ECC_MODOP_SUB, a, b, out);
}

/* out = src^(2^n). */
static int fe_sqr_n(uint32_t out[FE_WORDS], const uint32_t src[FE_WORDS], uint32_t n)
{
    int ret = 0;
    uint32_t i;

    (void) memcpy(out, src, FE_WORDS * sizeof(uint32_t));

    for (i = 0U; (ret == 0) && (i < n); i++)
    {
        ret = fe_mul(out, out, out);
    }

    return ret;
}

static int fe_equal(const uint32_t a[FE_WORDS], const uint32_t b[FE_WORDS])
{
    return (memcmp(a, b, FE_WORDS * sizeof(uint32_t)) == 0) ? 1 : 0;
}

/* out = z^((p + 3) / 8) = z^(2^252 - 2): 251 squarings + 12 multiplications. */
static int fe_pow_p38(uint32_t out[FE_WORDS], const uint32_t z[FE_WORDS])
{
    uint32_t t0[FE_WORDS];
    uint32_t t1[FE_WORDS];
    uint32_t t2[FE_WORDS];
    int ret = fe_mul(t0, z, z);

    ret = (ret != 0) ? ret : fe_sqr_n(t1, t0, 2U);
    ret = (ret != 0) ? ret : fe_mul(t1, t1, z);
    ret = (ret != 0) ? ret : fe_mul(t0, t0, t1);
    ret = (ret != 0) ? ret : fe_mul(t0, t0, t0);
    ret = (ret != 0) ? ret : fe_mul(t0, t1, t0);   /* 2^5 - 1 */
    ret = (ret != 0) ? ret : fe_sqr_n(t1, t0, 5U);
    ret = (ret != 0) ? ret : fe_mul(t0, t1, t0);   /* 2^10 - 1 */
    ret = (ret != 0) ? ret : fe_sqr_n(t1, t0, 10U);
    ret = (ret != 0) ? ret : fe_mul(t1, t1, t0);   /* 2^20 - 1 */
    ret = (ret != 0) ? ret : fe_sqr_n(t2, t1, 20U);
    ret = (ret != 0) ? ret : fe_mul(t1, t2, t1);   /* 2^40 - 1 */
    ret = (ret != 0) ? ret : fe_sqr_n(t1, t1, 10U);
    ret = (ret != 0) ? ret : fe_mul(t0, t1, t0);   /* 2^50 - 1 */
    ret = (ret != 0) ? ret : fe_sqr_n(t1, t0, 50U);
    ret = (ret != 0) ? ret : fe_mul(t1, t1, t0);   /* 2^100 - 1 */
    ret = (ret != 0) ? ret : fe_sqr_n(t2, t1, 100U);
    ret = (ret != 0) ? ret : fe_mul(t1, t2, t1);   /* 2^200 - 1 */
    ret = (ret != 0) ? ret : fe_sqr_n(t1, t1, 50U);
    ret = (ret != 0) ? ret : fe_mul(t0, t1, t0);   /* 2^250 - 1 */
    ret = (ret != 0) ? ret : fe_sqr_n(t0, t0, 2U);
    ret = (ret != 0) ? ret : fe_mul(t0, t0, z);    /* 2^252 - 3 */
    ret = (ret != 0) ? ret : fe_mul(out, t0, z);
    return ret;
}

/* x-only doubling (RFC 7748 ladder formulas): (X:Z) <- 2*(X:Z). */
static int x25519_double(uint32_t x[FE_WORDS], uint32_t z[FE_WORDS])
{
    static const uint32_t s_fe_a24[FE_WORDS] = {121665U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    uint32_t aa[FE_WORDS];
    uint32_t bb[FE_WORDS];
    uint32_t e[FE_WORDS];
    int ret = fe_add(aa, x, z);

    ret = (ret != 0) ? ret : fe_mul(aa, aa, aa);
    ret = (ret != 0) ? ret : fe_sub(bb, x, z);
    ret = (ret != 0) ? ret : fe_mul(bb, bb, bb);
    ret = (ret != 0) ? ret : fe_sub(e, aa, bb);
    ret = (ret != 0) ? ret : fe_mul(x, aa, bb);
    ret = (ret != 0) ? ret : fe_mul(z, e, s_fe_a24);
    ret = (ret != 0) ? ret : fe_add(z, z, aa);
    ret = (ret != 0) ? ret : fe_mul(z, z, e);
    return ret;
}

/*
 * Turn the peer u into the affine point 8*P = (x, y) the engine needs. Sets
 * *unusable if P has small order (8*P is the identity) or lies on the twist (no y).
 */
static int x25519_peer_point(const uint8_t u[NVT_X25519_BYTES], uint32_t x[FE_WORDS],
                             uint32_t y[FE_WORDS], int *unusable)
{
    static const uint32_t s_fe_sqrt_m1[FE_WORDS] =
    {
        0x4a0ea0b0U, 0xc4ee1b27U, 0xad2fe478U, 0x2f431806U,
        0x3dfbd7a7U, 0x2b4d0099U, 0x4fc1df0bU, 0x2b832480U
    };
    static const uint32_t s_fe_zero[FE_WORDS] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    static const uint32_t s_fe_one[FE_WORDS] = {1U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    static const uint32_t s_fe_nine[FE_WORDS] = {9U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    static const uint32_t s_fe_a[FE_WORDS] = {486662U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    /* 8 * (9, y): the base point already has order l, so key derivation skips the peer prep. */
    static const uint32_t s_fe_8g_x[FE_WORDS] =
    {
        0x48c99968U, 0xf1716fedU, 0xad74a91eU, 0x7a78edcaU,
        0xc8b65ca1U, 0xd83b884dU, 0xaad65c2dU, 0x275fa6d7U
    };
    static const uint32_t s_fe_8g_y[FE_WORDS] =
    {
        0x608d78d5U, 0x3ad69291U, 0x8f3a6e06U, 0xb0b86398U,
        0xbf994f73U, 0x7230bb96U, 0x7046c61bU, 0x1f7a4445U
    };
    uint32_t z[FE_WORDS] = {1U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    uint32_t rhs[FE_WORDS];
    uint32_t t[FE_WORDS];
    int ret;
    uint32_t i;

    *unusable = 0;

    for (i = 0U; i < FE_WORDS; i++)
    {
        x[i] = ((uint32_t) u[4U * i]) | ((uint32_t) u[(4U * i) + 1U] << 8U) |
               ((uint32_t) u[(4U * i) + 2U] << 16U) | ((uint32_t) u[(4U * i) + 3U] << 24U);
    }

    x[FE_WORDS - 1U] &= 0x7FFFFFFFU;

    /* u < 2^255: only p..2^255-1 needs reducing, and that leaves x[0] - p[0]. */
    if ((x[FE_WORDS - 1U] == s_fe_p[FE_WORDS - 1U]) && (x[0] >= s_fe_p[0]) &&
            (memcmp(&x[1], &s_fe_p[1], (FE_WORDS - 2U) * sizeof(uint32_t)) == 0))
    {
        x[0] -= s_fe_p[0];
        (void) memset(&x[1], 0, (FE_WORDS - 1U) * sizeof(uint32_t));
    }

    if (fe_equal(x, s_fe_nine) != 0)
    {
        (void) memcpy(x, s_fe_8g_x, sizeof(s_fe_8g_x));
        (void) memcpy(y, s_fe_8g_y, sizeof(s_fe_8g_y));
        return 0;
    }

    fe_hw_begin();
    ret = 0;

    for (i = 0U; (ret == 0) && (i < 3U); i++)
    {
        ret = x25519_double(x, z);
    }

    if ((ret == 0) && (fe_equal(z, s_fe_zero) != 0))
    {
        *unusable = 1;
        return 0;
    }

    /* x = X/Z; rhs = x((x + A)x + 1); y = rhs^((p+3)/8), times sqrt(-1) if needed. */
    ret = (ret != 0) ? ret : fe_hw_op(ECC_MODOP_DIV, z, s_fe_one, t);
    ret = (ret != 0) ? ret : fe_mul(x, x, t);
    ret = (ret != 0) ? ret : fe_add(rhs, x, s_fe_a);
    ret = (ret != 0) ? ret : fe_mul(rhs, rhs, x);
    ret = (ret != 0) ? ret : fe_add(rhs, rhs, s_fe_one);
    ret = (ret != 0) ? ret : fe_mul(rhs, rhs, x);
    ret = (ret != 0) ? ret : fe_pow_p38(y, rhs);
    ret = (ret != 0) ? ret : fe_mul(t, y, y);

    if ((ret == 0) && (fe_equal(t, rhs) == 0))
    {
        ret = fe_mul(y, y, s_fe_sqrt_m1);
        ret = (ret != 0) ? ret : fe_mul(t, y, y);

        if ((ret == 0) && (fe_equal(t, rhs) == 0))
        {
            *unusable = 1;
        }
    }

    return ret;
}

static void fe_to_hex(const uint32_t a[FE_WORDS], char hex[(2U * NVT_X25519_BYTES) + 1U])
{
    uint8_t be[NVT_X25519_BYTES];
    uint32_t i;

    for (i = 0U; i < FE_WORDS; i++)
    {
        uint32_t w = a[FE_WORDS - 1U - i];

        be[4U * i] = (uint8_t)(w >> 24U);
        be[(4U * i) + 1U] = (uint8_t)(w >> 16U);
        be[(4U * i) + 2U] = (uint8_t)(w >> 8U);
        be[(4U * i) + 3U] = (uint8_t) w;
    }

    nvt_ecc_bin_to_hex(be, NVT_X25519_BYTES, hex);
}

/**
 * @brief Compute X25519(scalar, u) (RFC 7748) on the ECC engine.
 * @param scalar  32-byte little-endian private scalar (clamped here).
 * @param u       32-byte little-endian peer u-coordinate.
 * @param out     Receives the 32-byte little-endian result.
 * @return PSA_SUCCESS, PSA_ERROR_NOT_SUPPORTED for small-order or twist inputs
 *         (left to software), or PSA_ERROR_HARDWARE_FAILURE.
 */
psa_status_t nvt_x25519(const uint8_t scalar[NVT_X25519_BYTES],
                        const uint8_t u[NVT_X25519_BYTES],
                        uint8_t out[NVT_X25519_BYTES])
{
    uint32_t x[FE_WORDS];
    uint32_t y[FE_WORDS];
    uint8_t x_be[NVT_X25519_BYTES];
    uint8_t k_be[NVT_X25519_BYTES];
    char x_hex[(2U * NVT_X25519_BYTES) + 1U];
    char y_hex[(2U * NVT_X25519_BYTES) + 1U];
    char k_hex[(2U * NVT_X25519_BYTES) + 1U];
    char out_x_hex[(2U * NVT_X25519_BYTES) + 1U];
    char out_y_hex[(2U * NVT_X25519_BYTES) + 1U];
    int unusable = 0;
    int32_t ret;
    size_t i;

    if ((scalar == NULL) || (u == NULL) || (out == NULL))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    nvt_crpt_note_secrets(NVT_CRPT_SECRET_ECC);

    if (nvt_crpt_seed_prng() != PSA_SUCCESS)
    {
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    if (x25519_peer_point(u, x, y, &unusable) != 0)
    {
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    if (unusable != 0)
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    /* Clamp, then k/8: 8*P has order l and k/8 < 2^252 < l, so blinding is exact. */
    for (i = 0U; i < NVT_X25519_BYTES; i++)
    {
        k_be[i] = scalar[NVT_X25519_BYTES - 1U - i];
    }

    k_be[0] = (uint8_t)((k_be[0] & 0x7FU) | 0x40U);
    k_be[NVT_X25519_BYTES - 1U] &= 0xF8U;

    for (i = NVT_X25519_BYTES - 1U; i > 0U; i--)
    {
        k_be[i] = (uint8_t)((k_be[i] >> 3U) | (uint8_t)(k_be[i - 1U] << 5U));
    }

    k_be[0] >>= 3U;

    fe_to_hex(x, x_hex);
    fe_to_hex(y, y_hex);
    nvt_ecc_bin_to_hex(k_be, NVT_X25519_BYTES, k_hex);
    mbedtls_platform_zeroize(k_be, sizeof(k_be));

    ret = ECC_Mutiply(CRPT, CURVE_25519, x_hex, y_hex, k_hex, out_x_hex, out_y_hex);
    mbedtls_platform_zeroize(k_hex, sizeof(k_hex));

    if ((ret == 0) && (hex_to_bin_leftpad(out_x_hex, x_be, NVT_X25519_BYTES) == 0))
    {
        for (i = 0U; i < NVT_X25519_BYTES; i++)
        {
            out[i] = x_be[NVT_X25519_BYTES - 1U - i];
        }
    }
    else
    {
        ret = -1;
    }

    mbedtls_platform_zeroize(out_x_hex, sizeof(out_x_hex));
    mbedtls_platform_zeroize(out_y_hex, sizeof(out_y_hex));
    mbedtls_platform_zeroize(x_be, sizeof(x_be));
    return (ret == 0) ? PSA_SUCCESS : PSA_ERROR_HARDWARE_FAILURE;
}

#if defined(NVT_PSA_ENABLE_DRIVER_SELF_TESTS)
/* ------------------------------------------------------------------------
 * Self-test (mirrors nvt_psa_aes.c's nvt_aes_self_test() pattern). Covers
 * every HW-supported curve using freshly HW-generated keys - no hardcoded
 * vectors, so there is nothing to hand-transcribe incorrectly.
 * ------------------------------------------------------------------------ */

static int s_ecc_selftest_pass;
static int s_ecc_selftest_total;

static void ecc_selftest_report(const char *name, const char *test, int ok)
{
    PSA_DEBUG_LOG("nvt-ecc", "  [%s] ECC %s %s\n",
                  ok ? "PASS" : "FAIL", name, test);
    (void) name;
    (void) test;
    s_ecc_selftest_total++;
    s_ecc_selftest_pass += ok ? 1 : 0;
}

static void ecc_selftest_curve(E_ECC_CURVE curve, const char *name)
{
    static const uint8_t hash[32] = "nvt ECC self-test fixed digest!"; /* 32 bytes, not a real SHA-256 - fine, HW only derives e from it. */
    uint8_t priv[NVT_ECC_MAX_BYTES];
    uint8_t qx[NVT_ECC_MAX_BYTES];
    uint8_t qy[NVT_ECC_MAX_BYTES];
    uint8_t sig[2U * NVT_ECC_MAX_BYTES];
    uint8_t alice_priv[NVT_ECC_MAX_BYTES];
    uint8_t alice_qx[NVT_ECC_MAX_BYTES];
    uint8_t alice_qy[NVT_ECC_MAX_BYTES];
    uint8_t bob_priv[NVT_ECC_MAX_BYTES];
    uint8_t bob_qx[NVT_ECC_MAX_BYTES];
    uint8_t bob_qy[NVT_ECC_MAX_BYTES];
    uint8_t alice_secret[NVT_ECC_MAX_BYTES];
    uint8_t bob_secret[NVT_ECC_MAX_BYTES];
    size_t priv_len;
    size_t qx_len;
    size_t qy_len;
    size_t sig_len;
    size_t alice_priv_len;
    size_t alice_qx_len;
    size_t alice_qy_len;
    size_t bob_priv_len;
    size_t bob_qx_len;
    size_t bob_qy_len;
    size_t alice_secret_len;
    size_t bob_secret_len;

    if (nvt_ecc_generate_keypair(curve, priv, sizeof(priv), &priv_len,
                                 qx, sizeof(qx), &qx_len, qy, sizeof(qy), &qy_len) != PSA_SUCCESS ||
            nvt_ecc_sign_hash(curve, priv, priv_len, hash, sizeof(hash), sig, sizeof(sig), &sig_len) != PSA_SUCCESS)
    {
        ecc_selftest_report(name, "keygen/sign/verify", 0);
    }
    else
    {
        ecc_selftest_report(name, "keygen/sign/verify",
                            nvt_ecc_verify_hash(curve, qx, qx_len, qy, qy_len, hash, sizeof(hash), sig, sig_len) == PSA_SUCCESS);
    }

    if (nvt_ecc_generate_keypair(curve, alice_priv, sizeof(alice_priv), &alice_priv_len,
                                 alice_qx, sizeof(alice_qx), &alice_qx_len,
                                 alice_qy, sizeof(alice_qy), &alice_qy_len) != PSA_SUCCESS ||
            nvt_ecc_generate_keypair(curve, bob_priv, sizeof(bob_priv), &bob_priv_len,
                                     bob_qx, sizeof(bob_qx), &bob_qx_len,
                                     bob_qy, sizeof(bob_qy), &bob_qy_len) != PSA_SUCCESS)
    {
        ecc_selftest_report(name, "ECDH Alice==Bob", 0);
        return;
    }

    if (nvt_ecdh_key_agreement(curve, alice_priv, alice_priv_len, bob_qx, bob_qx_len, bob_qy, bob_qy_len,
                               alice_secret, sizeof(alice_secret), &alice_secret_len) != PSA_SUCCESS ||
            nvt_ecdh_key_agreement(curve, bob_priv, bob_priv_len, alice_qx, alice_qx_len, alice_qy, alice_qy_len,
                                   bob_secret, sizeof(bob_secret), &bob_secret_len) != PSA_SUCCESS)
    {
        ecc_selftest_report(name, "ECDH Alice==Bob", 0);
        return;
    }

    ecc_selftest_report(name, "ECDH Alice==Bob",
                        (alice_secret_len == bob_secret_len) && memcmp(alice_secret, bob_secret, alice_secret_len) == 0);
}

/**
 * @brief Run key-generation, ECDSA, and ECDH checks for configured test curves.
 * @return Zero when all checks pass; non-zero when any check fails.
 */
int nvt_ecc_self_test(void)
{
    static const struct
    {
        E_ECC_CURVE curve;
        const char *name;
    } s_curves[] =
    {
        {CURVE_P_192,  "P-192"},  {CURVE_P_224,  "P-224"},  {CURVE_P_256,  "P-256"},
        {CURVE_P_384,  "P-384"},  {CURVE_P_521,  "P-521"},
        {CURVE_KO_192, "KO-192"}, {CURVE_KO_256, "KO-256"},
        {CURVE_B_163,  "B-163"},  {CURVE_B_233,  "B-233"},  {CURVE_B_283,  "B-283"},
        {CURVE_B_409,  "B-409"},  {CURVE_B_571,  "B-571"},
        {CURVE_K_163,  "K-163"},  {CURVE_K_233,  "K-233"},  {CURVE_K_283,  "K-283"},
        {CURVE_K_409,  "K-409"},  {CURVE_K_571,  "K-571"},
        {CURVE_BP_256, "BP-256"}, {CURVE_BP_384, "BP-384"}, {CURVE_BP_512, "BP-512"},
    };
    size_t i;

    s_ecc_selftest_pass = 0;
    s_ecc_selftest_total = 0;

    PSA_DEBUG_LOG("nvt-ecc", "=========================================\n");
    PSA_DEBUG_LOG("nvt-ecc", "  ECC HW Accelerator Verification Suite\n");
    PSA_DEBUG_LOG("nvt-ecc", "=========================================\n");

    for (i = 0; i < sizeof(s_curves) / sizeof(s_curves[0]); i++)
    {
        ecc_selftest_curve(s_curves[i].curve, s_curves[i].name);
    }

    PSA_DEBUG_LOG("nvt-ecc", "\n=========================================\n");
    PSA_DEBUG_LOG("nvt-ecc", "  Test Results: %d/%d PASSED\n", s_ecc_selftest_pass, s_ecc_selftest_total);
    PSA_DEBUG_LOG("nvt-ecc", "=========================================\n");

    return (s_ecc_selftest_pass == s_ecc_selftest_total) ? 0 : 1;
}
#endif /* NVT_PSA_ENABLE_DRIVER_SELF_TESTS */
