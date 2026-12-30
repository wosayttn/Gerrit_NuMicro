/**************************************************************************//**
 * @file     nvt_psa_rsa.h
 * @version  V1.00
 * @brief    NVT RSA helper header file
 * @details  Internal native RSA helper interface for the M2354 CRPT
 *           accelerator. Supports PKCS#1 v1.5 and PSS sign/verify, and
 *           SHA-256/MGF1-SHA-256 OAEP encrypt/decrypt. Operations poll
 *           CRPT->INTSTS directly; the PSA transparent-driver entry points are
 *           in nvt_rsa_driver_entrypoints.c/h.
 *
 *           RSA_MODE_NORMAL is used for verify and non-CRT sign. An optional
 *           RSA_MODE_CRT path accelerates private-key signing. Hardware key
 *           sizes are 1024/2048/3072/4096 bits; the engine performs modular
 *           exponentiation while padding is handled in software per RFC 8017.
 *           Hardware CRT mode is unsupported for 1024-bit keys, so CRT helpers
 *           reject n_len == 128 with PSA_ERROR_NOT_SUPPORTED.
 *
 *           Initialize CRPT and set SYS_SRAMPC1_RSA_Msk to normal power before
 *           use. No IRQ/NVIC setup is required. PSS/OAEP use software
 *           mbedtls_sha256() for MGF1 and label/salt hashing, not the hardware
 *           SHA engine. These operations do not implement RSA blinding and
 *           remain sensitive to power/timing side channels. The CRT engine
 *           derives Dp/Dq/Rp/Rq/Cp/Cq internally from D, P, and Q.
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

#ifndef TF_PSA_CRYPTO_NVT_PSA_RSA_H
#define TF_PSA_CRYPTO_NVT_PSA_RSA_H

#include <psa/crypto_types.h>
#include <stddef.h>
#include <stdint.h>

/// @cond HIDDEN_SYMBOLS

/** @brief Minimum RSA modulus size supported by the hardware, in bytes. */
#define NVT_RSA_MIN_BYTES 128U
/** @brief Maximum RSA modulus size supported by the hardware, in bytes. */
#define NVT_RSA_MAX_BYTES 512U
/** @brief SHA-256 digest size in bytes used by RSA padding helpers. */
#define NVT_RSA_HASH_BYTES 32U /* SHA-256 digest size */
/** @brief Largest digest (SHA-512) accepted by the hash-generic RSA helpers. */
#define NVT_RSA_MAX_HASH_BYTES 64U

/*
 * Sign a SHA-256 hash with the RSA private key (n, d). n_len selects the key
 * size and must be one of {128, 256, 384, 512} (1024/2048/3072/4096-bit);
 * n and d are big-endian, d zero-padded up to n_len internally if shorter.
 * sig_size must be >= n_len; on success *sig_length == n_len.
 */
psa_status_t nvt_rsa_sign_pkcs1v15_sha256(const uint8_t *n, size_t n_len,
                                          const uint8_t *d, size_t d_len,
                                          const uint8_t hash[NVT_RSA_HASH_BYTES],
                                          uint8_t *sig, size_t sig_size, size_t *sig_length);

/*
 * Same as nvt_rsa_sign_pkcs1v15_sha256() but uses the HW's CRT mode for the
 * private-key operation (~3-4x faster). p_len/q_len must each equal n_len/2
 * (the standard balanced-RSA factor size); d is still the full private
 * exponent - the HW derives Dp/Dq/Rp/Rq/Cp/Cq internally, nothing extra to
 * compute here. NOT supported for 1024-bit keys (n_len == 128) - returns
 * PSA_ERROR_NOT_SUPPORTED (see Table 6.36-7 in the M2354 TRM).
 */
psa_status_t nvt_rsa_sign_pkcs1v15_sha256_crt(const uint8_t *n, size_t n_len,
                                              const uint8_t *p, size_t p_len,
                                              const uint8_t *q, size_t q_len,
                                              const uint8_t *d, size_t d_len,
                                              const uint8_t hash[NVT_RSA_HASH_BYTES],
                                              uint8_t *sig, size_t sig_size, size_t *sig_length);

/*
 * SCAP (side-channel-protected blinding) variant of nvt_rsa_sign_pkcs1v15_sha256();
 * supported at every HW key size, but like the CRT variant still requires P/Q.
 */
psa_status_t nvt_rsa_sign_pkcs1v15_sha256_scap(const uint8_t *n, size_t n_len,
                                               const uint8_t *p, size_t p_len,
                                               const uint8_t *q, size_t q_len,
                                               const uint8_t *d, size_t d_len,
                                               const uint8_t hash[NVT_RSA_HASH_BYTES],
                                               uint8_t *sig, size_t sig_size, size_t *sig_length);

/* CRT + SCAP combined; same >= 2048-bit gating as the plain CRT variant. */
psa_status_t nvt_rsa_sign_pkcs1v15_sha256_crt_scap(const uint8_t *n, size_t n_len,
                                                   const uint8_t *p, size_t p_len,
                                                   const uint8_t *q, size_t q_len,
                                                   const uint8_t *d, size_t d_len,
                                                   const uint8_t hash[NVT_RSA_HASH_BYTES],
                                                   uint8_t *sig, size_t sig_size, size_t *sig_length);

/*
 * Verify a signature (sig_length == n_len) against a SHA-256 hash with the
 * RSA public key (n, e). e is big-endian with length e_len (commonly 3 bytes
 * for 65537), n is big-endian with length n_len (see nvt_rsa_sign_pkcs1v15_sha256).
 */
psa_status_t nvt_rsa_verify_pkcs1v15_sha256(const uint8_t *n, size_t n_len,
                                            const uint8_t *e, size_t e_len,
                                            const uint8_t hash[NVT_RSA_HASH_BYTES],
                                            const uint8_t *sig, size_t sig_length);

/*
 * RSASSA-PSS sign/verify with SHA-256 (hash + MGF1), per RFC 8017 section 9.1.
 * salt_len is commonly NVT_RSA_HASH_BYTES; both sides must agree on it.
 */
psa_status_t nvt_rsa_sign_pss_sha256(const uint8_t *n, size_t n_len,
                                     const uint8_t *d, size_t d_len,
                                     const uint8_t hash[NVT_RSA_HASH_BYTES], size_t salt_len,
                                     uint8_t *sig, size_t sig_size, size_t *sig_length);

/* CRT-accelerated variant of nvt_rsa_sign_pss_sha256(); p_len/q_len must == n_len/2.
 * NOT supported for 1024-bit keys (n_len == 128) - returns PSA_ERROR_NOT_SUPPORTED. */
psa_status_t nvt_rsa_sign_pss_sha256_crt(const uint8_t *n, size_t n_len,
                                         const uint8_t *p, size_t p_len,
                                         const uint8_t *q, size_t q_len,
                                         const uint8_t *d, size_t d_len,
                                         const uint8_t hash[NVT_RSA_HASH_BYTES], size_t salt_len,
                                         uint8_t *sig, size_t sig_size, size_t *sig_length);

psa_status_t nvt_rsa_verify_pss_sha256(const uint8_t *n, size_t n_len,
                                       const uint8_t *e, size_t e_len,
                                       const uint8_t hash[NVT_RSA_HASH_BYTES], size_t salt_len,
                                       const uint8_t *sig, size_t sig_length);

/*
 * RSAES-OAEP encrypt/decrypt with SHA-256 (hash + MGF1), per RFC 8017 section
 * 7.1. label may be NULL (empty label, the common case) with label_len 0.
 * Decrypt failures (bad padding) all return the SAME PSA_ERROR_INVALID_PADDING
 * via a uniform, branch-minimized decode path - never distinguish *why*
 * decoding failed, to avoid a Manger's-attack-style padding oracle.
 */
psa_status_t nvt_rsa_oaep_encrypt_sha256(const uint8_t *n, size_t n_len,
                                         const uint8_t *e, size_t e_len,
                                         const uint8_t *label, size_t label_len,
                                         const uint8_t *msg, size_t msg_len,
                                         uint8_t *out, size_t out_size, size_t *out_len);

psa_status_t nvt_rsa_oaep_decrypt_sha256(const uint8_t *n, size_t n_len,
                                         const uint8_t *d, size_t d_len,
                                         const uint8_t *label, size_t label_len,
                                         const uint8_t *in, size_t in_len,
                                         uint8_t *msg, size_t msg_size, size_t *msg_len);

/* CRT-accelerated variant of nvt_rsa_oaep_decrypt_sha256(); p_len/q_len must == n_len/2.
 * NOT supported for 1024-bit keys (n_len == 128) - returns PSA_ERROR_NOT_SUPPORTED. */
psa_status_t nvt_rsa_oaep_decrypt_sha256_crt(const uint8_t *n, size_t n_len,
                                             const uint8_t *p, size_t p_len,
                                             const uint8_t *q, size_t q_len,
                                             const uint8_t *d, size_t d_len,
                                             const uint8_t *label, size_t label_len,
                                             const uint8_t *in, size_t in_len,
                                             uint8_t *msg, size_t msg_size, size_t *msg_len);

/* SCAP variant of nvt_rsa_oaep_decrypt_sha256_crt(); supported at every HW key size. */
psa_status_t nvt_rsa_oaep_decrypt_sha256_scap(const uint8_t *n, size_t n_len,
                                              const uint8_t *p, size_t p_len,
                                              const uint8_t *q, size_t q_len,
                                              const uint8_t *d, size_t d_len,
                                              const uint8_t *label, size_t label_len,
                                              const uint8_t *in, size_t in_len,
                                              uint8_t *msg, size_t msg_size, size_t *msg_len);

/* CRT + SCAP combined; same >= 2048-bit gating as the plain CRT variant. */
psa_status_t nvt_rsa_oaep_decrypt_sha256_crt_scap(const uint8_t *n, size_t n_len,
                                                  const uint8_t *p, size_t p_len,
                                                  const uint8_t *q, size_t q_len,
                                                  const uint8_t *d, size_t d_len,
                                                  const uint8_t *label, size_t label_len,
                                                  const uint8_t *in, size_t in_len,
                                                  uint8_t *msg, size_t msg_size, size_t *msg_len);

/*
 * Private-key operations in the side-channel-protected mode the HW allows for
 * this key size: CRT+SCAP at >= 2048-bit, SCAP at 1024-bit. Used by PSA dispatch.
 */
psa_status_t nvt_rsa_sign_pkcs1v15_sha256_protected(const uint8_t *n, size_t n_len,
                                                    const uint8_t *p, size_t p_len,
                                                    const uint8_t *q, size_t q_len,
                                                    const uint8_t *d, size_t d_len,
                                                    const uint8_t hash[NVT_RSA_HASH_BYTES],
                                                    uint8_t *sig, size_t sig_size, size_t *sig_length);

psa_status_t nvt_rsa_sign_pss_sha256_protected(const uint8_t *n, size_t n_len,
                                               const uint8_t *p, size_t p_len,
                                               const uint8_t *q, size_t q_len,
                                               const uint8_t *d, size_t d_len,
                                               const uint8_t hash[NVT_RSA_HASH_BYTES], size_t salt_len,
                                               uint8_t *sig, size_t sig_size, size_t *sig_length);

psa_status_t nvt_rsa_oaep_decrypt_sha256_protected(const uint8_t *n, size_t n_len,
                                                   const uint8_t *p, size_t p_len,
                                                   const uint8_t *q, size_t q_len,
                                                   const uint8_t *d, size_t d_len,
                                                   const uint8_t *label, size_t label_len,
                                                   const uint8_t *in, size_t in_len,
                                                   uint8_t *msg, size_t msg_size, size_t *msg_len);

/*
 * Hash-generic forms used by PSA dispatch. hash_alg is PSA_ALG_SHA_1/224/256/384/512;
 * PSS and OAEP use the same hash for MGF1. hash_len must equal the digest size.
 * The *_sha256 functions above are fixed-SHA-256 shorthands for these.
 */
size_t nvt_rsa_hash_len(psa_algorithm_t hash_alg);

psa_status_t nvt_rsa_sign_pkcs1v15_protected(const uint8_t *n, size_t n_len,
                                             const uint8_t *p, size_t p_len,
                                             const uint8_t *q, size_t q_len,
                                             const uint8_t *d, size_t d_len,
                                             psa_algorithm_t hash_alg,
                                             const uint8_t *hash, size_t hash_len,
                                             uint8_t *sig, size_t sig_size, size_t *sig_length);

psa_status_t nvt_rsa_verify_pkcs1v15(const uint8_t *n, size_t n_len,
                                     const uint8_t *e, size_t e_len,
                                     psa_algorithm_t hash_alg,
                                     const uint8_t *hash, size_t hash_len,
                                     const uint8_t *sig, size_t sig_length);

psa_status_t nvt_rsa_sign_pss_protected(const uint8_t *n, size_t n_len,
                                        const uint8_t *p, size_t p_len,
                                        const uint8_t *q, size_t q_len,
                                        const uint8_t *d, size_t d_len,
                                        psa_algorithm_t hash_alg,
                                        const uint8_t *hash, size_t hash_len, size_t salt_len,
                                        uint8_t *sig, size_t sig_size, size_t *sig_length);

psa_status_t nvt_rsa_verify_pss(const uint8_t *n, size_t n_len,
                                const uint8_t *e, size_t e_len,
                                psa_algorithm_t hash_alg,
                                const uint8_t *hash, size_t hash_len, size_t salt_len,
                                const uint8_t *sig, size_t sig_length);

psa_status_t nvt_rsa_oaep_encrypt(const uint8_t *n, size_t n_len,
                                  const uint8_t *e, size_t e_len,
                                  psa_algorithm_t hash_alg,
                                  const uint8_t *label, size_t label_len,
                                  const uint8_t *msg, size_t msg_len,
                                  uint8_t *out, size_t out_size, size_t *out_len);

psa_status_t nvt_rsa_oaep_decrypt_protected(const uint8_t *n, size_t n_len,
                                            const uint8_t *p, size_t p_len,
                                            const uint8_t *q, size_t q_len,
                                            const uint8_t *d, size_t d_len,
                                            psa_algorithm_t hash_alg,
                                            const uint8_t *label, size_t label_len,
                                            const uint8_t *in, size_t in_len,
                                            uint8_t *msg, size_t msg_size, size_t *msg_len);

/*
 * Query whether a given (key-size, mode) combination is supported by the HW
 * engine, per M2354 TRM Table 6.36-7 - returns PSA_SUCCESS if supported,
 * PSA_ERROR_NOT_SUPPORTED otherwise. is_crt/is_scap are booleans (0 or 1);
 * e.g. (n_len=256, is_crt=1, is_scap=0) asks about plain CRT at 2048-bit.
 */
psa_status_t nvt_rsa_mode_supported(size_t n_len, int is_crt, int is_scap);

/*
 * Generates a fresh RSA keypair via the SOFTWARE mbedtls_rsa_gen_key()
 * (tf-psa-crypto/drivers/builtin/src/rsa.c, TRNG-seeded) - key generation is
 * infrequent/not performance-critical and correctness-sensitive, so it is
 * deliberately NOT reimplemented on the HW engine (see
 * /memories/repo/pqc-mbedtls4-porting.md). n/e/d/p/q are exported as plain
 * big-endian byte buffers via mbedtls_mpi_write_binary() - no ASN.1/DER
 * involved - ready to feed directly into the sign/verify/OAEP functions
 * above. nbits must be one of {1024, 2048, 3072, 4096}.
 */
psa_status_t nvt_rsa_generate_key_pair(size_t nbits, uint32_t exponent,
                                       uint8_t *n, size_t n_size, size_t *n_len,
                                       uint8_t *e, size_t e_size, size_t *e_len,
                                       uint8_t *d, size_t d_size, size_t *d_len,
                                       uint8_t *p, size_t p_size, size_t *p_len,
                                       uint8_t *q, size_t q_size, size_t *q_len);

/*
 * Hardware self-test: generates a key pair (software, TRNG-seeded) per
 * HW-supported key size {1024,2048,3072,4096}-bit, then round-trips
 * sign+verify and encrypt+decrypt through every mode the HW/size
 * combination supports (Normal always; CRT/SCAP/CRT_SCAP per
 * nvt_rsa_mode_supported()), logging PASS/FAIL via PSA_DEBUG_LOG. Mirrors
 * nvt_aes_self_test()'s pattern. Returns 0 if everything passed, 1 otherwise.
 */
#if defined(NVT_PSA_ENABLE_DRIVER_SELF_TESTS)
    int nvt_rsa_self_test(void);
#endif

/// @endcond HIDDEN_SYMBOLS

#endif /* TF_PSA_CRYPTO_NVT_PSA_RSA_H */
