/**************************************************************************//**
 * @file     psa_get_started_example.h
 * @version  V1.00
 * @brief    PSA Crypto get-started example header file
 * @details  Feature switches and declarations for PSA Crypto examples.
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

#ifndef PSA_GET_STARTED_EXAMPLE_H
#define PSA_GET_STARTED_EXAMPLE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Enable PSA example output through the C library when set to 1. */
#ifndef PSA_EXAMPLE_OUTPUT
#define PSA_EXAMPLE_OUTPUT 0
#endif

/* Set each switch to 0/1 to disable/enable a specific get-started function. */
//#define PSA_GET_STARTED_ENABLE_IMPORT_A_KEY                       1
//#define PSA_GET_STARTED_ENABLE_SIGN_A_MESSAGE_USING_RSA           1
/** @brief Compile the symmetric-cipher encryption example. */
#define PSA_GET_STARTED_ENABLE_ENCRYPT_WITH_SYMMETRIC_CIPHERS     1
/** @brief Compile the symmetric-cipher decryption example. */
#define PSA_GET_STARTED_ENABLE_DECRYPT_WITH_SYMMETRIC_CIPHERS     1
/** @brief Compile the message hashing example. */
#define PSA_GET_STARTED_ENABLE_HASH_A_MESSAGE                     1
/** @brief Compile the hash verification example. */
#define PSA_GET_STARTED_ENABLE_VERIFY_A_HASH                      1
//#define PSA_GET_STARTED_ENABLE_GENERATE_RANDOM_VALUE              1
//#define PSA_GET_STARTED_ENABLE_DERIVE_A_KEY_HKDF                  1
/** @brief Compile the authenticated-encryption example. */
#define PSA_GET_STARTED_ENABLE_AUTHENTICATE_AND_ENCRYPT_A_MESSAGE 1
/** @brief Compile the authenticated-decryption example. */
#define PSA_GET_STARTED_ENABLE_AUTHENTICATE_AND_DECRYPT_A_MESSAGE 1
//#define PSA_GET_STARTED_ENABLE_GENERATE_AND_EXPORT_KEYS           1

/// @cond HIDDEN_SYMBOLS

/* Set each switch to 0/1 to disable/enable a specific get-started function. */
#if PSA_GET_STARTED_ENABLE_ENCRYPT_WITH_SYMMETRIC_CIPHERS
void encrypt_with_symmetric_ciphers(const uint8_t *key, size_t key_len);
#endif
#if PSA_GET_STARTED_ENABLE_DECRYPT_WITH_SYMMETRIC_CIPHERS
void decrypt_with_symmetric_ciphers(const uint8_t *key, size_t key_len);
#endif
#if PSA_GET_STARTED_ENABLE_HASH_A_MESSAGE
void hash_a_message(void);
#endif
#if PSA_GET_STARTED_ENABLE_VERIFY_A_HASH
void verify_a_hash(void);
#endif

#if PSA_GET_STARTED_ENABLE_AUTHENTICATE_AND_ENCRYPT_A_MESSAGE
void authenticate_and_encrypt_a_message(void);
void authenticate_and_encrypt_a_message_gcm(void);
#endif

/// @endcond HIDDEN_SYMBOLS

#if PSA_GET_STARTED_ENABLE_AUTHENTICATE_AND_DECRYPT_A_MESSAGE
void authenticate_and_decrypt_a_message(void);
void authenticate_and_decrypt_a_message_gcm(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* PSA_GET_STARTED_EXAMPLE_H */
