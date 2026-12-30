/*
 * Wrapper test program for symmetric_ciphers_test.c.
 *
 * This file keeps the original tutorial-style function unchanged and provides
 * a buildable entry point plus output verification using a known AES-128-CBC
 * test vector.
 */

#include "psa/crypto.h"

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "psa/crypto.h"
#include "psa_crypto_core.h"

#include "psa_get_started_example.h"

#include "nvt_psa_aes.h"
#include "nvt_crpt.h"
#define SOME_CIPHERTEXT { \
        0x76, 0x49, 0xab, 0xac, 0x81, 0x19, 0xb2, 0x46, \
        0xce, 0xe9, 0x8e, 0x9b, 0x12, 0xe9, 0x19, 0x7d \
    }

#define ENCRYPTED_WITH_IV { \
        0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, \
        0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f \
    }





psa_status_t mbedtls_psa_external_get_random(
    mbedtls_psa_external_random_context_t *context,
    uint8_t *output,
    size_t output_size,
    size_t *output_length)
{
    (void) context;
    return nvt_crpt_get_random(output, output_size, output_length);
}

void decrypt_with_symmetric_ciphers_2(const uint8_t *key, size_t key_len)
{
    enum
    {
        block_size = PSA_BLOCK_CIPHER_BLOCK_LENGTH(PSA_KEY_TYPE_AES),
    };

    static const uint8_t expected_plaintext[block_size] =
    {
        0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96,
        0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93, 0x17, 0x2a
    };

    psa_status_t status;
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_algorithm_t alg = PSA_ALG_CBC_NO_PADDING;
    psa_cipher_operation_t operation = PSA_CIPHER_OPERATION_INIT;
    uint8_t ciphertext[block_size] = SOME_CIPHERTEXT;
    uint8_t iv[block_size] = ENCRYPTED_WITH_IV;
    uint8_t output[block_size];
    size_t update_output_len;
    size_t finish_output_len;
    size_t total_output_len;
    size_t index;
    psa_key_id_t key_id;

    printf("Decrypt with cipher...\t");
    fflush(stdout);

    status = psa_crypto_init();

    if (status != PSA_SUCCESS)
    {
        printf("Failed to initialize PSA Crypto\n");
        return;
    }

    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_DECRYPT);
    psa_set_key_algorithm(&attributes, alg);
    psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attributes, 128);

    status = psa_import_key(&attributes, key, key_len, &key_id);

    if (status != PSA_SUCCESS)
    {
        printf("Failed to import a key\n");
        return;
    }

    printf("Done import a key\n");

    psa_reset_key_attributes(&attributes);

    status = psa_cipher_decrypt_setup(&operation, key_id, alg);

    if (status != PSA_SUCCESS)
    {
        printf("Failed to begin cipher operation\n");
        return;
    }

    printf("Done begin cipher operation\n");

    status = psa_cipher_set_iv(&operation, iv, sizeof(iv));

    if (status != PSA_SUCCESS)
    {
        printf("Failed to set IV\n");
        return;
    }

    printf("Done set IV\n");

    status = psa_cipher_update(&operation, ciphertext, sizeof(ciphertext),
                               output, sizeof(output), &update_output_len);

    if (status != PSA_SUCCESS)
    {
        printf("Failed to update cipher operation\n");
        return;
    }

    printf("Done update cipher operation\n");

    status = psa_cipher_finish(&operation,
                               output + update_output_len,
                               sizeof(output) - update_output_len,
                               &finish_output_len);

    if (status != PSA_SUCCESS)
    {
        printf("Failed to finish cipher operation\n");
        return;
    }

    total_output_len = update_output_len + finish_output_len;

    printf("Update_output_len=%u\n", (unsigned) update_output_len);
    printf("Finish_output_len=%u\n", (unsigned) finish_output_len);
    printf("Total_output_len=%u\n", (unsigned) total_output_len);
    printf("Final_output=");

    for (index = 0; index < total_output_len; index++)
    {
        printf("%02x", output[index]);
    }

    printf("\n");

    if (total_output_len != sizeof(expected_plaintext))
    {
        printf("Verification failed: expected %u plaintext bytes, got %u\n",
               (unsigned) sizeof(expected_plaintext),
               (unsigned) total_output_len);
    }
    else if (memcmp(output, expected_plaintext, sizeof(expected_plaintext)) != 0)
    {
        printf("Verification failed: decrypted plaintext mismatch\n");
        printf("Expected: ");

        for (index = 0; index < sizeof(expected_plaintext); index++)
        {
            printf("%02x", expected_plaintext[index]);
        }

        printf("\nActual  : ");

        for (index = 0; index < total_output_len; index++)
        {
            printf("%02x", output[index]);
        }

        printf("\n");
    }
    else
    {
        printf("Verification passed: AES-128-CBC decrypted plaintext matches the expected vector\n");
    }

    psa_cipher_abort(&operation);
    psa_destroy_key(key_id);
    mbedtls_psa_crypto_free();
}

static int encrypt_with_alg_and_pattern(psa_algorithm_t alg,
                                        const uint8_t *key,
                                        size_t key_len,
                                        const uint8_t *plaintext,
                                        size_t plaintext_len,
                                        const uint8_t *iv,
                                        size_t iv_len,
                                        const uint8_t *expected,
                                        size_t expected_len,
                                        const char *alg_name)
{
    psa_status_t status;
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_key_id_t key_id;
    psa_cipher_operation_t operation = PSA_CIPHER_OPERATION_INIT;
    uint8_t output[64];
    size_t output_len = 0;
    size_t total_len = 0;

    status = psa_crypto_init();

    if (status != PSA_SUCCESS)
    {
        printf("[%s] Failed to initialize PSA Crypto\n", alg_name);
        return 1;
    }

    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
    psa_set_key_algorithm(&attributes, alg);
    psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attributes, 128);

    status = psa_import_key(&attributes, key, key_len, &key_id);
    psa_reset_key_attributes(&attributes);

    if (status != PSA_SUCCESS)
    {
        printf("[%s] Failed to import key\n", alg_name);
        mbedtls_psa_crypto_free();
        return 1;
    }

    status = psa_cipher_encrypt_setup(&operation, key_id, alg);

    if (status != PSA_SUCCESS)
    {
        printf("[%s] Failed to begin cipher operation\n", alg_name);
        psa_destroy_key(key_id);
        mbedtls_psa_crypto_free();
        return 1;
    }

    if (alg != PSA_ALG_ECB_NO_PADDING)
    {
        status = psa_cipher_set_iv(&operation, iv, iv_len);

        if (status != PSA_SUCCESS)
        {
            printf("[%s] Failed to set IV\n", alg_name);
            psa_cipher_abort(&operation);
            psa_destroy_key(key_id);
            mbedtls_psa_crypto_free();
            return 1;
        }
    }

    status = psa_cipher_update(&operation, plaintext,
                               (alg == PSA_ALG_CFB || alg == PSA_ALG_OFB) ? 7u : plaintext_len,
                               output, sizeof(output), &output_len);

    if (status != PSA_SUCCESS)
    {
        printf("[%s] Failed to update cipher operation\n", alg_name);
        psa_cipher_abort(&operation);
        psa_destroy_key(key_id);
        mbedtls_psa_crypto_free();
        return 1;
    }

    total_len += output_len;

    if (total_len < plaintext_len)
    {
        status = psa_cipher_update(&operation, plaintext + total_len,
                                   plaintext_len - total_len, output + total_len,
                                   sizeof(output) - total_len, &output_len);

        if (status != PSA_SUCCESS)
        {
            printf("[%s] Failed to update split cipher operation\n", alg_name);
            psa_cipher_abort(&operation);
            psa_destroy_key(key_id);
            mbedtls_psa_crypto_free();
            return 1;
        }

        total_len += output_len;
    }

    status = psa_cipher_finish(&operation, output + total_len,
                               sizeof(output) - total_len, &output_len);

    if (status != PSA_SUCCESS)
    {
        printf("[%s] Failed to finish cipher operation\n", alg_name);
        psa_cipher_abort(&operation);
        psa_destroy_key(key_id);
        mbedtls_psa_crypto_free();
        return 1;
    }

    total_len += output_len;

    if (total_len != expected_len ||
            memcmp(output, expected, expected_len) != 0)
    {
        size_t i;

        printf("[%s] Pattern mismatch\n", alg_name);
        printf("Expected: ");

        for (i = 0; i < expected_len; i++)
        {
            printf("%02x", expected[i]);
        }

        printf("\nActual  : ");

        for (i = 0; i < total_len; i++)
        {
            printf("%02x", output[i]);
        }

        printf("\n");
        psa_cipher_abort(&operation);
        psa_destroy_key(key_id);
        mbedtls_psa_crypto_free();
        return 1;
    }

    if (alg == PSA_ALG_CFB || alg == PSA_ALG_OFB)
    {
        size_t first_length = 0u;
        size_t second_length = 0u;
        size_t final_length = 0u;
        uint8_t prefixed[80];
        uint8_t one_shot[64];
        size_t one_shot_length = 0u;

        psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
        psa_set_key_bits(&attributes, 128u);
        status = nvt_cipher_transparent_cipher_encrypt(&attributes, key, key_len,
                                                       alg, iv, iv_len, plaintext,
                                                       plaintext_len, one_shot,
                                                       sizeof(one_shot), &one_shot_length);

        if (status != PSA_SUCCESS || one_shot_length != expected_len ||
                memcmp(one_shot, expected, expected_len) != 0)
        {
            printf("[%s] One-shot encrypt mismatch: status=%ld\n", alg_name, (long) status);
            psa_cipher_abort(&operation);
            psa_destroy_key(key_id);
            psa_reset_key_attributes(&attributes);
            mbedtls_psa_crypto_free();
            return 1;
        }

        memcpy(prefixed, iv, iv_len);
        memcpy(prefixed + iv_len, expected, expected_len);
        status = nvt_cipher_transparent_cipher_decrypt(&attributes, key, key_len,
                                                       alg, prefixed, iv_len + expected_len,
                                                       one_shot, sizeof(one_shot),
                                                       &one_shot_length);
        psa_reset_key_attributes(&attributes);

        if (status != PSA_SUCCESS || one_shot_length != plaintext_len ||
                memcmp(one_shot, plaintext, plaintext_len) != 0)
        {
            printf("[%s] One-shot decrypt mismatch: status=%ld\n", alg_name, (long) status);
            psa_cipher_abort(&operation);
            psa_destroy_key(key_id);
            mbedtls_psa_crypto_free();
            return 1;
        }

        psa_cipher_abort(&operation);
        status = psa_cipher_decrypt_setup(&operation, key_id, alg);

        if (status == PSA_SUCCESS)
        {
            status = psa_cipher_set_iv(&operation, iv, iv_len);
        }

        if (status == PSA_SUCCESS)
        {
            status = psa_cipher_update(&operation, output, 7u,
                                       output, 7u, &first_length);
        }

        if (status == PSA_SUCCESS && first_length == 7u)
        {
            status = psa_cipher_update(&operation, output + 7u, expected_len - 7u,
                                       output + 7u, expected_len - 7u, &second_length);
        }

        if (status == PSA_SUCCESS && second_length == expected_len - 7u)
        {
            status = psa_cipher_finish(&operation, output + expected_len,
                                       sizeof(output) - expected_len, &final_length);
        }

        if (status != PSA_SUCCESS || first_length != 7u ||
                second_length != expected_len - 7u || final_length != 0u ||
                memcmp(output, plaintext, plaintext_len) != 0)
        {
            printf("[%s] Split in-place decrypt mismatch: status=%ld, lengths=%lu/%lu/%lu\n",
                   alg_name, (long) status, (unsigned long) first_length,
                   (unsigned long) second_length, (unsigned long) final_length);
            psa_cipher_abort(&operation);
            psa_destroy_key(key_id);
            mbedtls_psa_crypto_free();
            return 1;
        }
    }

    psa_cipher_abort(&operation);
    psa_destroy_key(key_id);
    mbedtls_psa_crypto_free();
    printf("[%s] Pattern verified\n", alg_name);
    return 0;
}

int encrypt_with_symmetric_ciphers_ecb_pattern(void)
{
    static const uint8_t key[16] =
    {
        0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
        0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c
    };
    static const uint8_t plaintext[16] =
    {
        0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96,
        0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93, 0x17, 0x2a
    };
    static const uint8_t expected[16] =
    {
        0x3a, 0xd7, 0x7b, 0xb4, 0x0d, 0x7a, 0x36, 0x60,
        0xa8, 0x9e, 0xca, 0xf3, 0x24, 0x66, 0xef, 0x97
    };

    return encrypt_with_alg_and_pattern(PSA_ALG_ECB_NO_PADDING,
                                        key, sizeof(key),
                                        plaintext, sizeof(plaintext),
                                        NULL, 0,
                                        expected, sizeof(expected),
                                        "PSA_ALG_ECB_NO_PADDING");
}

int encrypt_with_symmetric_ciphers_cfb_pattern(void)
{
    static const uint8_t key[16] =
    {
        0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
        0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c
    };
    static const uint8_t iv[16] =
    {
        0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
        0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f
    };
    static const uint8_t plaintext[32] =
    {
        0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96,
        0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93, 0x17, 0x2a,
        0xae, 0x2d, 0x8a, 0x57, 0x1e, 0x03, 0xac, 0x9c,
        0x9e, 0xb7, 0x6f, 0xac, 0x45, 0xaf, 0x8e, 0x51
    };
    static const uint8_t expected[32] =
    {
        0x3b, 0x3f, 0xd9, 0x2e, 0xb7, 0x2d, 0xad, 0x20,
        0x33, 0x34, 0x49, 0xf8, 0xe8, 0x3c, 0xfb, 0x4a,
        0xc8, 0xa6, 0x45, 0x37, 0xa0, 0xb3, 0xa9, 0x3f,
        0xcd, 0xe3, 0xcd, 0xad, 0x9f, 0x1c, 0xe5, 0x8b
    };

    return encrypt_with_alg_and_pattern(PSA_ALG_CFB,
                                        key, sizeof(key),
                                        plaintext, sizeof(plaintext),
                                        iv, sizeof(iv),
                                        expected, sizeof(expected),
                                        "PSA_ALG_CFB");
}

int encrypt_with_symmetric_ciphers_ofb_pattern(void)
{
    static const uint8_t key[16] =
    {
        0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
        0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c
    };
    static const uint8_t iv[16] =
    {
        0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
        0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f
    };
    static const uint8_t plaintext[32] =
    {
        0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96,
        0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93, 0x17, 0x2a,
        0xae, 0x2d, 0x8a, 0x57, 0x1e, 0x03, 0xac, 0x9c,
        0x9e, 0xb7, 0x6f, 0xac, 0x45, 0xaf, 0x8e, 0x51
    };
    static const uint8_t expected[32] =
    {
        0x3b, 0x3f, 0xd9, 0x2e, 0xb7, 0x2d, 0xad, 0x20,
        0x33, 0x34, 0x49, 0xf8, 0xe8, 0x3c, 0xfb, 0x4a,
        0x77, 0x89, 0x50, 0x8d, 0x16, 0x91, 0x8f, 0x03,
        0xf5, 0x3c, 0x52, 0xda, 0xc5, 0x4e, 0xd8, 0x25
    };

    return encrypt_with_alg_and_pattern(PSA_ALG_OFB,
                                        key, sizeof(key),
                                        plaintext, sizeof(plaintext),
                                        iv, sizeof(iv),
                                        expected, sizeof(expected),
                                        "PSA_ALG_OFB");
}

static int test_aes_ctr_nist(void)
{
    static const uint8_t key[16] =
    {
        0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
        0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c
    };
    static const uint8_t iv[16] =
    {
        0xf0, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7,
        0xf8, 0xf9, 0xfa, 0xfb, 0xfc, 0xfd, 0xfe, 0xff
    };
    static const uint8_t plaintext[64] =
    {
        0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96,
        0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93, 0x17, 0x2a,
        0xae, 0x2d, 0x8a, 0x57, 0x1e, 0x03, 0xac, 0x9c,
        0x9e, 0xb7, 0x6f, 0xac, 0x45, 0xaf, 0x8e, 0x51,
        0x30, 0xc8, 0x1c, 0x46, 0xa3, 0x5c, 0xe4, 0x11,
        0xe5, 0xfb, 0xc1, 0x19, 0x1a, 0x0a, 0x52, 0xef,
        0xf6, 0x9f, 0x24, 0x45, 0xdf, 0x4f, 0x9b, 0x17,
        0xad, 0x2b, 0x41, 0x7b, 0xe6, 0x6c, 0x37, 0x10
    };
    static const uint8_t expected_ciphertext[64] =
    {
        0x87, 0x4d, 0x61, 0x91, 0xb6, 0x20, 0xe3, 0x26,
        0x1b, 0xef, 0x68, 0x64, 0x99, 0x0d, 0xb6, 0xce,
        0x98, 0x06, 0xf6, 0x6b, 0x79, 0x70, 0xfd, 0xff,
        0x86, 0x17, 0x18, 0x7b, 0xb9, 0xff, 0xfd, 0xff,
        0x5a, 0xe4, 0xdf, 0x3e, 0xdb, 0xd5, 0xd3, 0x5e,
        0x5b, 0x4f, 0x09, 0x02, 0x0d, 0xb0, 0x3e, 0xab,
        0x1e, 0x03, 0x1d, 0xda, 0x2f, 0xbe, 0x03, 0xd1,
        0x79, 0x21, 0x70, 0xa0, 0xf3, 0x00, 0x9c, 0xee
    };
    static const size_t encrypt_chunks[] = {7U, 9U, 1U, 31U, 16U};
    static const size_t decrypt_chunks[] = {16U, 1U, 15U, 17U, 15U};
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_key_id_t key_id = PSA_KEY_ID_NULL;
    psa_cipher_operation_t operation = PSA_CIPHER_OPERATION_INIT;
    uint8_t output[sizeof(plaintext)];
    uint8_t prefixed[sizeof(iv) + sizeof(expected_ciphertext)];
    size_t offset;
    size_t total_length;
    size_t output_length;
    size_t finish_length;
    size_t index;
    psa_status_t status;
    int result = 1;

    status = psa_crypto_init();

    if (status != PSA_SUCCESS)
    {
        printf("[AES-CTR] PSA initialization failed: %ld\n", (long) status);
        return 1;
    }

    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
    psa_set_key_algorithm(&attributes, PSA_ALG_CTR);
    psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attributes, 128U);
    status = psa_import_key(&attributes, key, sizeof(key), &key_id);
    psa_reset_key_attributes(&attributes);

    if (status != PSA_SUCCESS)
    {
        printf("[AES-CTR] Key import failed: %ld\n", (long) status);
        goto cleanup;
    }

    psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attributes, 128u);
    status = nvt_cipher_transparent_cipher_encrypt(&attributes, key, sizeof(key),
                                                   PSA_ALG_CTR, iv, sizeof(iv),
                                                   plaintext, sizeof(plaintext),
                                                   output, sizeof(output), &output_length);

    if (status != PSA_SUCCESS || output_length != sizeof(expected_ciphertext) ||
            memcmp(output, expected_ciphertext, sizeof(expected_ciphertext)) != 0)
    {
        printf("[AES-CTR] One-shot encrypt mismatch: %ld\n", (long) status);
        goto cleanup;
    }

    memcpy(prefixed, iv, sizeof(iv));
    memcpy(prefixed + sizeof(iv), expected_ciphertext, sizeof(expected_ciphertext));
    status = nvt_cipher_transparent_cipher_decrypt(&attributes, key, sizeof(key),
                                                   PSA_ALG_CTR, prefixed, sizeof(prefixed),
                                                   output, sizeof(output), &output_length);
    psa_reset_key_attributes(&attributes);

    if (status != PSA_SUCCESS || output_length != sizeof(plaintext) ||
            memcmp(output, plaintext, sizeof(plaintext)) != 0)
    {
        printf("[AES-CTR] One-shot decrypt mismatch: %ld\n", (long) status);
        goto cleanup;
    }

    printf("[PASS] AES-128-CTR one-shot NIST encrypt/decrypt\n");

    for (index = 0U; index < 2U; index++)
    {
        const uint8_t *input = (index == 0U) ? plaintext : expected_ciphertext;
        const uint8_t *expected = (index == 0U) ? expected_ciphertext : plaintext;
        const size_t *chunks = (index == 0U) ? encrypt_chunks : decrypt_chunks;
        size_t chunk_count = (index == 0U)
                             ? sizeof(encrypt_chunks) / sizeof(encrypt_chunks[0])
                             : sizeof(decrypt_chunks) / sizeof(decrypt_chunks[0]);

        status = (index == 0U)
                 ? psa_cipher_encrypt_setup(&operation, key_id, PSA_ALG_CTR)
                 : psa_cipher_decrypt_setup(&operation, key_id, PSA_ALG_CTR);

        if (status == PSA_SUCCESS)
        {
            status = psa_cipher_set_iv(&operation, iv, sizeof(iv));
        }

        if (status != PSA_SUCCESS)
        {
            printf("[AES-CTR] %s setup failed: %ld\n",
                   index == 0U ? "Encrypt" : "Decrypt", (long) status);
            goto cleanup;
        }

        offset = 0U;
        total_length = 0U;

        for (size_t chunk_index = 0U; chunk_index < chunk_count; chunk_index++)
        {
            status = psa_cipher_update(&operation,
                                       input + offset,
                                       chunks[chunk_index],
                                       output + total_length,
                                       sizeof(output) - total_length,
                                       &output_length);

            if (status != PSA_SUCCESS || output_length != chunks[chunk_index])
            {
                printf("[AES-CTR] Update %lu failed: status=%ld, output=%lu\n",
                       (unsigned long) chunk_index, (long) status,
                       (unsigned long) output_length);
                goto cleanup;
            }

            offset += chunks[chunk_index];
            total_length += output_length;
        }

        status = psa_cipher_finish(&operation,
                                   output + total_length,
                                   sizeof(output) - total_length,
                                   &finish_length);

        if (status != PSA_SUCCESS || finish_length != 0U ||
                total_length != sizeof(output) ||
                memcmp(output, expected, sizeof(output)) != 0)
        {
            printf("[AES-CTR] %s vector mismatch: status=%ld\n",
                   index == 0U ? "Encrypt" : "Decrypt", (long) status);
            goto cleanup;
        }

        psa_cipher_abort(&operation);
        printf("[PASS] AES-128-CTR %s NIST vector (multipart)\n",
               index == 0U ? "encrypt" : "decrypt");
    }

    result = 0;

cleanup:
    psa_cipher_abort(&operation);
    psa_reset_key_attributes(&attributes);

    if (key_id != PSA_KEY_ID_NULL)
    {
        psa_destroy_key(key_id);
    }

    mbedtls_psa_crypto_free();
    return result;
}

/*
 * AES-128-CBC-PKCS7. Key/IV/plaintext from NIST SP 800-38A F.2.1; expected
 * ciphertexts computed with Python `cryptography`. The direct driver calls
 * prove the hardware handles PKCS7 (the driver used to return NOT_SUPPORTED).
 */
static int test_aes_cbc_pkcs7(void)
{
    static const uint8_t key[16] =
    {
        0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
        0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c
    };
    static const uint8_t iv[16] =
    {
        0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
        0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f
    };
    static const uint8_t plaintext[33] =
    {
        0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96,
        0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93, 0x17, 0x2a,
        0xae, 0x2d, 0x8a, 0x57, 0x1e, 0x03, 0xac, 0x9c,
        0x9e, 0xb7, 0x6f, 0xac, 0x45, 0xaf, 0x8e, 0x51,
        0x30
    };
    static const uint8_t ct_0[16] =
    {
        0xc8, 0x4a, 0xf0, 0xb6, 0x13, 0x43, 0x5d, 0x5d,
        0x91, 0x82, 0x80, 0x1a, 0x9b, 0xd9, 0x32, 0x0b
    };
    static const uint8_t ct_17[32] =
    {
        0x76, 0x49, 0xab, 0xac, 0x81, 0x19, 0xb2, 0x46,
        0xce, 0xe9, 0x8e, 0x9b, 0x12, 0xe9, 0x19, 0x7d,
        0x34, 0xd2, 0xd2, 0x60, 0x17, 0x31, 0x13, 0x00,
        0x8c, 0x28, 0x11, 0x2c, 0x77, 0x66, 0x8c, 0x86
    };
    static const uint8_t ct_32[48] =
    {
        0x76, 0x49, 0xab, 0xac, 0x81, 0x19, 0xb2, 0x46,
        0xce, 0xe9, 0x8e, 0x9b, 0x12, 0xe9, 0x19, 0x7d,
        0x50, 0x86, 0xcb, 0x9b, 0x50, 0x72, 0x19, 0xee,
        0x95, 0xdb, 0x11, 0x3a, 0x91, 0x76, 0x78, 0xb2,
        0x55, 0xe2, 0x1d, 0x71, 0x00, 0xb9, 0x88, 0xff,
        0xec, 0x32, 0xfe, 0xea, 0xfa, 0xf2, 0x35, 0x38
    };
    static const uint8_t ct_33[48] =
    {
        0x76, 0x49, 0xab, 0xac, 0x81, 0x19, 0xb2, 0x46,
        0xce, 0xe9, 0x8e, 0x9b, 0x12, 0xe9, 0x19, 0x7d,
        0x50, 0x86, 0xcb, 0x9b, 0x50, 0x72, 0x19, 0xee,
        0x95, 0xdb, 0x11, 0x3a, 0x91, 0x76, 0x78, 0xb2,
        0x89, 0x52, 0xd7, 0x0a, 0x60, 0xe8, 0x38, 0x27,
        0x48, 0xf7, 0xe7, 0x5c, 0x96, 0x5d, 0x86, 0xd2
    };
    static const struct
    {
        size_t pt_len;
        const uint8_t *ct;
        size_t ct_len;
    } cases[] =
    {
        {0U, ct_0, sizeof(ct_0)},     /* whole padding block */
        {17U, ct_17, sizeof(ct_17)},
        {32U, ct_32, sizeof(ct_32)},  /* block-aligned: extra padding block */
        {33U, ct_33, sizeof(ct_33)},
    };
    static const size_t encrypt_chunks[] = {5U, 11U, 1U, 16U};  /* 33 bytes */
    static const size_t decrypt_chunks[] = {16U, 1U, 15U, 16U}; /* 48 bytes */
    /* XOR into C1[15] flips P2[15] (pad 0x0f of the 17-byte case) to 14, 0, 16, 47. */
    static const uint8_t bad_pad_flips[] = {0x01U, 0x0fU, 0x1fU, 0x20U};
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_key_id_t key_id = PSA_KEY_ID_NULL;
    psa_cipher_operation_t operation = PSA_CIPHER_OPERATION_INIT;
    uint8_t prefixed[sizeof(iv) + 48U];
    uint8_t output[64];
    size_t output_length;
    size_t total_length;
    size_t offset;
    size_t index;
    psa_status_t status;
    int result = 1;

    status = psa_crypto_init();

    if (status != PSA_SUCCESS)
    {
        printf("[AES-CBC-PKCS7] PSA initialization failed: %ld\n", (long) status);
        return 1;
    }

    psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attributes, 128U);

    for (index = 0U; index < sizeof(cases) / sizeof(cases[0]); index++)
    {
        status = nvt_cipher_transparent_cipher_encrypt(&attributes, key, sizeof(key),
                                                       PSA_ALG_CBC_PKCS7, iv, sizeof(iv),
                                                       plaintext, cases[index].pt_len,
                                                       output, sizeof(output), &output_length);

        if (status != PSA_SUCCESS || output_length != cases[index].ct_len ||
                memcmp(output, cases[index].ct, cases[index].ct_len) != 0)
        {
            printf("[AES-CBC-PKCS7] %lu-byte HW encrypt mismatch: %ld\n",
                   (unsigned long) cases[index].pt_len, (long) status);
            goto cleanup;
        }

        memcpy(prefixed, iv, sizeof(iv));
        memcpy(prefixed + sizeof(iv), cases[index].ct, cases[index].ct_len);
        status = nvt_cipher_transparent_cipher_decrypt(&attributes, key, sizeof(key),
                                                       PSA_ALG_CBC_PKCS7, prefixed,
                                                       sizeof(iv) + cases[index].ct_len,
                                                       output, sizeof(output), &output_length);

        if (status != PSA_SUCCESS || output_length != cases[index].pt_len ||
                memcmp(output, plaintext, cases[index].pt_len) != 0)
        {
            printf("[AES-CBC-PKCS7] %lu-byte HW decrypt mismatch: %ld\n",
                   (unsigned long) cases[index].pt_len, (long) status);
            goto cleanup;
        }

        printf("[PASS] AES-128-CBC-PKCS7 %lu-byte HW one-shot encrypt/decrypt\n",
               (unsigned long) cases[index].pt_len);
    }

    for (index = 0U; index < sizeof(bad_pad_flips); index++)
    {
        memcpy(prefixed, iv, sizeof(iv));
        memcpy(prefixed + sizeof(iv), ct_17, sizeof(ct_17));
        prefixed[sizeof(iv) + 15U] ^= bad_pad_flips[index];
        status = nvt_cipher_transparent_cipher_decrypt(&attributes, key, sizeof(key),
                                                       PSA_ALG_CBC_PKCS7, prefixed,
                                                       sizeof(iv) + sizeof(ct_17),
                                                       output, sizeof(output), &output_length);

        if (status != PSA_ERROR_INVALID_PADDING)
        {
            printf("[AES-CBC-PKCS7] bad padding (flip 0x%02x) not rejected: %ld\n",
                   bad_pad_flips[index], (long) status);
            goto cleanup;
        }
    }

    printf("[PASS] AES-128-CBC-PKCS7 bad padding (pad 14, 0, 16, 47) -> INVALID_PADDING\n");

    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
    psa_set_key_algorithm(&attributes, PSA_ALG_CBC_PKCS7);
    status = psa_import_key(&attributes, key, sizeof(key), &key_id);

    if (status != PSA_SUCCESS)
    {
        printf("[AES-CBC-PKCS7] Key import failed: %ld\n", (long) status);
        goto cleanup;
    }

    for (index = 0U; index < 2U; index++)
    {
        const uint8_t *input = (index == 0U) ? plaintext : ct_33;
        const uint8_t *expected = (index == 0U) ? ct_33 : plaintext;
        const size_t expected_len = (index == 0U) ? sizeof(ct_33) : sizeof(plaintext);
        const size_t *chunks = (index == 0U) ? encrypt_chunks : decrypt_chunks;
        const size_t chunk_count = (index == 0U)
                                   ? sizeof(encrypt_chunks) / sizeof(encrypt_chunks[0])
                                   : sizeof(decrypt_chunks) / sizeof(decrypt_chunks[0]);
        size_t chunk_index;

        status = (index == 0U)
                 ? psa_cipher_encrypt_setup(&operation, key_id, PSA_ALG_CBC_PKCS7)
                 : psa_cipher_decrypt_setup(&operation, key_id, PSA_ALG_CBC_PKCS7);

        if (status == PSA_SUCCESS)
        {
            status = psa_cipher_set_iv(&operation, iv, sizeof(iv));
        }

        offset = 0U;
        total_length = 0U;

        for (chunk_index = 0U; (status == PSA_SUCCESS) && (chunk_index < chunk_count); chunk_index++)
        {
            status = psa_cipher_update(&operation, input + offset, chunks[chunk_index],
                                       output + total_length, sizeof(output) - total_length,
                                       &output_length);
            offset += chunks[chunk_index];
            total_length += output_length;
        }

        if (status == PSA_SUCCESS)
        {
            status = psa_cipher_finish(&operation, output + total_length,
                                       sizeof(output) - total_length, &output_length);
            total_length += output_length;
        }

        if (status != PSA_SUCCESS || total_length != expected_len ||
                memcmp(output, expected, expected_len) != 0)
        {
            printf("[AES-CBC-PKCS7] multipart %s mismatch: status=%ld, length=%lu\n",
                   index == 0U ? "encrypt" : "decrypt", (long) status,
                   (unsigned long) total_length);
            goto cleanup;
        }

        psa_cipher_abort(&operation);
        printf("[PASS] AES-128-CBC-PKCS7 multipart %s (unaligned chunks)\n",
               index == 0U ? "encrypt" : "decrypt");
    }

    status = psa_cipher_decrypt_setup(&operation, key_id, PSA_ALG_CBC_PKCS7);

    if (status == PSA_SUCCESS)
    {
        status = psa_cipher_set_iv(&operation, iv, sizeof(iv));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_cipher_update(&operation, ct_33, sizeof(ct_33),
                                   output, sizeof(output), &total_length);
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_cipher_finish(&operation, output + total_length, 0U, &output_length);
    }

    psa_cipher_abort(&operation);

    if (status != PSA_ERROR_BUFFER_TOO_SMALL)
    {
        printf("[AES-CBC-PKCS7] short finish buffer not rejected: %ld\n", (long) status);
        goto cleanup;
    }

    printf("[PASS] AES-128-CBC-PKCS7 short finish buffer -> BUFFER_TOO_SMALL\n");

    memcpy(prefixed, iv, sizeof(iv));
    memcpy(prefixed + sizeof(iv), ct_17, 17U);
    status = psa_cipher_decrypt(key_id, PSA_ALG_CBC_PKCS7, prefixed, sizeof(iv) + 17U,
                                output, sizeof(output), &output_length);

    if (status != PSA_ERROR_INVALID_ARGUMENT)
    {
        printf("[AES-CBC-PKCS7] partial-block ciphertext not rejected: %ld\n", (long) status);
        goto cleanup;
    }

    printf("[PASS] AES-128-CBC-PKCS7 partial-block ciphertext -> INVALID_ARGUMENT\n");

    status = psa_cipher_encrypt(key_id, PSA_ALG_CBC_PKCS7, plaintext, sizeof(plaintext),
                                prefixed, sizeof(prefixed), &total_length);

    if (status == PSA_SUCCESS)
    {
        status = psa_cipher_decrypt(key_id, PSA_ALG_CBC_PKCS7, prefixed, total_length,
                                    output, sizeof(output), &output_length);
    }

    if (status != PSA_SUCCESS || total_length != sizeof(prefixed) ||
            output_length != sizeof(plaintext) ||
            memcmp(output, plaintext, sizeof(plaintext)) != 0)
    {
        printf("[AES-CBC-PKCS7] PSA random-IV round trip failed: %ld\n", (long) status);
        goto cleanup;
    }

    printf("[PASS] AES-128-CBC-PKCS7 PSA one-shot round trip (random IV)\n");
    result = 0;

cleanup:
    psa_cipher_abort(&operation);
    psa_reset_key_attributes(&attributes);

    if (key_id != PSA_KEY_ID_NULL)
    {
        psa_destroy_key(key_id);
    }

    mbedtls_psa_crypto_free();
    return result;
}

/*
 * CCM* without a tag (IEEE 802.15.4 encryption only) is AES-CTR with the first counter block
 * 0x01 || nonce(13) || 0x0001. The KATs are SHA-256 digests of ciphertexts computed with an
 * independent AES implementation (Python `cryptography`).
 */
static int test_aes_ccm_star_no_tag(void)
{
    static const uint8_t key[16] =
    {
        0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
        0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f
    };
    static const uint8_t nonce[13] =
    {
        0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xab, 0xac
    };
    static const struct
    {
        size_t length;
        uint8_t digest[32];
    } vectors[] =
    {
        {1u, {0xbb, 0xee, 0xbd, 0x87, 0x9e, 0x1d, 0xff, 0x69, 0x18, 0x54, 0x6d, 0xc0, 0xc1, 0x79, 0xfd, 0xde, 0x50, 0x5f, 0x2a, 0x21, 0x59, 0x1c, 0x9a, 0x9c, 0x96, 0xe3, 0x6b, 0x05, 0x4e, 0xc5, 0xaf, 0x83}},
        {15u, {0x01, 0x9b, 0x5f, 0x30, 0xe1, 0x23, 0x62, 0x7c, 0x19, 0x58, 0x1a, 0x72, 0x12, 0x8c, 0x5e, 0xa2, 0x75, 0x9b, 0x21, 0x3f, 0xc8, 0xa4, 0xe4, 0x5f, 0x7b, 0x2b, 0x0a, 0xdc, 0xa9, 0xbb, 0xf8, 0x04}},
        {16u, {0x02, 0xf5, 0x65, 0xcd, 0xb0, 0xf9, 0x90, 0x88, 0x91, 0xdf, 0x5a, 0x41, 0x25, 0x43, 0x48, 0x26, 0x7f, 0x2c, 0x3c, 0x33, 0xba, 0xfc, 0x09, 0x90, 0x04, 0xf4, 0x72, 0x98, 0x0c, 0xa0, 0xb1, 0x0d}},
        {17u, {0xc8, 0xdd, 0x93, 0x0a, 0x66, 0xf8, 0x54, 0x0a, 0x30, 0x1f, 0x77, 0xc3, 0x9a, 0xef, 0x16, 0xf5, 0x3b, 0xaa, 0x5b, 0x43, 0xc3, 0xf9, 0x5e, 0xb3, 0x04, 0x53, 0xd0, 0xeb, 0x5b, 0x99, 0xb7, 0x39}},
        {100u, {0x01, 0x40, 0x5c, 0x78, 0x5e, 0x28, 0x12, 0xe5, 0x67, 0x17, 0x9d, 0x2c, 0x8b, 0xe6, 0x50, 0x05, 0x16, 0x64, 0x00, 0x40, 0x69, 0xbb, 0x97, 0xae, 0x84, 0x8d, 0xa3, 0x7a, 0xd4, 0x4f, 0x2f, 0x1f}},
        {256u, {0xa3, 0x55, 0x8f, 0x30, 0x88, 0xf8, 0x9d, 0x44, 0x01, 0x81, 0x54, 0x69, 0x4b, 0xc3, 0xa5, 0x0a, 0x05, 0x20, 0x84, 0xda, 0xd5, 0x6a, 0xcc, 0xd6, 0xa9, 0x44, 0x06, 0xd7, 0xb9, 0x28, 0xb2, 0x6d}},
        {1000u, {0x39, 0x47, 0x34, 0x95, 0xab, 0x5e, 0x5d, 0xc1, 0x30, 0x05, 0x23, 0x89, 0x5b, 0x91, 0x78, 0xaf, 0x96, 0x80, 0x49, 0xd4, 0x35, 0xfd, 0xee, 0x4d, 0x33, 0xd6, 0x4c, 0x81, 0xd4, 0x44, 0xbb, 0x49}}
    };
    static uint8_t plaintext[1000];
    static uint8_t ciphertext[1000];
    static uint8_t decrypted[1000];
    static uint8_t prefixed[13 + 1000];
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_key_id_t key_id = PSA_KEY_ID_NULL;
    psa_cipher_operation_t operation = PSA_CIPHER_OPERATION_INIT;
    uint8_t digest[32];
    size_t digest_length;
    size_t output_length;
    size_t total_length;
    size_t finish_length;
    size_t index;
    size_t byte_index;
    psa_status_t status;
    int result = 1;

    status = psa_crypto_init();

    if (status != PSA_SUCCESS)
    {
        printf("[CCM*] PSA initialization failed: %ld\n", (long) status);
        return 1;
    }

    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
    psa_set_key_algorithm(&attributes, PSA_ALG_CCM_STAR_NO_TAG);
    psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attributes, 128U);
    status = psa_import_key(&attributes, key, sizeof(key), &key_id);

    if (status != PSA_SUCCESS)
    {
        printf("[CCM*] Key import failed: %ld\n", (long) status);
        goto cleanup;
    }

    for (index = 0U; index < sizeof(vectors) / sizeof(vectors[0]); index++)
    {
        const size_t length = vectors[index].length;
        size_t split;

        for (byte_index = 0U; byte_index < length; byte_index++)
        {
            plaintext[byte_index] = (uint8_t)(byte_index * 7U + 3U);
        }

        /* Direct driver call: proves the hardware takes the algorithm. */
        status = nvt_cipher_transparent_cipher_encrypt(&attributes, key, sizeof(key),
                                                       PSA_ALG_CCM_STAR_NO_TAG, nonce, sizeof(nonce),
                                                       plaintext, length,
                                                       ciphertext, sizeof(ciphertext), &output_length);

        if (status == PSA_SUCCESS)
        {
            status = psa_hash_compute(PSA_ALG_SHA_256, ciphertext, length,
                                      digest, sizeof(digest), &digest_length);
        }

        if (status != PSA_SUCCESS || output_length != length ||
                memcmp(digest, vectors[index].digest, sizeof(digest)) != 0)
        {
            printf("[CCM*] %lu-byte encrypt mismatch: %ld\n", (unsigned long) length, (long) status);
            goto cleanup;
        }

        (void) memcpy(prefixed, nonce, sizeof(nonce));
        (void) memcpy(prefixed + sizeof(nonce), ciphertext, length);
        status = nvt_cipher_transparent_cipher_decrypt(&attributes, key, sizeof(key),
                                                       PSA_ALG_CCM_STAR_NO_TAG,
                                                       prefixed, sizeof(nonce) + length,
                                                       decrypted, sizeof(decrypted), &output_length);

        if (status != PSA_SUCCESS || output_length != length ||
                memcmp(decrypted, plaintext, length) != 0)
        {
            printf("[CCM*] %lu-byte decrypt mismatch: %ld\n", (unsigned long) length, (long) status);
            goto cleanup;
        }

        /* PSA multipart with the nonce set by the caller and an odd first chunk. */
        split = (length > 5U) ? 5U : length;
        status = psa_cipher_encrypt_setup(&operation, key_id, PSA_ALG_CCM_STAR_NO_TAG);

        if (status == PSA_SUCCESS)
        {
            status = psa_cipher_set_iv(&operation, nonce, sizeof(nonce));
        }

        if (status == PSA_SUCCESS)
        {
            status = psa_cipher_update(&operation, plaintext, split,
                                       decrypted, sizeof(decrypted), &output_length);
        }

        total_length = output_length;

        if (status == PSA_SUCCESS)
        {
            status = psa_cipher_update(&operation, plaintext + split, length - split,
                                       decrypted + total_length, sizeof(decrypted) - total_length,
                                       &output_length);
            total_length += output_length;
        }

        if (status == PSA_SUCCESS)
        {
            status = psa_cipher_finish(&operation, decrypted + total_length,
                                       sizeof(decrypted) - total_length, &finish_length);
            total_length += finish_length;
        }

        psa_cipher_abort(&operation);

        if (status != PSA_SUCCESS || total_length != length ||
                memcmp(decrypted, ciphertext, length) != 0)
        {
            printf("[CCM*] %lu-byte multipart mismatch: %ld\n", (unsigned long) length, (long) status);
            goto cleanup;
        }

        printf("[PASS] CCM* no-tag %lu bytes: driver one-shot, decrypt and PSA multipart\n",
               (unsigned long) length);
    }

    /* The nonce must be 13 bytes. */
    status = nvt_cipher_transparent_cipher_encrypt(&attributes, key, sizeof(key),
                                                   PSA_ALG_CCM_STAR_NO_TAG, key, 16U,
                                                   plaintext, 16U,
                                                   ciphertext, sizeof(ciphertext), &output_length);

    if (status != PSA_ERROR_INVALID_ARGUMENT)
    {
        printf("[CCM*] A 16-byte nonce was not rejected: %ld\n", (long) status);
        goto cleanup;
    }

    printf("[PASS] CCM* no-tag rejects a nonce that is not 13 bytes\n");
    result = 0;

cleanup:
    psa_cipher_abort(&operation);
    psa_reset_key_attributes(&attributes);

    if (key_id != PSA_KEY_ID_NULL)
    {
        psa_destroy_key(key_id);
    }

    mbedtls_psa_crypto_free();
    return result;
}

/* ARIA/Camellia use the same modes as the AES driver, which must decline them so the
 * builtin driver answers (KATs: RFC 5794 ARIA-128, RFC 3713 Camellia-128). */
static int test_non_aes_block_cipher_fallback(void)
{
    static const struct
    {
        const char *name;
        psa_key_type_t type;
        uint8_t key[16];
        uint8_t pt[16];
        uint8_t ct[16];
    } cases[] =
    {
        {
            "ARIA-128", PSA_KEY_TYPE_ARIA,
            {
                0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
                0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f
            },
            {
                0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
                0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff
            },
            {
                0xd7, 0x18, 0xfb, 0xd6, 0xab, 0x64, 0x4c, 0x73,
                0x9d, 0xa9, 0x5f, 0x3b, 0xe6, 0x45, 0x17, 0x78
            }
        },
        {
            "Camellia-128", PSA_KEY_TYPE_CAMELLIA,
            {
                0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef,
                0xfe, 0xdc, 0xba, 0x98, 0x76, 0x54, 0x32, 0x10
            },
            {
                0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef,
                0xfe, 0xdc, 0xba, 0x98, 0x76, 0x54, 0x32, 0x10
            },
            {
                0x67, 0x67, 0x31, 0x38, 0x54, 0x96, 0x69, 0x73,
                0x08, 0x57, 0x06, 0x56, 0x48, 0xea, 0xbe, 0x43
            }
        }
    };
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_key_id_t key_id = PSA_KEY_ID_NULL;
    uint8_t output[16];
    size_t output_length;
    size_t index;
    psa_status_t status;
    int result = 1;

    status = psa_crypto_init();

    if (status != PSA_SUCCESS)
    {
        printf("[ARIA/Camellia] PSA initialization failed: %ld\n", (long) status);
        return 1;
    }

    for (index = 0U; index < sizeof(cases) / sizeof(cases[0]); index++)
    {
        psa_set_key_type(&attributes, cases[index].type);
        psa_set_key_bits(&attributes, 128U);
        status = nvt_cipher_transparent_cipher_encrypt(&attributes, cases[index].key, 16U,
                                                       PSA_ALG_ECB_NO_PADDING, NULL, 0U,
                                                       cases[index].pt, 16U,
                                                       output, sizeof(output), &output_length);

        if (status != PSA_ERROR_NOT_SUPPORTED)
        {
            printf("[%s] AES driver did not decline: %ld\n", cases[index].name, (long) status);
            goto cleanup;
        }

        psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_ENCRYPT);
        psa_set_key_algorithm(&attributes, PSA_ALG_ECB_NO_PADDING);
        status = psa_import_key(&attributes, cases[index].key, 16U, &key_id);
        psa_reset_key_attributes(&attributes);

        if (status == PSA_SUCCESS)
        {
            status = psa_cipher_encrypt(key_id, PSA_ALG_ECB_NO_PADDING, cases[index].pt, 16U,
                                        output, sizeof(output), &output_length);
        }

        if (status != PSA_SUCCESS || output_length != 16U ||
                memcmp(output, cases[index].ct, 16U) != 0)
        {
            printf("[%s] ECB software fallback failed: %ld\n", cases[index].name, (long) status);
            goto cleanup;
        }

        psa_destroy_key(key_id);
        key_id = PSA_KEY_ID_NULL;
        printf("[PASS] %s ECB via software fallback (AES driver declines)\n", cases[index].name);
    }

    result = 0;

cleanup:
    psa_reset_key_attributes(&attributes);

    if (key_id != PSA_KEY_ID_NULL)
    {
        psa_destroy_key(key_id);
    }

    mbedtls_psa_crypto_free();
    return result;
}

/* ECB/CBC without padding accept update chunks of any size; only the total must be
 * whole blocks by finish (NIST SP 800-38A F.1.1 / F.2.1). */
static int test_block_mode_unaligned_updates(void)
{
    static const uint8_t key[16] =
    {
        0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
        0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c
    };
    static const uint8_t iv[16] =
    {
        0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
        0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f
    };
    static const uint8_t plaintext[64] =
    {
        0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96,
        0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93, 0x17, 0x2a,
        0xae, 0x2d, 0x8a, 0x57, 0x1e, 0x03, 0xac, 0x9c,
        0x9e, 0xb7, 0x6f, 0xac, 0x45, 0xaf, 0x8e, 0x51,
        0x30, 0xc8, 0x1c, 0x46, 0xa3, 0x5c, 0xe4, 0x11,
        0xe5, 0xfb, 0xc1, 0x19, 0x1a, 0x0a, 0x52, 0xef,
        0xf6, 0x9f, 0x24, 0x45, 0xdf, 0x4f, 0x9b, 0x17,
        0xad, 0x2b, 0x41, 0x7b, 0xe6, 0x6c, 0x37, 0x10
    };
    static const uint8_t ecb_ct[64] =
    {
        0x3a, 0xd7, 0x7b, 0xb4, 0x0d, 0x7a, 0x36, 0x60,
        0xa8, 0x9e, 0xca, 0xf3, 0x24, 0x66, 0xef, 0x97,
        0xf5, 0xd3, 0xd5, 0x85, 0x03, 0xb9, 0x69, 0x9d,
        0xe7, 0x85, 0x89, 0x5a, 0x96, 0xfd, 0xba, 0xaf,
        0x43, 0xb1, 0xcd, 0x7f, 0x59, 0x8e, 0xce, 0x23,
        0x88, 0x1b, 0x00, 0xe3, 0xed, 0x03, 0x06, 0x88,
        0x7b, 0x0c, 0x78, 0x5e, 0x27, 0xe8, 0xad, 0x3f,
        0x82, 0x23, 0x20, 0x71, 0x04, 0x72, 0x5d, 0xd4
    };
    static const uint8_t cbc_ct[64] =
    {
        0x76, 0x49, 0xab, 0xac, 0x81, 0x19, 0xb2, 0x46,
        0xce, 0xe9, 0x8e, 0x9b, 0x12, 0xe9, 0x19, 0x7d,
        0x50, 0x86, 0xcb, 0x9b, 0x50, 0x72, 0x19, 0xee,
        0x95, 0xdb, 0x11, 0x3a, 0x91, 0x76, 0x78, 0xb2,
        0x73, 0xbe, 0xd6, 0xb8, 0xe3, 0xc1, 0x74, 0x3b,
        0x71, 0x16, 0xe6, 0x9e, 0x22, 0x22, 0x95, 0x16,
        0x3f, 0xf1, 0xca, 0xa1, 0x68, 0x1f, 0xac, 0x09,
        0x12, 0x0e, 0xca, 0x30, 0x75, 0x86, 0xe1, 0xa7
    };
    static const size_t chunks[] = {5U, 11U, 1U, 31U, 16U};
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_key_id_t key_id = PSA_KEY_ID_NULL;
    psa_cipher_operation_t operation = PSA_CIPHER_OPERATION_INIT;
    uint8_t output[64];
    size_t output_length;
    size_t total_length;
    size_t offset;
    size_t index;
    psa_status_t status;
    int result = 1;

    status = psa_crypto_init();

    if (status != PSA_SUCCESS)
    {
        printf("[ECB/CBC] PSA initialization failed: %ld\n", (long) status);
        return 1;
    }

    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
    psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attributes, 128U);

    for (index = 0U; index < 4U; index++)
    {
        const psa_algorithm_t alg = (index < 2U) ? PSA_ALG_ECB_NO_PADDING : PSA_ALG_CBC_NO_PADDING;
        const int encrypt = (index % 2U) == 0U;
        const uint8_t *ciphertext = (index < 2U) ? ecb_ct : cbc_ct;
        const uint8_t *input = encrypt ? plaintext : ciphertext;
        const uint8_t *expected = encrypt ? ciphertext : plaintext;
        const char *name = (index < 2U) ? "ECB" : "CBC";
        size_t chunk_index;

        psa_set_key_algorithm(&attributes, alg);
        status = psa_import_key(&attributes, key, sizeof(key), &key_id);

        if (status == PSA_SUCCESS)
        {
            status = encrypt ? psa_cipher_encrypt_setup(&operation, key_id, alg)
                     : psa_cipher_decrypt_setup(&operation, key_id, alg);
        }

        if ((status == PSA_SUCCESS) && (alg == PSA_ALG_CBC_NO_PADDING))
        {
            status = psa_cipher_set_iv(&operation, iv, sizeof(iv));
        }

        offset = 0U;
        total_length = 0U;

        for (chunk_index = 0U;
                (status == PSA_SUCCESS) && (chunk_index < sizeof(chunks) / sizeof(chunks[0]));
                chunk_index++)
        {
            status = psa_cipher_update(&operation, input + offset, chunks[chunk_index],
                                       output + total_length, sizeof(output) - total_length,
                                       &output_length);
            offset += chunks[chunk_index];
            total_length += output_length;
        }

        if (status == PSA_SUCCESS)
        {
            status = psa_cipher_finish(&operation, output + total_length,
                                       sizeof(output) - total_length, &output_length);
            total_length += output_length;
        }

        psa_cipher_abort(&operation);

        if (status != PSA_SUCCESS || total_length != sizeof(output) ||
                memcmp(output, expected, sizeof(output)) != 0)
        {
            printf("[%s] unaligned multipart %s failed: status=%ld, length=%lu\n", name,
                   encrypt ? "encrypt" : "decrypt", (long) status, (unsigned long) total_length);
            goto cleanup;
        }

        printf("[PASS] AES-128-%s multipart %s (unaligned chunks)\n", name,
               encrypt ? "encrypt" : "decrypt");

        /* 17 bytes leave a partial block that finish must reject. */
        status = encrypt ? psa_cipher_encrypt_setup(&operation, key_id, alg)
                 : psa_cipher_decrypt_setup(&operation, key_id, alg);

        if ((status == PSA_SUCCESS) && (alg == PSA_ALG_CBC_NO_PADDING))
        {
            status = psa_cipher_set_iv(&operation, iv, sizeof(iv));
        }

        if (status == PSA_SUCCESS)
        {
            status = psa_cipher_update(&operation, input, 17U, output, sizeof(output),
                                       &output_length);
        }

        if (status == PSA_SUCCESS)
        {
            status = psa_cipher_finish(&operation, output + output_length,
                                       sizeof(output) - output_length, &total_length);
        }

        psa_cipher_abort(&operation);

        if (status != PSA_ERROR_INVALID_ARGUMENT)
        {
            printf("[%s] partial block at finish not rejected: %ld\n", name, (long) status);
            goto cleanup;
        }

        psa_destroy_key(key_id);
        key_id = PSA_KEY_ID_NULL;
    }

    printf("[PASS] AES-128-ECB/CBC partial block at finish -> INVALID_ARGUMENT\n");
    result = 0;

cleanup:
    psa_cipher_abort(&operation);
    psa_reset_key_attributes(&attributes);

    if (key_id != PSA_KEY_ID_NULL)
    {
        psa_destroy_key(key_id);
    }

    mbedtls_psa_crypto_free();
    return result;
}

static int test_aes_cmac_nist(void)
{
    static const uint8_t key_128[16] =
    {
        0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
        0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c
    };
    static const uint8_t key_192[24] =
    {
        0x8e, 0x73, 0xb0, 0xf7, 0xda, 0x0e, 0x64, 0x52,
        0xc8, 0x10, 0xf3, 0x2b, 0x80, 0x90, 0x79, 0xe5,
        0x62, 0xf8, 0xea, 0xd2, 0x52, 0x2c, 0x6b, 0x7b
    };
    static const uint8_t key_256[32] =
    {
        0x60, 0x3d, 0xeb, 0x10, 0x15, 0xca, 0x71, 0xbe,
        0x2b, 0x73, 0xae, 0xf0, 0x85, 0x7d, 0x77, 0x81,
        0x1f, 0x35, 0x2c, 0x07, 0x3b, 0x61, 0x08, 0xd7,
        0x2d, 0x98, 0x10, 0xa3, 0x09, 0x14, 0xdf, 0xf4
    };
    static const uint8_t invalid_key_160[20] = {0};
    static const uint8_t message[64] =
    {
        0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96,
        0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93, 0x17, 0x2a,
        0xae, 0x2d, 0x8a, 0x57, 0x1e, 0x03, 0xac, 0x9c,
        0x9e, 0xb7, 0x6f, 0xac, 0x45, 0xaf, 0x8e, 0x51,
        0x30, 0xc8, 0x1c, 0x46, 0xa3, 0x5c, 0xe4, 0x11,
        0xe5, 0xfb, 0xc1, 0x19, 0x1a, 0x0a, 0x52, 0xef,
        0xf6, 0x9f, 0x24, 0x45, 0xdf, 0x4f, 0x9b, 0x17,
        0xad, 0x2b, 0x41, 0x7b, 0xe6, 0x6c, 0x37, 0x10
    };
    static const uint8_t expected_empty[16] =
    {
        0xbb, 0x1d, 0x69, 0x29, 0xe9, 0x59, 0x37, 0x28,
        0x7f, 0xa3, 0x7d, 0x12, 0x9b, 0x75, 0x67, 0x46
    };
    static const uint8_t expected_one_block[16] =
    {
        0x07, 0x0a, 0x16, 0xb4, 0x6b, 0x4d, 0x41, 0x44,
        0xf7, 0x9b, 0xdd, 0x9d, 0xd0, 0x4a, 0x28, 0x7c
    };
    static const uint8_t expected_128_20_bytes[16] =
    {
        0x7d, 0x85, 0x44, 0x9e, 0xa6, 0xea, 0x19, 0xc8,
        0x23, 0xa7, 0xbf, 0x78, 0x83, 0x7d, 0xfa, 0xde
    };
    static const uint8_t expected_128_64_bytes[16] =
    {
        0x51, 0xf0, 0xbe, 0xbf, 0x7e, 0x3b, 0x9d, 0x92,
        0xfc, 0x49, 0x74, 0x17, 0x79, 0x36, 0x3c, 0xfe
    };
    static const uint8_t expected_192_empty[16] =
    {
        0xd1, 0x7d, 0xdf, 0x46, 0xad, 0xaa, 0xcd, 0xe5,
        0x31, 0xca, 0xc4, 0x83, 0xde, 0x7a, 0x93, 0x67
    };
    static const uint8_t expected_192_one_block[16] =
    {
        0x9e, 0x99, 0xa7, 0xbf, 0x31, 0xe7, 0x10, 0x90,
        0x06, 0x62, 0xf6, 0x5e, 0x61, 0x7c, 0x51, 0x84
    };
    static const uint8_t expected_192_20_bytes[16] =
    {
        0x3d, 0x75, 0xc1, 0x94, 0xed, 0x96, 0x07, 0x04,
        0x44, 0xa9, 0xfa, 0x7e, 0xc7, 0x40, 0xec, 0xf8
    };
    static const uint8_t expected_192_64_bytes[16] =
    {
        0xa1, 0xd5, 0xdf, 0x0e, 0xed, 0x79, 0x0f, 0x79,
        0x4d, 0x77, 0x58, 0x96, 0x59, 0xf3, 0x9a, 0x11
    };
    static const uint8_t expected_256_empty[16] =
    {
        0x02, 0x89, 0x62, 0xf6, 0x1b, 0x7b, 0xf8, 0x9e,
        0xfc, 0x6b, 0x55, 0x1f, 0x46, 0x67, 0xd9, 0x83
    };
    static const uint8_t expected_256_one_block[16] =
    {
        0x28, 0xa7, 0x02, 0x3f, 0x45, 0x2e, 0x8f, 0x82,
        0xbd, 0x4b, 0xf2, 0x8d, 0x8c, 0x37, 0xc3, 0x5c
    };
    static const uint8_t expected_256_20_bytes[16] =
    {
        0x15, 0x67, 0x27, 0xdc, 0x08, 0x78, 0x94, 0x4a,
        0x02, 0x3c, 0x1f, 0xe0, 0x3b, 0xad, 0x6d, 0x93
    };
    static const uint8_t expected_256_64_bytes[16] =
    {
        0xe1, 0x99, 0x21, 0x90, 0x54, 0x9f, 0x6e, 0xd5,
        0x69, 0x6a, 0x2c, 0x05, 0x6c, 0x31, 0x54, 0x10
    };
    static const struct
    {
        const uint8_t *key;
        size_t key_length;
        const char *name;
        const uint8_t *expected_empty;
        const uint8_t *expected_one_block;
        const uint8_t *expected_20_bytes;
        const uint8_t *expected_64_bytes;
    } key_cases[] =
    {
        {
            key_128, sizeof(key_128), "AES-128",
            expected_empty, expected_one_block, expected_128_20_bytes,
            expected_128_64_bytes
        },
        {
            key_192, sizeof(key_192), "AES-192",
            expected_192_empty, expected_192_one_block,
            expected_192_20_bytes, expected_192_64_bytes
        },
        {
            key_256, sizeof(key_256), "AES-256",
            expected_256_empty, expected_256_one_block,
            expected_256_20_bytes, expected_256_64_bytes
        }
    };
    static const struct
    {
        const uint8_t *input;
        size_t input_length;
        const char *name;
    } message_cases[] =
    {
        {NULL, 0u, "empty"},
        {message, 16u, "one-block"},
        {message, 20u, "20-byte"},
        {message, sizeof(message), "64-byte"}
    };
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_key_id_t key_id = PSA_KEY_ID_NULL;
    uint8_t actual[16];
    size_t actual_length;
    size_t key_index;
    size_t message_index;
    psa_status_t status;
    int result = 1;

    status = psa_crypto_init();

    if (status != PSA_SUCCESS)
    {
        printf("[CMAC] PSA initialization failed: %ld\n", (long) status);
        return 1;
    }

    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_SIGN_MESSAGE);
    psa_set_key_algorithm(&attributes,
                          PSA_ALG_AT_LEAST_THIS_LENGTH_MAC(PSA_ALG_CMAC, 8u));
    psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attributes, 160u);
    status = psa_import_key(&attributes, invalid_key_160,
                            sizeof(invalid_key_160), &key_id);
    psa_reset_key_attributes(&attributes);

    if (status != PSA_ERROR_INVALID_ARGUMENT || key_id != PSA_KEY_ID_NULL)
    {
        printf("[FAIL] Invalid AES-CMAC key size was not rejected: status=%ld\n",
               (long) status);

        if (key_id != PSA_KEY_ID_NULL)
        {
            psa_destroy_key(key_id);
            key_id = PSA_KEY_ID_NULL;
        }

        goto cleanup;
    }

    printf("[PASS] Invalid AES-CMAC key size rejected at import\n");

    for (key_index = 0u;
            key_index < sizeof(key_cases) / sizeof(key_cases[0]); key_index++)
    {
        psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_SIGN_MESSAGE |
                                PSA_KEY_USAGE_VERIFY_MESSAGE);
        psa_set_key_algorithm(&attributes,
                              PSA_ALG_AT_LEAST_THIS_LENGTH_MAC(PSA_ALG_CMAC, 8u));
        psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
        psa_set_key_bits(&attributes, key_cases[key_index].key_length * 8u);
        status = psa_import_key(&attributes, key_cases[key_index].key,
                                key_cases[key_index].key_length, &key_id);
        psa_reset_key_attributes(&attributes);

        if (status != PSA_SUCCESS)
        {
            printf("[CMAC] %s key import failed: %ld\n",
                   key_cases[key_index].name, (long) status);
            goto cleanup;
        }

        for (message_index = 0u;
                message_index < sizeof(message_cases) / sizeof(message_cases[0]);
                message_index++)
        {
            const uint8_t *expected = message_index == 0u ?
                                      key_cases[key_index].expected_empty :
                                      message_index == 1u ? key_cases[key_index].expected_one_block :
                                      message_index == 2u ? key_cases[key_index].expected_20_bytes :
                                      key_cases[key_index].expected_64_bytes;

            status = psa_mac_compute(
                         key_id, PSA_ALG_TRUNCATED_MAC(PSA_ALG_CMAC, 16u),
                         message_cases[message_index].input,
                         message_cases[message_index].input_length,
                         actual, sizeof(actual), &actual_length);

            if (status != PSA_SUCCESS || actual_length != sizeof(actual) ||
                    memcmp(actual, expected, sizeof(actual)) != 0)
            {
                printf("[FAIL] %s CMAC %s builtin oracle: status=%ld\n",
                       key_cases[key_index].name,
                       message_cases[message_index].name, (long) status);
                goto cleanup;
            }

#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)

            if (nvt_psa_cmac_last_compute_path != NVT_PSA_CMAC_PATH_BUILTIN_FALLBACK)
            {
                printf("[FAIL] %s CMAC %s oracle did not use builtin fallback\n",
                       key_cases[key_index].name,
                       message_cases[message_index].name);
                goto cleanup;
            }

#endif
            printf("[PASS] %s CMAC %s builtin oracle vector\n",
                   key_cases[key_index].name,
                   message_cases[message_index].name);

            status = psa_mac_compute(key_id, PSA_ALG_CMAC,
                                     message_cases[message_index].input,
                                     message_cases[message_index].input_length,
                                     actual, sizeof(actual), &actual_length);

            if (status != PSA_SUCCESS || actual_length != sizeof(actual) ||
                    memcmp(actual, expected, sizeof(actual)) != 0)
            {
                printf("[FAIL] %s CMAC %s NIST vector: status=%ld\n",
                       key_cases[key_index].name,
                       message_cases[message_index].name, (long) status);
                printf("[CMAC] actual=");

                for (size_t byte_index = 0u; byte_index < sizeof(actual); byte_index++)
                {
                    printf("%02x", actual[byte_index]);
                }

                printf(" expected=");

                for (size_t byte_index = 0u; byte_index < sizeof(actual); byte_index++)
                {
                    printf("%02x", expected[byte_index]);
                }

                printf("\n");
                goto cleanup;
            }

#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)

            if (nvt_psa_cmac_last_compute_path != NVT_PSA_CMAC_PATH_HARDWARE_AES)
            {
                printf("[FAIL] %s CMAC %s did not use CRPT AES\n",
                       key_cases[key_index].name,
                       message_cases[message_index].name);
                goto cleanup;
            }

            printf("[PATH] %s CMAC %s: software composition + hardware AES\n",
                   key_cases[key_index].name,
                   message_cases[message_index].name);
#endif
            printf("[PASS] %s CMAC %s NIST vector\n",
                   key_cases[key_index].name,
                   message_cases[message_index].name);
        }

        status = psa_mac_compute(key_id,
                                 PSA_ALG_TRUNCATED_MAC(PSA_ALG_CMAC, 8u),
                                 message, sizeof(message), actual,
                                 sizeof(actual), &actual_length);

        if (status != PSA_SUCCESS || actual_length != 8u ||
                memcmp(actual, key_cases[key_index].expected_64_bytes, 8u) != 0)
        {
            printf("[FAIL] %s truncated CMAC builtin fallback: status=%ld\n",
                   key_cases[key_index].name, (long) status);
            goto cleanup;
        }

#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)

        if (nvt_psa_cmac_last_compute_path != NVT_PSA_CMAC_PATH_BUILTIN_FALLBACK)
        {
            printf("[FAIL] %s truncated CMAC did not use builtin fallback\n",
                   key_cases[key_index].name);
            goto cleanup;
        }

        printf("[PATH] %s truncated CMAC: builtin fallback\n",
               key_cases[key_index].name);
#endif
        printf("[PASS] %s truncated CMAC vector\n", key_cases[key_index].name);

        actual_length = 0u;
        status = psa_mac_compute(key_id, PSA_ALG_CMAC,
                                 message, 16u, actual, sizeof(actual) - 1u,
                                 &actual_length);

        if (status != PSA_ERROR_BUFFER_TOO_SMALL)
        {
            printf("[FAIL] %s CMAC too-small output status=%ld\n",
                   key_cases[key_index].name, (long) status);
            goto cleanup;
        }

        printf("[PASS] %s CMAC too-small output rejected\n",
               key_cases[key_index].name);

#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)

        if (key_index == 0u)
        {
            actual_length = 0u;
            nvt_psa_test_force_hardware_failure = 1u;
            status = psa_mac_compute(key_id, PSA_ALG_CMAC,
                                     message, 16u, actual, sizeof(actual),
                                     &actual_length);
            nvt_psa_test_force_hardware_failure = 0u;

            if (status != PSA_ERROR_HARDWARE_FAILURE ||
                    nvt_psa_cmac_last_compute_path != NVT_PSA_CMAC_PATH_FAILED)
            {
                printf("[FAIL] CMAC hardware error was not propagated: status=%ld\n",
                       (long) status);
                goto cleanup;
            }

            printf("[PASS] CMAC hardware error propagates without fallback\n");
        }

#endif

        psa_destroy_key(key_id);
        key_id = PSA_KEY_ID_NULL;
    }

    result = 0;

cleanup:
#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)
    nvt_psa_test_force_hardware_failure = 0u;
#endif

    if (key_id != PSA_KEY_ID_NULL)
    {
        psa_destroy_key(key_id);
    }

    mbedtls_psa_crypto_free();
    return result;
}

int main_task(void)
{
    static const uint8_t key[] =
    {
        0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
        0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c
    };

    printf("Run symmetric_ciphers_decrypt_test\n");
    decrypt_with_symmetric_ciphers(key, sizeof(key));

    printf("Run symmetric_ciphers_encrypt_test\n");
    encrypt_with_symmetric_ciphers(key, sizeof(key));

    printf("Run hash_a_message_test\n");
    hash_a_message();

    printf("Run verify_a_hash_test\n");
    verify_a_hash();

    printf("Run symmetric_ciphers_ecb_test\n");
    encrypt_with_symmetric_ciphers_ecb_pattern();
    printf("Done!\n");

    printf("Run symmetric_ciphers_cfb_test\n");

    if (encrypt_with_symmetric_ciphers_cfb_pattern() != 0)
    {
        printf("[FAIL] CFB regression suite failed; stopping sample\n");
        return 1;
    }

    printf("Done!\n");

    printf("Run symmetric_ciphers_ofb_test\n");

    if (encrypt_with_symmetric_ciphers_ofb_pattern() != 0)
    {
        printf("[FAIL] OFB regression suite failed; stopping sample\n");
        return 1;
    }

    printf("Done!\n");

    printf("Run symmetric_ciphers_ctr_test\n");

    if (test_aes_ctr_nist() != 0)
    {
        printf("[FAIL] CTR regression suite failed; stopping sample\n");
        return 1;
    }

    printf("Done!\n");

    printf("Run symmetric_ciphers_cbc_pkcs7_test\n");

    if (test_aes_cbc_pkcs7() != 0)
    {
        printf("[FAIL] CBC-PKCS7 regression suite failed; stopping sample\n");
        return 1;
    }

    printf("Done!\n");

    printf("Run symmetric_ciphers_ccm_star_no_tag_test\n");

    if (test_aes_ccm_star_no_tag() != 0)
    {
        printf("[FAIL] CCM* no-tag suite failed; stopping sample\n");
        return 1;
    }

    printf("Done!\n");

    printf("Run symmetric_ciphers_unaligned_block_mode_test\n");

    if (test_block_mode_unaligned_updates() != 0)
    {
        printf("[FAIL] ECB/CBC unaligned update suite failed; stopping sample\n");
        return 1;
    }

    printf("Done!\n");

    printf("Run non_aes_block_cipher_fallback_test\n");

    if (test_non_aes_block_cipher_fallback() != 0)
    {
        printf("[FAIL] ARIA/Camellia fallback suite failed; stopping sample\n");
        return 1;
    }

    printf("Done!\n");

    printf("Run symmetric_ciphers_cmac_test\n");

    if (test_aes_cmac_nist() != 0)
    {
        printf("[FAIL] CMAC regression suite failed; stopping sample\n");
        return 1;
    }

    printf("Done!\n");

    printf("Run authenticate_and_encrypt_a_message_gcm_test\n");
    authenticate_and_encrypt_a_message_gcm();
    printf("Done!\n");

    printf("Run authenticate_and_decrypt_a_message_gcm_test\n");
    authenticate_and_decrypt_a_message_gcm();
    printf("Done!\n");

    //    printf("nvt_aes_self_test\n");
    //    nvt_aes_self_test();
    //    printf("Done!\n");

    return 0;
}