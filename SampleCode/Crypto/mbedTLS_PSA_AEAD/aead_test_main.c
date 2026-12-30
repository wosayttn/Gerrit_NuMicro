#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "NuMicro.h"
#include "nvt_crpt.h"
#include "mbedtls/private/gcm.h"
#include "mbedtls/private/ccm.h"
#include "mbedtls/private/aes.h"
#include "psa/crypto.h"

#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)
#include "nvt_psa_aes.h"
#include "nvt_psa_ccm.h"
#include "nvt_crpt.h"
#include "nvt_psa_gcm.h"

static int test_gcm_direct_boundaries(void)
{
    static const uint8_t expected[49] =
    {
        0x3f, 0xe9, 0x5b, 0xef, 0x64, 0x66, 0x2d, 0xdc,
        0xf1, 0x9a, 0x96, 0xcc, 0x58, 0x4d, 0x21, 0x46,
        0x49, 0x93, 0x20, 0xee, 0xc9, 0x0b, 0x88, 0x23,
        0x7f, 0x90, 0xef, 0x85, 0x41, 0x3e, 0x85, 0xf6,
        0x75, 0x31, 0x3c, 0xe5, 0x9a, 0x35, 0xd6, 0xb3,
        0xe7, 0x5c, 0x5c, 0x22, 0x6a, 0x6e, 0xc3, 0xc0,
        0x46
    };
    static nvt_psa_gcm_operation_t context;
    static const uint8_t key[16] = {0};
    static const uint8_t nonce[13] = {0};
    static const uint8_t long_nonce[257] = {0};
    static const uint8_t aad[241] = {0};
    static const uint8_t plaintext[33] = {0};
    uint8_t output[sizeof(expected)];
    uint8_t recovered[sizeof(plaintext)];
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_status_t status;
    size_t output_length = 0u;
    size_t recovered_length = 0u;
    size_t index;
    int ret;

    nvt_psa_gcm_init(&context);
    memset(context.fb_buf, 0xa5, sizeof(context.fb_buf));
    ret = nvt_psa_gcm_starts(&context, 0, long_nonce, 256u);

    if (ret != 0 || context.gcm_buf_bytes != sizeof(context.gcm_buf))
    {
        printf("[FAIL] GCM direct nonce exact capacity ret=%d\n", ret);
        return 1;
    }

    ret = nvt_psa_gcm_starts(&context, 0, long_nonce, sizeof(long_nonce));

    if (ret != MBEDTLS_ERR_GCM_BAD_INPUT)
    {
        printf("[FAIL] GCM direct nonce over capacity ret=%d\n", ret);
        return 1;
    }

    for (index = 0u; index < sizeof(context.fb_buf); index++)
    {
        if (context.fb_buf[index] != 0xa5u)
        {
            printf("[FAIL] GCM direct nonce feedback canary\n");
            return 1;
        }
    }

    nvt_psa_gcm_free(&context);

    psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attributes, 128u);
    status = nvt_psa_gcm_encrypt(&attributes, key, sizeof(key), PSA_ALG_GCM,
                                 nonce, sizeof(nonce), aad, 240u, plaintext,
                                 sizeof(plaintext), output, sizeof(output), &output_length);

    if (status != PSA_SUCCESS || output_length != sizeof(expected) ||
            memcmp(output, expected, sizeof(expected)) != 0)
    {
        printf("[FAIL] GCM direct cascade exact capacity status=%ld\n", (long) status);
        return 1;
    }

    status = nvt_psa_gcm_decrypt(&attributes, key, sizeof(key), PSA_ALG_GCM,
                                 nonce, sizeof(nonce), aad, 240u, output,
                                 output_length, recovered, sizeof(recovered), &recovered_length);

    if (status != PSA_SUCCESS || recovered_length != sizeof(plaintext) ||
            memcmp(recovered, plaintext, sizeof(plaintext)) != 0)
    {
        printf("[FAIL] GCM direct cascade decrypt status=%ld\n", (long) status);
        return 1;
    }

    status = nvt_psa_gcm_encrypt(&attributes, key, sizeof(key), PSA_ALG_GCM,
                                 nonce, sizeof(nonce), aad, sizeof(aad), plaintext,
                                 sizeof(plaintext), output, sizeof(output), &output_length);

    if (status != PSA_ERROR_NOT_SUPPORTED)
    {
        printf("[FAIL] GCM direct cascade over capacity status=%ld\n", (long) status);
        return 1;
    }

    psa_reset_key_attributes(&attributes);
    printf("[PASS] GCM direct packer and cascade capacity boundaries\n");
    return 0;
}

static int test_review_boundaries(void)
{
    static const uint8_t expected_tag[16] =
    {
        0x7c, 0x5d, 0x45, 0x69, 0xef, 0x7e, 0x06, 0x4b,
        0x05, 0xfb, 0x4f, 0xfc, 0x23, 0x9b, 0xf1, 0x96
    };
    const uint8_t key[16] = {0};
    const uint8_t nonce[13] = {0};
    const uint8_t aad[1] = {0};
    const uint8_t oversized_aad[MAX_GCM_BUF + 17u] = {0};
    const uint8_t plaintext[225] = {0};
    static nvt_psa_ccm_operation_t ccm_operation;
    uint8_t ciphertext[sizeof(plaintext) + 16u];
    uint8_t decrypted[sizeof(plaintext)];
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_key_id_t key_id = PSA_KEY_ID_NULL;
    size_t output_length = 0u;
    size_t decrypted_length = 0u;
    psa_status_t status;
    int ccm_status;
    int result = 1;

    if ((nvt_aead_transparent_set_nonce(NULL, NULL, 0u) != PSA_ERROR_INVALID_ARGUMENT) ||
            (nvt_aead_transparent_set_lengths(NULL, 0u, 0u) != PSA_ERROR_INVALID_ARGUMENT) ||
            (nvt_aead_transparent_update_ad(NULL, NULL, 0u) != PSA_ERROR_INVALID_ARGUMENT) ||
            (nvt_aead_transparent_update(NULL, NULL, 0u, NULL, 0u, NULL) != PSA_ERROR_INVALID_ARGUMENT) ||
            (nvt_aead_transparent_finish(NULL, NULL, 0u, NULL, NULL, 0u, NULL) != PSA_ERROR_INVALID_ARGUMENT) ||
            (nvt_aead_transparent_verify(NULL, NULL, 0u, NULL, NULL, 0u) != PSA_ERROR_INVALID_ARGUMENT) ||
            (nvt_aead_transparent_abort(NULL) != PSA_ERROR_INVALID_ARGUMENT))
    {
        printf("[FAIL] AEAD NULL operation checks\n");
        return 1;
    }

    ccm_status = nvt_psa_ccm_encrypt_and_tag(&ccm_operation, SIZE_MAX - 1u,
                                             NULL, 0u, NULL, 0u, NULL, NULL,
                                             NULL, 0u);

    if (ccm_status != PSA_ERROR_INVALID_ARGUMENT)
    {
        printf("[FAIL] CCM payload size overflow guard status=%d\n", ccm_status);
        return 1;
    }

    psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attributes, 128u);
    psa_set_key_algorithm(&attributes, PSA_ALG_GCM);
    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);

    status = nvt_psa_gcm_encrypt(&attributes, key, sizeof(key), PSA_ALG_GCM,
                                 nonce, sizeof(nonce), aad, sizeof(aad),
                                 plaintext, sizeof(plaintext), ciphertext,
                                 sizeof(ciphertext), &output_length);

    if (status != PSA_ERROR_NOT_SUPPORTED)
    {
        printf("[FAIL] GCM packed buffer boundary status=%ld\n", (long) status);
        goto cleanup;
    }

    status = nvt_psa_gcm_encrypt(&attributes, key, sizeof(key), PSA_ALG_GCM,
                                 nonce, sizeof(nonce), oversized_aad,
                                 sizeof(oversized_aad), plaintext, sizeof(plaintext),
                                 ciphertext, sizeof(ciphertext), &output_length);

    if (status != PSA_ERROR_NOT_SUPPORTED)
    {
        printf("[FAIL] GCM oversized AAD boundary status=%ld\n", (long) status);
        goto cleanup;
    }

    status = psa_import_key(&attributes, key, sizeof(key), &key_id);

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_encrypt(key_id, PSA_ALG_GCM, nonce, sizeof(nonce),
                                  aad, sizeof(aad), plaintext, sizeof(plaintext),
                                  ciphertext, sizeof(ciphertext), &output_length);
    }

    if ((status != PSA_SUCCESS) || (output_length != sizeof(ciphertext)) ||
            (memcmp(ciphertext + sizeof(plaintext), expected_tag, sizeof(expected_tag)) != 0))
    {
        printf("[FAIL] GCM boundary fallback encrypt status=%ld\n", (long) status);
        goto cleanup;
    }

    status = psa_aead_decrypt(key_id, PSA_ALG_GCM, nonce, sizeof(nonce),
                              aad, sizeof(aad), ciphertext, output_length,
                              decrypted, sizeof(decrypted), &decrypted_length);

    if ((status != PSA_SUCCESS) || (decrypted_length != sizeof(plaintext)) ||
            (memcmp(decrypted, plaintext, sizeof(plaintext)) != 0))
    {
        printf("[FAIL] GCM boundary fallback decrypt status=%ld\n", (long) status);
        goto cleanup;
    }

    printf("[PASS] AEAD NULL checks and GCM packed-buffer fallback\n");
    result = 0;

cleanup:

    if (key_id != PSA_KEY_ID_NULL)
    {
        (void) psa_destroy_key(key_id);
    }

    psa_reset_key_attributes(&attributes);
    return result;
}

static int test_aead_primitives(void)
{
    static const uint8_t expected[16] =
    {
        0x66, 0xe9, 0x4b, 0xd4, 0xef, 0x8a, 0x2c, 0x3b,
        0x88, 0x4c, 0xfa, 0x59, 0xca, 0x34, 0x2b, 0x2e
    };
    static const uint8_t expected_squared[16] =
    {
        0xa5, 0x69, 0x90, 0x1b, 0xb4, 0xb1, 0x89, 0x06,
        0xf5, 0x05, 0x9d, 0x24, 0x46, 0x5c, 0x90, 0x4d
    };
    const uint8_t zero[16] = {0};
    const uint8_t identity[16] = {0x80};
    uint8_t blocks[32] = {0};
    uint8_t output[16] = {0};
    psa_status_t status = nvt_crpt_acquire();
    const char *stage = "lock";
    size_t index;

    if (status == PSA_SUCCESS)
    {
        stage = "AES zero";
        status = nvt_psa_aes_encrypt_block(zero, 128u, zero, output);

        if (status == PSA_SUCCESS && memcmp(output, expected, 16u) == 0)
        {
            stage = "GHASH identity";
            status = nvt_psa_aes_ghash_block(zero, 128u, identity, output);

            if (status == PSA_SUCCESS && memcmp(output, expected, 16u) == 0)
            {
                stage = "GHASH zero";
                status = nvt_psa_aes_ghash_block(zero, 128u, zero, output);

                if (status == PSA_SUCCESS && memcmp(output, zero, 16u) != 0)
                {
                    status = PSA_ERROR_CORRUPTION_DETECTED;
                }
            }
            else if (status == PSA_SUCCESS)
            {
                status = PSA_ERROR_CORRUPTION_DETECTED;
            }
        }
        else if (status == PSA_SUCCESS)
        {
            status = PSA_ERROR_CORRUPTION_DETECTED;
        }

        if (status == PSA_SUCCESS)
        {
            stage = "GHASH zero/identity";
            blocks[16] = 0x80u;
            status = nvt_psa_aes_ghash_blocks(zero, 128u, blocks,
                                              sizeof(blocks), output);

            if (status == PSA_SUCCESS && memcmp(output, expected, 16u) != 0)
            {
                status = PSA_ERROR_CORRUPTION_DETECTED;
            }
        }

        if (status == PSA_SUCCESS)
        {
            stage = "GHASH identity/zero";
            blocks[16] = 0u;
            blocks[0] = 0x80u;
            status = nvt_psa_aes_ghash_blocks(zero, 128u, blocks,
                                              sizeof(blocks), output);

            if (status == PSA_SUCCESS &&
                    memcmp(output, expected_squared, 16u) != 0)
            {
                status = PSA_ERROR_CORRUPTION_DETECTED;
            }
        }

        nvt_crpt_release();
    }

    if (status != PSA_SUCCESS)
    {
        printf("[FAIL] primitive %s status=%ld output=", stage, (long) status);

        for (index = 0u; index < sizeof(output); index++)
        {
            printf("%02x", (unsigned int) output[index]);
        }

        printf("\n");
        return 1;
    }

    printf("[PASS] hardware AES/GHASH primitive KATs (DMA composition primitives)\n");
    return 0;
}
#endif

static const uint8_t ccm_key[16] =
{
    0xc0, 0xc1, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7,
    0xc8, 0xc9, 0xca, 0xcb, 0xcc, 0xcd, 0xce, 0xcf
};
static const uint8_t ccm_nonce[13] =
{
    0x00, 0x00, 0x00, 0x03, 0x02, 0x01, 0x00,
    0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5
};
static const uint8_t ccm_aad[8] =
{
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07
};
static const uint8_t ccm_plaintext[23] =
{
    0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f,
    0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
    0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d, 0x1e
};
static const uint8_t ccm_expected[31] =
{
    0x58, 0x8c, 0x97, 0x9a, 0x61, 0xc6, 0x63, 0xd2,
    0xf0, 0x66, 0xd0, 0xc2, 0xc0, 0xf9, 0x89, 0x80,
    0x6d, 0x5f, 0x6b, 0x61, 0xda, 0xc3, 0x84,
    0x17, 0xe8, 0xd1, 0x2c, 0xfd, 0xf9, 0x26, 0xe0
};

static const uint8_t gcm_key[16] = {0};
static const uint8_t gcm_nonce[12] = {0};
static const uint8_t gcm_aad[16] = {0};
static const uint8_t gcm_plaintext[16] = {0};
static const uint8_t gcm_expected[32] =
{
    0x03, 0x88, 0xda, 0xce, 0x60, 0xb6, 0xa3, 0x92,
    0xf3, 0x28, 0xc2, 0xb9, 0x71, 0xb2, 0xfe, 0x78,
    0xd2, 0x4e, 0x50, 0x3a, 0x1b, 0xb0, 0x37, 0x07,
    0x1c, 0x71, 0xb3, 0x5d, 0x98, 0x7b, 0x86, 0x57
};

static psa_status_t import_aes_key(const uint8_t *key,
                                   size_t key_length,
                                   psa_algorithm_t alg,
                                   psa_key_usage_t usage,
                                   psa_key_id_t *key_id)
{
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_status_t status;

    psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attributes, (uint32_t)(key_length * 8u));
    psa_set_key_usage_flags(&attributes, usage);
    psa_set_key_algorithm(&attributes, alg);
    status = psa_import_key(&attributes, key, key_length, key_id);
    psa_reset_key_attributes(&attributes);
    return status;
}

static int check_decrypt_failure(psa_key_id_t key_id,
                                 psa_algorithm_t alg,
                                 const uint8_t *nonce,
                                 size_t nonce_length,
                                 const uint8_t *aad,
                                 size_t aad_length,
                                 const uint8_t *ciphertext,
                                 size_t ciphertext_length,
                                 size_t payload_length)
{
    uint8_t bad_ciphertext[64];
    uint8_t plaintext[64];
    size_t plaintext_length = 99u;
    psa_status_t status;
    size_t index;

    if (ciphertext_length > sizeof(bad_ciphertext) ||
            payload_length > sizeof(plaintext))
    {
        return 1;
    }

    memcpy(bad_ciphertext, ciphertext, ciphertext_length);
    bad_ciphertext[ciphertext_length - 1u] ^= 1u;
    memset(plaintext, 0xa5, sizeof(plaintext));
    status = psa_aead_decrypt(key_id, alg, nonce, nonce_length,
                              aad, aad_length, bad_ciphertext,
                              ciphertext_length, plaintext, sizeof(plaintext),
                              &plaintext_length);

    if (status != PSA_ERROR_INVALID_SIGNATURE || plaintext_length != 0u)
    {
        printf("[FAIL] AEAD bad-tag status=%ld length=%lu\n",
               (long) status, (unsigned long) plaintext_length);
        return 1;
    }

    for (index = 0u; index < payload_length; index++)
    {
        if (plaintext[index] != 0u)
        {
            printf("[FAIL] AEAD plaintext was not cleared after bad tag\n");
            return 1;
        }
    }

    return 0;
}

static int test_ccm_known_answer(void)
{
    const psa_algorithm_t alg = PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_CCM, 8);
    uint8_t ciphertext[sizeof(ccm_expected)];
    uint8_t plaintext[sizeof(ccm_plaintext)];
    size_t ciphertext_length = 0u;
    size_t plaintext_length = 0u;
    psa_key_id_t key_id = PSA_KEY_ID_NULL;
    psa_status_t status;
    int result = 1;

    status = import_aes_key(ccm_key, sizeof(ccm_key), alg,
                            PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT,
                            &key_id);

    if (status != PSA_SUCCESS)
    {
        printf("[FAIL] CCM key import: %ld\n", (long) status);
        return 1;
    }

    status = psa_aead_encrypt(key_id, alg, ccm_nonce, sizeof(ccm_nonce),
                              ccm_aad, sizeof(ccm_aad), ccm_plaintext,
                              sizeof(ccm_plaintext), ciphertext,
                              sizeof(ciphertext), &ciphertext_length);

    if (status != PSA_SUCCESS || ciphertext_length != sizeof(ccm_expected) ||
            memcmp(ciphertext, ccm_expected, sizeof(ccm_expected)) != 0)
    {
        printf("[FAIL] CCM RFC 3610 encrypt: status=%ld length=%lu\n",
               (long) status, (unsigned long) ciphertext_length);
        goto cleanup;
    }

    status = psa_aead_decrypt(key_id, alg, ccm_nonce, sizeof(ccm_nonce),
                              ccm_aad, sizeof(ccm_aad), ciphertext,
                              ciphertext_length, plaintext, sizeof(plaintext),
                              &plaintext_length);

    if (status != PSA_SUCCESS || plaintext_length != sizeof(ccm_plaintext) ||
            memcmp(plaintext, ccm_plaintext, sizeof(ccm_plaintext)) != 0)
    {
        printf("[FAIL] CCM RFC 3610 decrypt: status=%ld length=%lu\n",
               (long) status, (unsigned long) plaintext_length);
        goto cleanup;
    }

    if (check_decrypt_failure(key_id, alg, ccm_nonce, sizeof(ccm_nonce),
                              ccm_aad, sizeof(ccm_aad), ciphertext,
                              ciphertext_length, sizeof(ccm_plaintext)) != 0)
    {
        goto cleanup;
    }

    printf("[PASS] PSA AES-CCM RFC 3610 encrypt/decrypt and bad-tag rejection\n");
    result = 0;

cleanup:
    psa_destroy_key(key_id);
    return result;
}

static int test_ccm_multipart(void)
{
    const psa_algorithm_t alg = PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_CCM, 8);
    static psa_aead_operation_t operation = PSA_AEAD_OPERATION_INIT;
    uint8_t ciphertext[sizeof(ccm_plaintext) + PSA_BLOCK_CIPHER_BLOCK_MAX_SIZE];
    uint8_t tag[sizeof(ccm_expected) - sizeof(ccm_plaintext)];
    uint8_t plaintext[sizeof(ciphertext)];
    uint8_t finish_output[PSA_AEAD_FINISH_OUTPUT_SIZE(PSA_KEY_TYPE_AES,
                                                      PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_CCM, 8))];
    uint8_t verify_output[PSA_AEAD_VERIFY_OUTPUT_SIZE(PSA_KEY_TYPE_AES,
                                                      PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_CCM, 8))];
    size_t output_length = 0u;
    size_t ciphertext_length = 0u;
    size_t tag_length = 0u;
    size_t plaintext_length = 0u;
    psa_key_id_t key_id = PSA_KEY_ID_NULL;
    psa_status_t status;
    int result = 1;

    status = import_aes_key(ccm_key, sizeof(ccm_key), alg,
                            PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT,
                            &key_id);

    if (status != PSA_SUCCESS)
    {
        printf("[FAIL] CCM multipart key import: %ld\n", (long) status);
        return 1;
    }

    status = psa_aead_encrypt_setup(&operation, key_id, alg);

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_set_nonce(&operation, ccm_nonce, sizeof(ccm_nonce));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_abort(&operation);
    }

    if (status != PSA_SUCCESS)
    {
        printf("[FAIL] CCM multipart abort: %ld\n", (long) status);
        psa_aead_abort(&operation);
        goto cleanup;
    }

    status = psa_aead_encrypt_setup(&operation, key_id, alg);

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_set_nonce(&operation, ccm_nonce, sizeof(ccm_nonce));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_set_lengths(&operation, sizeof(ccm_aad),
                                      sizeof(ccm_plaintext));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update_ad(&operation, ccm_aad, 3u);
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update_ad(&operation, ccm_aad + 3u,
                                    sizeof(ccm_aad) - 3u);
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update(&operation, ccm_plaintext, 9u, ciphertext,
                                 PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg, 9u),
                                 &output_length);
    }

    if (status == PSA_SUCCESS)
    {
        if (output_length > PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg, 9u) ||
                output_length > sizeof(ciphertext))
        {
            status = PSA_ERROR_CORRUPTION_DETECTED;
        }
        else
        {
            ciphertext_length += output_length;
        }
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update(&operation, ccm_plaintext + 9u,
                                 sizeof(ccm_plaintext) - 9u,
                                 ciphertext + ciphertext_length,
                                 PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg,
                                                             sizeof(ccm_plaintext) - 9u),
                                 &output_length);
    }

    if (status == PSA_SUCCESS)
    {
        if (output_length > PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg,
                                                        sizeof(ccm_plaintext) - 9u) ||
                output_length > sizeof(ciphertext) - ciphertext_length)
        {
            status = PSA_ERROR_CORRUPTION_DETECTED;
        }
        else
        {
            ciphertext_length += output_length;
        }
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_finish(&operation, finish_output, sizeof(finish_output),
                                 &output_length, tag, sizeof(tag), &tag_length);
    }

    if (status == PSA_SUCCESS)
    {
        if (output_length > sizeof(finish_output) ||
                output_length > sizeof(ciphertext) - ciphertext_length)
        {
            status = PSA_ERROR_CORRUPTION_DETECTED;
        }
        else
        {
            memcpy(ciphertext + ciphertext_length, finish_output, output_length);
            ciphertext_length += output_length;
        }
    }

    if (status != PSA_SUCCESS || ciphertext_length != sizeof(ccm_plaintext) ||
            tag_length != sizeof(tag) ||
            memcmp(ciphertext, ccm_expected, sizeof(ccm_plaintext)) != 0 ||
            memcmp(tag, ccm_expected + sizeof(ccm_plaintext), sizeof(tag)) != 0)
    {
        printf("[FAIL] CCM multipart encrypt: status=%ld ciphertext=%lu tag=%lu\n",
               (long) status, (unsigned long) ciphertext_length,
               (unsigned long) tag_length);
        psa_aead_abort(&operation);
        goto cleanup;
    }

    status = psa_aead_decrypt_setup(&operation, key_id, alg);

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_set_nonce(&operation, ccm_nonce, sizeof(ccm_nonce));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_set_lengths(&operation, sizeof(ccm_aad),
                                      sizeof(ccm_plaintext));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update_ad(&operation, ccm_aad, 3u);
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update_ad(&operation, ccm_aad + 3u,
                                    sizeof(ccm_aad) - 3u);
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update(&operation, ciphertext, 9u, plaintext,
                                 PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg, 9u),
                                 &output_length);
    }

    if (status == PSA_SUCCESS)
    {
        if (output_length > PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg, 9u) ||
                output_length > sizeof(plaintext))
        {
            status = PSA_ERROR_CORRUPTION_DETECTED;
        }
        else
        {
            plaintext_length += output_length;
        }
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update(&operation, ciphertext + 9u,
                                 ciphertext_length - 9u,
                                 plaintext + plaintext_length,
                                 PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg,
                                                             ciphertext_length - 9u),
                                 &output_length);
    }

    if (status == PSA_SUCCESS)
    {
        if (output_length > PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg,
                                                        ciphertext_length - 9u) ||
                output_length > sizeof(plaintext) - plaintext_length)
        {
            status = PSA_ERROR_CORRUPTION_DETECTED;
        }
        else
        {
            plaintext_length += output_length;
        }
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_verify(&operation, verify_output, sizeof(verify_output),
                                 &output_length, tag, tag_length);
    }

    if (status == PSA_SUCCESS)
    {
        if (output_length > sizeof(verify_output) ||
                output_length > sizeof(plaintext) - plaintext_length)
        {
            status = PSA_ERROR_CORRUPTION_DETECTED;
        }
        else
        {
            memcpy(plaintext + plaintext_length, verify_output, output_length);
            plaintext_length += output_length;
        }
    }

    if (status != PSA_SUCCESS || plaintext_length != sizeof(ccm_plaintext) ||
            memcmp(plaintext, ccm_plaintext, sizeof(ccm_plaintext)) != 0)
    {
        printf("[FAIL] CCM multipart decrypt: status=%ld plaintext=%lu\n",
               (long) status, (unsigned long) plaintext_length);
        psa_aead_abort(&operation);
        goto cleanup;
    }

    tag[0] ^= 1u;
    status = psa_aead_decrypt_setup(&operation, key_id, alg);

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_set_nonce(&operation, ccm_nonce, sizeof(ccm_nonce));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_set_lengths(&operation, sizeof(ccm_aad),
                                      sizeof(ccm_plaintext));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update_ad(&operation, ccm_aad, sizeof(ccm_aad));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update(&operation, ciphertext, ciphertext_length,
                                 plaintext,
                                 PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg,
                                                             ciphertext_length),
                                 &output_length);
    }

    if (status == PSA_SUCCESS &&
            (output_length > PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg,
                                                         ciphertext_length) ||
             output_length > sizeof(plaintext)))
    {
        status = PSA_ERROR_CORRUPTION_DETECTED;
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_verify(&operation, verify_output, sizeof(verify_output),
                                 &output_length, tag, tag_length);
    }

    memset(plaintext, 0, sizeof(plaintext));
    memset(verify_output, 0, sizeof(verify_output));

    if (status != PSA_ERROR_INVALID_SIGNATURE)
    {
        printf("[FAIL] CCM multipart bad-tag rejection: %ld\n", (long) status);
        goto cleanup;
    }

    printf("[PASS] PSA AES-CCM multipart streaming, bounded final output and bad-tag rejection\n");
    result = 0;

cleanup:
    psa_aead_abort(&operation);
    psa_destroy_key(key_id);
    return result;
}

static int test_gcm_known_answer(void)
{
    const psa_algorithm_t alg = PSA_ALG_GCM;
    uint8_t ciphertext[sizeof(gcm_expected)];
    uint8_t plaintext[sizeof(gcm_plaintext)];
    size_t ciphertext_length = 0u;
    size_t plaintext_length = 0u;
    psa_key_id_t key_id = PSA_KEY_ID_NULL;
    psa_status_t status;
    int result = 1;

    status = import_aes_key(gcm_key, sizeof(gcm_key), alg,
                            PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT,
                            &key_id);

    if (status != PSA_SUCCESS)
    {
        printf("[FAIL] GCM key import: %ld\n", (long) status);
        return 1;
    }

    status = psa_aead_encrypt(key_id, alg, gcm_nonce, sizeof(gcm_nonce),
                              gcm_aad, sizeof(gcm_aad), gcm_plaintext,
                              sizeof(gcm_plaintext), ciphertext,
                              sizeof(ciphertext), &ciphertext_length);

    if (status != PSA_SUCCESS || ciphertext_length != sizeof(gcm_expected) ||
            memcmp(ciphertext, gcm_expected, sizeof(gcm_expected)) != 0)
    {
        printf("[FAIL] GCM zero-input KAT encrypt: status=%ld length=%lu\n",
               (long) status, (unsigned long) ciphertext_length);
        goto cleanup;
    }

    status = psa_aead_decrypt(key_id, alg, gcm_nonce, sizeof(gcm_nonce),
                              gcm_aad, sizeof(gcm_aad), ciphertext,
                              ciphertext_length, plaintext, sizeof(plaintext),
                              &plaintext_length);

    if (status != PSA_SUCCESS || plaintext_length != sizeof(gcm_plaintext) ||
            memcmp(plaintext, gcm_plaintext, sizeof(gcm_plaintext)) != 0)
    {
        printf("[FAIL] GCM zero-input KAT decrypt: status=%ld length=%lu\n",
               (long) status, (unsigned long) plaintext_length);
        goto cleanup;
    }

    if (check_decrypt_failure(key_id, alg, gcm_nonce, sizeof(gcm_nonce),
                              gcm_aad, sizeof(gcm_aad), ciphertext,
                              ciphertext_length, sizeof(gcm_plaintext)) != 0)
    {
        goto cleanup;
    }

    printf("[PASS] PSA AES-GCM zero-input KAT encrypt/decrypt and bad-tag rejection\n");
    result = 0;

cleanup:
    psa_destroy_key(key_id);
    return result;
}

static int test_gcm_multipart(void)
{
    const psa_algorithm_t alg = PSA_ALG_GCM;
    static psa_aead_operation_t operation = PSA_AEAD_OPERATION_INIT;
    const uint8_t message[37] = {0};
    uint8_t expected[sizeof(message) + PSA_AEAD_TAG_MAX_SIZE];
    uint8_t ciphertext[sizeof(expected)];
    uint8_t tag[PSA_AEAD_TAG_MAX_SIZE];
    uint8_t plaintext[sizeof(expected)];
    uint8_t finish_output[PSA_AEAD_FINISH_OUTPUT_SIZE(PSA_KEY_TYPE_AES, PSA_ALG_GCM)];
    uint8_t verify_output[PSA_AEAD_VERIFY_OUTPUT_SIZE(PSA_KEY_TYPE_AES, PSA_ALG_GCM)];
    size_t output_length;
    size_t expected_length = 0u;
    size_t ciphertext_length = 0u;
    size_t tag_length = 0u;
    size_t plaintext_length = 0u;
    psa_key_id_t key_id = PSA_KEY_ID_NULL;
    psa_status_t status;
    int result = 1;

    status = import_aes_key(gcm_key, sizeof(gcm_key), alg,
                            PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT,
                            &key_id);

    if (status != PSA_SUCCESS)
    {
        printf("[FAIL] GCM multipart key import: %ld\n", (long) status);
        return 1;
    }

    status = psa_aead_encrypt_setup(&operation, key_id, alg);

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_set_nonce(&operation, gcm_nonce, sizeof(gcm_nonce));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update_ad(&operation, gcm_aad, 5u);
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_abort(&operation);
    }

    if (status != PSA_SUCCESS)
    {
        printf("[FAIL] GCM multipart abort: %ld\n", (long) status);
        psa_aead_abort(&operation);
        goto cleanup;
    }

    status = psa_aead_encrypt(key_id, alg, gcm_nonce, sizeof(gcm_nonce),
                              gcm_aad, sizeof(gcm_aad), message, sizeof(message),
                              expected, sizeof(expected), &expected_length);

    if (status != PSA_SUCCESS || expected_length != sizeof(expected))
    {
        printf("[FAIL] GCM multipart reference: %ld\n", (long) status);
        goto cleanup;
    }

    status = psa_aead_encrypt_setup(&operation, key_id, alg);

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_set_nonce(&operation, gcm_nonce, sizeof(gcm_nonce));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_set_lengths(&operation, sizeof(gcm_aad),
                                      sizeof(message));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update_ad(&operation, gcm_aad, 5u);
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update_ad(&operation, gcm_aad + 5u,
                                    sizeof(gcm_aad) - 5u);
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update(&operation, message, 7u,
                                 ciphertext,
                                 PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg, 7u),
                                 &output_length);
    }

    if (status == PSA_SUCCESS)
    {
        if (output_length > PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg, 7u) ||
                output_length > sizeof(ciphertext))
        {
            status = PSA_ERROR_CORRUPTION_DETECTED;
        }
        else
        {
            ciphertext_length += output_length;
        }
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update(&operation, message + 7u,
                                 sizeof(message) - 7u,
                                 ciphertext + ciphertext_length,
                                 PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg,
                                                             sizeof(message) - 7u),
                                 &output_length);
    }

    if (status == PSA_SUCCESS)
    {
        if (output_length > PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg,
                                                        sizeof(message) - 7u) ||
                output_length > sizeof(ciphertext) - ciphertext_length)
        {
            status = PSA_ERROR_CORRUPTION_DETECTED;
        }
        else
        {
            ciphertext_length += output_length;
        }
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_finish(&operation, finish_output, sizeof(finish_output),
                                 &output_length,
                                 tag, sizeof(tag),
                                 &tag_length);
    }

    if (status == PSA_SUCCESS)
    {
        if (output_length > sizeof(finish_output) ||
                output_length > sizeof(ciphertext) - ciphertext_length)
        {
            status = PSA_ERROR_CORRUPTION_DETECTED;
        }
        else
        {
            memcpy(ciphertext + ciphertext_length, finish_output, output_length);
            ciphertext_length += output_length;
        }
    }

    if (status != PSA_SUCCESS || ciphertext_length != sizeof(message) ||
            tag_length != sizeof(tag) ||
            memcmp(ciphertext, expected, sizeof(message)) != 0 ||
            memcmp(tag, expected + sizeof(message), sizeof(tag)) != 0)
    {
        printf("[FAIL] GCM multipart encrypt: status=%ld ciphertext=%lu tag=%lu\n",
               (long) status, (unsigned long) ciphertext_length,
               (unsigned long) tag_length);
        psa_aead_abort(&operation);
        goto cleanup;
    }

    status = psa_aead_decrypt_setup(&operation, key_id, alg);

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_set_nonce(&operation, gcm_nonce, sizeof(gcm_nonce));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_set_lengths(&operation, sizeof(gcm_aad),
                                      sizeof(message));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update_ad(&operation, gcm_aad, 5u);
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update_ad(&operation, gcm_aad + 5u,
                                    sizeof(gcm_aad) - 5u);
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update(&operation, ciphertext, 7u,
                                 plaintext,
                                 PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg, 7u),
                                 &output_length);
    }

    if (status == PSA_SUCCESS)
    {
        if (output_length > PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg, 7u) ||
                output_length > sizeof(plaintext))
        {
            status = PSA_ERROR_CORRUPTION_DETECTED;
        }
        else
        {
            plaintext_length += output_length;
        }
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update(&operation, ciphertext + 7u,
                                 ciphertext_length - 7u,
                                 plaintext + plaintext_length,
                                 PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg,
                                                             ciphertext_length - 7u),
                                 &output_length);
    }

    if (status == PSA_SUCCESS)
    {
        if (output_length > PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg,
                                                        ciphertext_length - 7u) ||
                output_length > sizeof(plaintext) - plaintext_length)
        {
            status = PSA_ERROR_CORRUPTION_DETECTED;
        }
        else
        {
            plaintext_length += output_length;
        }
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_verify(&operation, verify_output, sizeof(verify_output),
                                 &output_length,
                                 tag, tag_length);
    }

    if (status == PSA_SUCCESS)
    {
        if (output_length > sizeof(verify_output) ||
                output_length > sizeof(plaintext) - plaintext_length)
        {
            status = PSA_ERROR_CORRUPTION_DETECTED;
        }
        else
        {
            memcpy(plaintext + plaintext_length, verify_output, output_length);
            plaintext_length += output_length;
        }
    }

    if (status != PSA_SUCCESS || plaintext_length != sizeof(message) ||
            memcmp(plaintext, message, sizeof(message)) != 0)
    {
        printf("[FAIL] GCM multipart decrypt: status=%ld plaintext=%lu\n",
               (long) status, (unsigned long) plaintext_length);
        psa_aead_abort(&operation);
        goto cleanup;
    }

    tag[0] ^= 1u;
    status = psa_aead_decrypt_setup(&operation, key_id, alg);

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_set_nonce(&operation, gcm_nonce, sizeof(gcm_nonce));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update_ad(&operation, gcm_aad, sizeof(gcm_aad));
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update(&operation, ciphertext, ciphertext_length,
                                 plaintext,
                                 PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg,
                                                             ciphertext_length),
                                 &output_length);
    }

    if (status == PSA_SUCCESS &&
            (output_length > PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES, alg,
                                                         ciphertext_length) ||
             output_length > sizeof(plaintext)))
    {
        status = PSA_ERROR_CORRUPTION_DETECTED;
    }

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_verify(&operation, verify_output, sizeof(verify_output),
                                 &output_length, tag, tag_length);
    }

    memset(plaintext, 0, sizeof(plaintext));
    memset(verify_output, 0, sizeof(verify_output));

    if (status != PSA_ERROR_INVALID_SIGNATURE)
    {
        printf("[FAIL] GCM multipart bad-tag rejection: %ld\n", (long) status);
        goto cleanup;
    }

    printf("[PASS] PSA AES-GCM multipart streaming, bounded final output and bad-tag rejection\n");
    result = 0;

cleanup:
    psa_aead_abort(&operation);
    psa_destroy_key(key_id);
    return result;
}

static int test_ccm_empty_aad_known_answer(void)
{
    /* Reference values from an independent AES-CCM implementation. */
    static const uint8_t expected_payload[31] =
    {
        0x58, 0x8c, 0x97, 0x9a, 0x61, 0xc6, 0x63, 0xd2,
        0xf0, 0x66, 0xd0, 0xc2, 0xc0, 0xf9, 0x89, 0x80,
        0x6d, 0x5f, 0x6b, 0x61, 0xda, 0xc3, 0x84, 0x7c,
        0x20, 0x51, 0xa7, 0xae, 0x20, 0x0b, 0xcf
    };
    static const uint8_t expected_tag_only[8] =
    {
        0xf4, 0x81, 0x22, 0x03, 0x4d, 0x40, 0xc8, 0x98
    };
    static const size_t payload_lengths[2] = { sizeof(ccm_plaintext), 0u };
    static const uint8_t *const expected[2] = { expected_payload, expected_tag_only };
    static const size_t expected_lengths[2] =
    {
        sizeof(expected_payload), sizeof(expected_tag_only)
    };
    const psa_algorithm_t alg = PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_CCM, 8);
    uint8_t ciphertext[sizeof(expected_payload)];
    uint8_t plaintext[sizeof(ccm_plaintext)];
    size_t ciphertext_length;
    size_t plaintext_length;
    psa_key_id_t key_id = PSA_KEY_ID_NULL;
    psa_status_t status;
    size_t index;
    int result = 1;
#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;

    psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attributes, 128u);
#endif

    status = import_aes_key(ccm_key, sizeof(ccm_key), alg,
                            PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT,
                            &key_id);

    if (status != PSA_SUCCESS)
    {
        printf("[FAIL] CCM empty-AAD key import: %ld\n", (long) status);
        return 1;
    }

    for (index = 0u; index < 2u; index++)
    {
#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)
        /* Calling the driver directly proves the result is not builtin fallback. */
        ciphertext_length = 0u;
        status = nvt_aead_transparent_encrypt(&attributes, ccm_key, sizeof(ccm_key),
                                              alg, ccm_nonce, sizeof(ccm_nonce),
                                              NULL, 0u, ccm_plaintext,
                                              payload_lengths[index], ciphertext,
                                              sizeof(ciphertext), &ciphertext_length);

        if (status != PSA_SUCCESS || ciphertext_length != expected_lengths[index] ||
                memcmp(ciphertext, expected[index], expected_lengths[index]) != 0)
        {
            printf("[FAIL] CCM empty-AAD driver encrypt case=%lu status=%ld\n",
                   (unsigned long) index, (long) status);
            goto cleanup;
        }

        plaintext_length = 99u;
        status = nvt_aead_transparent_decrypt(&attributes, ccm_key, sizeof(ccm_key),
                                              alg, ccm_nonce, sizeof(ccm_nonce),
                                              NULL, 0u, expected[index],
                                              expected_lengths[index], plaintext,
                                              sizeof(plaintext), &plaintext_length);

        if (status != PSA_SUCCESS || plaintext_length != payload_lengths[index] ||
                memcmp(plaintext, ccm_plaintext, payload_lengths[index]) != 0)
        {
            printf("[FAIL] CCM empty-AAD driver decrypt case=%lu status=%ld\n",
                   (unsigned long) index, (long) status);
            goto cleanup;
        }

#endif

        ciphertext_length = 0u;
        status = psa_aead_encrypt(key_id, alg, ccm_nonce, sizeof(ccm_nonce),
                                  NULL, 0u, ccm_plaintext, payload_lengths[index],
                                  ciphertext, sizeof(ciphertext), &ciphertext_length);

        if (status != PSA_SUCCESS || ciphertext_length != expected_lengths[index] ||
                memcmp(ciphertext, expected[index], expected_lengths[index]) != 0)
        {
            printf("[FAIL] CCM empty-AAD encrypt case=%lu status=%ld\n",
                   (unsigned long) index, (long) status);
            goto cleanup;
        }

        plaintext_length = 99u;
        status = psa_aead_decrypt(key_id, alg, ccm_nonce, sizeof(ccm_nonce),
                                  NULL, 0u, ciphertext, ciphertext_length,
                                  plaintext, sizeof(plaintext), &plaintext_length);

        if (status != PSA_SUCCESS || plaintext_length != payload_lengths[index] ||
                memcmp(plaintext, ccm_plaintext, payload_lengths[index]) != 0)
        {
            printf("[FAIL] CCM empty-AAD decrypt case=%lu status=%ld\n",
                   (unsigned long) index, (long) status);
            goto cleanup;
        }

        if (check_decrypt_failure(key_id, alg, ccm_nonce, sizeof(ccm_nonce),
                                  NULL, 0u, ciphertext, ciphertext_length,
                                  payload_lengths[index]) != 0)
        {
            goto cleanup;
        }
    }

#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)
    printf("[PASS] NVT driver and PSA AES-CCM empty-AAD known answers\n");
#else
    printf("[PASS] PSA AES-CCM empty-AAD known answers\n");
#endif
    result = 0;

cleanup:
    psa_destroy_key(key_id);
#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)
    psa_reset_key_attributes(&attributes);
#endif
    return result;
}

typedef struct
{
    psa_algorithm_t alg;
    size_t key_length;
    size_t nonce_length;
    size_t payload_length;
    size_t aad_length;
    const char *digest;
    const char *tag;
} multipart_vector_t;

static const multipart_vector_t multipart_vectors[] =
{
    {
        PSA_ALG_GCM, 16u, 12u, 513u, 257u,
        "839a0d072b2e93960e897e1c1f48870a8c760e0913665841ac5f9365d7581cff",
        "cff384b189cf2da0b364a680e2944374"
    },
    {
        PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_CCM, 12), 24u, 13u, 513u, 257u,
        "dd8f628a95a67da2234773e13719b7572e986ed2b57372f030a6525e7f8a7d15",
        "e87b6982fe01fd46bc0795a0"
    },
    {
        PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_GCM, 8), 32u, 33u, 513u, 257u,
        "1cae95f1635bc42982a95ea6c016182e1ae8413d014bfdbde04cbffc3b481058",
        "bb254145a59a4cd0"
    },
    {
        PSA_ALG_CCM, 16u, 13u, 513u, 257u,
        "fed4222723e9c9f1bb078897de550a79463a0e2836e76f4117320f47256e755f",
        "3f6ea87aa767f84720a7a8fa8881dade"
    },
    {
        PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_GCM, 12), 24u, 17u, 513u, 257u,
        "fa2df82a162f54e32cd9b4ee592cea2e7d3f61191f69535a4739190cf43b7f30",
        "0c116b71e194de76c43d4760"
    },
    {
        PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_CCM, 8), 32u, 13u, 513u, 257u,
        "aa5616cc9b89f1cd804da5a99301c1f1238ad4054d6388711b2c2ad897cef72e",
        "b5d382f7ddf92571"
    },
    {
        PSA_ALG_GCM, 16u, 12u, 0u, 0u,
        "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
        "47af3e527c9b37ee597baa598d3883f1"
    },
    {
        PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_CCM, 12), 24u, 13u, 0u, 257u,
        "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
        "b64a78661a63485c02e75763"
    },
    {
        PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_GCM, 12), 24u, 17u, 0u, 257u,
        "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
        "2c5ed74ded53327dfb0a6c17"
    },
    {
        PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_CCM, 8), 32u, 13u, 513u, 0u,
        "aa5616cc9b89f1cd804da5a99301c1f1238ad4054d6388711b2c2ad897cef72e",
        "978aee7d6204a3e4"
    },
    {
        PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_GCM, 8), 32u, 33u, 513u, 0u,
        "1cae95f1635bc42982a95ea6c016182e1ae8413d014bfdbde04cbffc3b481058",
        "248b926b0d95f980"
    },
    {
        PSA_ALG_CCM, 16u, 13u, 0u, 0u,
        "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
        "133b3539afcfed085449c544536050db"
    }
};

typedef struct
{
    uint32_t aes;
    uint32_t ghash;
} multipart_counts_t;

typedef struct
{
    psa_aead_operation_t operation;
    psa_key_id_t key_id;
    uint8_t ciphertext[513u + PSA_BLOCK_CIPHER_BLOCK_MAX_SIZE];
    uint8_t tag[PSA_AEAD_TAG_MAX_SIZE];
    size_t tag_length;
    size_t produced;
    multipart_counts_t counts;
} multipart_lane_t;

static multipart_lane_t multipart_lanes[2];
static uint8_t multipart_plaintext[513];
static uint8_t multipart_aad[257];
static uint8_t multipart_chunk[17u + PSA_BLOCK_CIPHER_BLOCK_MAX_SIZE];

static multipart_counts_t multipart_counts(void)
{
    multipart_counts_t counts = {0u, 0u};
#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)
    counts.aes = nvt_psa_aead_aes_blocks;
    counts.ghash = nvt_psa_aead_ghash_blocks;
#endif
    return counts;
}

static void multipart_record(multipart_lane_t *lane, multipart_counts_t before)
{
    multipart_counts_t after = multipart_counts();
    lane->counts.aes += after.aes - before.aes;
    lane->counts.ghash += after.ghash - before.ghash;
}

static int matches_hex(const uint8_t *bytes, size_t length, const char *hex)
{
    static const char digits[] = "0123456789abcdef";
    size_t index;

    if (strlen(hex) != length * 2u)
    {
        return 0;
    }

    for (index = 0u; index < length; index++)
    {
        if (hex[index * 2u] != digits[bytes[index] >> 4] ||
                hex[index * 2u + 1u] != digits[bytes[index] & 15u])
        {
            return 0;
        }
    }

    return 1;
}

static psa_status_t multipart_hash_kat(void)
{
    const uint8_t message[] = {'a', 'b', 'c'};
    uint8_t digest[32];
    size_t length = 0u;
    psa_status_t status = psa_hash_compute(PSA_ALG_SHA_256, message,
                                           sizeof(message), digest, sizeof(digest), &length);

    if (status == PSA_SUCCESS && (length != sizeof(digest) ||
                                  !matches_hex(digest, length,
                                               "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad")))
    {
        status = PSA_ERROR_CORRUPTION_DETECTED;
    }

    return status;
}

static psa_status_t multipart_start(multipart_lane_t *lane,
                                    const multipart_vector_t *vector,
                                    int decrypt)
{
    uint8_t nonce[33];
    size_t index;
    psa_status_t status;
    multipart_counts_t before = multipart_counts();

    for (index = 0u; index < sizeof(nonce); index++)
    {
        nonce[index] = (uint8_t)(index * 3u + 1u);
    }

    lane->produced = 0u;
    lane->counts.aes = 0u;
    lane->counts.ghash = 0u;
    status = decrypt ? psa_aead_decrypt_setup(&lane->operation, lane->key_id,
                                              vector->alg) :
             psa_aead_encrypt_setup(&lane->operation, lane->key_id,
                                    vector->alg);

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_set_nonce(&lane->operation, nonce, vector->nonce_length);
    }

    if (status == PSA_SUCCESS &&
            PSA_ALG_AEAD_WITH_DEFAULT_LENGTH_TAG(vector->alg) == PSA_ALG_CCM)
    {
        status = psa_aead_set_lengths(&lane->operation, vector->aad_length,
                                      vector->payload_length);
    }

    multipart_record(lane, before);
    return status;
}

#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)
static psa_status_t multipart_force_failure(multipart_lane_t *lane,
                                            const multipart_vector_t *vector)
{
    size_t output_length = 0u;
    psa_status_t abort_status;
    psa_status_t status = multipart_start(lane, vector, 0);
    nvt_psa_test_force_hardware_failure = 0u;

    if (status == PSA_SUCCESS)
    {
        status = psa_aead_update_ad(&lane->operation, multipart_aad, vector->aad_length);
    }

    if (status == PSA_SUCCESS)
    {
        nvt_psa_test_force_hardware_failure = 1u;
        status = psa_aead_update(&lane->operation, multipart_plaintext, 16u,
                                 multipart_chunk,
                                 PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES,
                                                             vector->alg, 16u),
                                 &output_length);
        nvt_psa_test_force_hardware_failure = 0u;
        status = (status == PSA_ERROR_HARDWARE_FAILURE) ? PSA_SUCCESS :
                 PSA_ERROR_CORRUPTION_DETECTED;
    }

    nvt_psa_test_force_hardware_failure = 0u;
    abort_status = psa_aead_abort(&lane->operation);
    return status == PSA_SUCCESS ? abort_status : status;
}
#endif

static psa_status_t multipart_append(multipart_lane_t *lane,
                                     const uint8_t *output, size_t length)
{
    if (length > sizeof(lane->ciphertext) - lane->produced)
    {
        return PSA_ERROR_CORRUPTION_DETECTED;
    }

    memcpy(lane->ciphertext + lane->produced, output, length);
    lane->produced += length;
    return PSA_SUCCESS;
}

static int test_multipart_pair(size_t first)
{
    static const size_t chunks[] = {1u, 7u, 15u, 17u, 16u};
    static const size_t aad_chunks[] = {1u, 7u, 15u, 17u, 16u, 64u, 96u};
    uint8_t key[32];
    uint8_t digest[32];
    uint8_t final_output[PSA_AEAD_FINISH_OUTPUT_SIZE(PSA_KEY_TYPE_AES, PSA_ALG_GCM)];
    uint8_t verify_output[PSA_AEAD_VERIFY_OUTPUT_SIZE(PSA_KEY_TYPE_AES, PSA_ALG_CCM)];
    size_t output_length = 0u;
    size_t digest_length = 0u;
    size_t offset;
    size_t chunk_index;
    size_t lane_index;
    size_t index;
    int decrypt;
    psa_status_t status = PSA_SUCCESS;
    const char *stage = "import";

    memset(multipart_lanes, 0, sizeof(multipart_lanes));

    for (index = 0u; index < sizeof(key); index++)
    {
        key[index] = (uint8_t) index;
    }

    for (lane_index = 0u; lane_index < 2u; lane_index++)
    {
        const multipart_vector_t *vector = &multipart_vectors[first + lane_index];
        status = import_aes_key(key, vector->key_length, vector->alg,
                                PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT,
                                &multipart_lanes[lane_index].key_id);

        if (status != PSA_SUCCESS)
        {
            goto cleanup;
        }
    }

#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)

    if (first < 6u)
    {
        stage = "forced hardware failure (no fallback)";

        for (lane_index = 0u; lane_index < 2u; lane_index++)
        {
            status = multipart_force_failure(&multipart_lanes[lane_index],
                                             &multipart_vectors[first + lane_index]);

            if (status != PSA_SUCCESS)
            {
                goto cleanup;
            }
        }
    }

#endif

    for (decrypt = 0; decrypt < 2; decrypt++)
    {
        stage = "setup/nonce/lengths";

        for (lane_index = 0u; lane_index < 2u; lane_index++)
        {
            status = multipart_start(&multipart_lanes[lane_index],
                                     &multipart_vectors[first + lane_index], decrypt);

            if (status != PSA_SUCCESS)
            {
                goto cleanup;
            }
        }

        stage = "AAD";

        for (offset = 0u, chunk_index = 0u; offset < sizeof(multipart_aad);
                chunk_index++)
        {
            size_t amount = aad_chunks[chunk_index %
                                                   (sizeof(aad_chunks) / sizeof(aad_chunks[0]))];

            if (amount > sizeof(multipart_aad) - offset)
            {
                amount = sizeof(multipart_aad) - offset;
            }

            for (lane_index = 0u; lane_index < 2u; lane_index++)
            {
                multipart_lane_t *lane = &multipart_lanes[lane_index];
                const multipart_vector_t *vector = &multipart_vectors[first + lane_index];
                multipart_counts_t before = multipart_counts();
                status = psa_aead_update_ad(&lane->operation, multipart_aad + offset,
                                            offset < vector->aad_length ? amount : 0u);
                multipart_record(lane, before);

                if (status != PSA_SUCCESS)
                {
                    goto cleanup;
                }
            }

            status = multipart_hash_kat();

            if (status != PSA_SUCCESS)
            {
                goto cleanup;
            }

            offset += amount;
        }

        stage = "zero update";

        for (lane_index = 0u; lane_index < 2u; lane_index++)
        {
            multipart_counts_t before = multipart_counts();
            status = psa_aead_update(&multipart_lanes[lane_index].operation,
                                     multipart_chunk, 0u, multipart_chunk,
                                     PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES,
                                                                 multipart_vectors[first + lane_index].alg, 0u),
                                     &output_length);
            multipart_record(&multipart_lanes[lane_index], before);

            if (status != PSA_SUCCESS || output_length != 0u)
            {
                status = status == PSA_SUCCESS ? PSA_ERROR_CORRUPTION_DETECTED : status;
                goto cleanup;
            }
        }

        stage = "in-place update";

        for (offset = 0u, chunk_index = 0u; offset < sizeof(multipart_plaintext);
                chunk_index++)
        {
            size_t amount = chunks[chunk_index % 5u];

            if (amount > sizeof(multipart_plaintext) - offset)
            {
                amount = sizeof(multipart_plaintext) - offset;
            }

            for (lane_index = 0u; lane_index < 2u; lane_index++)
            {
                multipart_lane_t *lane = &multipart_lanes[lane_index];
                const multipart_vector_t *vector = &multipart_vectors[first + lane_index];
                multipart_counts_t before;

                if (offset >= vector->payload_length)
                {
                    continue;
                }

                memcpy(multipart_chunk, decrypt ? lane->ciphertext + offset :
                       multipart_plaintext + offset, amount);
                before = multipart_counts();
                status = psa_aead_update(&lane->operation, multipart_chunk, amount,
                                         multipart_chunk,
                                         PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES,
                                                                     vector->alg, amount),
                                         &output_length);
                multipart_record(lane, before);

                if (status != PSA_SUCCESS ||
                        output_length > PSA_AEAD_UPDATE_OUTPUT_SIZE(PSA_KEY_TYPE_AES,
                                                                    vector->alg, amount) ||
                        output_length > sizeof(multipart_chunk))
                {
                    status = status == PSA_SUCCESS ? PSA_ERROR_CORRUPTION_DETECTED : status;
                    goto cleanup;
                }

                status = multipart_append(lane, multipart_chunk, output_length);

                if (status != PSA_SUCCESS)
                {
                    goto cleanup;
                }
            }

            status = multipart_hash_kat();

            if (status != PSA_SUCCESS)
            {
                goto cleanup;
            }

            offset += amount;
        }

        stage = "finish/verify/oracle";

        for (lane_index = 0u; lane_index < 2u; lane_index++)
        {
            multipart_lane_t *lane = &multipart_lanes[lane_index];
            const multipart_vector_t *vector = &multipart_vectors[first + lane_index];
            multipart_counts_t before = multipart_counts();

            if (decrypt)
            {
                status = psa_aead_verify(&lane->operation, verify_output,
                                         sizeof(verify_output), &output_length,
                                         lane->tag, lane->tag_length);
            }
            else
            {
                status = psa_aead_finish(&lane->operation, final_output,
                                         sizeof(final_output), &output_length,
                                         lane->tag, sizeof(lane->tag), &lane->tag_length);
            }

            multipart_record(lane, before);

            if (status != PSA_SUCCESS || output_length >
                    (decrypt ? sizeof(verify_output) : sizeof(final_output)))
            {
                status = status == PSA_SUCCESS ? PSA_ERROR_CORRUPTION_DETECTED : status;
                goto cleanup;
            }

            status = multipart_append(lane, decrypt ? verify_output : final_output,
                                      output_length);

            if (status != PSA_SUCCESS)
            {
                goto cleanup;
            }

            if (lane->produced != vector->payload_length ||
                    (decrypt && memcmp(lane->ciphertext, multipart_plaintext,
                                       vector->payload_length) != 0))
            {
                status = PSA_ERROR_CORRUPTION_DETECTED;
                goto cleanup;
            }

            if (!decrypt)
            {
                status = psa_hash_compute(PSA_ALG_SHA_256, lane->ciphertext,
                                          lane->produced, digest, sizeof(digest),
                                          &digest_length);

                if (status != PSA_SUCCESS || digest_length != sizeof(digest) ||
                        !matches_hex(digest, digest_length, vector->digest) ||
                        !matches_hex(lane->tag, lane->tag_length, vector->tag))
                {
                    status = status == PSA_SUCCESS ? PSA_ERROR_CORRUPTION_DETECTED : status;
                    goto cleanup;
                }
            }

#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)

            if (lane->counts.aes == 0u ||
                    (PSA_ALG_AEAD_WITH_DEFAULT_LENGTH_TAG(vector->alg) == PSA_ALG_GCM &&
                     lane->counts.ghash == 0u))
            {
                stage = "hardware counters";
                status = PSA_ERROR_CORRUPTION_DETECTED;
                goto cleanup;
            }

            printf("[PASS] hardware multipart case=%lu %s AES=%lu GHASH=%lu\n",
                   (unsigned long)(first + lane_index), decrypt ? "dec" : "enc",
                   (unsigned long) lane->counts.aes, (unsigned long) lane->counts.ghash);
#endif
        }
    }

    printf("[PASS] multipart pair=%lu oracle, interleave/hash, in-place, zero updates\n",
           (unsigned long)(first / 2u));
#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)

    if (first < 6u)
    {
        printf("[PASS] hardware failure propagated; abort and same-key recovery pair=%lu\n",
               (unsigned long)(first / 2u));
    }

#endif

cleanup:

    for (index = 0u; index < 2u; index++)
    {
        psa_aead_abort(&multipart_lanes[index].operation);
        psa_destroy_key(multipart_lanes[index].key_id);
    }

    if (status != PSA_SUCCESS)
    {
        printf("[FAIL] multipart case=%lu %s status=%ld\n",
               (unsigned long)(first + lane_index), stage, (long) status);
    }

    return status != PSA_SUCCESS;
}

static int test_expanded_multipart(void)
{
    size_t index;

    for (index = 0u; index < sizeof(multipart_plaintext); index++)
    {
        multipart_plaintext[index] = (uint8_t)(index * 7u + 3u);
    }

    for (index = 0u; index < sizeof(multipart_aad); index++)
    {
        multipart_aad[index] = (uint8_t)(index * 5u + 9u);
    }

    for (index = 0u; index < sizeof(multipart_vectors) / sizeof(multipart_vectors[0]);
            index += 2u)
    {
        if (test_multipart_pair(index) != 0)
        {
            return 1;
        }
    }

    return 0;
}

/* One-shot GCM and CCM across the driver's 256-byte staging boundary. Expected values are
 * the SHA-256 of ciphertext || tag from an independent implementation (Python
 * cryptography); key, nonce, AAD and payload follow the patterns below. */
typedef struct
{
    uint16_t aad_len;
    uint16_t pt_len;
    uint8_t hw;             /* 0: the driver must decline (AAD larger than its buffer). */
    uint8_t digest[32];
    uint8_t nonce_len;      /* 0: 12 bytes. */
    uint8_t tag_len;        /* 0: 16 bytes. */
} aead_len_vector_t;

#define AEAD_LEN_MAX 16384u

static const uint8_t aead_len_key[16] =
{
    0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
    0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d, 0x1e, 0x1f
};
static const uint8_t aead_len_nonce[13] =
{
    0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xab, 0xac
};

static psa_algorithm_t aead_len_base_alg;

static const aead_len_vector_t gcm_len_vectors[] =
{
    {13u, 1u, 1, {0xaf, 0x5e, 0x4b, 0x7d, 0xd0, 0xd2, 0xc4, 0x4e, 0x88, 0x7d, 0x96, 0x92, 0xe1, 0x91, 0x69, 0x9e, 0x77, 0x87, 0x8b, 0xe3, 0x86, 0x39, 0xcb, 0x84, 0x6c, 0x8a, 0xb2, 0x75, 0x49, 0xd2, 0x98, 0x78}},
    {13u, 15u, 1, {0x50, 0x8a, 0x93, 0x5c, 0x66, 0xfc, 0x33, 0xa6, 0x3a, 0xc4, 0xbd, 0xe2, 0x26, 0xad, 0x7d, 0xc3, 0x6d, 0xcb, 0x8b, 0x7c, 0x02, 0x47, 0x54, 0x4f, 0x86, 0xb8, 0x4a, 0xa7, 0x82, 0xef, 0x2c, 0xa0}},
    {13u, 16u, 1, {0xcf, 0x59, 0x0d, 0x82, 0x7f, 0x83, 0x77, 0x54, 0xd9, 0x79, 0x2e, 0x17, 0xf8, 0x06, 0x80, 0xfd, 0x1a, 0x06, 0x6a, 0xcb, 0x36, 0x93, 0x3d, 0x63, 0x44, 0xa8, 0xf2, 0x25, 0xf9, 0xe3, 0x43, 0x7c}},
    {13u, 17u, 1, {0x52, 0x67, 0x63, 0xff, 0x19, 0x2e, 0xd0, 0x17, 0xde, 0x59, 0x56, 0xd3, 0x19, 0x11, 0xd7, 0x67, 0x11, 0x28, 0xed, 0x12, 0xd6, 0x8b, 0x63, 0xa1, 0xc7, 0xac, 0xb1, 0x8a, 0xf3, 0xd8, 0x50, 0xe2}},
    {13u, 239u, 1, {0x6e, 0x38, 0x6e, 0x56, 0xbd, 0x01, 0xf8, 0x4a, 0x0a, 0x5c, 0x41, 0x0e, 0x1f, 0x64, 0x6b, 0xf4, 0xd5, 0x15, 0x92, 0x41, 0x61, 0xff, 0x8f, 0x4e, 0x8d, 0x4b, 0x53, 0x59, 0x79, 0x9a, 0xeb, 0xe4}},
    {13u, 240u, 1, {0x26, 0xa3, 0xc5, 0xf4, 0x92, 0xbd, 0x9f, 0xd6, 0xe5, 0xa8, 0x7e, 0xd7, 0x55, 0xcb, 0x20, 0xbd, 0x09, 0x6e, 0xc0, 0x4b, 0x5e, 0x5c, 0x8f, 0xa0, 0x1c, 0x4b, 0x9e, 0x4f, 0x19, 0xe0, 0x6b, 0x74}},
    {13u, 241u, 1, {0x99, 0x5e, 0xea, 0x5d, 0xd7, 0x33, 0x69, 0xf9, 0x63, 0xcc, 0x52, 0x83, 0xee, 0x5b, 0x81, 0x19, 0x85, 0x7d, 0x3d, 0xc1, 0x03, 0x1c, 0x39, 0x2e, 0xb0, 0x6a, 0x34, 0x79, 0x0e, 0xb7, 0xf9, 0x8f}},
    {13u, 255u, 1, {0x52, 0xd9, 0xa4, 0x01, 0x6f, 0x45, 0x69, 0x91, 0xca, 0xb6, 0x58, 0x26, 0x9d, 0xd4, 0xb0, 0x12, 0x97, 0x24, 0xf7, 0x80, 0x18, 0x58, 0x95, 0x99, 0x58, 0x2e, 0xd4, 0xeb, 0x18, 0x96, 0xea, 0x2c}},
    {13u, 256u, 1, {0x95, 0x85, 0xec, 0xd5, 0xfd, 0x97, 0xae, 0x11, 0xbe, 0x52, 0x14, 0xa1, 0x1a, 0x83, 0x98, 0x84, 0xa8, 0xc6, 0x56, 0x7b, 0x40, 0xef, 0x15, 0x4f, 0x2b, 0xa1, 0xae, 0xde, 0xe3, 0x00, 0x32, 0xae}},
    {13u, 257u, 1, {0x87, 0xbe, 0xe8, 0xb5, 0x6b, 0x4d, 0x4f, 0xdc, 0x9b, 0x57, 0xa1, 0x0c, 0xe6, 0x1c, 0x4e, 0xb2, 0x69, 0x19, 0x80, 0x01, 0xd8, 0x87, 0xc7, 0x2b, 0x9f, 0xf7, 0xb2, 0x20, 0x5e, 0x97, 0x97, 0xf6}},
    {13u, 272u, 1, {0x24, 0x1a, 0x5d, 0x0c, 0xa6, 0xc9, 0x0e, 0x2e, 0xb1, 0xfd, 0xd1, 0x78, 0x56, 0x64, 0x1b, 0x64, 0xe9, 0xec, 0xa0, 0xf0, 0x7a, 0xd1, 0x18, 0x3d, 0x7b, 0xc3, 0x38, 0x0b, 0xd8, 0x66, 0xa3, 0x8c}},
    {13u, 273u, 1, {0xb2, 0xe3, 0xa8, 0xc3, 0xfa, 0x08, 0x43, 0x77, 0x27, 0x43, 0x49, 0x55, 0xb9, 0x50, 0x87, 0x57, 0x03, 0x09, 0xfd, 0x49, 0xbe, 0x27, 0x6e, 0x24, 0x9f, 0x58, 0xf8, 0xad, 0x94, 0x6f, 0x0e, 0x87}},
    {13u, 511u, 1, {0x7c, 0x0b, 0xa6, 0xe0, 0xe2, 0xb5, 0xe0, 0x53, 0xd0, 0x88, 0xa6, 0x42, 0xa0, 0x74, 0xac, 0x71, 0x0a, 0x45, 0xd1, 0x2d, 0xd6, 0x49, 0x82, 0x42, 0x8d, 0x75, 0x10, 0x6a, 0x39, 0xed, 0x60, 0x1c}},
    {13u, 512u, 1, {0x99, 0xcd, 0xce, 0x42, 0x9e, 0x51, 0xf0, 0x37, 0x96, 0x3f, 0x55, 0x3f, 0x83, 0xe9, 0xdf, 0xd0, 0xe6, 0x04, 0x21, 0xb9, 0x49, 0x6d, 0x3b, 0x9b, 0x3e, 0x3c, 0xc8, 0x9a, 0x4d, 0x51, 0x01, 0x01}},
    {13u, 513u, 1, {0x64, 0x49, 0x00, 0xcd, 0x1b, 0x49, 0x2e, 0x13, 0x03, 0x33, 0xe7, 0x7d, 0x6b, 0x9a, 0xaa, 0x57, 0xab, 0xd5, 0xe7, 0xfb, 0xab, 0x8f, 0x98, 0x4a, 0xf6, 0xe2, 0x87, 0xc4, 0xbe, 0x5c, 0xc2, 0xde}},
    {13u, 1000u, 1, {0x7d, 0x69, 0x43, 0x1f, 0xeb, 0x71, 0xdf, 0xd5, 0x5c, 0x75, 0xd7, 0x75, 0xb9, 0x9e, 0x3d, 0xe9, 0x0f, 0x9d, 0x09, 0x64, 0x65, 0x56, 0xb9, 0x21, 0xda, 0x0b, 0xe1, 0x39, 0x3b, 0xb4, 0xe1, 0x79}},
    {13u, 1024u, 1, {0x61, 0x8d, 0x38, 0x20, 0x97, 0xbc, 0xc4, 0x3e, 0x1c, 0x58, 0x68, 0x26, 0xb4, 0x0f, 0x91, 0xfd, 0x0b, 0xd5, 0xca, 0x0e, 0xc8, 0xde, 0xfa, 0x46, 0xed, 0x90, 0xac, 0x33, 0xa0, 0x66, 0x7a, 0x64}},
    {13u, 4095u, 1, {0x8d, 0x9b, 0xdc, 0x62, 0x54, 0x92, 0xa0, 0xf7, 0x28, 0xa3, 0x84, 0xe4, 0x4c, 0xdd, 0x57, 0xce, 0x92, 0xb6, 0x2b, 0x7d, 0xfe, 0x68, 0xdd, 0x11, 0x43, 0x5a, 0xef, 0xf5, 0x22, 0xf9, 0x82, 0x7b}},
    {13u, 4096u, 1, {0xbf, 0x8f, 0xe2, 0x41, 0xce, 0xd4, 0xa5, 0x05, 0x65, 0x01, 0xd6, 0x73, 0x99, 0xb3, 0x9f, 0x66, 0x64, 0xd6, 0xfc, 0xa0, 0x25, 0xc4, 0x4a, 0x3c, 0xec, 0xa1, 0x54, 0x5d, 0x6f, 0x7d, 0xf7, 0x35}},
    {13u, 16383u, 1, {0xdd, 0x5f, 0xf8, 0xf4, 0x77, 0xde, 0x5a, 0x23, 0xe7, 0x4e, 0x21, 0x4b, 0xb1, 0xcc, 0x13, 0xa6, 0x8f, 0xee, 0x77, 0xfb, 0xc7, 0xc5, 0x78, 0xff, 0x06, 0x4e, 0x9c, 0x17, 0xd2, 0x6c, 0x22, 0x4f}},
    {13u, 16384u, 1, {0x47, 0xcd, 0x5f, 0x80, 0x0e, 0x01, 0x08, 0x20, 0x58, 0x97, 0x37, 0x29, 0x84, 0xfa, 0x6a, 0x38, 0xab, 0x48, 0xd6, 0x76, 0xfa, 0x44, 0x16, 0x27, 0x2e, 0x11, 0x60, 0x42, 0x48, 0x14, 0x6b, 0xb9}},
    {0u, 257u, 1, {0x77, 0xb1, 0x1d, 0x96, 0xea, 0xb7, 0x1b, 0x5d, 0x52, 0x5c, 0xc8, 0x67, 0x6d, 0xff, 0x22, 0x3f, 0xab, 0x27, 0xa9, 0x84, 0x10, 0x60, 0x1d, 0xc0, 0xa5, 0x9b, 0x73, 0xff, 0x65, 0x53, 0xe6, 0x0e}},
    {0u, 1024u, 1, {0x1f, 0xaa, 0x65, 0x74, 0xb9, 0x79, 0xf4, 0x97, 0x16, 0x11, 0x1f, 0xaa, 0x40, 0x2c, 0xa2, 0xad, 0x8a, 0x64, 0xcb, 0xc7, 0x57, 0xc1, 0x04, 0x46, 0x77, 0x79, 0xee, 0x62, 0x86, 0x89, 0xdc, 0xb7}},
    {32u, 1024u, 1, {0x4d, 0xb4, 0x9f, 0xdb, 0xc7, 0x63, 0x0c, 0xb1, 0xec, 0x74, 0x95, 0xe9, 0x01, 0x4d, 0xf0, 0x6e, 0x5c, 0xec, 0xa9, 0x7c, 0xa7, 0xb8, 0x9f, 0xc1, 0xc8, 0x88, 0xcf, 0xb5, 0x98, 0xa5, 0x47, 0xc2}},
    {32u, 4096u, 1, {0x19, 0xe7, 0xb9, 0x06, 0x93, 0xfe, 0xba, 0xa6, 0xcd, 0xf0, 0x0d, 0x37, 0x4b, 0xec, 0xb6, 0x29, 0xe4, 0xfc, 0x25, 0xfc, 0x2e, 0xf3, 0xdb, 0xb1, 0x89, 0xb7, 0x34, 0xcb, 0x43, 0xaf, 0x6c, 0xf0}},
    {240u, 300u, 1, {0xe0, 0x85, 0x42, 0xa0, 0xa2, 0x91, 0x38, 0x7a, 0xe2, 0x72, 0x3e, 0xf8, 0x28, 0xd1, 0xa9, 0x06, 0x53, 0x3e, 0x32, 0x6b, 0x12, 0x25, 0x83, 0xb4, 0xa6, 0x5b, 0xe7, 0xa2, 0x88, 0x6c, 0x1f, 0x12}},
    {256u, 4096u, 1, {0xda, 0xf4, 0x86, 0x29, 0x0c, 0x57, 0xa0, 0x74, 0x46, 0xf6, 0xe4, 0x60, 0x77, 0x63, 0xab, 0x96, 0x35, 0xd2, 0x56, 0x30, 0x7b, 0x81, 0xf9, 0x0c, 0x1f, 0x86, 0xc6, 0x75, 0x10, 0x5c, 0x1e, 0xd9}},
    {257u, 1000u, 0, {0x4f, 0xb4, 0xf9, 0xf8, 0x59, 0xc7, 0xde, 0x4b, 0x5b, 0x34, 0x64, 0x5b, 0x31, 0x75, 0x07, 0x0d, 0x15, 0xdc, 0x77, 0x27, 0xf3, 0xa5, 0x88, 0xb4, 0x5d, 0x7a, 0xde, 0xb1, 0xf9, 0x01, 0xed, 0x6a}},
};

/* CCM: a payload beyond 224 bytes (with 13 bytes of AAD) takes two DMA rounds, up to 256 bytes; longer payloads
 * and 239 bytes of AAD (B0 plus the AAD must fit in 256 bytes) are declined and the PSA call falls back to software. */
static const aead_len_vector_t ccm_len_vectors[] =
{
    {13u, 1u, 1, {0xcb, 0xbb, 0xec, 0x60, 0xce, 0x1c, 0xc1, 0x26, 0x04, 0x30, 0xc3, 0x54, 0xc9, 0x57, 0x52, 0xfb, 0x6c, 0x59, 0xcd, 0xf1, 0x39, 0xe3, 0xc1, 0x5c, 0x05, 0x39, 0xed, 0x3a, 0xc2, 0x8c, 0xa5, 0x0d}, 12u, 16u},
    {13u, 15u, 1, {0x11, 0x6b, 0x35, 0xab, 0xfe, 0x22, 0x9d, 0xf7, 0x16, 0x2d, 0x03, 0x90, 0x7d, 0x31, 0x09, 0x07, 0x45, 0x5f, 0x51, 0x23, 0x54, 0xc1, 0x68, 0x9d, 0xe9, 0x8c, 0x79, 0x51, 0x91, 0x1b, 0x6e, 0x5f}, 12u, 16u},
    {13u, 16u, 1, {0x31, 0x49, 0x6e, 0x10, 0x61, 0xd1, 0xcc, 0x3b, 0x7b, 0x9b, 0x4e, 0x37, 0x7f, 0xfc, 0x02, 0x86, 0xb2, 0x06, 0x63, 0x14, 0x6e, 0xf2, 0x01, 0xf5, 0xe7, 0x8b, 0xb4, 0x21, 0x0a, 0x21, 0x41, 0xd5}, 12u, 16u},
    {13u, 17u, 1, {0x97, 0x4d, 0x75, 0x26, 0x60, 0xce, 0x79, 0x0c, 0x9f, 0x60, 0xa9, 0x3c, 0x6f, 0xdf, 0x81, 0xc7, 0x8c, 0xb8, 0x5d, 0xba, 0x89, 0xa7, 0xc1, 0x84, 0x5b, 0x82, 0x8f, 0xd3, 0x5b, 0x37, 0x3c, 0x95}, 12u, 16u},
    {13u, 207u, 1, {0x46, 0x86, 0x22, 0x77, 0x24, 0xeb, 0x5c, 0x5d, 0x7f, 0xb3, 0xd2, 0x65, 0xcb, 0x4d, 0xee, 0xe3, 0xcf, 0x85, 0xc5, 0x84, 0xf6, 0x5e, 0xbd, 0x2f, 0xa6, 0xcc, 0x64, 0x86, 0xd6, 0xb2, 0xd5, 0x67}, 12u, 16u},
    {13u, 208u, 1, {0x1b, 0xde, 0xff, 0x27, 0xbe, 0xe8, 0xc1, 0x81, 0x06, 0x88, 0xda, 0x15, 0x35, 0x9a, 0xaa, 0x94, 0x11, 0xfc, 0xf9, 0xb8, 0x00, 0x1c, 0x1c, 0x06, 0x9e, 0xa5, 0x74, 0x7b, 0x9a, 0x9a, 0x05, 0xc2}, 12u, 16u},
    {13u, 209u, 1, {0x43, 0x17, 0x0b, 0x1e, 0x69, 0x4b, 0x81, 0xfa, 0x56, 0x28, 0x36, 0x81, 0x1b, 0xd5, 0xc8, 0x8a, 0x68, 0x0a, 0xe3, 0x59, 0x11, 0x38, 0x5e, 0x54, 0x20, 0xb9, 0x05, 0xaa, 0x06, 0xe6, 0x94, 0x9d}, 12u, 16u},
    {13u, 223u, 1, {0x8c, 0x1e, 0x9d, 0x85, 0x93, 0x1a, 0x87, 0xf7, 0x4e, 0x72, 0x9e, 0x2b, 0x73, 0x43, 0xb6, 0x0e, 0xb0, 0x1a, 0xce, 0x31, 0xe5, 0x14, 0x7e, 0xbc, 0x4d, 0x9f, 0x2c, 0x10, 0x22, 0x9a, 0xd3, 0x74}, 12u, 16u},
    {13u, 224u, 1, {0x28, 0x29, 0x35, 0x07, 0xef, 0xad, 0x61, 0xb8, 0x43, 0x82, 0x96, 0x23, 0xdf, 0x1a, 0x37, 0x9e, 0xb3, 0xe1, 0xe9, 0xd7, 0x36, 0x1b, 0xd1, 0xfd, 0x8a, 0xe9, 0xa9, 0xda, 0x97, 0xe4, 0xfc, 0x3f}, 12u, 16u},
    {13u, 225u, 1, {0xfb, 0x5a, 0x4a, 0x2f, 0xae, 0xf0, 0xdf, 0x88, 0xe7, 0x25, 0x3c, 0x0c, 0x74, 0x82, 0x2a, 0x6a, 0x35, 0xd5, 0xf9, 0xc5, 0xb5, 0xb5, 0x3d, 0xd4, 0x88, 0x13, 0xf5, 0xfc, 0x98, 0xfb, 0xe4, 0x64}, 12u, 16u},
    {13u, 239u, 1, {0xda, 0xb2, 0x7b, 0x02, 0xa9, 0xe0, 0xad, 0xb4, 0xd1, 0xee, 0xf2, 0xce, 0x2b, 0xbf, 0x7b, 0xff, 0xee, 0x4c, 0x56, 0x93, 0x39, 0xdc, 0x33, 0x34, 0xd5, 0x40, 0xac, 0x77, 0xf6, 0x4e, 0x94, 0x15}, 12u, 16u},
    {13u, 240u, 1, {0xc0, 0xd5, 0x92, 0x34, 0xa9, 0x0f, 0xff, 0xc8, 0xfd, 0x2e, 0x5a, 0xa1, 0x41, 0x6a, 0xf3, 0x6e, 0x16, 0x6a, 0xdc, 0x8f, 0xcc, 0x83, 0x9d, 0x34, 0x85, 0xab, 0xbe, 0xa7, 0x4a, 0xe9, 0x84, 0x9d}, 12u, 16u},
    {13u, 241u, 1, {0xc3, 0xd8, 0x40, 0x82, 0xa1, 0xf3, 0x08, 0x21, 0xd8, 0x9d, 0xf8, 0x23, 0xd1, 0xdc, 0x71, 0x54, 0x20, 0x15, 0x78, 0xa2, 0x6d, 0xb6, 0xc0, 0x09, 0xb7, 0xfd, 0xbc, 0xe9, 0xa3, 0xfc, 0xf9, 0xd9}, 12u, 16u},
    {13u, 255u, 1, {0x03, 0xd5, 0x4f, 0x2e, 0x26, 0xda, 0xb4, 0x2e, 0xb4, 0x12, 0x59, 0x19, 0xfc, 0x2f, 0xa2, 0x5a, 0x1f, 0x10, 0xe6, 0x20, 0xc2, 0xf9, 0xf9, 0x37, 0xca, 0x6c, 0xf5, 0xea, 0xbb, 0x38, 0x9e, 0x7c}, 12u, 16u},
    {13u, 256u, 1, {0x05, 0x32, 0x25, 0x67, 0x1d, 0x3a, 0x6b, 0x6c, 0x65, 0x9f, 0x5c, 0xb7, 0xb5, 0x50, 0xeb, 0xaf, 0x16, 0x45, 0x8d, 0x36, 0x35, 0x1a, 0x91, 0xa0, 0x4b, 0xcc, 0x03, 0xeb, 0xd2, 0x28, 0xae, 0xfb}, 12u, 16u},
    {13u, 257u, 0, {0x1a, 0x46, 0x89, 0x29, 0x29, 0x94, 0x27, 0xb5, 0xf2, 0x6b, 0xf5, 0xcc, 0x39, 0x63, 0x9a, 0x4e, 0xbf, 0x7c, 0x61, 0x9f, 0x9f, 0xe7, 0xbb, 0x63, 0x6f, 0x49, 0xa0, 0x68, 0xfb, 0x8e, 0xf3, 0xdf}, 12u, 16u},
    {13u, 272u, 0, {0x7a, 0xbf, 0xdf, 0x36, 0x3c, 0x8b, 0x20, 0xdc, 0x67, 0x2a, 0x05, 0x8d, 0xfe, 0xbc, 0x5b, 0xbb, 0xe5, 0xbb, 0x4f, 0x50, 0x96, 0xab, 0xbe, 0xf5, 0xf9, 0xb4, 0x5f, 0x3b, 0x50, 0x74, 0x6b, 0x93}, 12u, 16u},
    {13u, 273u, 0, {0xca, 0xeb, 0xbd, 0x65, 0x1d, 0x16, 0x15, 0xe8, 0xbb, 0x9c, 0xa9, 0x12, 0x6f, 0x90, 0xf7, 0xda, 0xe7, 0x9a, 0x84, 0xf5, 0x90, 0x30, 0x5e, 0x92, 0x81, 0xf6, 0x36, 0x85, 0xb7, 0xa7, 0x74, 0x60}, 12u, 16u},
    {13u, 511u, 0, {0x95, 0x4a, 0x19, 0x27, 0x16, 0x71, 0x58, 0x79, 0x50, 0xeb, 0xb7, 0xe0, 0xb1, 0x19, 0xac, 0x69, 0x27, 0x11, 0xba, 0xca, 0xf4, 0xba, 0x1d, 0x1c, 0xbc, 0x94, 0x10, 0xe3, 0xb6, 0x07, 0x8e, 0x5b}, 12u, 16u},
    {13u, 512u, 0, {0xe5, 0xbd, 0x30, 0xb4, 0x63, 0x78, 0xac, 0xd0, 0x31, 0xd8, 0x3b, 0x5d, 0x2e, 0xdf, 0xb6, 0x1f, 0xc6, 0x71, 0x16, 0x70, 0x25, 0x4d, 0xc6, 0xe6, 0xea, 0x7b, 0xca, 0xf1, 0x70, 0xea, 0x38, 0xf3}, 12u, 16u},
    {13u, 513u, 0, {0x3b, 0x05, 0xa7, 0x8c, 0xb9, 0x99, 0x02, 0x8f, 0x54, 0xb3, 0xad, 0xba, 0xb1, 0x3e, 0xb5, 0xbd, 0x22, 0xa4, 0x3d, 0xf2, 0x56, 0xa8, 0x13, 0x3e, 0xe3, 0xcf, 0x44, 0x2e, 0x48, 0x18, 0x47, 0x48}, 12u, 16u},
    {13u, 1000u, 0, {0x42, 0x5c, 0x91, 0x62, 0x84, 0x24, 0xd7, 0x56, 0x36, 0xfc, 0xd7, 0xe0, 0x92, 0x32, 0x4b, 0x34, 0xe7, 0x5d, 0xb3, 0xa9, 0x15, 0xe4, 0xc8, 0xf5, 0xb1, 0x17, 0x10, 0x15, 0xcb, 0x37, 0x7f, 0x02}, 12u, 16u},
    {13u, 1024u, 0, {0x49, 0x8a, 0xd6, 0xad, 0xef, 0x15, 0x28, 0xfe, 0x4a, 0x47, 0x40, 0xbd, 0x4e, 0xe3, 0xbb, 0xad, 0x57, 0x3f, 0x7c, 0xeb, 0xbc, 0xad, 0x40, 0xb5, 0x93, 0xaa, 0x5f, 0xf1, 0xec, 0xfc, 0x05, 0xa5}, 12u, 16u},
    {13u, 4095u, 0, {0x8b, 0x1c, 0x4b, 0x19, 0x74, 0xe7, 0x9d, 0x49, 0x53, 0x27, 0x0f, 0xa0, 0x13, 0x15, 0x15, 0xca, 0x18, 0x68, 0x00, 0x82, 0x2d, 0x5b, 0xc8, 0x99, 0xce, 0xd3, 0x7b, 0xa6, 0x48, 0x23, 0x09, 0xd7}, 12u, 16u},
    {13u, 4096u, 0, {0xdb, 0x4e, 0x4a, 0x11, 0xdc, 0x68, 0xf3, 0x17, 0x38, 0xa6, 0xf2, 0x9b, 0xca, 0x1c, 0x54, 0xed, 0x17, 0x70, 0xd3, 0xae, 0x1e, 0x84, 0x3f, 0x93, 0x82, 0x46, 0xb8, 0x6d, 0x47, 0x4c, 0xcc, 0xee}, 12u, 16u},
    {13u, 16383u, 0, {0x08, 0xad, 0xd8, 0xad, 0xd5, 0x34, 0x4b, 0x3d, 0x06, 0xd1, 0x15, 0x00, 0x8d, 0x3c, 0x95, 0x49, 0xee, 0xde, 0xe8, 0xa5, 0x6b, 0x64, 0x34, 0x15, 0x0f, 0x51, 0x07, 0x74, 0xf4, 0x8b, 0x84, 0x4d}, 12u, 16u},
    {13u, 16384u, 0, {0x93, 0x80, 0x4c, 0x4a, 0x8a, 0x7e, 0x23, 0x6a, 0xc0, 0xb7, 0xb6, 0xa5, 0x32, 0x54, 0x1c, 0x07, 0x35, 0x80, 0xdd, 0xce, 0x5c, 0xe4, 0x3d, 0x04, 0xf8, 0xae, 0xab, 0xb0, 0x0f, 0x86, 0x17, 0x9c}, 12u, 16u},
    {0u, 240u, 1, {0x9d, 0x62, 0x8e, 0x01, 0x3d, 0xa5, 0x2a, 0x33, 0x61, 0x25, 0x89, 0x77, 0x7f, 0x4d, 0x07, 0x7f, 0x42, 0x27, 0x39, 0xb6, 0x78, 0x5d, 0x86, 0x07, 0x55, 0x8d, 0x85, 0x9e, 0x14, 0x3e, 0x34, 0xc1}, 12u, 16u},
    {0u, 241u, 1, {0x76, 0x37, 0x44, 0xdf, 0x6a, 0xe1, 0x6d, 0x09, 0x88, 0xcb, 0x5d, 0x6c, 0x9e, 0x0d, 0xfc, 0x2c, 0xb2, 0x20, 0xcf, 0x76, 0xb0, 0xee, 0xa1, 0xbf, 0xfb, 0x4a, 0x70, 0x54, 0x22, 0xd0, 0xfb, 0xc4}, 12u, 16u},
    {0u, 4096u, 0, {0xa2, 0xdb, 0xd7, 0xea, 0x1b, 0x4c, 0xf7, 0x3f, 0x62, 0x0d, 0xac, 0xd4, 0xf3, 0xf6, 0x22, 0x07, 0x2f, 0xe4, 0x37, 0x33, 0xa5, 0x2a, 0x05, 0x33, 0xba, 0x89, 0x42, 0x1f, 0x52, 0xd5, 0x84, 0x93}, 12u, 8u},
    {32u, 1024u, 0, {0x07, 0xa0, 0x89, 0x6f, 0x5a, 0xc6, 0xe5, 0x97, 0x21, 0x2e, 0x7a, 0x81, 0x9f, 0xba, 0x75, 0x74, 0x56, 0x88, 0xd6, 0x06, 0x6e, 0xda, 0x78, 0xef, 0x98, 0xa9, 0x86, 0x46, 0x0f, 0x0b, 0x82, 0x00}, 13u, 16u},
    {238u, 1000u, 0, {0x3f, 0x71, 0xd5, 0x1f, 0xc0, 0x6e, 0x74, 0x3f, 0x4b, 0x3b, 0xdd, 0x3a, 0x78, 0xa5, 0x21, 0x8d, 0xcd, 0xfb, 0x64, 0xbc, 0xdd, 0xcf, 0xaf, 0x80, 0xe4, 0xd0, 0x99, 0x79, 0x23, 0x11, 0xb4, 0xa4}, 12u, 16u},
    {239u, 1000u, 0, {0x50, 0x40, 0xe1, 0x78, 0x85, 0x76, 0x01, 0x84, 0xf1, 0xb1, 0x8a, 0xab, 0xcc, 0x8b, 0xa1, 0x1b, 0x5f, 0x1d, 0xf9, 0x07, 0x5c, 0xc1, 0xbb, 0xaa, 0x35, 0xe4, 0x53, 0x0b, 0x41, 0xfb, 0x3c, 0xf7}, 12u, 16u},
    {13u, 4096u, 0, {0xdb, 0x07, 0x9d, 0x26, 0x3e, 0xe6, 0x89, 0x50, 0x00, 0xff, 0xe4, 0x85, 0x89, 0x92, 0x82, 0xf7, 0xef, 0x4d, 0x80, 0x0a, 0x82, 0x0d, 0xf6, 0xb8, 0x72, 0x30, 0xe7, 0xc8, 0xf0, 0xf7, 0x81, 0x66}, 12u, 8u},
    {13u, 300u, 0, {0x0f, 0x6a, 0x29, 0x01, 0x40, 0x73, 0x15, 0x15, 0x7e, 0xee, 0xed, 0xdc, 0x09, 0x3a, 0x9c, 0x2e, 0x50, 0xac, 0x98, 0xfd, 0xce, 0x57, 0x9a, 0x90, 0x2d, 0xaf, 0xbe, 0x69, 0x10, 0x8a, 0x4e, 0xdf}, 7u, 16u},
    {13u, 300u, 0, {0x68, 0xd8, 0x1b, 0x49, 0x01, 0x48, 0xde, 0x1c, 0x3a, 0xda, 0x63, 0x57, 0x28, 0x6d, 0x30, 0xe6, 0x0e, 0x38, 0xef, 0x57, 0x96, 0x1a, 0xb5, 0xdd, 0xc9, 0x01, 0xf9, 0x88, 0x6d, 0x70, 0x29, 0x98}, 13u, 4u},
    {13u, 16384u, 0, {0xc0, 0x77, 0x68, 0x23, 0xf0, 0x80, 0xe2, 0x6a, 0x44, 0xdf, 0x4f, 0x78, 0xb7, 0xc9, 0x42, 0x98, 0x99, 0x10, 0xc7, 0x38, 0xbb, 0x7f, 0x5f, 0x6f, 0x1a, 0x86, 0x34, 0x62, 0x1e, 0xa7, 0x61, 0xdf}, 13u, 16u},
};

/* Two extra bytes in each buffer let the data start at an unaligned address. */
static uint8_t aead_len_pt[AEAD_LEN_MAX + 4u];
static uint8_t aead_len_ct[AEAD_LEN_MAX + 20u];
static uint8_t aead_len_out[AEAD_LEN_MAX + 20u];
static uint8_t aead_len_sw[AEAD_LEN_MAX + 16u];
static uint8_t aead_len_aad[257];

static size_t aead_len_nonce_len(const aead_len_vector_t *vec)
{
    return (vec->nonce_len != 0u) ? vec->nonce_len : 12u;
}

static size_t aead_len_tag_len(const aead_len_vector_t *vec)
{
    return (vec->tag_len != 0u) ? vec->tag_len : 16u;
}

static psa_algorithm_t aead_len_alg(const aead_len_vector_t *vec)
{
    return PSA_ALG_AEAD_WITH_SHORTENED_TAG(aead_len_base_alg, aead_len_tag_len(vec));
}

static const char *aead_len_name(void)
{
    return (aead_len_base_alg == PSA_ALG_CCM) ? "CCM" : "GCM";
}

static psa_status_t aead_len_crypt(int direct, int decrypt, psa_key_id_t key_id,
                                   const aead_len_vector_t *vec, const uint8_t *input, size_t input_len,
                                   uint8_t *output, size_t output_size, size_t *output_len)
{
    const psa_algorithm_t alg = aead_len_alg(vec);
    const size_t nonce_len = aead_len_nonce_len(vec);
    const size_t aad_len = vec->aad_len;

#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)

    if (direct != 0)
    {
        psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;

        psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
        psa_set_key_bits(&attributes, 128u);

        if (decrypt != 0)
        {
            return nvt_aead_transparent_decrypt(&attributes, aead_len_key, sizeof(aead_len_key),
                                                alg, aead_len_nonce, nonce_len,
                                                aead_len_aad, aad_len, input, input_len,
                                                output, output_size, output_len);
        }

        return nvt_aead_transparent_encrypt(&attributes, aead_len_key, sizeof(aead_len_key),
                                            alg, aead_len_nonce, nonce_len,
                                            aead_len_aad, aad_len, input, input_len,
                                            output, output_size, output_len);
    }

#else
    (void) direct;
#endif

    if (decrypt != 0)
    {
        return psa_aead_decrypt(key_id, alg, aead_len_nonce, nonce_len,
                                aead_len_aad, aad_len, input, input_len,
                                output, output_size, output_len);
    }

    return psa_aead_encrypt(key_id, alg, aead_len_nonce, nonce_len,
                            aead_len_aad, aad_len, input, input_len,
                            output, output_size, output_len);
}

/* The digest is taken from an aligned copy so the hash driver's own handling of odd addresses is not part of this test. */
static int aead_len_digest_matches(const uint8_t *data, size_t length, const uint8_t *expected)
{
    uint8_t hash[32];
    size_t hash_length = 0u;

    (void) memcpy(aead_len_sw, data, length);
    return (psa_hash_compute(PSA_ALG_SHA_256, aead_len_sw, length, hash, sizeof(hash),
                             &hash_length) == PSA_SUCCESS) &&
           (hash_length == sizeof(hash)) && (memcmp(hash, expected, sizeof(hash)) == 0);
}

static int aead_len_fail(const aead_len_vector_t *vec, uint32_t offset, int direct,
                         const char *what, long status)
{
    printf("[FAIL] %s one-shot payload %u AAD %u offset %lu %s: %s (status=%ld)\n",
           aead_len_name(), (unsigned int) vec->pt_len, (unsigned int) vec->aad_len,
           (unsigned long) offset,
           (direct != 0) ? "driver" : "PSA", what, status);
    return 1;
}

static int aead_len_check_case(const aead_len_vector_t *vec, psa_key_id_t key_id,
                               uint32_t offset, int direct)
{
    const size_t pt_len = vec->pt_len;
    const size_t ct_len = pt_len + aead_len_tag_len(vec);
    uint8_t *in = &aead_len_pt[offset];
    uint8_t *ct = &aead_len_ct[offset];
    uint8_t *out = &aead_len_out[offset];
    const psa_status_t expect = ((direct != 0) && (vec->hw == 0u)) ? PSA_ERROR_NOT_SUPPORTED : PSA_SUCCESS;
    psa_status_t status;
    size_t length = 0u;
    size_t index;

    for (index = 0u; index < pt_len; index++)
    {
        in[index] = (uint8_t)(index * 7u + 3u);
    }

    (void) memset(ct, 0xa5, ct_len);
    status = aead_len_crypt(direct, 0, key_id, vec, in, pt_len, ct, ct_len, &length);

    if (status != expect)
    {
        return aead_len_fail(vec, offset, direct, "encrypt status", (long) status);
    }

    if (expect != PSA_SUCCESS)
    {
        return 0;
    }

    if ((length != ct_len) || !aead_len_digest_matches(ct, ct_len, vec->digest))
    {
        return aead_len_fail(vec, offset, direct, "ciphertext or tag differs from the reference", (long) length);
    }

    (void) memset(out, 0, pt_len);
    status = aead_len_crypt(direct, 1, key_id, vec, ct, ct_len, out, pt_len, &length);

    if ((status != PSA_SUCCESS) || (length != pt_len) || (memcmp(out, in, pt_len) != 0))
    {
        return aead_len_fail(vec, offset, direct, "decrypt", (long) status);
    }

    /* First payload byte, last payload byte and first tag byte. */
    {
        const size_t flips[3] = { 0u, pt_len - 1u, pt_len };
        size_t flip;

        for (flip = 0u; flip < 3u; flip++)
        {
            ct[flips[flip]] ^= 0x01u;
            status = aead_len_crypt(direct, 1, key_id, vec, ct, ct_len, out, pt_len, &length);
            ct[flips[flip]] ^= 0x01u;

            if (status != PSA_ERROR_INVALID_SIGNATURE)
            {
                return aead_len_fail(vec, offset, direct, "tampered message accepted", (long) status);
            }
        }
    }

    return 0;
}

static volatile uint32_t aead_len_wraps;

void SysTick_Handler(void)
{
    aead_len_wraps++;
}

/* SysTick wraps every 2^24 cycles (175 ms at 96 MHz), shorter than a 16 KB software encryption. */
static uint64_t aead_len_now(void)
{
    uint32_t wraps;
    uint32_t value;

    do
    {
        wraps = aead_len_wraps;
        value = SysTick->VAL;
    } while (wraps != aead_len_wraps);

    return ((uint64_t) wraps * 0x01000000u) + (0x00ffffffu - value);
}

static uint32_t aead_len_ticks(uint64_t start)
{
    return (uint32_t)(aead_len_now() - start);
}

static void aead_len_time_case(const aead_len_vector_t *vec, psa_key_id_t key_id)
{
    const size_t pt_len = vec->pt_len;
    const size_t aad_len = vec->aad_len;
    const size_t nonce_len = aead_len_nonce_len(vec);
    const size_t tag_len = aead_len_tag_len(vec);
    const uint32_t runs = (pt_len >= 4096u) ? 1u : 3u;
    const uint32_t ticks_per_us = SystemCoreClock / 1000000u;
    uint32_t best_enc = UINT32_MAX;
    uint32_t best_dec = UINT32_MAX;
    uint32_t best_sw = UINT32_MAX;
    mbedtls_gcm_context sw_gcm;
    mbedtls_ccm_context sw_ccm;
    size_t length = 0u;
    uint32_t run;
    uint64_t start;
    uint32_t ticks;
    size_t index;

    for (index = 0u; index < pt_len; index++)
    {
        aead_len_pt[index] = (uint8_t)(index * 7u + 3u);
    }

    for (run = 0u; run < runs; run++)
    {
        start = aead_len_now();
        (void) aead_len_crypt(0, 0, key_id, vec, aead_len_pt, pt_len, aead_len_ct, pt_len + tag_len, &length);
        ticks = aead_len_ticks(start);
        best_enc = (ticks < best_enc) ? ticks : best_enc;

        start = aead_len_now();
        (void) aead_len_crypt(0, 1, key_id, vec, aead_len_ct, pt_len + tag_len, aead_len_out, pt_len, &length);
        ticks = aead_len_ticks(start);
        best_dec = (ticks < best_dec) ? ticks : best_dec;
    }

    mbedtls_gcm_init(&sw_gcm);
    mbedtls_ccm_init(&sw_ccm);
    (void) mbedtls_gcm_setkey(&sw_gcm, MBEDTLS_CIPHER_ID_AES, aead_len_key, 128u);
    (void) mbedtls_ccm_setkey(&sw_ccm, MBEDTLS_CIPHER_ID_AES, aead_len_key, 128u);

    for (run = 0u; run < runs; run++)
    {
        start = aead_len_now();

        if (aead_len_base_alg == PSA_ALG_CCM)
        {
            (void) mbedtls_ccm_encrypt_and_tag(&sw_ccm, pt_len, aead_len_nonce, nonce_len,
                                               aead_len_aad, aad_len, aead_len_pt,
                                               aead_len_sw, &aead_len_sw[pt_len], tag_len);
        }
        else
        {
            (void) mbedtls_gcm_crypt_and_tag(&sw_gcm, MBEDTLS_GCM_ENCRYPT, pt_len,
                                             aead_len_nonce, nonce_len,
                                             aead_len_aad, aad_len, aead_len_pt,
                                             aead_len_sw, tag_len, &aead_len_sw[pt_len]);
        }

        ticks = aead_len_ticks(start);
        best_sw = (ticks < best_sw) ? ticks : best_sw;
    }

    mbedtls_gcm_free(&sw_gcm);
    mbedtls_ccm_free(&sw_ccm);
    printf("    %5u B payload, %3u B AAD, %2u B nonce, %2u B tag: PSA encrypt %lu us, decrypt %lu us; software encrypt %lu us%s\n",
           (unsigned int) pt_len, (unsigned int) aad_len, (unsigned int) nonce_len, (unsigned int) tag_len,
           (unsigned long)(best_enc / ticks_per_us), (unsigned long)(best_dec / ticks_per_us),
           (unsigned long)(best_sw / ticks_per_us),
           (vec->hw == 0u) ? " (PSA falls back to software)" : "");
}

static int aead_len_run(psa_algorithm_t base_alg, const aead_len_vector_t *vectors, size_t count)
{
    psa_key_id_t key_id = PSA_KEY_ID_NULL;
    size_t vector;
    uint32_t offset;
    int result = 1;

    aead_len_base_alg = base_alg;

    for (vector = 0u; vector < sizeof(aead_len_aad); vector++)
    {
        aead_len_aad[vector] = (uint8_t)(vector * 5u + 9u);
    }

    if (import_aes_key(aead_len_key, sizeof(aead_len_key),
                       PSA_ALG_AEAD_WITH_AT_LEAST_THIS_LENGTH_TAG(base_alg, 4),
                       PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT, &key_id) != PSA_SUCCESS)
    {
        printf("[FAIL] %s one-shot length key import\n", aead_len_name());
        return 1;
    }

    SysTick->LOAD = 0x00ffffffu;
    SysTick->VAL = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;

    for (vector = 0u; vector < count; vector++)
    {
        for (offset = 0u; offset < 2u; offset++)
        {
            if (aead_len_check_case(&vectors[vector], key_id, offset, 0) != 0)
            {
                goto cleanup;
            }

#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)

            /* Calling the driver directly proves the hardware ran it, not the builtin fallback. */
            if (aead_len_check_case(&vectors[vector], key_id, offset, 1) != 0)
            {
                goto cleanup;
            }

#endif
        }

        aead_len_time_case(&vectors[vector], key_id);
    }

#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)
    printf("[PASS] AES-%s one-shot 1..16384 B payload, driver and PSA, aligned and odd addresses\n", aead_len_name());
#else
    printf("[PASS] AES-%s one-shot 1..16384 B payload via PSA, aligned and odd addresses\n", aead_len_name());
#endif
    result = 0;

cleanup:
    (void) psa_destroy_key(key_id);
    return result;
}

static int test_gcm_oneshot_lengths(void)
{
    return aead_len_run(PSA_ALG_GCM, gcm_len_vectors, sizeof(gcm_len_vectors) / sizeof(gcm_len_vectors[0]));
}

static uint32_t prng_seed_source(void)
{
    return ((CRPT->PRNG_CTL & CRPT_PRNG_CTL_SEEDSRC_Msk) != 0u) ? 1u : 0u;
}

static psa_status_t prng_timed_seed(uint32_t *microseconds)
{
    const uint32_t ticks_per_us = SystemCoreClock / 1000000u;
    psa_status_t status = nvt_crpt_acquire();
    uint64_t start;

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    start = aead_len_now();
    status = nvt_crpt_seed_prng();
    *microseconds = aead_len_ticks(start) / ticks_per_us;
    nvt_crpt_release();
    return status;
}

static psa_status_t prng_one_shot_gcm(void)
{
    static const uint8_t message[16] = { 0u };
    psa_key_id_t key_id = PSA_KEY_ID_NULL;
    uint8_t output[32];
    size_t output_length = 0u;
    psa_status_t status;

    if (import_aes_key(aead_len_key, sizeof(aead_len_key), PSA_ALG_GCM,
                       PSA_KEY_USAGE_ENCRYPT, &key_id) != PSA_SUCCESS)
    {
        return PSA_ERROR_GENERIC_ERROR;
    }

    status = psa_aead_encrypt(key_id, PSA_ALG_GCM, aead_len_nonce, 12u, NULL, 0u,
                              message, sizeof(message), output, sizeof(output), &output_length);
    (void) psa_destroy_key(key_id);
    return status;
}

/* Times the PRNG seeding, first from the TRNG and then, after each one-shot GCM (a CRPT reset), again. */
static int test_prng_seed_after_gcm(void)
{
    uint32_t first_us = 0u;
    uint32_t again_us = 0u;
    uint32_t after_gcm_us = 0u;
    uint32_t drbg_start_us = 0u;
    uint32_t fast_us = 0u;
    uint32_t fast_again_us = 0u;
    uint32_t src_seeded;
    uint32_t src_after_gcm;
    uint32_t src_fast;
    uint8_t random_bytes[4];
    size_t random_length = 0u;
    uint64_t start;
    psa_status_t status;

    SysTick->LOAD = 0x00ffffffu;
    SysTick->VAL = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;

    status = prng_timed_seed(&first_us);
    src_seeded = prng_seed_source();

    if (status == PSA_SUCCESS)
    {
        status = prng_timed_seed(&again_us);
    }

    if (status == PSA_SUCCESS)
    {
        status = prng_one_shot_gcm();
    }

    src_after_gcm = prng_seed_source();

    if (status == PSA_SUCCESS)
    {
        status = prng_timed_seed(&after_gcm_us);
    }

    if (status == PSA_SUCCESS)
    {
        const uint32_t ticks_per_us = SystemCoreClock / 1000000u;

        start = aead_len_now();
        status = nvt_crpt_get_random(random_bytes, sizeof(random_bytes), &random_length);
        drbg_start_us = aead_len_ticks(start) / ticks_per_us;
    }

    if (status == PSA_SUCCESS)
    {
        status = prng_one_shot_gcm();
    }

    if (status == PSA_SUCCESS)
    {
        status = prng_timed_seed(&fast_us);
    }

    src_fast = prng_seed_source();

    if (status == PSA_SUCCESS)
    {
        status = prng_timed_seed(&fast_again_us);
    }

    printf("    PRNG seeding: first call %lu us, repeated call %lu us; seed source bit %lu after seeding, %lu after a one-shot GCM\n",
           (unsigned long) first_us, (unsigned long) again_us, (unsigned long) src_seeded,
           (unsigned long) src_after_gcm);
    printf("    re-seeding after a one-shot GCM: %lu us; first DRBG use %lu us; re-seeding with the DRBG running: %lu us (seed source bit %lu), repeated call %lu us (status %ld)\n",
           (unsigned long) after_gcm_us, (unsigned long) drbg_start_us, (unsigned long) fast_us,
           (unsigned long) src_fast, (unsigned long) fast_again_us, (long) status);

    if ((status != PSA_SUCCESS) || (again_us > 1000u) || (fast_again_us > 1000u) || (fast_us > 1000u))
    {
        printf("[FAIL] PRNG seeding: expected a cheap re-seed from the DRBG and a cheap repeated call\n");
        return 1;
    }

    printf("[PASS] PRNG is re-seeded after a one-shot GCM discards the seed\n");
    return 0;
}

/* A finished operation must not leave the AES key or counter in the CRPT registers. */
static int test_aes_registers_cleared(void)
{
    static const uint8_t message[16] = { 0u };
    static const psa_algorithm_t algs[2] = { PSA_ALG_GCM, PSA_ALG_CCM };
    static const char *const names[2] = { "GCM", "CCM" };
    size_t index;

    for (index = 0u; index < 2u; index++)
    {
        psa_key_id_t key_id = PSA_KEY_ID_NULL;
        uint8_t output[32];
        size_t output_length = 0u;
        uint32_t residue = 0u;
        psa_status_t status;
        size_t word;

        if (import_aes_key(aead_len_key, sizeof(aead_len_key), algs[index],
                           PSA_KEY_USAGE_ENCRYPT, &key_id) != PSA_SUCCESS)
        {
            printf("[FAIL] %s register residue: key import\n", names[index]);
            return 1;
        }

        status = psa_aead_encrypt(key_id, algs[index], aead_len_nonce, 12u, NULL, 0u,
                                  message, sizeof(message), output, sizeof(output), &output_length);
        (void) psa_destroy_key(key_id);

        for (word = 0u; word < 8u; word++)
        {
            residue |= CRPT->AES_KEY[word];
        }

        for (word = 0u; word < 4u; word++)
        {
            residue |= CRPT->AES_IV[word];
        }

        if ((status != PSA_SUCCESS) || (residue != 0u))
        {
            printf("[FAIL] %s leaves the AES key or counter in the CRPT registers (status=%ld)\n",
                   names[index], (long) status);
            return 1;
        }
    }

    printf("[PASS] AES key and counter registers are cleared after GCM and CCM\n");
    return 0;
}

static int test_ccm_oneshot_lengths(void)
{
    return aead_len_run(PSA_ALG_CCM, ccm_len_vectors, sizeof(ccm_len_vectors) / sizeof(ccm_len_vectors[0]));
}

int run_aead_tests(void)
{
#if defined(MBEDTLS_PSA_NVT_TEST_HOOKS)

    if (test_aead_primitives() != 0 || test_review_boundaries() != 0 ||
            test_gcm_direct_boundaries() != 0)
    {
        return 1;
    }

#endif

    if (test_ccm_known_answer() != 0 ||
            test_ccm_multipart() != 0 ||
            test_gcm_known_answer() != 0 ||
            test_gcm_multipart() != 0 ||
            test_ccm_empty_aad_known_answer() != 0 ||
            test_expanded_multipart() != 0 ||
            test_gcm_oneshot_lengths() != 0 ||
            test_prng_seed_after_gcm() != 0 ||
            test_aes_registers_cleared() != 0 ||
            test_ccm_oneshot_lengths() != 0)
    {
        return 1;
    }

    return 0;
}