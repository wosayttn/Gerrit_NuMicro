/**************************************************************************//**
 * @file     nvt_psa_gcm.c
 * @version  V1.00
 * @brief    NVT AES-GCM helper source file
 * @details  GCM primitives and PSA operation helpers for the NVT AEAD driver.
 *           Implements the NIST SP 800-38D GCM construction using the M2354
 *           CRPT AES-GCM engine and the shared NVT AES helper for block
 *           operations. The implementation uses Shoup's method with 4-bit
 *           tables as described in the cited MGV proposal.
 *
 * @copyright SPDX-License-Identifier: Apache-2.0 OR GPL-2.0-or-later
 * @copyright Copyright The Mbed TLS Contributors
 * @copyright Copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

/*
 * Licensed under the Apache License, Version 2.0 (the "License"); you may
 * not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * This file is part of mbed TLS (https://tls.mbed.org).
 */

/*
 * http://csrc.nist.gov/publications/nistpubs/800-38D/SP-800-38D.pdf
 *
 * See also:
 * [MGV] http://csrc.nist.gov/groups/ST/toolkit/BCM/documents/proposedmodes/gcm/gcm-revised-spec.pdf
 *
 * We use the algorithm described as Shoup's method with 4-bit tables in
 * [MGV] 4.1, pp. 12-13, to enhance speed without using too much memory.
 */

#include "tf_psa_crypto_common.h"
#include "nvt_psa_gcm.h"
#include <string.h>
#include <psa/crypto.h>
#include "mbedtls/private/gcm.h"
#include "mbedtls/private/error_common.h"
#include "mbedtls/platform.h"
#include "mbedtls/platform_util.h"
#include "psa_crypto_core.h"
#include "mbedtls/constant_time.h"
#include "nvt_crpt.h"
#include "nvt_psa_aes.h"
#include "NuMicro.h"


/// @cond HIDDEN_SYMBOLS
#define START       CRPT_AES_CTL_START_Msk
#define DMAEN       CRPT_AES_CTL_DMAEN_Msk
#define DMALAST     CRPT_AES_CTL_DMALAST_Msk
#define DMACC       CRPT_AES_CTL_DMACSCAD_Msk
#define FBIN        CRPT_AES_CTL_FBIN_Msk
#define FBOUT       CRPT_AES_CTL_FBOUT_Msk

#define GCM_MODE    (AES_MODE_GCM << CRPT_AES_CTL_OPMODE_Pos)
#define GHASH_MODE  (AES_MODE_GHASH << CRPT_AES_CTL_OPMODE_Pos)
#define CTR_MODE    (AES_MODE_CTR << CRPT_AES_CTL_OPMODE_Pos)
/// @endcond HIDDEN_SYMBOLS

static psa_algorithm_t nvt_psa_gcm_base_algorithm(psa_algorithm_t algorithm)
{
    const psa_algorithm_t tag_flags =
        PSA_ALG_AEAD_TAG_LENGTH_MASK | PSA_ALG_AEAD_AT_LEAST_THIS_LENGTH_FLAG;

    return (psa_algorithm_t)(algorithm & (~tag_flags));
}

static void nvt_psa_gcm_store_be64(uint8_t *output, uint64_t value)
{
    uint32_t index;

    for (index = 0U; index < 8U; index++)
    {
        uint32_t shift = 56U - (index * 8U);

        output[index] = (uint8_t)((value >> shift) & UINT64_C(0xFF));
    }
}


/*
NOTE: pbuf must be word alignment

    GCM input format must be block alignment. The block size is 16 bytes.
    {IV}{IV nbits}{A}{P/C}


*/

static int nvt_gcm_packed_fits(size_t iv_len, size_t aad_len,
                               size_t payload_len, size_t capacity)
{
    size_t required = 0u;
    size_t aligned;

    if ((iv_len > capacity) || (aad_len > capacity) ||
            (payload_len > capacity) || (capacity > (SIZE_MAX - 16u)))
    {
        return 0;
    }

    if (iv_len != 0u)
    {
        aligned = (iv_len + 15u) & ~(size_t) 15u;
        required = aligned + ((iv_len == 12u) ? 0u : 16u);
    }

    aligned = (aad_len + 15u) & ~(size_t) 15u;

    if ((required > capacity) || (aligned > (capacity - required)))
    {
        return 0;
    }

    required += aligned;
    aligned = (payload_len + 15u) & ~(size_t) 15u;
    return aligned <= (capacity - required);
}

static int nvt_gcm_one_shot(size_t iv_len, size_t aad_len, size_t payload_len)
{
    size_t available = MAX_GCM_BUF - 16u;

    if (iv_len > available)
    {
        return 0;
    }

    available -= iv_len;

    if (aad_len > available)
    {
        return 0;
    }

    return payload_len <= (available - aad_len);
}

static int nvt_gcm_legacy_supported(size_t iv_len, size_t aad_len,
                                    size_t payload_len, size_t capacity)
{
#if SIZE_MAX > UINT32_MAX

    if ((iv_len > UINT32_MAX) || (aad_len > UINT32_MAX) ||
            (payload_len > UINT32_MAX))
    {
        return 0;
    }

#endif

    if (nvt_gcm_one_shot(iv_len, aad_len, payload_len))
    {
        return nvt_gcm_packed_fits(iv_len, aad_len, payload_len, capacity);
    }

    return (payload_len != 0u) &&
           nvt_gcm_packed_fits(iv_len, aad_len, 0u, capacity) &&
           nvt_gcm_packed_fits(0u, aad_len, 0u, capacity);
}

static int AES_GCMPacker(const uint8_t *iv, size_t iv_len, const uint8_t *A, size_t A_len, const uint8_t *P, size_t P_len, uint8_t *pbuf, size_t capacity, uint32_t *psize)
{
    uint32_t i;
    uint32_t u32Offset = 0;

    if (!nvt_gcm_packed_fits(iv_len, A_len, P_len, capacity))
    {
        return MBEDTLS_ERR_GCM_BAD_INPUT;
    }

    /* IV Section:

       if bitlen(IV) == 96
         IV section = IV || 31'bit 0 || 1

       if bitlen(IV) != 96
         IV section = 128'align(IV) || 64'bit 0 || 64'bitlen(IV)
    */
    if (iv_len > 0U)
    {
        uint32_t iv_len_aligned;

        iv_len_aligned = iv_len;

        if (iv_len & 0xFU)
        {
            iv_len_aligned = ((iv_len + 16U) >> 4) << 4;
        }

        /* fill iv to output */
        for (i = 0; i < iv_len_aligned; i++)
        {
            if (i < iv_len)
            {
                pbuf[i] = iv[i];
            }
            else
            {
                pbuf[i] = 0; // padding zero
            }
        }

        /* fill iv len to output */
        if (iv_len == 12U)
        {
            pbuf[15] = 1;
            u32Offset += 16U;
        }
        else
        {
            uint8_t *pu8;

            /* Padding zero. 64'bit 0 */
            (void) memset(&pbuf[iv_len_aligned], 0, 8);

            /* 64'bitlen(IV) */
            pu8 = &pbuf[iv_len_aligned + 8U];
            nvt_psa_gcm_store_be64(pu8, (uint64_t) iv_len * 8U);
            u32Offset += iv_len_aligned + 16U;
        }
    }


    /* A Section = 128'align(A) */
    if (A_len > 0U)
    {
        uint32_t A_len_aligned;

        A_len_aligned = A_len;

        if (A_len & 0xFU)
        {
            A_len_aligned = ((A_len + 16U) >> 4) << 4;
        }

        for (i = 0; i < A_len_aligned; i++)
        {
            if (i < A_len)
            {
                pbuf[u32Offset + i] = A[i];
            }
            else
            {
                pbuf[u32Offset + i] = 0; // padding zero
            }
        }

        u32Offset += A_len_aligned;
    }

    /* P/C Section = 128'align(P/C) */
    if (P_len > 0U)
    {
        uint32_t P_len_aligned;

        P_len_aligned = P_len;

        if (P_len & 0xFU)
        {
            P_len_aligned = ((P_len + 16U) >> 4) << 4;
        }

        for (i = 0; i < P_len_aligned; i++)
        {
            if (i < P_len)
            {
                pbuf[u32Offset + i] = P[i];
            }
            else
            {
                pbuf[u32Offset + i] = 0; // padding zero
            }
        }

        u32Offset += P_len_aligned;
    }

    *psize = u32Offset;
    return 0;
}


static int32_t AES_Run(uint32_t u32Option)
{
    int32_t timeout = 0x1000000;

    CRPT->AES_CTL = u32Option | START;

    /* Waiting for AES calculation */
    while ((CRPT->INTSTS & CRPT_INTSTS_AESIF_Msk) == 0U)
    {
        if (timeout-- < 0)
        {
            return -1;
        }
    }

    CRPT->INTSTS = CRPT_INTSTS_AESIF_Msk;

    return 0;
}


/*
    AES_GCMTag is only used by AES_GCMEnc to calculate tag.
*/
static int32_t _GCMTag(nvt_psa_gcm_operation_t *ctx, const uint8_t *iv, uint32_t ivlen, const uint8_t *A, uint32_t alen, const uint8_t *P, uint32_t plen, uint8_t *tagbuf)
{
    int32_t ret;
    uint32_t i;
    uint32_t len;
    __ALIGNED(4) uint8_t inputblock[(MAX_GCM_BUF * 2U) + 128U] = {0}; /* alen + ivlen + ivlen must < 128 */
    uint32_t ghashbuf[16 / 4] = {0};
    uint32_t u32OptBasic;
    uint32_t u32OptKeySize;
    __ALIGNED(4) uint8_t tag[16] = {0};

    /* Prepare key size option */
    i = ctx->keySize >> 3U;
    u32OptKeySize = (((i >> 2U) << 1U) | (i & 1U)) << CRPT_AES_CTL_KEYSZ_Pos;

    /* Basic options for AES */
    u32OptBasic = CRPT_AES_CTL_ENCRPT_Msk | CRPT_AES_CTL_INSWAP_Msk | CRPT_AES_CTL_OUTSWAP_Msk | u32OptKeySize;

    /* Set byte count of IV */
    CRPT->AES_GCM_IVCNT[0] = ivlen;
    CRPT->AES_GCM_IVCNT[1] = 0;
    /* Set bytes count of A */
    CRPT->AES_GCM_ACNT[0] = alen;
    CRPT->AES_GCM_ACNT[1] = 0;
    /* Set bytes count of P */
    CRPT->AES_GCM_PCNT[0] = plen;
    CRPT->AES_GCM_PCNT[1] = 0;


    // GHASH(128'align(A) || 128'align(C) || 64'bitlen(A) || 64'bitlen(C))
    // GHASH Calculation
    if (nvt_gcm_one_shot(ivlen, alen, plen))
    {
        /* Just one shot if plen < maximum block size */

        ret = AES_GCMPacker(0, 0, A, alen, P, plen, inputblock,
                            sizeof(inputblock) - 16u, &len);

        if (ret != 0)
        {
            return ret;
        }

        /* append 64'bitlen(A) || 64'bitlen(C) */
        nvt_psa_gcm_store_be64(&inputblock[len], (uint64_t) alen * 8U);
        nvt_psa_gcm_store_be64(&inputblock[len + 8u], (uint64_t) plen * 8U);

        /* adding the length of 64'bitlen(A) and 64'bitlen(C) */
        len += 16U;

        CRPT->AES_SADDR = (uint32_t)&inputblock[0];
        CRPT->AES_DADDR = (uint32_t)&ghashbuf[0];
        CRPT->AES_CNT = len;


        ret = AES_Run(u32OptBasic | GHASH_MODE | DMAEN | DMALAST);

        if (ret != 0)
        {
            return ret;
        }

    }
    else
    {
        uint32_t plen_cur;
        uint32_t input_offset;
        uint8_t *pout;

        /* Calculate GHASH block by block, DMA casecade mode */

        /* feedback buffer is necessary for casecade mode */
        CRPT->AES_FBADDR = (uint32_t)ctx->fb_buf;
        (void) memset(ctx->fb_buf, 0, sizeof(ctx->fb_buf));

        /* inital DMA for GHASH casecade */
        if (alen)
        {
            /* Prepare the blocked buffer for GCM */
            ret = AES_GCMPacker(0, 0, A, alen, 0, 0, ctx->gcm_buf,
                                sizeof(ctx->gcm_buf), &len);

            if (ret != 0)
            {
                return ret;
            }

            CRPT->AES_SADDR = (uint32_t)ctx->gcm_buf;
            CRPT->AES_DADDR = (uint32_t)&ghashbuf[0];
            CRPT->AES_CNT = len;

            ret = AES_Run(u32OptBasic | GHASH_MODE | FBOUT | DMAEN);

            if (ret != 0)
            {
                return ret;
            }
        }

        /* Caculate GHASH block by block */
        input_offset = 0u;
        pout = (uint8_t *)&ghashbuf[0];
        plen_cur = plen;
        len = GCM_PBLOCK_SIZE;

        while (plen_cur)
        {

            len = plen_cur;

            if (len > GCM_PBLOCK_SIZE)
            {
                len = GCM_PBLOCK_SIZE;
            }

            plen_cur -= len;

            if (plen_cur)
            {
                /* Sill has data for next block, it means current block size is full size */

                /* len should be alway 16 bytes alignment in here */
                /* The engine ignores SADDR bits 1:0, so stage the caller's data in the aligned buffer. */
                (void) memcpy(ctx->gcm_buf, &P[input_offset], len);
                CRPT->AES_SADDR = (uint32_t)ctx->gcm_buf;
                CRPT->AES_DADDR = (uint32_t)pout;
                CRPT->AES_CNT = len;

                ret = AES_Run(u32OptBasic | GHASH_MODE | FBIN | FBOUT | DMAEN | DMACC);

                if (ret != 0)
                {
                    return ret;
                }

            }
            else
            {
                /* Next block data size is 0, it means current block size is not full size and this is last block */

                /* copy last C data to inputblock for zero padding */
                (void) memcpy(inputblock, &P[input_offset], len);

                /* 16 bytes alignment check */
                if (len & 0xfU)
                {
                    /* zero padding */
                    (void) memset(&inputblock[len], 0, 16U - (len & 0xfU));

                    /* len must be 16 bytes alignment */
                    len = ((len + 16U) >> 4U) << 4U;
                }

                /* append 64'bitlen(A) || 64'bitlen(C) */
                nvt_psa_gcm_store_be64(&inputblock[len], (uint64_t) alen * 8U);
                nvt_psa_gcm_store_be64(&inputblock[len + 8u], (uint64_t) plen * 8U);

                /* adding the length of 64'bitlen(A) and 64'bitlen(C) */
                len += 16U;

                CRPT->AES_SADDR = (uint32_t)&inputblock[0];
                CRPT->AES_DADDR = (uint32_t)pout;
                CRPT->AES_CNT = len;

                ret = AES_Run(u32OptBasic | GHASH_MODE | FBIN | FBOUT | DMAEN | DMACC | DMALAST);

                if (ret != 0)
                {
                    return ret;
                }


            }

            input_offset += len;
        }
    }

    // CTR(IV, GHASH(128'align(A) || 128'align(C) || 64'bitlen(A) || 64'bitlen(C)))
    // CTR calculation

    /* Prepare IV */
    if (ivlen != 12U)
    {
        uint32_t u32ivbuf[4] = {0};
        uint8_t *piv;

        // IV = GHASH(128'align(IV) || 64'bitlen(0) || 64'bitlen(IV))

        piv = (uint8_t *)&u32ivbuf[0];
        ret = AES_GCMPacker(iv, ivlen, 0, 0, 0, 0, ctx->gcm_buf,
                            sizeof(ctx->gcm_buf), &len);

        if (ret != 0)
        {
            return ret;
        }

        CRPT->AES_SADDR = (uint32_t)ctx->gcm_buf;
        CRPT->AES_DADDR = (uint32_t)piv;
        CRPT->AES_CNT = len;

        ret = AES_Run(u32OptBasic | GHASH_MODE | DMAEN | DMALAST);

        if (ret != 0)
        {
            return ret;
        }

        /* SET CTR IV */
        for (i = 0U; i < 4U; i++)
        {
            CRPT->AES_IV[i] = ((uint32_t) piv[i * 4U] << 24U) |
                              ((uint32_t) piv[(i * 4U) + 1U] << 16U) |
                              ((uint32_t) piv[(i * 4U) + 2U] << 8U) |
                              (uint32_t) piv[(i * 4U) + 3U];
        }
    }
    else
    {
        // IV = 128'align(IV) || 31'bitlen(0) || 1

        /* SET CTR IV */
        for (i = 0U; i < 3U; i++)
        {
            CRPT->AES_IV[i] = ((uint32_t) iv[i * 4U] << 24U) |
                              ((uint32_t) iv[(i * 4U) + 1U] << 16U) |
                              ((uint32_t) iv[(i * 4U) + 2U] << 8U) |
                              (uint32_t) iv[(i * 4U) + 3U];
        }

        CRPT->AES_IV[3U] = 0x00000001U;
    }

    CRPT->AES_SADDR = (uint32_t)&ghashbuf[0];
    CRPT->AES_DADDR = (uint32_t)tag;
    CRPT->AES_CNT = 16;

    ret = AES_Run(u32OptBasic | CTR_MODE | DMAEN | DMALAST);

    if (ret != 0)
    {
        return ret;
    }

    (void) memcpy(tagbuf, tag, 16);

    return ret;
}


static int32_t _GCM(nvt_psa_gcm_operation_t *ctx, const uint8_t *iv, size_t ivlen, const uint8_t *A, size_t alen, const uint8_t *P, size_t plen, uint8_t *buf, uint8_t *tag, uint32_t tag_len)
{
    int32_t ret;
    int32_t i;
    uint32_t u32OptBasic;
    size_t plen_aligned;
    uint32_t size;
    uint32_t key[8];

    for (i = 0; i < 8; i++)
    {
        key[i] = CRPT->AES_KEY[i];
    }

    SYS->IPRST0 = SYS_IPRST0_CRPTRST_Msk;
    SYS->IPRST0 = 0;

    for (i = 0; i < 8; i++)
    {
        CRPT->AES_KEY[i] = key[i];
    }

    mbedtls_platform_zeroize(key, sizeof(key));

    u32OptBasic = ctx->basicOpt;

    /* Set byte count of IV */
    CRPT->AES_GCM_IVCNT[0] = ivlen & 0xFFFFFFFFUL;
    CRPT->AES_GCM_IVCNT[1] = (uint64_t)ivlen >> 32;

    /* Set bytes count of A */
    CRPT->AES_GCM_ACNT[0] = alen & 0xFFFFFFFFUL;
    CRPT->AES_GCM_ACNT[1] = (uint64_t)alen >> 32;

    /* Set bytes count of P */
    CRPT->AES_GCM_PCNT[0] = plen & 0xFFFFFFFFUL;
    CRPT->AES_GCM_PCNT[1] = (uint64_t)plen >> 32;

    plen_aligned = (plen & 0xFU) ? (((plen + 16U) / 16U) * 16U) : plen;

    if (nvt_gcm_one_shot(ivlen, alen, plen))
    {
        /* Just one shot */

        /* Prepare the blocked buffer for GCM */
        ret = AES_GCMPacker(iv, ivlen, A, alen, P, plen, ctx->gcm_buf,
                            sizeof(ctx->gcm_buf), &size);

        if (ret != 0)
        {
            return ret;
        }

        CRPT->AES_SADDR = (uint32_t)ctx->gcm_buf;
        CRPT->AES_DADDR = (uint32_t)ctx->out_buf;
        CRPT->AES_CNT = size;

        ret = AES_Run(u32OptBasic | GCM_MODE | DMAEN | DMALAST);

        if (ret != 0)
        {
            return ret;
        }

        (void) memcpy(buf, ctx->out_buf, plen);
        (void) memcpy(tag, &ctx->out_buf[plen_aligned], tag_len);

    }
    else
    {
        size_t plen_cur;
        size_t len_aligned = 0u;
        size_t input_offset;
        size_t output_offset;

        /* Process P block by block, DMA casecade mode */

        /* inital DMA for AES-GCM casecade */

        /* Prepare the blocked buffer for GCM */
        ret = AES_GCMPacker(iv, ivlen, A, alen, 0, 0, ctx->gcm_buf,
                            sizeof(ctx->gcm_buf), &size);

        if (ret != 0)
        {
            return ret;
        }

        CRPT->AES_SADDR = (uint32_t)ctx->gcm_buf;
        CRPT->AES_DADDR = (uint32_t)ctx->out_buf;
        CRPT->AES_CNT = size;

        /* feedback buffer is necessary for casecade mode */
        CRPT->AES_FBADDR = (uint32_t)ctx->fb_buf;

        ret = AES_Run(u32OptBasic | GCM_MODE | FBOUT | DMAEN);

        if (ret != 0)
        {
            return ret;
        }

        /* Start to encrypt P data */
        plen_cur = plen;
        input_offset = 0u;
        output_offset = 0u;

        while (plen_cur)
        {
            size_t len = plen_cur;

            if (len > GCM_PBLOCK_SIZE)
            {
                len = GCM_PBLOCK_SIZE;
            }

            plen_cur -= len;

            /* Prepare the blocked buffer for GCM */
            (void) memcpy(ctx->gcm_buf, &P[input_offset], len);

            /* padding 0 if necessary */
            if (len & 0xfU)
            {
                (void) memset(&ctx->gcm_buf[len], 0, 16U - (len & 0xfU));
                len_aligned = ((len + 16U) >> 4) << 4;
            }
            else
            {
                len_aligned = len;
            }

            CRPT->AES_SADDR = (uint32_t)ctx->gcm_buf;
            CRPT->AES_DADDR = (uint32_t)ctx->out_buf;
            CRPT->AES_CNT = len_aligned;


            if (plen_cur)
            {
                /* casecade n */
                ret = AES_Run(u32OptBasic | GCM_MODE | FBIN | FBOUT | DMAEN | DMACC);
            }
            else
            {
                /* last casecade */
                ret = AES_Run(u32OptBasic | GCM_MODE | FBIN | FBOUT | DMAEN | DMACC | DMALAST);
            }

            if (ret < 0)
            {
                return ret;
            }

            (void) memcpy(&buf[output_offset], ctx->out_buf, len);

            input_offset += len;
            output_offset += len;
        }

        (void) memcpy(tag, &ctx->out_buf[len_aligned], tag_len);
    }

    if (ctx->mode)
    {
        /* Need to calculate Tag when plen % 16 == 1 or 15 */
        if (((plen & 0xfU) == 1U) || ((plen & 0xfU) == 15U))
        {
            uint8_t full_tag[16];
            ret = _GCMTag(ctx, iv, ivlen, A, alen, buf, plen, full_tag);

            if (ret != 0)
            {
                mbedtls_platform_zeroize(full_tag, sizeof(full_tag));
                return ret;
            }

            (void) memcpy(tag, full_tag, tag_len);
            mbedtls_platform_zeroize(full_tag, sizeof(full_tag));
        }
    }

    return 0;
}


/**
 * @brief Initialize a GCM operation context and reset the CRPT peripheral.
 * @param ctx  Context to initialize.
 */
void nvt_psa_gcm_init(nvt_psa_gcm_operation_t *ctx)
{
    mbedtls_platform_zeroize(ctx, sizeof(nvt_psa_gcm_operation_t));

    /* Reset Crypto */
    SYS->IPRST0 |= SYS_IPRST0_CRPTRST_Msk;
    SYS->IPRST0 ^= SYS_IPRST0_CRPTRST_Msk;

}

/**
 * @brief Load an AES key into the GCM context and hardware key registers.
 * @param ctx      GCM operation context.
 * @param cipher   Cipher identifier supplied by the caller.
 * @param key      Raw AES key bytes.
 * @param keybits  Key size in bits (128, 192, or 256).
 * @return Zero on success, otherwise an Mbed TLS GCM error code.
 */
int nvt_psa_gcm_setkey(nvt_psa_gcm_operation_t *ctx,
                       mbedtls_cipher_id_t cipher,
                       const unsigned char *key,
                       unsigned int keybits)
{

    uint32_t i;
    uint32_t klen;
    uint32_t keySizeOpt;

    if ((cipher != MBEDTLS_CIPHER_ID_AES) ||
            !((keybits == 128U) || (keybits == 192U) || (keybits == 256U)))
    {
        return MBEDTLS_ERR_GCM_BAD_INPUT;
    }

    klen = keybits / 8U;
    ctx->keySize = klen;

    nvt_crpt_note_secrets(NVT_CRPT_SECRET_AES);

    for (i = 0U; i < (klen / 4U); i++)
    {
        uint32_t offset = i * 4U;

        CRPT->AES_KEY[i] = ((uint32_t) key[offset] << 24U) |
                           ((uint32_t) key[offset + 1U] << 16U) |
                           ((uint32_t) key[offset + 2U] << 8U) |
                           (uint32_t) key[offset + 3U];
    }

    /* Prepare key size option */
    i = klen >> 3U;
    keySizeOpt = (((i >> 2U) << 1U) | (i & 1U)) << CRPT_AES_CTL_KEYSZ_Pos;

    /* Basic options for AES */
    ctx->basicOpt = CRPT_AES_CTL_INSWAP_Msk |
                    CRPT_AES_CTL_OUTSWAP_Msk |
                    CRPT_AES_CTL_DMAEN_Msk |
                    GCM_MODE |
                    keySizeOpt;

    return (0);
}

/**
 * @brief Start GCM processing with the supplied nonce.
 * @param ctx     GCM context with key configured.
 * @param mode    GCM encrypt or decrypt mode.
 * @param iv      Nonce bytes.
 * @param iv_len  Nonce length in bytes.
 * @return Zero on success, otherwise an Mbed TLS GCM error code.
 */
int nvt_psa_gcm_starts(nvt_psa_gcm_operation_t *ctx,
                       int mode,
                       const unsigned char *iv,
                       size_t iv_len)
{


    uint32_t size;

    /* Polling on INTSTS below; do not enable the AES IRQ, or the shared
     * CRPT_IRQHandler (which only clears the SHA flag) re-triggers forever. */

    if (mode == MBEDTLS_GCM_ENCRYPT)
    {
        ctx->basicOpt |= CRPT_AES_CTL_ENCRPT_Msk;
    }

    /* Set byte count of IV */
    CRPT->AES_GCM_IVCNT[0] = (uint32_t) iv_len;
    CRPT->AES_GCM_IVCNT[1] = 0U;

    if (AES_GCMPacker(iv, iv_len, 0, 0, 0, 0, ctx->gcm_buf,
                      sizeof(ctx->gcm_buf), &size) != 0)
    {
        return MBEDTLS_ERR_GCM_BAD_INPUT;
    }

    ctx->gcm_buf_bytes = size;

    return (0);
}


/**
 * @brief Encrypt or decrypt one GCM message and calculate its tag.
 * @param ctx      GCM context with key configured.
 * @param mode     GCM encrypt or decrypt mode.
 * @param length   Payload length in bytes.
 * @param iv       Nonce bytes.
 * @param iv_len   Nonce length in bytes.
 * @param add      Additional authenticated data.
 * @param add_len  AAD length in bytes.
 * @param input    Input plaintext or ciphertext.
 * @param output   Output ciphertext or plaintext.
 * @param tag_len  Authentication-tag length in bytes.
 * @param tag      Output buffer for the calculated tag.
 * @return Zero on success, otherwise an Mbed TLS GCM error code.
 */
int nvt_psa_gcm_crypt_and_tag(nvt_psa_gcm_operation_t *ctx,
                              int mode,
                              size_t length,
                              const unsigned char *iv,
                              size_t iv_len,
                              const unsigned char *add,
                              size_t add_len,
                              const unsigned char *input,
                              unsigned char *output,
                              size_t tag_len,
                              unsigned char *tag)
{
    int ret;

    ctx->mode = mode;

    if (mode)
    {
        ctx->basicOpt |= CRPT_AES_CTL_ENCRPT_Msk;
    }
    else
    {
        ctx->basicOpt &= ~CRPT_AES_CTL_ENCRPT_Msk;
    }


    ret = _GCM(ctx, iv, iv_len, add, add_len, input, length, output, tag, tag_len);

    return (ret);
}

/**
 * @brief Authenticate and decrypt one GCM message.
 * @param ctx      GCM context with key configured.
 * @param length   Ciphertext payload length in bytes.
 * @param iv       Nonce bytes.
 * @param iv_len   Nonce length in bytes.
 * @param add      Additional authenticated data.
 * @param add_len  AAD length in bytes.
 * @param tag      Authentication tag to verify.
 * @param tag_len  Tag length in bytes.
 * @param input    Ciphertext input.
 * @param output   Plaintext output buffer.
 * @return Zero on success, otherwise an Mbed TLS GCM error code.
 */
static int nvt_psa_gcm_auth_decrypt(nvt_psa_gcm_operation_t *ctx,
                                    size_t length,
                                    const unsigned char *iv,
                                    size_t iv_len,
                                    const unsigned char *add,
                                    size_t add_len,
                                    const unsigned char *tag,
                                    size_t tag_len,
                                    const unsigned char *input,
                                    unsigned char *output)
{
    int ret;
    unsigned char check_tag[16];
    size_t i;
    int diff;

    ret = nvt_psa_gcm_crypt_and_tag(ctx, MBEDTLS_GCM_DECRYPT, length,
                                    iv, iv_len, add, add_len,
                                    input, output, tag_len, check_tag);

    if (ret != 0)
    {
        return (ret);
    }

    /* Check tag in "constant-time" */
    diff = 0;
    i = 0U;

    for (; i < tag_len; i++)
    {
        diff |= tag[i] ^ check_tag[i];
    }

    if (diff != 0)
    {
        mbedtls_platform_zeroize(output, length);
        return (MBEDTLS_ERR_GCM_AUTH_FAILED);
    }

    return (0);
}



/* ===== PSA Wrapper Layer Functions ===== */
/// @cond HIDDEN_SYMBOLS
#define NVT_GCM_MAX_AAD_BYTES UINT64_C(0x1fffffffffffffff)
#define NVT_GCM_MAX_DATA_BYTES UINT64_C(0xfffffffe0)
/// @endcond HIDDEN_SYMBOLS

static psa_status_t nvt_psa_gcm_fail(nvt_aead_operation_t *operation,
                                     psa_status_t status)
{
    if (operation != NULL)
    {
        mbedtls_platform_zeroize(operation, sizeof(*operation));
    }

    return status;
}

static void nvt_psa_gcm_store_length(uint8_t output[8], uint64_t length)
{
    uint64_t bits = (uint64_t) length * 8u;
    size_t index;

    for (index = 0u; index < 8u; index++)
    {
        output[7u - index] = (uint8_t) bits;
        bits >>= 8;
    }
}

static void nvt_psa_gcm_increment(uint8_t counter[16])
{
    size_t index;

    for (index = 16u; index > 12u; index--)
    {
        counter[index - 1u]++;

        if (counter[index - 1u] != 0u)
        {
            break;
        }
    }
}

static psa_status_t nvt_psa_gcm_hash(nvt_aead_operation_t *operation)
{
    psa_status_t status;
    size_t index;

    for (index = 0u; index < 16u; index++)
    {
        operation->stream.block[index] ^= operation->stream.auth[index];
    }

    status = nvt_psa_aes_ghash_block(operation->key, operation->key_bits,
                                     operation->stream.block,
                                     operation->stream.auth);
    mbedtls_platform_zeroize(operation->stream.block, 16u);
    operation->stream.used = 0u;
    return status;
}

static psa_status_t nvt_psa_gcm_hash_blocks(nvt_aead_operation_t *operation,
                                            const uint8_t *input,
                                            size_t input_offset,
                                            size_t length)
{
    uint8_t blocks[NVT_PSA_AES_BLOCK_BATCH_SIZE];
    psa_status_t status;
    size_t index;

    for (index = 0u; index < length; index++)
    {
        blocks[index] = input[input_offset + index];
    }

    for (index = 0u; index < 16u; index++)
    {
        blocks[index] ^= operation->stream.auth[index];
    }

    status = nvt_psa_aes_ghash_blocks(operation->key, operation->key_bits,
                                      blocks, length, operation->stream.auth);
    mbedtls_platform_zeroize(blocks, sizeof(blocks));
    return status;
}

static psa_status_t nvt_psa_gcm_update_blocks(nvt_aead_operation_t *operation,
                                              const uint8_t *input,
                                              uint8_t *output,
                                              size_t length)
{
    uint8_t counters[NVT_PSA_AES_BLOCK_BATCH_SIZE] = { 0 };
    uint8_t keystream[NVT_PSA_AES_BLOCK_BATCH_SIZE];
    psa_status_t status;
    size_t offset;

    for (offset = 0u; offset < length; offset += 16u)
    {
        (void) memcpy(&counters[offset], operation->stream.counter, 16u);
        nvt_psa_gcm_increment(operation->stream.counter);
    }

    status = nvt_psa_aes_encrypt_blocks(operation->key, operation->key_bits,
                                        counters, keystream, length);

    if (status == PSA_SUCCESS)
    {
        size_t index;

        for (index = 0u; index < length; index++)
        {
            counters[index] = input[index] ^ keystream[index];
        }

        status = nvt_psa_gcm_hash_blocks(operation,
                                         ((operation->is_encrypt != 0u) ? counters : input), 0u, length);

        if (status == PSA_SUCCESS)
        {
            (void) memcpy(output, counters, length);
        }
    }

    mbedtls_platform_zeroize(counters, sizeof(counters));
    mbedtls_platform_zeroize(keystream, sizeof(keystream));
    return status;
}

static psa_status_t nvt_psa_gcm_hash_input(nvt_aead_operation_t *operation,
                                           const uint8_t *input,
                                           size_t input_length)
{
    psa_status_t status;
    size_t amount;
    size_t input_offset = 0u;
    size_t remaining = input_length;
    size_t index;

    while (remaining != 0u)
    {
        if ((operation->stream.used == 0u) && (remaining >= 32u))
        {
            amount = remaining - (remaining % 16u);

            if (amount > NVT_PSA_AES_BLOCK_BATCH_SIZE)
            {
                amount = NVT_PSA_AES_BLOCK_BATCH_SIZE;
            }

            status = nvt_psa_gcm_hash_blocks(operation, input, input_offset, amount);

            if (status != PSA_SUCCESS)
            {
                return status;
            }

            input_offset += amount;
            remaining -= amount;
            continue;
        }

        amount = 16u - operation->stream.used;

        if (amount > remaining)
        {
            amount = remaining;
        }

        for (index = 0u; index < amount; index++)
        {
            operation->stream.block[operation->stream.used + index] = input[input_offset + index];
        }

        operation->stream.used += amount;
        input_offset += amount;
        remaining -= amount;

        if (operation->stream.used == 16u)
        {
            status = nvt_psa_gcm_hash(operation);

            if (status != PSA_SUCCESS)
            {
                return status;
            }
        }
    }

    return PSA_SUCCESS;
}

static psa_status_t nvt_psa_gcm_end_aad(nvt_aead_operation_t *operation)
{
    psa_status_t status = PSA_SUCCESS;

    if (operation->stream.aad_finished == 0u)
    {
        if (operation->stream.used != 0u)
        {
            status = nvt_psa_gcm_hash(operation);
        }

        operation->stream.aad_finished = 1u;
    }

    return status;
}

static psa_status_t nvt_psa_gcm_final_tag(nvt_aead_operation_t *operation,
                                          uint8_t tag[16])
{
    psa_status_t status;

    if ((operation->multipart_lengths_set != 0u) &&
            ((operation->multipart_aad_length != operation->multipart_aad_expected) ||
             (operation->multipart_data_length != operation->multipart_data_expected)))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return status;
    }

    status = nvt_psa_gcm_end_aad(operation);

    if ((status == PSA_SUCCESS) && (operation->stream.used != 0u))
    {
        status = nvt_psa_gcm_hash(operation);
    }

    if (status == PSA_SUCCESS)
    {
        nvt_psa_gcm_store_length(operation->stream.block,
                                 operation->multipart_aad_length);
        nvt_psa_gcm_store_length(&operation->stream.block[8u],
                                 operation->multipart_data_length);
        status = nvt_psa_gcm_hash(operation);
    }

    nvt_crpt_release();

    if (status == PSA_SUCCESS)
    {
        size_t index;

        for (index = 0u; index < 16u; index++)
        {
            tag[index] = operation->stream.auth[index] ^ operation->stream.mask[index];
        }
    }

    return status;
}

/**
 * @brief Initialize a PSA multipart GCM operation.
 * @param operation   AEAD operation context to initialize.
 * @param attributes  PSA key attributes.
 * @param key         Raw AES key.
 * @param key_length  Key length in bytes.
 * @param alg         PSA GCM algorithm, including tag length.
 * @param is_encrypt  Non-zero for encryption, zero for decryption.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_psa_gcm_setup(nvt_aead_operation_t *operation,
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

    if ((attributes == NULL) || (key == NULL) || (is_encrypt > 1u))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if ((nvt_psa_gcm_base_algorithm(alg) != nvt_psa_gcm_base_algorithm(PSA_ALG_GCM)) ||
            (PSA_ALG_IS_AEAD_ON_BLOCK_CIPHER(alg) == 0) ||
            ((alg & PSA_ALG_AEAD_AT_LEAST_THIS_LENGTH_FLAG) != 0u) ||
            (psa_get_key_type(attributes) != PSA_KEY_TYPE_AES))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    tag_length = PSA_ALG_AEAD_GET_TAG_LENGTH(alg);

    if ((tag_length != 4u) && (tag_length != 8u) &&
            ((tag_length < 12u) || (tag_length > 16u)))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    key_bits = psa_get_key_bits(attributes);

    if (((key_bits != 128u) && (key_bits != 192u) && (key_bits != 256u)) ||
            (key_length != (key_bits / 8u)))
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    (void) memcpy(operation->key, key, key_length);
    operation->key_bits = (uint32_t) key_bits;
    operation->key_type = PSA_KEY_TYPE_AES;
    operation->alg = alg;
    operation->is_encrypt = is_encrypt;
    operation->tag_length = tag_length;
    operation->stream.keystream_used = 16u;
    operation->active = 1u;
    return PSA_SUCCESS;
}

/**
 * @brief Encrypt one message with GCM and append its authentication tag.
 * @param attributes              PSA AES key attributes.
 * @param key                     Raw AES key.
 * @param key_length              Key length in bytes.
 * @param alg                     PSA GCM algorithm.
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
psa_status_t nvt_psa_gcm_encrypt(const psa_key_attributes_t *attributes,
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
    size_t tag_length;
    uint8_t tag_buffer[16];

    (void) key_length;

    if (ciphertext_length == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (nvt_psa_gcm_base_algorithm(alg) != nvt_psa_gcm_base_algorithm(PSA_ALG_GCM))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    tag_length = (size_t) PSA_ALG_AEAD_GET_TAG_LENGTH(alg);

    if (tag_length > sizeof(tag_buffer))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if ((ciphertext_size < plaintext_length) ||
            ((ciphertext_size - plaintext_length) < tag_length))
    {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    if (!nvt_gcm_legacy_supported(nonce_length, additional_data_length,
                                  plaintext_length, sizeof(operation.gcm_buf)))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    nvt_psa_gcm_init(&operation);

    ret = nvt_psa_gcm_setkey(&operation,
                             MBEDTLS_CIPHER_ID_AES,
                             key,
                             (unsigned int) psa_get_key_bits(attributes));

    if (ret != 0)
    {
        nvt_psa_gcm_free(&operation);
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    ret = nvt_psa_gcm_crypt_and_tag(&operation,
                                    MBEDTLS_GCM_ENCRYPT,
                                    plaintext_length,
                                    nonce,
                                    nonce_length,
                                    additional_data,
                                    additional_data_length,
                                    plaintext,
                                    ciphertext,
                                    tag_length,
                                    tag_buffer);

    if (ret != 0)
    {
        nvt_psa_gcm_free(&operation);
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    if (tag_length > 0U)
    {
        (void) memcpy(&ciphertext[plaintext_length], tag_buffer, tag_length);
    }

    *ciphertext_length = plaintext_length + tag_length;

    nvt_psa_gcm_free(&operation);
    return PSA_SUCCESS;
}

/**
 * @brief Authenticate and decrypt one GCM message.
 * @param attributes              PSA AES key attributes.
 * @param key                     Raw AES key.
 * @param key_length              Key length in bytes.
 * @param alg                     PSA GCM algorithm.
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
psa_status_t nvt_psa_gcm_decrypt(const psa_key_attributes_t *attributes,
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

    if (plaintext_length == NULL)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    if (nvt_psa_gcm_base_algorithm(alg) != nvt_psa_gcm_base_algorithm(PSA_ALG_GCM))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    tag_length = (size_t) PSA_ALG_AEAD_GET_TAG_LENGTH(alg);

    if (tag_length > 16u)
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    if (ciphertext_length < tag_length)
    {
        return PSA_ERROR_INVALID_ARGUMENT;
    }

    payload_length = ciphertext_length - tag_length;

    if (plaintext_size < payload_length)
    {
        return PSA_ERROR_BUFFER_TOO_SMALL;
    }

    if (!nvt_gcm_legacy_supported(nonce_length, additional_data_length,
                                  payload_length, sizeof(operation.gcm_buf)))
    {
        return PSA_ERROR_NOT_SUPPORTED;
    }

    nvt_psa_gcm_init(&operation);

    ret = nvt_psa_gcm_setkey(&operation,
                             MBEDTLS_CIPHER_ID_AES,
                             key,
                             (unsigned int) psa_get_key_bits(attributes));

    if (ret != 0)
    {
        nvt_psa_gcm_free(&operation);
        return PSA_ERROR_HARDWARE_FAILURE;
    }

    tag = &ciphertext[payload_length];

    ret = nvt_psa_gcm_auth_decrypt(&operation,
                                   payload_length,
                                   nonce,
                                   nonce_length,
                                   additional_data,
                                   additional_data_length,
                                   tag,
                                   tag_length,
                                   ciphertext,
                                   plaintext);

    if (ret != 0)
    {
        nvt_psa_gcm_free(&operation);

        if (ret == MBEDTLS_ERR_GCM_AUTH_FAILED)
        {
            return PSA_ERROR_INVALID_SIGNATURE;
        }

        return PSA_ERROR_HARDWARE_FAILURE;
    }

    *plaintext_length = payload_length;

    nvt_psa_gcm_free(&operation);
    return PSA_SUCCESS;
}

/**
 * @brief Set the nonce for an active multipart GCM operation.
 * @param operation     Active operation context.
 * @param nonce         Nonce bytes.
 * @param nonce_length  Nonce length in bytes.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_psa_gcm_set_nonce(nvt_aead_operation_t *operation,
                                   const uint8_t *nonce,
                                   size_t nonce_length)
{
    psa_status_t status;

    if ((operation == NULL) || (operation->active == 0u))
    {
        return PSA_ERROR_BAD_STATE;
    }

    if (operation->multipart_nonce_set != 0u)
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_BAD_STATE);
    }

    if ((nonce == NULL) || (nonce_length == 0u) ||
            (uint64_t) nonce_length > NVT_GCM_MAX_AAD_BYTES)
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_INVALID_ARGUMENT);
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return nvt_psa_gcm_fail(operation, status);
    }

    if (nonce_length == 12u)
    {
        (void) memcpy(operation->stream.counter, nonce, nonce_length);
        operation->stream.counter[15] = 1u;
    }
    else
    {
        status = nvt_psa_gcm_hash_input(operation, nonce, nonce_length);

        if ((status == PSA_SUCCESS) && (operation->stream.used != 0u))
        {
            status = nvt_psa_gcm_hash(operation);
        }

        if (status == PSA_SUCCESS)
        {
            nvt_psa_gcm_store_length(&operation->stream.block[8u], nonce_length);
            status = nvt_psa_gcm_hash(operation);
        }

        if (status == PSA_SUCCESS)
        {
            (void) memcpy(operation->stream.counter, operation->stream.auth, 16u);
            mbedtls_platform_zeroize(operation->stream.auth, 16u);
        }
    }

    if (status == PSA_SUCCESS)
    {
        status = nvt_psa_aes_encrypt_block(operation->key, operation->key_bits,
                                           operation->stream.counter,
                                           operation->stream.mask);
    }

    nvt_crpt_release();

    if (status != PSA_SUCCESS)
    {
        return nvt_psa_gcm_fail(operation, status);
    }

    nvt_psa_gcm_increment(operation->stream.counter);
    operation->multipart_nonce_length = nonce_length;
    operation->multipart_nonce_set = 1u;
    operation->stream.initialized = 1u;
    return PSA_SUCCESS;
}

/**
 * @brief Declare expected AAD and payload lengths for multipart GCM.
 * @param operation               Active operation context.
 * @param additional_data_length  Total AAD length in bytes.
 * @param plaintext_length        Total payload length in bytes.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_psa_gcm_set_lengths(nvt_aead_operation_t *operation,
                                     size_t additional_data_length,
                                     size_t plaintext_length)
{
    if ((operation == NULL) || (operation->active == 0u))
    {
        return PSA_ERROR_BAD_STATE;
    }

    if ((operation->multipart_lengths_set != 0u) ||
            (operation->multipart_body_started != 0u) ||
            (operation->multipart_aad_length != 0u) ||
            (operation->multipart_data_length != 0u))
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_BAD_STATE);
    }

    if (((uint64_t) additional_data_length > NVT_GCM_MAX_AAD_BYTES) ||
            ((uint64_t) plaintext_length > NVT_GCM_MAX_DATA_BYTES))
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_INVALID_ARGUMENT);
    }

    operation->multipart_aad_expected = additional_data_length;
    operation->multipart_data_expected = plaintext_length;
    operation->multipart_lengths_set = 1u;

    return PSA_SUCCESS;
}

/**
 * @brief Add a chunk of additional authenticated data to multipart GCM.
 * @param operation     Active operation context.
 * @param input         AAD chunk; may be NULL when empty.
 * @param input_length  AAD chunk length in bytes.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_psa_gcm_update_ad(nvt_aead_operation_t *operation,
                                   const uint8_t *input,
                                   size_t input_length)
{
    if ((operation == NULL) || (operation->active == 0u))
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_BAD_STATE);
    }

    if ((operation->multipart_nonce_set == 0u) ||
            (operation->multipart_body_started != 0u))
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_BAD_STATE);
    }

    if ((input == NULL) && (input_length != 0u))
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_INVALID_ARGUMENT);
    }

    if ((operation->multipart_aad_length > NVT_GCM_MAX_AAD_BYTES) ||
            ((uint64_t) input_length >
             (NVT_GCM_MAX_AAD_BYTES - operation->multipart_aad_length)))
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_INVALID_ARGUMENT);
    }

    if ((operation->multipart_lengths_set != 0u) &&
            (input_length >
             (operation->multipart_aad_expected - operation->multipart_aad_length)))
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_INVALID_ARGUMENT);
    }

    if (input_length != 0u)
    {
        psa_status_t status;

        status = nvt_crpt_acquire();

        if (status != PSA_SUCCESS)
        {
            return nvt_psa_gcm_fail(operation, status);
        }

        status = nvt_psa_gcm_hash_input(operation, input, input_length);
        nvt_crpt_release();

        if (status != PSA_SUCCESS)
        {
            return nvt_psa_gcm_fail(operation, status);
        }

        operation->multipart_aad_length += input_length;
    }

    return PSA_SUCCESS;
}

/**
 * @brief Process a plaintext or ciphertext chunk in multipart GCM.
 * @param operation      Active operation context.
 * @param input          Input data chunk.
 * @param input_length   Input length in bytes.
 * @param output         Output data buffer.
 * @param output_size    Output buffer capacity in bytes.
 * @param output_length  Receives the number of bytes written.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_psa_gcm_update(nvt_aead_operation_t *operation,
                                const uint8_t *input,
                                size_t input_length,
                                uint8_t *output,
                                size_t output_size,
                                size_t *output_length)
{
    psa_status_t status;
    size_t produced = 0u;
    uint8_t input_byte;
    uint8_t output_byte;

    if (output_length == NULL)
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_INVALID_ARGUMENT);
    }

    *output_length = 0u;

    if ((operation == NULL) || (operation->active == 0u))
    {
        return PSA_ERROR_BAD_STATE;
    }

    if ((operation->multipart_nonce_set == 0u) ||
            (operation->stream.initialized == 0u))
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_BAD_STATE);
    }

    if (((input == NULL) || (output == NULL)) && (input_length != 0u))
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_INVALID_ARGUMENT);
    }

    if (output_size < input_length)
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_BUFFER_TOO_SMALL);
    }

    if ((operation->multipart_data_length > NVT_GCM_MAX_DATA_BYTES) ||
            ((uint64_t) input_length >
             (NVT_GCM_MAX_DATA_BYTES - operation->multipart_data_length)))
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_INVALID_ARGUMENT);
    }

    if (operation->multipart_lengths_set != 0u)
    {
        if (operation->multipart_aad_length != operation->multipart_aad_expected)
        {
            return nvt_psa_gcm_fail(operation, PSA_ERROR_BAD_STATE);
        }

        if (input_length >
                (operation->multipart_data_expected - operation->multipart_data_length))
        {
            return nvt_psa_gcm_fail(operation, PSA_ERROR_INVALID_ARGUMENT);
        }
    }

    status = nvt_crpt_acquire();

    if (status != PSA_SUCCESS)
    {
        return nvt_psa_gcm_fail(operation, status);
    }

    status = nvt_psa_gcm_end_aad(operation);

    while ((status == PSA_SUCCESS) && (produced < input_length))
    {
        if ((operation->stream.keystream_used == 16u) &&
                (operation->stream.used == 0u) &&
                ((input_length - produced) >= 32u))
        {
            size_t batch_length;

            batch_length = (input_length - produced) / 16u * 16u;

            if (batch_length > NVT_PSA_AES_BLOCK_BATCH_SIZE)
            {
                batch_length = NVT_PSA_AES_BLOCK_BATCH_SIZE;
            }

            status = nvt_psa_gcm_update_blocks(operation, &input[produced],
                                               &output[produced], batch_length);

            if (status != PSA_SUCCESS)
            {
                continue;
            }

            produced += batch_length;
            continue;
        }

        if (operation->stream.keystream_used == 16u)
        {
            status = nvt_psa_aes_encrypt_block(operation->key, operation->key_bits,
                                               operation->stream.counter,
                                               operation->stream.keystream);

            if (status != PSA_SUCCESS)
            {
                break;
            }

            nvt_psa_gcm_increment(operation->stream.counter);
            operation->stream.keystream_used = 0u;
        }

        input_byte = input[produced];
        output_byte = input_byte ^
                      operation->stream.keystream[operation->stream.keystream_used];
        operation->stream.keystream_used++;
        operation->stream.block[operation->stream.used] =
            ((operation->is_encrypt != 0u) ? output_byte : input_byte);
        operation->stream.used++;
        output[produced] = output_byte;
        produced++;

        if (operation->stream.used == 16u)
        {
            status = nvt_psa_gcm_hash(operation);
        }
    }

    nvt_crpt_release();

    if (status != PSA_SUCCESS)
    {
        if (produced != 0u)
        {
            mbedtls_platform_zeroize(output, produced);
        }

        return nvt_psa_gcm_fail(operation, status);
    }

    operation->multipart_data_length += input_length;
    operation->multipart_body_started = 1u;
    *output_length = input_length;
    return PSA_SUCCESS;
}

/**
 * @brief Finish multipart GCM encryption and produce its authentication tag.
 * @param operation          Active encryption context.
 * @param ciphertext         No final ciphertext is emitted by this helper.
 * @param ciphertext_size    Ciphertext buffer capacity.
 * @param ciphertext_length  Receives the final ciphertext length (zero here).
 * @param tag                Output authentication-tag buffer.
 * @param tag_size           Tag buffer capacity in bytes.
 * @param tag_length         Receives the tag length.
 * @return PSA_SUCCESS on success, otherwise a PSA error status.
 */
psa_status_t nvt_psa_gcm_finish(nvt_aead_operation_t *operation,
                                uint8_t *ciphertext,
                                size_t ciphertext_size,
                                size_t *ciphertext_length,
                                uint8_t *tag,
                                size_t tag_size,
                                size_t *tag_length)
{
    psa_status_t status;
    uint8_t full_tag[16] = {0};

    (void) ciphertext;
    (void) ciphertext_size;

    if ((ciphertext_length == NULL) || (tag_length == NULL))
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_INVALID_ARGUMENT);
    }

    *ciphertext_length = 0u;
    *tag_length = 0u;

    if ((operation == NULL) || (operation->active == 0u) ||
            (operation->is_encrypt == 0u) ||
            (operation->multipart_nonce_set == 0u))
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_BAD_STATE);
    }

    if (tag == NULL)
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_INVALID_ARGUMENT);
    }

    if (tag_size < operation->tag_length)
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_BUFFER_TOO_SMALL);
    }

    status = nvt_psa_gcm_final_tag(operation, full_tag);

    if (status == PSA_SUCCESS)
    {
        (void) memcpy(tag, full_tag, operation->tag_length);
        *tag_length = operation->tag_length;
    }

    mbedtls_platform_zeroize(full_tag, sizeof(full_tag));
    return nvt_psa_gcm_fail(operation, status);
}

/**
 * @brief Verify the tag and finish multipart GCM decryption.
 * @param operation         Active decryption context.
 * @param plaintext         Unused by this GCM finalization helper.
 * @param plaintext_size    Unused by this GCM finalization helper.
 * @param plaintext_length  Receives zero when verification succeeds.
 * @param tag               Authentication tag to verify.
 * @param tag_length        Tag length in bytes.
 * @return PSA_SUCCESS when the tag matches, otherwise a PSA error status.
 */
psa_status_t nvt_psa_gcm_verify(nvt_aead_operation_t *operation,
                                uint8_t *plaintext,
                                size_t plaintext_size,
                                size_t *plaintext_length,
                                const uint8_t *tag,
                                size_t tag_length)
{
    psa_status_t status;
    uint8_t full_tag[16] = {0};

    (void) plaintext;
    (void) plaintext_size;

    if (plaintext_length == NULL)
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_INVALID_ARGUMENT);
    }

    *plaintext_length = 0u;

    if ((operation == NULL) || (operation->active == 0u) ||
            (operation->is_encrypt != 0u) ||
            (operation->multipart_nonce_set == 0u))
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_BAD_STATE);
    }

    if ((tag == NULL) || (tag_length != operation->tag_length))
    {
        return nvt_psa_gcm_fail(operation, PSA_ERROR_INVALID_ARGUMENT);
    }

    status = nvt_psa_gcm_final_tag(operation, full_tag);

    if (status == PSA_SUCCESS && mbedtls_ct_memcmp(full_tag, tag, tag_length) != 0)
    {
        status = PSA_ERROR_INVALID_SIGNATURE;
    }

    mbedtls_platform_zeroize(full_tag, sizeof(full_tag));
    return nvt_psa_gcm_fail(operation, status);
}

/**
 * @brief Abort and clear a multipart GCM operation.
 * @param operation  Operation context to abort; NULL is accepted.
 * @return PSA_SUCCESS.
 */
psa_status_t nvt_psa_gcm_abort(nvt_aead_operation_t *operation)
{
    if (operation != NULL)
    {
        nvt_psa_gcm_free(operation);
    }

    return PSA_SUCCESS;
}

/**
 * @brief Release GCM context resources and clear its contents.
 * @param ctx  Context to release; NULL is accepted.
 */
void nvt_psa_gcm_free(nvt_psa_gcm_operation_t *ctx)
{
    if (ctx == NULL)
    {
        return;
    }

    mbedtls_cipher_free(&ctx->cipher_ctx);

    mbedtls_platform_zeroize(ctx, sizeof(nvt_psa_gcm_operation_t));
}
