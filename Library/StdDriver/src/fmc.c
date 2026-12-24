/******************************************************************************
 * @file     fmc.c
 * @version  V1.00
 * @brief    FMC driver source file
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

#include "NuMicro.h"


/** @addtogroup Standard_Driver Standard Driver
    @{
*/

/** @addtogroup FMC_Driver FMC Driver
    @{
*/

/** @addtogroup FMC_EXPORTED_FUNCTIONS FMC Exported Functions
    @{
*/

int32_t g_FMC_i32ErrCode = FMC_OK; /*!< FMC global error code */
static uint32_t g_bDoISPFFTest = FALSE;

void FMC_ISPFF_Test(uint32_t bTRUE)
{
	g_bDoISPFFTest = bTRUE;
}

/**
  * @brief Get the APROM size.
  * @return The APROM size in bytes.
  * @retval   0: APROM size cannot be determined (read DID failed or invalid DID value).
  * @retval   Non-zero: APROM size in bytes.
  */
static uint32_t FMC_GetAPROMSize(void)
{
    uint32_t u32DID;
    uint32_t u32DID_N1;
    uint32_t u32Idx;
    static const uint32_t au32FMC_APROM_SIZE[4] =
    {
        0x20000UL,    /* DID bits[7:4] N1 field: 0x5 */
        0x40000UL,    /* DID bits[7:4] N1 field: 0x7 */
        0x80000UL,    /* DID bits[7:4] N1 field: 0x9 */
        0x100000UL    /* DID bits[7:4] N1 field: 0xB */
    };

    u32DID = FMC_ReadDID();

    if (u32DID == 0xFFFFFFFFUL)
    {
        /* Read DID failed, cannot determine APROM size. */
        return 0UL;
    }

    u32DID_N1 = (u32DID & 0x000000F0UL) >> 4UL;

    if ((u32DID_N1 < 0x5UL) || (u32DID_N1 > 0xBUL) || ((u32DID_N1 & 0x1UL) == 0UL))
    {
        /* Invalid DID N1 value, cannot determine APROM size. */
        return 0UL;
    }

    u32Idx = (u32DID_N1 - 5UL) / 2UL;

    if (u32Idx < (sizeof(au32FMC_APROM_SIZE) / sizeof(au32FMC_APROM_SIZE[0])))
    {
        return au32FMC_APROM_SIZE[u32Idx];
    }

    return 0UL;
}

/**
  * @brief Get the current boot source.
  * @return The current boot source.
  * @retval   0: Boot from APROM.
  * @retval   1: Boot from LDROM.
  */
int32_t FMC_GetBootSource(void)
{
    if ((FMC->ISPCTL & FMC_ISPCTL_BS_Msk) != 0UL)
    {
        return 1;
    }

    return 0;
}

/**
  * @brief    Enable FMC ISP function
  * @param    None
  * @return   None
  * @details  ISPEN bit of FMC_ISPCTL must be set before we can use ISP commands.
  *           Therefore, to use all FMC function APIs, user needs to call FMC_Open() first to enable ISP functions.
  *
  * @note     ISP functions are write-protected. User also needs to unlock it by calling SYS_UnlockReg() before using all ISP functions.
  */
void FMC_Open(void)
{
    FMC->ISPCTL |=  FMC_ISPCTL_ISPEN_Msk;
}

/**
  * @brief    Disable FMC ISP Functions
  * @param    None
  * @return   None
  * @details  This function will clear ISPEN bit of FMC_ISPCTL to disable ISP function.
  */
void FMC_Close(void)
{
    FMC->ISPCTL &= ~FMC_ISPCTL_ISPEN_Msk;
}

/**
  * @brief Execute FMC_ISPCMD_PAGE_ERASE command to erase a flash page. The page size is 8192 bytes.
  * @param[in]  u32PageAddr Address of the flash page to be erased.
  *             It must be a 8192 bytes aligned address.
  * @return ISP page erase success or not.
  * @retval   FMC_OK:         Success
  * @retval   FMC_ERR_TIMEOUT: Erase timed out.
  * @retval   FMC_ERR_FAIL:    Erase failed.
  *
  * @note     Global error code g_FMC_i32ErrCode
  *           FMC_ERR_TIMEOUT: Erase timed out.
  *           FMC_ERR_FAIL:    Erase failed.
  */
int32_t FMC_Erase(uint32_t u32PageAddr)
{
    int32_t i32RetCode = FMC_OK;
    uint32_t u32TimeOutCnt;

    g_FMC_i32ErrCode = FMC_OK;

    FMC->ISPCMD  = FMC_ISPCMD_PAGE_ERASE;
    FMC->ISPADDR = u32PageAddr;
    FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

    u32TimeOutCnt = FMC_TIMEOUT_ERASE;

    while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL)
    {
        if (u32TimeOutCnt == 0UL)
        {
            i32RetCode = FMC_ERR_TIMEOUT;
            g_FMC_i32ErrCode = i32RetCode;
            break;
        }
        u32TimeOutCnt--;
    }

    if ((FMC->ISPCTL & FMC_ISPCTL_ISPFF_Msk) != 0UL)
    {
        FMC->ISPCTL |= FMC_ISPCTL_ISPFF_Msk;
        i32RetCode = FMC_ERR_FAIL;
        g_FMC_i32ErrCode = i32RetCode;
    }

    return i32RetCode;
}

/**
  * @brief  Execute FMC_ISPCMD_PAGE_ERASE command to erase XOM region.
  *
  * @param[in]  u32XomNum  The XOM number (0 or 1).
  *
  * @return   XOM erase success or not.
  * @retval   FMC_OK:                Success
  * @retval   FMC_ERR_FAIL:          Erase failed.
  * @retval   FMC_ERR_TIMEOUT:       Erase timed out.
  * @retval   FMC_ERR_INVALID_PARAM: Invalid XOM number.
  *
  * @note     Global error code g_FMC_i32ErrCode
  *           FMC_ERR_FAIL:          Erase failed.
  *           FMC_ERR_TIMEOUT:       Erase timed out.
  *           FMC_ERR_INVALID_PARAM: Invalid XOM number.
  */
int32_t FMC_EraseXOM(uint32_t u32XomNum)
{
    int32_t  i32RetCode = FMC_OK;
    int32_t  i32Active;
    uint32_t u32TimeOutCnt;
    uint32_t u32Addr;

    g_FMC_i32ErrCode = FMC_OK;

    if (u32XomNum >= XOMR_CNT)
    {
        i32RetCode = FMC_ERR_INVALID_PARAM;
        g_FMC_i32ErrCode = i32RetCode;
        return i32RetCode;
    }

    i32Active = FMC_GetXOMState(u32XomNum);

    if (i32Active != 0)
    {
        switch (u32XomNum)
        {
            case 0U:
                u32Addr = (FMC->XOMR0STS & 0xFFFFFF00UL) >> 8UL;
                break;
            case 1U:
                u32Addr = (FMC->XOMR1STS & 0xFFFFFF00UL) >> 8UL;
                break;
            case 2U:
                u32Addr = (FMC->XOMR2STS & 0xFFFFFF00UL) >> 8UL;
                break;
            case 3U:
            default:
                u32Addr = (FMC->XOMR3STS & 0xFFFFFF00UL) >> 8UL;
                break;
        }

        FMC->ISPCMD  = FMC_ISPCMD_PAGE_ERASE;
        FMC->ISPADDR = u32Addr;
        FMC->ISPDAT  = 0x55AA03UL;
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;
#if defined (ISBEN) && (ISBEN == 1)
        __ISB();
#endif
        u32TimeOutCnt = FMC_TIMEOUT_ERASE;

        while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL)
        {
            if (u32TimeOutCnt == 0UL)
            {
                i32RetCode = FMC_ERR_TIMEOUT;
                break;
            }
            u32TimeOutCnt--;
        }

        /* Check ISPFF flag to know whether erase OK or fail. */
        if ((FMC->ISPCTL & FMC_ISPCTL_ISPFF_Msk) != 0UL)
        {
            FMC->ISPCTL |= FMC_ISPCTL_ISPFF_Msk;
            i32RetCode = FMC_ERR_FAIL;
        }
    }
    else
    {
        i32RetCode = FMC_ERR_XOM_INACTIVE;
    }

    g_FMC_i32ErrCode = i32RetCode;
    return i32RetCode;
}

/**
  * @brief  Check whether the XOM is activated or not.
  *
  * @param[in] u32XomNum    The XOM number (0 or 1).
  *
  * @retval   XOMR_ACTIVE:           XOM is activated.
  * @retval   XOMR_INACTIVE:         XOM is not activated.
  * @retval   FMC_ERR_INVALID_PARAM: Invalid XOM number.
  *
  * @details Returns the activation status of the specified XOMRn (n = 0 or 1).
  */
int32_t FMC_GetXOMState(uint32_t u32XomNum)
{
    int32_t  i32RetCode = 0;

    if (u32XomNum >= XOMR_CNT)
    {
        i32RetCode = FMC_ERR_INVALID_PARAM;
    }
    else
    {
        if (((FMC->XOMSTS & 0xFUL) & (1UL << u32XomNum)) == (1UL << u32XomNum))
        {
            return (int32_t)XOMR_ACTIVE;
        }
        else
        {
            return (int32_t)XOMR_INACTIVE;
        }
    }

    return i32RetCode;
}

/**
  * @brief     Configure an XOM region.
  * @param[in] u32XomNum    The XOM region number (0 or 1).
  * @param[in] u32XomBase   The XOM region base address.
  * @param[in] u8XomPage    The XOM region size in pages.
  *
  * @retval   FMC_OK:                Success.
  * @retval   XOMR_ACTIVE:           XOM region is already activated.
  * @retval   FMC_ERR_FAIL:          Program failed.
  * @retval   FMC_ERR_TIMEOUT:       Program timed out.
  * @retval   FMC_ERR_INVALID_PARAM: Invalid XOM number.
  *
  * @details  Programs the XOM base address and region size (in pages).
  *           The config update enable bit CFGUEN (FMC_ISPCTL[4]) must be set before calling this function.
  * @note     Global error code g_FMC_i32ErrCode
  *           FMC_ERR_FAIL:          Program failed.
  *           FMC_ERR_TIMEOUT:       Program timed out.
  *           FMC_ERR_INVALID_PARAM: Invalid XOM number.
  */
int32_t FMC_ConfigXOM(uint32_t u32XomNum, uint32_t u32XomBase, uint8_t u8XomPage)
{
    int32_t i32RetCode = 0;
    uint32_t u32TimeOutCnt;

    g_FMC_i32ErrCode = 0;

    if (u32XomNum >= XOMR_CNT)
    {
        i32RetCode = FMC_ERR_INVALID_PARAM;
        g_FMC_i32ErrCode = i32RetCode;
        return i32RetCode;
    }


    if (FMC_GetXOMState(u32XomNum) == (int32_t)XOMR_ACTIVE)
    {
        return (int32_t)XOMR_ACTIVE;
    }

    FMC->ISPCMD  = FMC_ISPCMD_PROGRAM;
    FMC->ISPADDR = FMC_XOM_BASE + (u32XomNum * 0x10UL);
    FMC->ISPDAT  = u32XomBase;
    FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

    u32TimeOutCnt = FMC_TIMEOUT_WRITE;

    while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL)
    {
        if (u32TimeOutCnt == 0UL)
        {
            i32RetCode = FMC_ERR_TIMEOUT;
            g_FMC_i32ErrCode = i32RetCode;
            break;
        }
        u32TimeOutCnt--;
    }

    if ((FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk) != 0UL)
    {
        FMC->ISPSTS |= FMC_ISPSTS_ISPFF_Msk;
        i32RetCode = FMC_ERR_FAIL;
        g_FMC_i32ErrCode = i32RetCode;
    }

    if (i32RetCode == 0)
    {
        FMC->ISPCMD  = FMC_ISPCMD_PROGRAM;
        FMC->ISPADDR = FMC_XOM_BASE + ((u32XomNum * 0x10UL) + 0x04UL);
        FMC->ISPDAT  = u8XomPage;
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;
        u32TimeOutCnt = FMC_TIMEOUT_WRITE;

        while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL)
        {
            if (u32TimeOutCnt == 0UL)
            {
                i32RetCode = FMC_ERR_TIMEOUT;
                g_FMC_i32ErrCode = i32RetCode;
                break;
            }
            u32TimeOutCnt--;
        }

        if ((FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk) != 0UL)
        {
            FMC->ISPSTS |= FMC_ISPSTS_ISPFF_Msk;
            i32RetCode = FMC_ERR_FAIL;
            g_FMC_i32ErrCode = i32RetCode;
        }
    }

    if (i32RetCode == FMC_OK)
    {
        FMC->ISPCMD  = FMC_ISPCMD_PROGRAM;
        FMC->ISPADDR = FMC_XOM_BASE + ((u32XomNum * 0x10UL) + 0x08UL);
        FMC->ISPDAT  = 0u;
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;
        u32TimeOutCnt = FMC_TIMEOUT_WRITE;

        while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL)
        {
            if (u32TimeOutCnt == 0UL)
            {
                i32RetCode = FMC_ERR_TIMEOUT;
                g_FMC_i32ErrCode = i32RetCode;
                break;
            }
            u32TimeOutCnt--;
        }

        if ((FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk) != 0UL)
        {
            FMC->ISPSTS |= FMC_ISPSTS_ISPFF_Msk;
            i32RetCode = FMC_ERR_FAIL;
            g_FMC_i32ErrCode = i32RetCode;
        }
    }

    return i32RetCode;
}

/**
  * @brief Execute FMC_ISPCMD_READ command to read a word from flash.
  * @param[in]  u32Addr Address of the flash location to be read.
  *             It must be a word aligned address.
  * @return The word data read from specified flash address.
  *         Return 0xFFFFFFFF if read failed.
  * @note   Global error code g_FMC_i32ErrCode
  *         FMC_ERR_FAIL:     Read failed.
  *         FMC_ERR_TIMEOUT:  Read timed out.
  */
uint32_t FMC_Read(uint32_t u32Addr)
{
    uint32_t u32TimeOutCnt;

    g_FMC_i32ErrCode = FMC_OK;
    FMC->ISPSTS  = FMC_ISPSTS_ISPFF_Msk;
    FMC->ISPCMD  = FMC_ISPCMD_READ;
    FMC->ISPADDR = u32Addr;
    FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

    u32TimeOutCnt = FMC_TIMEOUT_READ;

    while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL)
    {
        if (u32TimeOutCnt == 0UL)
        {
            g_FMC_i32ErrCode = FMC_ERR_TIMEOUT;
            return 0xFFFFFFFFUL;
        }
        u32TimeOutCnt--;
    }

    if ((FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk) != 0UL)
    {
        g_FMC_i32ErrCode = FMC_ERR_FAIL;
        return 0xFFFFFFFFUL;
    }

    return FMC->ISPDAT;
}


/**
  * @brief Execute FMC_ISPCMD_READ_64 command to read a double-word from flash.
  * @param[in]  u32Addr   Address of the flash location to be read.
  *             It must be a double-word aligned address.
  * @param[out] pu32Data0  holds data read from flash address u32Addr.
  * @param[out] pu32Data1  holds data read from flash address u32Addr + 4.
  * @retval   FMC_OK:          Success
  * @retval   FMC_ERR_TIMEOUT: Read timed out.
  * @retval   FMC_ERR_FAIL:    Read failed.
  *
  * @note     Global error code g_FMC_i32ErrCode
  *           FMC_ERR_TIMEOUT: Read timed out.
  *           FMC_ERR_FAIL:    Read failed.
  */
int32_t FMC_Read_64(uint32_t u32Addr, uint32_t *pu32Data0, uint32_t *pu32Data1)
{
    int32_t  i32RetCode = FMC_OK;
    uint32_t u32TimeOutCnt;

    g_FMC_i32ErrCode = FMC_OK;
    FMC->ISPCMD  = FMC_ISPCMD_READ_64;
    FMC->ISPADDR = u32Addr;
    FMC->ISPDAT  = 0x0U;
    FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

    u32TimeOutCnt = FMC_TIMEOUT_READ;

    while ((FMC->ISPSTS & FMC_ISPSTS_ISPBUSY_Msk) != 0UL)
    {
        if (u32TimeOutCnt == 0UL)
        {
            i32RetCode = FMC_ERR_TIMEOUT;
            g_FMC_i32ErrCode = i32RetCode;
            break;
        }
        u32TimeOutCnt--;
    }

    if ((FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk) != 0UL)
    {
        FMC->ISPSTS |= FMC_ISPSTS_ISPFF_Msk;
        i32RetCode = FMC_ERR_FAIL;
        g_FMC_i32ErrCode = i32RetCode;
    }
    else
    {
        *pu32Data0 = FMC->MPDAT0;
        *pu32Data1 = FMC->MPDAT1;
    }

    return i32RetCode;
}

/**
  * @brief A wrapper function of FMC_Read_64
  */
int32_t FMC_Read8Bytes(uint32_t u32Addr, uint32_t *pu32Data0, uint32_t *pu32Data1)
{
    return FMC_Read_64(u32Addr, pu32Data0, pu32Data1);
}

/**
  * @brief Execute FMC_ISPCMD_READ_64 command to read a double-word from flash.
  * @param[in]  u32Addr   Address of the flash location to be read.
  *             It must be a double-word aligned address.
  * @param[out] au32Data     The output data array.
  *                          - au32Data[0]: holds data read from flash address u32Addr.
  *                          - au32Data[1]: holds data read from flash address u32Addr + 4.
  *                          - au32Data[2]: If ECC error happened, au32Data[2] holds the bit number of error bit.
  * @retval   FMC_OK:          Success
  * @retval   FMC_ERR_TIMEOUT: Read timed out.
  * @retval   FMC_ERR_FAIL:    Read failed.
  * @retval   FMC_ERR_ECC:     ECC error is detected.
  *
  * @note     Global error code g_FMC_i32ErrCode
  *           FMC_ERR_TIMEOUT: Read timed out.
  *           FMC_ERR_FAIL:    Read failed.
  *           FMC_ERR_ECC:     ECC error is detected.
  */
int32_t FMC_Read_64_ECC(uint32_t u32Addr, uint32_t au32Data[])
{
    int32_t i32RetCode = FMC_OK;
    uint32_t u32TimeOutCnt;
    static const uint8_t au8FMC_ECC_ErrorBit[72] =
    {
        0x23, 0x43, 0x83, 0x3d, 0x45, 0x85, 0x89, 0x49,
        0x46, 0x86, 0x07, 0x7a, 0x8a, 0x0b, 0x13, 0x92,
        0x8c, 0x0d, 0x0e, 0xf4, 0x15, 0x16, 0x26, 0x25,
        0x19, 0x1a, 0x1c, 0xe9, 0x2a, 0x2c, 0x4c, 0x4a,
        0x32, 0x34, 0x38, 0xd3, 0x54, 0x58, 0x98, 0x94,
        0x64, 0x68, 0x70, 0xa7, 0xa8, 0xb0, 0x31, 0x29,
        0xc8, 0xd0, 0xe0, 0x4f, 0x51, 0x61, 0x62, 0x52,
        0x91, 0xa1, 0xc1, 0x9e, 0xa2, 0xc2, 0xc4, 0xa4,
        0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80
    };

    g_FMC_i32ErrCode = FMC_OK;
    FMC->ISPCMD  = FMC_ISPCMD_READ_64;
    FMC->ISPADDR = u32Addr;
    FMC->MPDAT0  = 0UL;
    FMC->MPDAT1  = 0UL;
    FMC->MPDATE  = 0UL;
    FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

    u32TimeOutCnt = FMC_TIMEOUT_READ;

    while ((FMC->ISPSTS & FMC_ISPSTS_ISPBUSY_Msk) != 0UL)
    {
        if (u32TimeOutCnt == 0UL)
        {
            i32RetCode = FMC_ERR_TIMEOUT;
            g_FMC_i32ErrCode = i32RetCode;
            break;
        }
        u32TimeOutCnt--;
    }

    if ((FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk) != 0UL)
    {
        au32Data[0] = FMC->MPDAT0;
        au32Data[1] = FMC->MPDAT1;
        au32Data[2] = FMC->MPDATE;

        FMC->ISPSTS = FMC_ISPSTS_ISPFF_Msk;
        i32RetCode = FMC_ERR_FAIL;
        g_FMC_i32ErrCode = i32RetCode;
    }
    else
    {
        au32Data[0] = FMC->MPDAT0;
        au32Data[1] = FMC->MPDAT1;

        if (FMC->ECCSTS != 0UL)
        {
            i32RetCode = FMC_ERR_ECC;
            g_FMC_i32ErrCode = i32RetCode;

            if (FMC->MPDATE != 0UL)     // Return ECC correction bit
            {
                uint32_t i;

                for (i = 0; i < (sizeof(au8FMC_ECC_ErrorBit) / sizeof(au8FMC_ECC_ErrorBit[0])); i++)
                {
                    if (au8FMC_ECC_ErrorBit[i] == FMC->MPDATE)
                    {
                        au32Data[2] = i;
                        break;
                    }
                }
            }
        }
    }

    return i32RetCode;
}

/**
  * @brief A wrapper function of FMC_Read_64_ECC
  */
int32_t FMC_Read8Bytes_ECC(uint32_t u32Addr, uint32_t au32Data[])
{
    return FMC_Read_64_ECC(u32Addr, au32Data);
}

int32_t FMC_Read_64_NoECC(uint32_t u32Addr, uint32_t au32Data[])
{
    int32_t i32RetCode = FMC_OK;
    int32_t i32TimeOutCnt;

    g_FMC_i32ErrCode = 0;
    FMC->ISPCMD  = FMC_ISPCMD_READ_NO_ECC;
    FMC->ISPADDR = u32Addr;
    FMC->ISPDAT  = 0x0UL;
    __DSB();
    FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;
    __DSB();

    i32TimeOutCnt = FMC_TIMEOUT_READ;
    while (FMC->ISPSTS & FMC_ISPSTS_ISPBUSY_Msk)
    {
        if( i32TimeOutCnt-- <= 0)
        {
            i32RetCode = FMC_ERR_TIMEOUT;
            g_FMC_i32ErrCode = i32RetCode;
            break;
        }
    }

    if(g_bDoISPFFTest)
    {
        if (FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk)
        {
            FMC->ISPSTS = FMC_ISPSTS_ISPFF_Msk;
            i32RetCode = FMC_ERR_FAIL;
            g_FMC_i32ErrCode = i32RetCode;
        }
        else
        {
            au32Data[0] = FMC->MPDAT0;
            au32Data[1] = FMC->MPDAT1;
            au32Data[2] = FMC->MPDATE;
        }
    }
    else
    {
        au32Data[0] = FMC->MPDAT0;
        au32Data[1] = FMC->MPDAT1;
        au32Data[2] = FMC->MPDATE;
    }

    return i32RetCode;
}

/**
  * @brief Execute FMC_ISPCMD_PROGRAM to program a word to XOM or user config.
  * @param[in]  u32Addr Address of the XOM or user config to be programmed.
  *             It must be a word aligned address.
  * @param[in]  u32Data The word data to be programmed.
  * @retval   FMC_OK:          Success
  * @retval   FMC_ERR_FAIL:    Program failed.
  * @retval   FMC_ERR_TIMEOUT: Program timed out.
  *
  * @details  This function is only used to program a word to XOM or user config.
  *           The M33 series introduces an ECC feature and therefore does not support word-write for normal flash programming.
  *           For normal flash programming (APROM, LDROM, and data flash) on the M33 series, use FMC_Write8Bytes() instead.
  * @note     Global error code g_FMC_i32ErrCode
  *           FMC_ERR_FAIL:    Program failed.
  *           FMC_ERR_TIMEOUT: Program timed out.
  */
int32_t FMC_Write(uint32_t u32Addr, uint32_t u32Data)
{
    uint32_t u32TimeOutCnt;

    g_FMC_i32ErrCode = FMC_OK;
    FMC->ISPCMD  = FMC_ISPCMD_PROGRAM;
    FMC->ISPADDR = u32Addr;
    FMC->ISPDAT  = u32Data;
    FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

    u32TimeOutCnt = FMC_TIMEOUT_WRITE;

    while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL)
    {
        if (u32TimeOutCnt == 0UL)
        {
            g_FMC_i32ErrCode = FMC_ERR_TIMEOUT;
            return g_FMC_i32ErrCode;
        }
        u32TimeOutCnt--;
    }

    if ((FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk) != 0UL)
    {
        g_FMC_i32ErrCode = FMC_ERR_FAIL;
        return g_FMC_i32ErrCode;
    }

    return FMC_OK;
}

/**
  * @brief Execute FMC_ISPCMD_PROGRAM_64 to program a double-word to flash.
  * @param[in]  u32Addr Address of the flash location to be programmed.
  *             It must be a double-word aligned address.
  * @param[in]  u32Data0   The word data to be programmed to flash address u32Addr.
  * @param[in]  u32Data1   The word data to be programmed to flash address u32Addr+4.
  * @retval   FMC_OK:          Success
  * @retval   FMC_ERR_FAIL:    Program failed.
  * @retval   FMC_ERR_TIMEOUT: Program timed out.
  *
  * @note     Global error code g_FMC_i32ErrCode
  *           FMC_ERR_FAIL:    Program failed.
  *           FMC_ERR_TIMEOUT: Program timed out.
  */
int32_t FMC_Write8Bytes(uint32_t u32Addr, uint32_t u32Data0, uint32_t u32Data1)
{
    int32_t i32RetCode = FMC_OK;
    uint32_t u32TimeOutCnt;

    g_FMC_i32ErrCode = FMC_OK;
    FMC->ISPCMD  = FMC_ISPCMD_PROGRAM_64;
    FMC->ISPADDR = u32Addr;
    FMC->MPDAT0  = u32Data0;
    FMC->MPDAT1  = u32Data1;
    FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

    u32TimeOutCnt = FMC_TIMEOUT_WRITE;

    while ((FMC->ISPSTS & FMC_ISPSTS_ISPBUSY_Msk) != 0UL)
    {
        if (u32TimeOutCnt == 0UL)
        {
            i32RetCode = FMC_ERR_TIMEOUT;
            g_FMC_i32ErrCode = i32RetCode;
            return i32RetCode;
        }
        u32TimeOutCnt--;
    }

    if ((FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk) != 0UL)
    {
        FMC->ISPSTS |= FMC_ISPSTS_ISPFF_Msk;
        i32RetCode = FMC_ERR_FAIL;
        g_FMC_i32ErrCode = i32RetCode;
    }

    return i32RetCode;
}

int32_t FMC_Write8Bytes_ECC(uint32_t u32Addr, uint32_t u32data0, uint32_t u32data1, uint32_t u32Syndrome)
{
    int32_t i32RetCode = FMC_OK;
    int32_t i32TimeOutCnt;

    g_FMC_i32ErrCode = 0;
    FMC->ISPCMD  = FMC_ISPCMD_PROGRAM_ECC;
    FMC->ISPADDR = u32Addr;
    FMC->MPDAT0  = u32data0;
    FMC->MPDAT1  = u32data1;
    FMC->MPDATE  = u32Syndrome;
    __DSB();
    FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;
    __DSB();

    i32TimeOutCnt = FMC_TIMEOUT_WRITE;
    while (FMC->ISPSTS & FMC_ISPSTS_ISPBUSY_Msk)
    {
        if( i32TimeOutCnt-- <= 0)
        {
            i32RetCode = FMC_ERR_TIMEOUT;
            g_FMC_i32ErrCode = i32RetCode;
            return i32RetCode;
        }
    }

    if(g_bDoISPFFTest)
    {
        if (FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk)
        {
            FMC->ISPSTS |= FMC_ISPSTS_ISPFF_Msk;
            i32RetCode = FMC_ERR_FAIL;
            g_FMC_i32ErrCode = i32RetCode;
        }
    }

    return i32RetCode;
}

/**
  * @brief Execute FMC_ISPCMD_READ command to read User Configuration.
  * @param[out]  au32Config A word array.
  *              au32Config[0] holds CONFIG0, while au32Config[1] holds CONFIG1.
  * @param[in] u32Count Available word count in u32Config.

  * @return Success or not.
  * @retval   FMC_OK:                Success
  * @retval   FMC_ERR_FAIL:          Read failed.
  * @retval   FMC_ERR_INVALID_PARAM: Invalid parameter.
  * @retval   FMC_ERR_TIMEOUT:       Read timed out.
  *
  * @note     Global error code g_FMC_i32ErrCode
  *           FMC_ERR_FAIL:          Read failed.
  *           FMC_ERR_INVALID_PARAM: Invalid parameter.
  *           FMC_ERR_TIMEOUT:       Read timed out.
  */
int32_t FMC_ReadConfig(uint32_t au32Config[], uint32_t u32Count)
{
    int32_t  i32RetCode = FMC_OK;

    g_FMC_i32ErrCode = FMC_OK;

    if (u32Count > FMC_USER_CONFIG_CNT)
    {
        g_FMC_i32ErrCode = FMC_ERR_INVALID_PARAM;
    }
    else
    {
        uint32_t i;

        for (i = 0UL; i < u32Count; i++)
        {
            if (i < (uint32_t)FMC_CONT_CONFIG_CNT)
            {
                au32Config[i] = FMC_Read(FMC_CONFIG_BASE + (i << 2));
            }
            else
            {
                au32Config[i] = FMC_Read(FMC_USER_CONFIG_16 + ((i - (uint32_t)FMC_CONT_CONFIG_CNT) << 2));
            }

            if (g_FMC_i32ErrCode != FMC_OK)
            {
                break;
            }
        }
    }

    i32RetCode = g_FMC_i32ErrCode;
    return i32RetCode;
}


/**
  * @brief Execute ISP commands to erase then write User Configuration.
  * @param[in] u32ConfigAddr   Address of config word
  * @param[in] u32ConfigVal    New config value to be written.
  * @retval    FMC_OK:          Success
  * @retval    FMC_ERR_FAIL:    Erase/program/read config failed.
  * @retval    FMC_ERR_TIMEOUT: Erase/program/read config timed out.
  *
  * @note     Global error code g_FMC_i32ErrCode
  *           FMC_ERR_FAIL:    Erase/program/read config failed.
  *           FMC_ERR_TIMEOUT: Erase/program/read config timed out.
  */
int32_t FMC_WriteConfig(uint32_t u32ConfigAddr, uint32_t u32ConfigVal)
{
    int32_t  i32RetCode = FMC_OK;
    uint32_t bIsCFGUEN  = ((FMC->ISPCTL & FMC_ISPCTL_CFGUEN_Msk) >> FMC_ISPCTL_CFGUEN_Pos);

    if (bIsCFGUEN == 0UL)
    {
        FMC_ENABLE_CFG_UPDATE();
    }

    if (FMC_EraseConfig(u32ConfigAddr) == FMC_OK)
    {
        if ((FMC_Read(u32ConfigAddr) == 0xFFFFFFFFUL) && (g_FMC_i32ErrCode == FMC_OK))
        {
            if (FMC_Write(u32ConfigAddr, u32ConfigVal) == FMC_OK)
            {
                if ((FMC_Read(u32ConfigAddr) != u32ConfigVal) && (g_FMC_i32ErrCode == FMC_OK))
                {
                    g_FMC_i32ErrCode = FMC_ERR_FAIL;
                }
            }
        }
    }

    if (g_FMC_i32ErrCode != FMC_OK)
    {
        FMC_CLR_FAIL_FLAG();
        i32RetCode = g_FMC_i32ErrCode;
    }

    if (bIsCFGUEN == 0UL)
    {
        FMC_DISABLE_CFG_UPDATE();
    }

    return i32RetCode;
}

/**
  * @brief      Execute FMC_ISPCMD_CFG_ERASE command to erase a config word.
  * @param[in]  u32ConfigAddr Address of config word to be erased.
  * @return     ISP config erase success or not.
  * @retval     FMC_OK:          Success
  * @retval     FMC_ERR_FAIL:    Erase failed.
  * @retval     FMC_ERR_TIMEOUT: Erase timed out.
  *
  * @note       Global error code g_FMC_i32ErrCode
  *             FMC_ERR_FAIL:    Erase failed.
  *             FMC_ERR_TIMEOUT: Erase timed out.
  */
int32_t FMC_EraseConfig(uint32_t u32ConfigAddr)
{
    int32_t i32RetCode = FMC_OK;
    uint32_t u32TimeOutCnt;

    g_FMC_i32ErrCode = FMC_OK;

    FMC->ISPCMD  = FMC_ISPCMD_CFG_ERASE;
    FMC->ISPADDR = u32ConfigAddr;
    FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

    u32TimeOutCnt = FMC_TIMEOUT_ERASE;

    while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL)
    {
        if (u32TimeOutCnt == 0UL)
        {
            i32RetCode = FMC_ERR_TIMEOUT;
            g_FMC_i32ErrCode = i32RetCode;
            break;
        }
        u32TimeOutCnt--;
    }

    if ((FMC->ISPCTL & FMC_ISPCTL_ISPFF_Msk) != 0UL)
    {
        FMC->ISPCTL |= FMC_ISPCTL_ISPFF_Msk;
        i32RetCode = FMC_ERR_FAIL;
        g_FMC_i32ErrCode = i32RetCode;
    }

    return i32RetCode;
}


/**
  * @brief Run CRC32 checksum calculation and get result.
  * @param[in] u32Addr   Starting flash address. It must be a page aligned address.
  * @param[in] u32Count  Byte count of flash to be calculated. It must be multiple of page size.
  * @retval   0xFFFFFFFF: Invalid parameter or command failed.
  * @retval   Otherwise:  The CRC32 checksum result.
  *
  * @note     Global error code g_FMC_i32ErrCode
  *           FMC_ERR_TIMEOUT:       Run/Read checksum operation timed out.
  *           FMC_ERR_INVALID_PARAM: u32Addr or u32Count must be aligned with page size.
  */
uint32_t  FMC_GetChkSum(uint32_t u32Addr, uint32_t u32Count)
{
    uint32_t u32RetCode;

    g_FMC_i32ErrCode = FMC_OK;

    if (((u32Addr % FMC_FLASH_PAGE_SIZE) != 0UL) || ((u32Count % FMC_FLASH_PAGE_SIZE) != 0UL))
    {
        g_FMC_i32ErrCode = FMC_ERR_INVALID_PARAM;
        return 0xFFFFFFFFUL;
    }
    else
    {
        uint32_t u32TimeOutCnt;

        FMC->ISPCMD  = FMC_ISPCMD_RUN_CKS;
        FMC->ISPADDR = u32Addr;
        FMC->ISPDAT  = u32Count;
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

        u32TimeOutCnt = FMC_TIMEOUT_CHKSUM;

        while ((FMC->ISPSTS & FMC_ISPSTS_ISPBUSY_Msk) != 0UL)
        {
            if (u32TimeOutCnt == 0UL)
            {
                g_FMC_i32ErrCode = FMC_ERR_TIMEOUT;
                return 0xFFFFFFFFUL;
            }
            u32TimeOutCnt--;
        }

        FMC->ISPCMD  = FMC_ISPCMD_READ_CKS;
        FMC->ISPADDR = u32Addr;
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

        u32TimeOutCnt = FMC_TIMEOUT_CHKSUM;

        while ((FMC->ISPSTS & FMC_ISPSTS_ISPBUSY_Msk) != 0UL)
        {
            if (u32TimeOutCnt == 0UL)
            {
                g_FMC_i32ErrCode = FMC_ERR_TIMEOUT;
                return 0xFFFFFFFFUL;
            }
            u32TimeOutCnt--;
        }

        u32RetCode = FMC->ISPDAT;
    }

    return u32RetCode;
}


/**
  * @brief Run flash all one verification and get result.
  * @param[in] u32Addr   Starting flash address. It must be a page aligned address.
  * @param[in] u32Count  Byte count of flash to be calculated. It must be multiple of page size.
  * @retval   READ_ALLONE_YES:      The contents of verified flash area are 0xFFFFFFFF.
  * @retval   READ_ALLONE_NOT:      Some contents of verified flash area are not 0xFFFFFFFF.
  * @retval   READ_ALLONE_CMD_FAIL: Unexpected error occurred.
  *
  * @note     Global error code g_FMC_i32ErrCode
  *           FMC_ERR_FAIL:    RUN_ALL_ONE or CHECK_ALL_ONE command failed.
  *           FMC_ERR_TIMEOUT: RUN_ALL_ONE or CHECK_ALL_ONE command timed out.
  */
uint32_t  FMC_CheckAllOne(uint32_t u32Addr, uint32_t u32Count)
{
    uint32_t u32RetCode = READ_ALLONE_CMD_FAIL;
    uint32_t  u32TimeOutCnt0;

    g_FMC_i32ErrCode = FMC_OK;

    FMC->ISPSTS   = FMC_ISPSTS_ALLONE_Msk;   /* Clear check all one bit */

    FMC->ISPCMD   = FMC_ISPCMD_RUN_ALL1;
    FMC->ISPADDR  = u32Addr;
    FMC->ISPDAT   = u32Count;
    FMC->ISPTRG   = FMC_ISPTRG_ISPGO_Msk;

    u32TimeOutCnt0 = FMC_TIMEOUT_CHKALLONE;

    while ((FMC->ISPSTS & FMC_ISPSTS_ISPBUSY_Msk) != 0UL)
    {
        if (u32TimeOutCnt0 == 0UL)
        {
            g_FMC_i32ErrCode = FMC_ERR_TIMEOUT;
            break;
        }
        u32TimeOutCnt0--;
    }

    if (g_FMC_i32ErrCode == FMC_OK)
    {
        uint32_t u32TimeOutCnt1 = FMC_TIMEOUT_CHKALLONE;

        do
        {
            FMC->ISPCMD  = FMC_ISPCMD_READ_ALL1;
            FMC->ISPADDR = u32Addr;
            FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

            u32TimeOutCnt0 = FMC_TIMEOUT_CHKALLONE;

            while ((FMC->ISPSTS & FMC_ISPSTS_ISPBUSY_Msk) != 0UL)
            {
                if (u32TimeOutCnt0 == 0UL)
                {
                    g_FMC_i32ErrCode = FMC_ERR_TIMEOUT;
                    break;
                }
                u32TimeOutCnt0--;
            }

            if (u32TimeOutCnt1 == 0UL)
            {
                g_FMC_i32ErrCode = FMC_ERR_TIMEOUT;
                break;
            }
            u32TimeOutCnt1--;
        } while ((FMC->ISPDAT == 0UL) && (g_FMC_i32ErrCode == 0));
    }

    if (g_FMC_i32ErrCode == FMC_OK)
    {
        if (FMC->ISPDAT == READ_ALLONE_YES)
        {
            u32RetCode = READ_ALLONE_YES;
        }
        else if (FMC->ISPDAT == READ_ALLONE_NOT)
        {
            u32RetCode = READ_ALLONE_NOT;
        }
        else
        {
            g_FMC_i32ErrCode = FMC_ERR_FAIL;
        }
    }

    return u32RetCode;
}

/**
  * @brief Execute FMC_ISPCMD_BANK_REMAP command to remap Bank0/Bank1.
  * @param[in] u32Bank    Target bank number (0 or 1) to remap.
  * @return Bank remap operation success or not.
  * @retval   FMC_OK:          Success
  * @retval   FMC_ERR_FAIL:    Remap failed.
  * @retval   FMC_ERR_TIMEOUT: Remap timed out.
  *
  * @note     Global error code g_FMC_i32ErrCode as return value.
  */
int32_t FMC_RemapBank(uint32_t u32Bank)
{
    int32_t i32RetCode = FMC_OK;
    uint32_t u32TimeOutCnt;

    g_FMC_i32ErrCode = FMC_OK;

    FMC->ISPCMD  = FMC_ISPCMD_BANK_REMAP;
    FMC->ISPADDR = u32Bank;
    FMC->ISPDAT  = 0x5AA55AA5UL;
    FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

    u32TimeOutCnt = FMC_TIMEOUT_WRITE;

    while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL)
    {
        if (u32TimeOutCnt == 0UL)
        {
            i32RetCode = FMC_ERR_TIMEOUT;
            g_FMC_i32ErrCode = i32RetCode;
            break;
        }
        u32TimeOutCnt--;
    }

    if ((FMC->ISPCTL & FMC_ISPCTL_ISPFF_Msk) != 0UL)
    {
        FMC->ISPCTL |= FMC_ISPCTL_ISPFF_Msk;
        i32RetCode = FMC_ERR_FAIL;
        g_FMC_i32ErrCode = i32RetCode;
    }

    return i32RetCode;
}

/**
  * @brief Execute FMC_ISPCMD_PAGE_ERASE command to erase specified APROM bank page by page.
  * @param[in]  u32BankAddr Base address of the flash bank to be erased.
  * @return ISP page erase success or not.
  * @retval   FMC_OK:               Success
  * @retval   FMC_ERR_TIMEOUT:      Command timed out
  * @retval   FMC_ERR_ERASE_FAILED: Erase failed
  *
  * @note     Global error code g_FMC_i32ErrCode
  *           FMC_ERR_TIMEOUT:      Command timed out
  *           FMC_ERR_ERASE_FAILED: Erase failed
  */
int32_t FMC_EraseBank(uint32_t u32BankAddr)
{
    int32_t  i32RetCode = FMC_OK;
    uint32_t u32Addr;
    uint32_t u32APROMSize;

    u32APROMSize = FMC_GetAPROMSize();

    if (u32APROMSize == 0UL)
    {
        g_FMC_i32ErrCode = FMC_ERR_INVALID_PARAM;
        return FMC_ERR_INVALID_PARAM;
    }

    if ((u32BankAddr != FMC_APROM_BASE) && (u32BankAddr != (u32APROMSize / 2UL)))
    {
        g_FMC_i32ErrCode = FMC_ERR_INVALID_PARAM;
        return FMC_ERR_INVALID_PARAM;
    }

    g_FMC_i32ErrCode = FMC_OK;

    for (u32Addr = u32BankAddr; u32Addr < (u32BankAddr + (u32APROMSize / 2UL)); u32Addr += FMC_FLASH_PAGE_SIZE)
    {
        uint32_t  u32TimeOutCnt;

        FMC->ISPCMD  = FMC_ISPCMD_PAGE_ERASE;
        FMC->ISPADDR = u32Addr;
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

        u32TimeOutCnt = FMC_TIMEOUT_ERASE;

        while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL)
        {
            if (u32TimeOutCnt == 0UL)
            {
                g_FMC_i32ErrCode = FMC_ERR_TIMEOUT;
                i32RetCode = FMC_ERR_TIMEOUT;
                break;;
            }
            u32TimeOutCnt--;
        }

        if (i32RetCode == FMC_OK)
        {
            if ((FMC->ISPCTL & FMC_ISPCTL_ISPFF_Msk) != 0UL)
            {
                FMC->ISPCTL |= FMC_ISPCTL_ISPFF_Msk;
                g_FMC_i32ErrCode = FMC_ERR_ERASE_FAILED;
                i32RetCode = FMC_ERR_ERASE_FAILED;
            }
        }
    }

    return i32RetCode;
}


/**
  * @brief  Read the 64-bits data from the specified OTP.
  * @param[in] u32OtpNum    The OTP number.
  * @param[in] pu32LowWord   Low word of the 64-bits data.
  * @param[in] pu32HighWord  High word of the 64-bits data.
  * @retval   FMC_OK   Success
  * @retval   -1  Read failed.
  * @retval   -2  Invalid OTP number.
  *
  * @note     Global error code g_FMC_i32ErrCode
  *           -1  Read failed or time-out
  *           -2  Invalid OTP number
  */
int32_t FMC_ReadOTP(uint32_t u32OtpNum, uint32_t *pu32LowWord, uint32_t *pu32HighWord)
{
    int32_t i32RetCode = FMC_OK;

    g_FMC_i32ErrCode = FMC_OK;

    if (u32OtpNum >= FMC_OTP_ENTRY_CNT)
    {
        g_FMC_i32ErrCode = -2;
        i32RetCode = -2;
    }

    if (i32RetCode == FMC_OK)
    {
        int32_t i32TimeOutCnt;

        FMC->ISPCMD  = FMC_ISPCMD_READ_64;
        FMC->ISPADDR = FMC_OTP_BASE + (u32OtpNum * 8UL);
        FMC->ISPDAT  = 0x0UL;
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

        i32TimeOutCnt = FMC_TIMEOUT_READ;

        while (FMC->ISPSTS & FMC_ISPSTS_ISPBUSY_Msk)
        {
            if (i32TimeOutCnt-- <= 0)
            {
                g_FMC_i32ErrCode = FMC_ERR_TIMEOUT;
                i32RetCode = FMC_ERR_TIMEOUT;
                break;
            }
        }

        if (FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk)
        {
            FMC->ISPSTS |= FMC_ISPSTS_ISPFF_Msk;
            g_FMC_i32ErrCode = -1;
            i32RetCode = -1;
        }
        else
        {
            *pu32LowWord = FMC->MPDAT0;
            *pu32HighWord = FMC->MPDAT1;
        }
    }

    return i32RetCode;
}

/**
  * @brief Program a 64-bits data to the specified OTP.
  * @param[in] u32OtpNum    The OTP number.
  * @param[in] u32LowWord   Low word of the 64-bits data.
  * @param[in] u32HighWord  High word of the 64-bits data.
  * @retval   FMC_OK   Success
  * @retval   -1  Program failed.
  * @retval   -2  Invalid OTP number.
  *
  * @note     Global error code g_FMC_i32ErrCode
  *           -1  Program failed or time-out
  *           -2  Invalid OTP number
  */
int32_t FMC_WriteOTP(uint32_t u32OtpNum, uint32_t u32LowWord, uint32_t u32HighWord)
{
    int32_t i32RetCode = FMC_OK;
    int32_t i32TimeOutCnt;

    g_FMC_i32ErrCode = FMC_OK;

    if (u32OtpNum >= FMC_OTP_ENTRY_CNT)
    {
        g_FMC_i32ErrCode = -2;
        i32RetCode = -2;
    }

    if (i32RetCode == FMC_OK)
    {
        FMC->ISPCMD  = FMC_ISPCMD_PROGRAM;
        FMC->ISPADDR = FMC_OTP_BASE + (u32OtpNum * 8UL);
        FMC->ISPDAT  = u32LowWord;
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

        i32TimeOutCnt = FMC_TIMEOUT_WRITE;

        while (FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk)
        {
            if (i32TimeOutCnt-- <= 0)
            {
                g_FMC_i32ErrCode = FMC_ERR_TIMEOUT;
                i32RetCode = FMC_ERR_TIMEOUT;
                break;
            }
        }

        if (FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk)
        {
            FMC->ISPSTS |= FMC_ISPSTS_ISPFF_Msk;
            g_FMC_i32ErrCode = -1;
            i32RetCode = -1;
        }
    }

    if (i32RetCode == FMC_OK)
    {
        FMC->ISPCMD  = FMC_ISPCMD_PROGRAM;
        FMC->ISPADDR = FMC_OTP_BASE + (u32OtpNum * 8UL) + 4UL;
        FMC->ISPDAT  = u32HighWord;
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

        i32TimeOutCnt = FMC_TIMEOUT_WRITE;

        while (FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk)
        {
            if (i32TimeOutCnt-- <= 0)
            {
                g_FMC_i32ErrCode = FMC_ERR_TIMEOUT;
                i32RetCode = FMC_ERR_TIMEOUT;
                break;
            }
        }

        if (FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk)
        {
            FMC->ISPSTS |= FMC_ISPSTS_ISPFF_Msk;
            g_FMC_i32ErrCode = -1;
            i32RetCode = -1;
        }
    }

    return i32RetCode;
}

/**
  * @brief  Lock the specified OTP.
  * @param[in] u32OtpNum    The OTP number.
  * @retval    FMC_OK  Success
  * @retval   -1  Failed to write OTP lock bits.
  * @retval   -2  Invalid OTP number.
  *
  * @note     Global error code g_FMC_i32ErrCode
  *           -1  Failed to write OTP lock bits or write time-out
  *           -2  Invalid OTP number
  */
int32_t FMC_LockOTP(uint32_t u32OtpNum)
{
    int32_t i32RetCode = FMC_OK;

    g_FMC_i32ErrCode = FMC_OK;

    if (u32OtpNum >= FMC_OTP_ENTRY_CNT)
    {
        g_FMC_i32ErrCode = -2;
        i32RetCode = -2;
    }

    if (i32RetCode == FMC_OK)
    {
        int32_t i32TimeOutCnt;

        FMC->ISPCMD  = FMC_ISPCMD_PROGRAM;
        FMC->ISPADDR = FMC_OTP_BASE + 0x800UL + (u32OtpNum * 4UL);
        FMC->ISPDAT  = 0UL;
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

        i32TimeOutCnt = FMC_TIMEOUT_WRITE;

        while (FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk)
        {
            if (i32TimeOutCnt-- <= 0)
            {
                g_FMC_i32ErrCode = FMC_ERR_TIMEOUT;
                i32RetCode = FMC_ERR_TIMEOUT;
                break;
            }
        }

        if (FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk)
        {
            FMC->ISPSTS |= FMC_ISPSTS_ISPFF_Msk;
            g_FMC_i32ErrCode = -1;
            i32RetCode = -1;
        }
    }

    return i32RetCode;
}

/**
  * @brief  Check the OTP is locked or not.
  * @param[in] u32OtpNum    The OTP number.
  * @retval   1   OTP is locked.
  * @retval   0   OTP is not locked.
  * @retval   -1  Failed to read OTP lock bits.
  * @retval   -2  Invalid OTP number.
  *
  * @note     Global error code g_FMC_i32ErrCode
  *           -1  Failed to read OTP lock bits or read time-out
  *           -2  Invalid OTP number
  */
int32_t FMC_IsOTPLocked(uint32_t u32OtpNum)
{
    int32_t i32RetCode = FMC_OK;

    g_FMC_i32ErrCode = FMC_OK;

    if (u32OtpNum >= FMC_OTP_ENTRY_CNT)
    {
        g_FMC_i32ErrCode = -2;
        i32RetCode = -2;
    }

    if (i32RetCode == FMC_OK)
    {
        int32_t i32TimeOutCnt;

        FMC->ISPCMD  = FMC_ISPCMD_READ;
        FMC->ISPADDR = FMC_OTP_BASE + 0x800UL + (u32OtpNum * 4UL);
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

        i32TimeOutCnt = FMC_TIMEOUT_READ;

        while (FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk)
        {
            if (i32TimeOutCnt-- <= 0)
            {
                g_FMC_i32ErrCode = -1;
                i32RetCode = FMC_ERR_TIMEOUT;
                break;
            }
        }

        if (FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk)
        {
            FMC->ISPSTS |= FMC_ISPSTS_ISPFF_Msk;
            g_FMC_i32ErrCode = -1;
            i32RetCode = -1;
        }
        else
        {
            if (FMC->ISPDAT != 0xFFFFFFFFUL)
            {
                g_FMC_i32ErrCode = -1;
                i32RetCode = 1;   /* Lock work was progrmmed. OTP was locked. */
            }
        }
    }

    return i32RetCode;
}

/**@}*/ /* end of group FMC_EXPORTED_FUNCTIONS */
/**@}*/ /* end of group FMC_Driver */
/**@}*/ /* end of group Standard_Driver */

/*** (C) COPYRIGHT 2026 Nuvoton Technology Corp. ***/
