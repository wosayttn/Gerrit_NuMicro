/**************************************************************************//**
 * @file     fmc.c
 * @version  V3.00
 * @brief    M253 series Flash Memory Controller(FMC) driver source file
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2020 Nuvoton Technology Corp. All rights reserved.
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

int32_t  g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS; /*!< FMC global error code */

uint32_t FMC_ReadUID(uint8_t u8Index)
{
    uint32_t u32Timeout = FMC_TIMEOUT_READ;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;
    FMC->ISPCMD = FMC_ISPCMD_READ_UID;
    FMC->ISPADDR = ((uint32_t)u8Index << 2UL);
    FMC->ISPDAT = 0UL;
    FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;
#if ISBEN
    __ISB();
#endif

    do
    {
        if (u32Timeout == 0U)
        {
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
            return 0xFFFFFFFFUL;
        }

        u32Timeout--;
    } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);

    return FMC->ISPDAT;
}

uint32_t FMC_ReadCID(void)
{
    uint32_t u32Timeout = FMC_TIMEOUT_READ;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;
    FMC->ISPCMD = FMC_ISPCMD_READ_CID;
    FMC->ISPADDR = 0x0UL;
    FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;
#if ISBEN
    __ISB();
#endif

    do
    {
        if (u32Timeout == 0U)
        {
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
            return 0xFFFFFFFFUL;
        }

        u32Timeout--;
    } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);

    return FMC->ISPDAT;
}

uint32_t FMC_ReadPID(void)
{
    uint32_t u32Timeout = FMC_TIMEOUT_READ;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;
    FMC->ISPCMD = FMC_ISPCMD_READ_PID;
    FMC->ISPADDR = 0x04UL;
    FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;
#if ISBEN
    __ISB();
#endif

    do
    {
        if (u32Timeout == 0U)
        {
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
            return 0xFFFFFFFFUL;
        }

        u32Timeout--;
    } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);

    return FMC->ISPDAT;
}

uint32_t FMC_ReadUCID(uint32_t u32Index)
{
    uint32_t u32Timeout = FMC_TIMEOUT_READ;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;
    FMC->ISPCMD = FMC_ISPCMD_READ_UID;
    FMC->ISPADDR = (0x04UL * u32Index) + 0x10UL;
    FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;
#if ISBEN
    __ISB();
#endif

    do
    {
        if (u32Timeout == 0U)
        {
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
            return 0xFFFFFFFFUL;
        }

        u32Timeout--;
    } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);

    return FMC->ISPDAT;
}

uint32_t FMC_ReadVBGCode(void)
{
    uint32_t u32Timeout = FMC_TIMEOUT_READ;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;
    FMC->ISPCMD = FMC_ISPCMD_READ_UID;
    FMC->ISPADDR = 0x70UL;
    FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;
#if ISBEN
    __ISB();
#endif

    do
    {
        if (u32Timeout == 0U)
        {
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
            return 0xFFFFFFFFUL;
        }

        u32Timeout--;
    } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);

    return FMC->ISPDAT;
}

uint32_t FMC_ReadVTEMPCode(void)
{
    uint32_t u32Timeout = FMC_TIMEOUT_READ;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;
    FMC->ISPCMD = FMC_ISPCMD_READ_UID;
    FMC->ISPADDR = 0x74UL;
    FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;
#if ISBEN
    __ISB();
#endif

    do
    {
        if (u32Timeout == 0U)
        {
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
            return 0xFFFFFFFFUL;
        }

        u32Timeout--;
    } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);

    return FMC->ISPDAT;
}

uint32_t FMC_ReadADCOffset(void)
{
    uint32_t u32Timeout = FMC_TIMEOUT_READ;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;
    FMC->ISPCMD = FMC_ISPCMD_READ_UID;
    FMC->ISPADDR = 0x78UL;
    FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;
#if ISBEN
    __ISB();
#endif

    do
    {
        if (u32Timeout == 0U)
        {
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
            return 0xFFFFFFFFUL;
        }

        u32Timeout--;
    } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);

    return FMC->ISPDAT;
}

void FMC_SetVectorPageAddr(uint32_t u32PageAddr)
{
    uint32_t u32Timeout = FMC_TIMEOUT_WRITE;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;
    FMC->ISPCMD = FMC_ISPCMD_VECMAP;
    FMC->ISPADDR = u32PageAddr;
    FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;
#if ISBEN
    __ISB();
#endif

    do
    {
        if (u32Timeout == 0U)
        {
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
            break;
        }

        u32Timeout--;
    } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);
}

uint32_t FMC_GetVECMAP(void)
{
    return (FMC->ISPSTS & FMC_ISPSTS_VECMAP_Msk);
}

uint32_t FMC_GetCheckSum(uint32_t u32Addr, int32_t i32Size)
{
    uint32_t u32Timeout;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;

    if (((u32Addr % 512UL) != 0UL) || ((i32Size % 512) != 0))
    {
        g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_INVALID_PARAM;
        return 0xFFFFFFFFUL;
    }

    FMC->ISPCMD = FMC_ISPCMD_CAL_CHECKSUM;
    FMC->ISPADDR = u32Addr;
    FMC->ISPDAT = (uint32_t)i32Size;
    FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;
#if ISBEN
    __ISB();
#endif

    u32Timeout = FMC_TIMEOUT_CHKSUM;

    do
    {
        if (u32Timeout == 0U)
        {
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
            return 0xFFFFFFFFUL;
        }

        u32Timeout--;
    } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);

    FMC->ISPCMD = FMC_ISPCMD_CHECKSUM;
    FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;

    u32Timeout = FMC_TIMEOUT_CHKSUM;

    do
    {
        if (u32Timeout == 0U)
        {
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
            return 0xFFFFFFFFUL;
        }

        u32Timeout--;
    } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);

    return FMC->ISPDAT;
}

/**
  * @brief      Set boot source from LDROM or APROM after next software reset
  *
  * @param[in]  i32BootSrc
  *                1: Boot from LDROM
  *                0: Boot from APROM
  *
  *
  * @details   This function is used to switch APROM boot or LDROM boot. User need to call
  *            FMC_SetBootSource to select boot source first, then use CPU reset or
  *            System Reset Request to reset system.
  *
  */
void FMC_SetBootSource(int32_t i32BootSrc)
{
    FMC_SELECT_NEXT_BOOT(((uint32_t)i32BootSrc) & 0x1UL);
}


/**
  * @brief    Disable ISP Functions
  *
  *
  *
  * @details  This function will clear ISPEN bit of ISPCON to disable ISP function
  *
  */
void FMC_Close(void)
{
    FMC_DISABLE_ISP();
}


/**
  * @brief    Get the current boot source
  *
  *
  * @retval   0 This chip is currently booting from APROM
  * @retval   1 This chip is currently booting from LDROM
  *
  * @note     This function only show the boot source.
  *           User need to read ISPSTA register to know if IAP mode supported or not in relative boot.
  */
int32_t FMC_GetBootSource(void)
{
    return FMC_GET_BOOT_STATUS();
}


/**
  * @brief    Enable FMC ISP function
  *
  *
  *
  * @details  ISPEN bit of ISPCON must be set before we can use ISP commands.
  *           Therefore, To use all FMC function APIs, user needs to call FMC_Open() first to enable ISP functions.
  *
  * @note     ISP functions are write-protected. user also needs to unlock it by calling SYS_UnlockReg() before using all ISP functions.
  *
  */
void FMC_Open(void)
{
    FMC_ENABLE_ISP();
}


/**
  * @brief       Read the User Configuration words.
  *
  * @param[out]  pu32Config  The word buffer to store the User Configuration data.
  * @param[in]   u32Count    The word count to be read.
  *
  * @retval       0 Success
  * @retval      -1 Failed
  *
  * @details     This function is used to read the settings of user configuration.
  *              if u32Count = 1, Only CONFIG0 will be returned to the buffer specified by pu32Config.
  *              if u32Count = 2, Both CONFIG0 and CONFIG1 will be returned.
  */
int32_t FMC_ReadConfig(uint32_t pu32Config[], uint32_t u32Count)
{
    uint32_t i;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;

    for (i = 0UL; i < u32Count; i++)
    {
        pu32Config[i] = FMC_Read(FMC_CONFIG_BASE + (i * 4UL));
    }

    return g_FMC_i32ErrCode;
}


/**
  * @brief    Write User Configuration
  *
  * @param[in]  pu32Config  The word buffer to store the User Configuration data.
  * @param[in]  u32Count    The word count to program to User Configuration.
  *
  * @retval     0 Success
  * @retval    -1 Failed
  *
  * @details  User must enable User Configuration update before writing it.
  *           User must erase User Configuration before writing it.
  *           User Configuration is also be page erase. User needs to backup necessary data
  *           before erase User Configuration.
  */
int32_t FMC_WriteConfig(const uint32_t pu32Config[], uint32_t u32Count)
{
    int32_t  i32Ret = 0;
    uint32_t i;

    for (i = 0UL; i < u32Count; i++)
    {
        FMC_Write(FMC_CONFIG_BASE + (i * 4UL), pu32Config[i]);

        if (FMC_Read(FMC_CONFIG_BASE + (i * 4UL)) != pu32Config[i])
        {
            i32Ret = -1;
        }
    }

    return i32Ret;
}


/**
  * @brief      Run CRC32 checksum calculation and get result.
  *
  * @param[in]  u32Addr    Starting flash address. It must be a page aligned address.
  * @param[in]  u32Count   Byte count of flash to be calculated. It must be a multiple of 512 bytes and not exceed INT32_MAX.
  *
  * @retval     0xFFFFFFFF  Invalid parameter or command timeout
  * @retval     Others      Checksum value of specify area
  *
  * @details    Run ISP checksum command to calculate specify area
  *
  * @note       g_FMC_i32ErrCode will be set to eFMC_ERRCODE_CMD_TIMEOUT if timeout.
  *             g_FMC_i32ErrCode will be set to eFMC_ERRCODE_INVALID_PARAM if not 512 aligned or the count exceeds INT32_MAX.
  *
  */
uint32_t  FMC_GetChkSum(uint32_t u32Addr, uint32_t u32Count)
{
    if (u32Count > (uint32_t)INT32_MAX)
    {
        g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_INVALID_PARAM;
        return 0xFFFFFFFFUL;
    }

    return FMC_GetCheckSum(u32Addr, (int32_t)u32Count);
}


/**
  * @brief Run flash all one verification and get result.
  *
  * @param[in] u32Addr   Starting flash address. It must be a page aligned address.
  * @param[in] u32Count  Byte count of flash to be calculated. It must be multiple of 512 bytes.
  *
  * @retval   READ_ALLONE_YES      The contents of verified flash area are 0xFFFFFFFF.
  * @retval   READ_ALLONE_NOT  Some contents of verified flash area are not 0xFFFFFFFF.
  * @retval   READ_ALLONE_CMD_FAIL  Unexpected error occurred.
  *
  * @details  Run ISP check all one command to check specify area is all one or not.
  *
  * @note     g_FMC_i32ErrCode will be set to eFMC_ERRCODE_CMD_TIMEOUT if timeout.
  *           g_FMC_i32ErrCode will be set to eFMC_ERRCODE_INVALID_PARAM if not 512 aligned.
  *
  */
uint32_t  FMC_CheckAllOne(uint32_t u32Addr, uint32_t u32Count)
{
    uint32_t u32Timeout;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;

    if (((u32Addr % 512UL) != 0UL) || ((u32Count % 512UL) != 0UL))
    {
        g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_INVALID_PARAM;
        return READ_ALLONE_CMD_FAIL;
    }

    FMC->ISPSTS |= FMC_ISPSTS_ALLONE_Msk;   /* clear check all one bit */

    FMC->ISPCMD   = FMC_ISPCMD_RUN_ALL1;
    FMC->ISPADDR  = u32Addr;
    FMC->ISPDAT   = u32Count;
    FMC->ISPTRG   = FMC_ISPTRG_ISPGO_Msk;

    u32Timeout = FMC_TIMEOUT_CHKALLONE;

    do
    {
        if (u32Timeout == 0UL)
        {
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
            return READ_ALLONE_CMD_FAIL;
        }

        u32Timeout--;
    } while ((FMC->ISPSTS & FMC_ISPSTS_ISPBUSY_Msk) != 0UL);

    u32Timeout = FMC_TIMEOUT_CHKALLONE;

    do
    {
        if (u32Timeout == 0UL)
        {
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
            return READ_ALLONE_CMD_FAIL;
        }

        FMC->ISPCMD  = FMC_ISPCMD_READ_ALL1;
        FMC->ISPADDR = u32Addr;
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

        do
        {
            if (u32Timeout == 0UL)
            {
                g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
                return READ_ALLONE_CMD_FAIL;
            }

            u32Timeout--;
        } while ((FMC->ISPSTS & FMC_ISPSTS_ISPBUSY_Msk) != 0UL);
    } while (FMC->ISPDAT == 0UL);

    if (FMC->ISPDAT == READ_ALLONE_YES)
    {
        return FMC->ISPDAT;
    }

    if (FMC->ISPDAT == READ_ALLONE_NOT)
    {
        return FMC->ISPDAT;
    }

    return READ_ALLONE_CMD_FAIL;
}


/**
  * @brief  Check the XOM is actived or not.
  *
  * @param[in] u32XomIndex  The XOM number. The value will always be 0 in M253 series.
  *
  * @retval   1   XOM is actived.
  * @retval   0   XOM is not actived.
  * @retval   -2  Invalid XOM number.
  *
  * @details To get specify XOM active status
  */
int32_t FMC_Is_XOM_Actived(uint32_t u32XomIndex)
{
    int32_t  i32Ret = 0;

    if (u32XomIndex >= 1UL)
    {
        i32Ret = -2;
    }

    if (i32Ret >= 0)
    {
        uint32_t u32Active;
        u32Active = (((FMC->XOMSTS) & 0xFUL) & (1UL << u32XomIndex)) >> u32XomIndex;
        i32Ret = (int32_t)u32Active;
    }

    return i32Ret;
}


/**
  * @brief     Config XOM Region
  * @param[in] u32XomIndex     The XOM number. The value will always be 0 in M253 series.
  * @param[in] u32XomBase      The XOM region base address.
  * @param[in] u8XomPageCount  The XOM page number of region size.
  *
  * @retval   0   Success
  * @retval   1   XOM is has already actived.
  * @retval   -1  Program failed.
  * @retval   -2  Invalid XOM number.
  *
  * @details  Program XOM base address and XOM size(page)
  *
  * @note     g_FMC_i32ErrCode will be set to eFMC_ERRCODE_CMD_TIMEOUT if timeout.
  *           g_FMC_i32ErrCode will be set to eFMC_ERRCODE_INVALID_PARAM if wrong xom number is set.
  *           g_FMC_i32ErrCode will be set to eFMC_ERRCODE_CMD_FAIL if command fail.
  */
int32_t FMC_Config_XOM(uint32_t u32XomIndex, uint32_t u32XomBase, uint8_t u8XomPageCount)
{
    uint32_t u32Timeout;
    int32_t  i32Ret = 0;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;

    if (u32XomIndex >= 1UL)
    {
        g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_INVALID_PARAM;
        i32Ret = -2;
    }

    if (i32Ret == 0)
    {
        i32Ret = FMC_Is_XOM_Actived(u32XomIndex);
    }

    if (i32Ret == 0)
    {
        FMC->ISPCMD  = FMC_ISPCMD_PROGRAM;
        FMC->ISPADDR = FMC_XOM_BASE + (u32XomIndex * 0x10UL);
        FMC->ISPDAT  = u32XomBase;
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

        u32Timeout = FMC_TIMEOUT_WRITE;

        do
        {
            if (u32Timeout == 0UL)
            {
                g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
                return -1;
            }

            u32Timeout--;
        } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);

        if ((FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk) != 0UL)
        {
            FMC->ISPSTS |= FMC_ISPSTS_ISPFF_Msk;
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_FAIL;
            i32Ret = -1;
        }
    }

    if (i32Ret == 0)
    {
        FMC->ISPCMD  = FMC_ISPCMD_PROGRAM;
        FMC->ISPADDR = FMC_XOM_BASE + ((u32XomIndex * 0x10UL) + 0x04UL);
        FMC->ISPDAT  = u8XomPageCount;
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

        u32Timeout = FMC_TIMEOUT_WRITE;

        do
        {
            if (u32Timeout == 0UL)
            {
                g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
                return -1;
            }

            u32Timeout--;
        } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);

        if ((FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk) != 0UL)
        {
            FMC->ISPSTS |= FMC_ISPSTS_ISPFF_Msk;
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_FAIL;
            i32Ret = -1;
        }
    }

    if (i32Ret == 0)
    {
        FMC->ISPCMD  = FMC_ISPCMD_PROGRAM;
        FMC->ISPADDR = FMC_XOM_BASE + ((u32XomIndex * 0x10UL) + 0x08UL);
        FMC->ISPDAT  = 0UL;
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;

        u32Timeout = FMC_TIMEOUT_WRITE;

        do
        {
            if (u32Timeout == 0UL)
            {
                g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
                return -1;
            }

            u32Timeout--;
        } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);

        if ((FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk) != 0UL)
        {
            FMC->ISPSTS |= FMC_ISPSTS_ISPFF_Msk;
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_FAIL;
            i32Ret = -1;
        }
    }

    return i32Ret;
}


/**
  * @brief  Execute Erase XOM Region
  *
  * @param[in]  u32XomIndex  The XOM number. The value will always be 0 in M253 series.
  *
  * @return   XOM erase success or not.
  * @retval    0  Success
  * @retval   -1  Erase failed
  * @retval   -2  Invalid XOM number.
  *
  * @details Execute FMC_ISPCMD_PAGE_ERASE command to erase XOM.
  *
  * @note    g_FMC_i32ErrCode will be set to eFMC_ERRCODE_CMD_TIMEOUT if timeout.
  *          g_FMC_i32ErrCode will be set to eFMC_ERRCODE_INVALID_PARAM if wrong xom number is set.
  *          g_FMC_i32ErrCode will be set to eFMC_ERRCODE_CMD_FAIL if command fail.
  */
int32_t FMC_Erase_XOM(uint32_t u32XomIndex)
{
    int32_t i32Active;
    int32_t i32Err = 0;
    uint32_t u32Timeout;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;

    if (u32XomIndex >= 1UL)
    {
        g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_INVALID_PARAM;
        i32Err = -2;
    }

    i32Active = FMC_Is_XOM_Actived(u32XomIndex);

    if (i32Active != 0)
    {
        uint32_t u32Addr;
        u32Addr =  FMC->XOMR0STS0;
        FMC->ISPCMD  = FMC_ISPCMD_PAGE_ERASE;
        FMC->ISPADDR = u32Addr;
        FMC->ISPDAT  = 0x55AA03UL;
        FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;
#if ISBEN
        __ISB();
#endif
        u32Timeout = FMC_TIMEOUT_ERASE;

        do
        {
            if (u32Timeout == 0UL)
            {
                g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
                i32Err = -1;
                break;
            }

            u32Timeout--;
        } while (FMC->ISPTRG != 0UL);

        /* Check ISPFF flag to know whether erase OK or fail. */
        if ((FMC->ISPCTL & FMC_ISPCTL_ISPFF_Msk) != 0UL)
        {
            FMC->ISPCTL |= FMC_ISPCTL_ISPFF_Msk;
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_FAIL;
            i32Err = -1;
        }
    }
    else
    {
        g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_FAIL;
        i32Err = -1;
    }

    return i32Err;
}


/**
 * @brief      Flash page erase
 *
 * @param[in]  u32Addr  Flash address including APROM, LDROM, Data Flash, and CONFIG
 *
 * @retval      0 Success
 * @retval     -1 Erase failed
 *
 * @details    To do flash page erase. The target address could be APROM, LDROM, Data Flash, or CONFIG.
 *             The page size is 512 bytes.
 *
 * @note       g_FMC_i32ErrCode will be set to eFMC_ERRCODE_CMD_TIMEOUT if timeout.
 *             g_FMC_i32ErrCode will be set to eFMC_ERRCODE_CMD_FAIL if command fail.
 *
 */
int32_t FMC_Erase(uint32_t u32Addr)
{
    int32_t  i32Ret = 0;
    uint32_t u32Timeout;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;

    FMC->ISPCMD  = FMC_ISPCMD_PAGE_ERASE;
    FMC->ISPADDR = u32Addr;
    FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;
#if ISBEN
    __ISB();
#endif

    u32Timeout = FMC_TIMEOUT_ERASE;

    do
    {
        if (u32Timeout == 0UL)
        {
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
            return -1;
        }

        u32Timeout--;
    } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);

    /* Check ISPFF flag to know whether erase OK or fail. */
    if ((FMC->ISPCTL & FMC_ISPCTL_ISPFF_Msk) != 0UL)
    {
        FMC->ISPCTL |= FMC_ISPCTL_ISPFF_Msk;
        g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_FAIL;
        i32Ret = -1;
    }

    return i32Ret;
}


/**
 * @brief       Read 32-bit Data from specified address of flash
 *
 * @param[in]   u32Addr  Flash address include APROM, LDROM, Data Flash, and CONFIG
 *
 * @return      The data of specified address
 *
 * @details     To read word data from Flash include APROM, LDROM, Data Flash, and CONFIG.
 *
 * @note        g_FMC_i32ErrCode will be set to eFMC_ERRCODE_CMD_TIMEOUT if timeout.
 *
 */
uint32_t FMC_Read(uint32_t u32Addr)
{
    uint32_t u32Timeout;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;
    FMC->ISPCMD  = FMC_ISPCMD_READ;
    FMC->ISPADDR = u32Addr;
    FMC->ISPDAT  = 0u;
    FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;
#if ISBEN
    __ISB();
#endif

    u32Timeout = FMC_TIMEOUT_READ;

    do
    {
        if (u32Timeout == 0UL)
        {
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
            return 0xFFFFFFFFUL;
        }

        u32Timeout--;
    } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);

    return FMC->ISPDAT;
}



/**
 * @brief      Program 32-bit data into specified address of flash
 *
 * @param[in]  u32Addr  Flash address include APROM, LDROM, Data Flash, and CONFIG
 * @param[in]  u32Data  32-bit Data to program
 *
 *
 * @details    To program word data into Flash include APROM, LDROM, Data Flash, and CONFIG.
 *             The corresponding functions in CONFIG are listed in FMC section of Technical Reference Manual.
 *
 * @note       g_FMC_i32ErrCode will be set to eFMC_ERRCODE_CMD_TIMEOUT if timeout.
 *             g_FMC_i32ErrCode will be set to eFMC_ERRCODE_CMD_FAIL if command fail.
 *
 */
void FMC_Write(uint32_t u32Addr, uint32_t u32Data)
{
    uint32_t u32Timeout;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;
    FMC->ISPCMD  = FMC_ISPCMD_PROGRAM;
    FMC->ISPADDR = u32Addr;
    FMC->ISPDAT  = u32Data;
    FMC->ISPTRG  = FMC_ISPTRG_ISPGO_Msk;
#if ISBEN
    __ISB();
#endif

    u32Timeout = FMC_TIMEOUT_WRITE;

    do
    {
        if (u32Timeout == 0UL)
        {
            g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
            break;
        }

        u32Timeout--;
    } while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL);

    if ((FMC->ISPSTS & FMC_ISPSTS_ISPFF_Msk) != 0UL)
    {
        g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_FAIL;
    }
}


/**
 * @brief      Program Multi-Word data into specified address of flash
 *
 * @param[in]  u32Addr  Flash address include APROM, LDROM, Data Flash, and CONFIG
 * @param[in]  pu32Buf  A data pointer is point to a data buffer start address;
 *
 * @retval     eFMC_ERRCODE_SUCCESS: Write data success
 * @retval     eFMC_ERRCODE_INVALID_PARAM: Invalid buffer or address
 * @retval     eFMC_ERRCODE_CMD_TIMEOUT: Program timeout
 * @retval     eFMC_ERRCODE_CMD_FAIL: Program failed
 *
 * @details    To program multi-words data into Flash include APROM, LDROM, and CONFIG.
 *             The function needs to execute in SRAM.
 *
 * @note       Global error code g_FMC_i32ErrCode
 *             eFMC_ERRCODE_INVALID_PARAM: Invalid buffer or address
 *             eFMC_ERRCODE_CMD_TIMEOUT: Program timeout
 *             eFMC_ERRCODE_CMD_FAIL: Program failed
 *
 * @details    If multi-word programming is interrupted during state transition,
 *             this function restores the write pointer from MPADDR and retries from
 *             the interrupted position until the chunk is completed or an error occurs.
 *
 */
int32_t FMC_Write128(uint32_t u32Addr, const uint32_t pu32Buf[])
{
    uint32_t u32Timeout;
    uint32_t i;
    uint32_t u32BufIdx;
    uint32_t u32OnProg;
    uint32_t u32MPStatus = 0UL;

    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_SUCCESS;

    /* pu32Buf must be valid, u32Addr must be multiple of 16. */
    if ((pu32Buf == (const uint32_t *)NULL) || ((u32Addr % 16UL) != 0UL))
    {
        g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_INVALID_PARAM;
        return (int32_t)eFMC_ERRCODE_INVALID_PARAM;
    }

    u32BufIdx = 0;
    FMC->ISPCMD  = FMC_ISPCMD_MULTI_PROG;
    FMC->ISPADDR = u32Addr;

    do
    {
        int32_t i32ErrStatus = (int32_t)eFMC_ERRCODE_SUCCESS;

        u32OnProg = TRUE;
        FMC->MPDAT0 = pu32Buf[u32BufIdx];
        FMC->MPDAT1 = pu32Buf[u32BufIdx + 1UL];
        FMC->MPDAT2 = pu32Buf[u32BufIdx + 2UL];
        FMC->MPDAT3 = pu32Buf[u32BufIdx + 3UL];
        FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;
        u32BufIdx += 4UL;

        /* Max data length is FMC_MULTI_WORD_PROG_LEN bytes (FMC_MULTI_WORD_PROG_LEN/4 words) */
        for (i = u32BufIdx; i < (FMC_MULTI_WORD_PROG_LEN / 4UL); i += 4UL)
        {
            u32Timeout = FMC_TIMEOUT_WRITE;

            do
            {
                if ((FMC->MPSTS & FMC_MPSTS_MPBUSY_Msk) == 0UL)
                {
                    /* ISP multi-word programming is interrupted.
                     * Resume address is derived from MPADDR and retry starts from this position.
                     */
                    FMC->ISPADDR = (FMC->MPADDR + 8UL) & (~0xFUL);
                    u32BufIdx = (FMC->ISPADDR - u32Addr) / 4UL;
                    i32ErrStatus = (int32_t)eFMC_ERRCODE_PROG_INTERRUPTED;
                    break;
                }

                if (u32Timeout-- == 0UL)
                {
                    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
                    return (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
                }
            } while ((FMC->MPSTS & (FMC_MPSTS_D0_Msk | FMC_MPSTS_D1_Msk)) != 0UL);

            if (i32ErrStatus == (int32_t)eFMC_ERRCODE_SUCCESS)
            {
                /* Update new data for D0 and D1 */
                FMC->MPDAT0 = pu32Buf[i];
                FMC->MPDAT1 = pu32Buf[i + 1UL];
                u32Timeout = FMC_TIMEOUT_WRITE;

                do
                {
                    if ((FMC->MPSTS & FMC_MPSTS_MPBUSY_Msk) == 0UL)
                    {
                        /* ISP multi-word programming is interrupted.
                         * Resume address is derived from MPADDR and retry starts from this position.
                         */
                        FMC->ISPADDR = (FMC->MPADDR + 8UL) & (~0xFUL);
                        u32BufIdx = (FMC->ISPADDR - u32Addr) / 4UL;
                        i32ErrStatus = (int32_t)eFMC_ERRCODE_PROG_INTERRUPTED;
                        break;
                    }

                    if (u32Timeout-- == 0UL)
                    {
                        g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
                        return (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
                    }
                } while ((FMC->MPSTS & (FMC_MPSTS_D0_Msk | FMC_MPSTS_D1_Msk)) != 0UL);

                if (i32ErrStatus == (int32_t)eFMC_ERRCODE_SUCCESS)
                {
                    /* Update new data for D2 and D3 */
                    FMC->MPDAT2 = pu32Buf[i + 2UL];
                    FMC->MPDAT3 = pu32Buf[i + 3UL];

                    if ((i + 4UL) >= (FMC_MULTI_WORD_PROG_LEN / 4UL))
                    {
                        u32Timeout = FMC_TIMEOUT_WRITE;

                        do
                        {
                            u32MPStatus = FMC->MPSTS;

                            if (((u32MPStatus & FMC_MPSTS_MPBUSY_Msk) == 0UL) && ((u32MPStatus & (0xFUL << FMC_MPSTS_D0_Pos)) != 0UL))
                            {
                                /* Final in-flight data exists but MP engine is interrupted.
                                 * Recover address and continue in the next do-while iteration.
                                 */
                                FMC->ISPADDR = (FMC->MPADDR + 8UL) & (~0xFUL);
                                u32BufIdx = (FMC->ISPADDR - u32Addr) / 4UL;
                                i32ErrStatus = (int32_t)eFMC_ERRCODE_PROG_INTERRUPTED;
                                break;
                            }

                            if (u32Timeout-- == 0UL)
                            {
                                g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
                                return (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
                            }
                        } while ((u32MPStatus & (0xFUL << FMC_MPSTS_D0_Pos)) != 0UL);
                    }
                }
            }

            if (i32ErrStatus != (int32_t)eFMC_ERRCODE_SUCCESS)
            {
                if (FMC_GET_FAIL_FLAG() != 0UL)
                {
                    FMC_CLR_FAIL_FLAG();
                    i32ErrStatus = (int32_t)eFMC_ERRCODE_CMD_FAIL;
                    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_FAIL;
                }

                break;
            }
        }

        /* Only stop retry loop when this chunk is not in interrupted-retry state. */
        if (i32ErrStatus != (int32_t)eFMC_ERRCODE_PROG_INTERRUPTED)
        {
            u32OnProg = FALSE;
            u32Timeout = FMC_TIMEOUT_WRITE;

            while ((FMC->ISPSTS & FMC_ISPSTS_ISPBUSY_Msk) != 0UL)
            {
                if (u32Timeout-- == 0UL)
                {
                    g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
                    return (int32_t)eFMC_ERRCODE_CMD_TIMEOUT;
                }
            }
        }
    } while (u32OnProg != 0UL);

    if (FMC_GET_FAIL_FLAG() != 0UL)
    {
        FMC_CLR_FAIL_FLAG();
        g_FMC_i32ErrCode = (int32_t)eFMC_ERRCODE_CMD_FAIL;
        return (int32_t)eFMC_ERRCODE_CMD_FAIL;
    }

    return (int32_t)eFMC_ERRCODE_SUCCESS;
}

/** @} end of group FMC_EXPORTED_FUNCTIONS */

/** @} end of group FMC_Driver */

/** @} end of group Standard_Driver */
