/**************************************************************************//**
 * @file     fvc.c
 * @version  V3.00
 * @brief    FVC driver source file
 *
 * @copyright SPDX-License-Identifier: Apache-2.0
 * @copyright Copyright (C) 2020 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/
#include "NuMicro.h"

/** @addtogroup Standard_Driver Standard Driver
  @{
*/

/** @addtogroup FVC_Driver FVC Driver
  @{
*/


/** @addtogroup FVC_EXPORTED_FUNCTIONS FVC Exported Functions
  @{
*/


/**
  * @brief      Initial firmware version counter
  * @param      None
  * @retval     0       Successful
  * @retval     -1      Failed
  * @details    FVC needs to be initialed before using it. This function is used to initial the FVC.
  *
  */
/**
  * @brief Wait for an FVC operation to finish.
  * @retval 0 Ready for access.
  * @retval -1 Polling budget exhausted.
  */
int32_t FVC_WaitIdle(void)
{
    uint32_t u32Timeout = 0x100000U;
    while ((FVC->STS & FVC_STS_BUSY_Msk) != 0U)
    {
        __NOP();
        if (--u32Timeout == 0U)
            return -1;
    }
    return 0;
}

int32_t FVC_Open(void)
{
    uint32_t u32Timeout;

    if (FVC_WaitIdle() != 0)
    {
        /* Accept an operation that completed as the polling budget expired. */
        if ((FVC->STS & FVC_STS_BUSY_Msk) != 0U)
            return -1;
    }

    /* Just return when it is ready */
    if (FVC->STS & FVC_STS_RDY_Msk)
    {
        return 0;
    }

    /* Init FVC */
    FVC->CTL = FVC_WVCODE | FVC_CTL_INIT_Msk;

    /* Waiting for ready */
    u32Timeout = 0x400000U;
    while ((FVC->STS & FVC_STS_RDY_Msk) == 0U)
    {
        if (u32Timeout-- == 0U)
        {
            /* Init timeout. */
            return -2;
        }
    }

    return 0;
}



/**
  * @brief      Enable anti version rollback
  * @param      None
  * @retval     0       Successful
  * @retval     -1      Failed
  * @details    FVC can limit the version number to be increased only to avoid version rollback.
  *             This function is used to enable it.
  *
  */
int32_t FVC_EnableMonotone(void)
{
    if (FVC_WaitIdle() != 0)
        return -1;
    FVC->CTL = FVC_WVCODE | FVC_CTL_MONOEN_Msk;

    return FVC_WaitIdle();
}

/**
  * @brief      Set non-volatile version counter
  * @param[in]  u32NvcIdx    Index number of non-volatile version counter. It could be 0, 1, 4, 5.
  * @param[in]  u32Cnt       Version Number. It could be 0~63 for u32NvcIdx=0, 1, and 0~255 for u32NvcIdx=4, 5
  * @retval     0       Successful
  * @retval     -1      Failed
  * @details    Set non-volatile version counter
  *
  */
int32_t FVC_SetNVC(uint32_t u32NvcIdx, uint32_t u32Cnt)
{
    if(u32NvcIdx < 2)
    {
        if(u32Cnt >= 64)
            /* The counter value is out of range */
            return -1;
    }
    else if(u32NvcIdx < 4)
        return -1;
    else if(u32NvcIdx < 6)
    {
        /* The counter value is out of range */
        if(u32Cnt >= 256)
            /* The counter value is out of range */
            return -1;
    }
    else
        return -1;

    if (FVC_WaitIdle() != 0)
        return -1;
    FVC_NVC_REG(u32NvcIdx) = (FVC_NVC_REG(u32NvcIdx) << 16) | (u32Cnt & 0xfful);
    if (FVC_WaitIdle() != 0)
        return -1;
    if(FVC_NVC_REG(u32NvcIdx) != u32Cnt)
        return -1;

    return 0;
}


/**
  * @brief      Get non-volatile version counter
  * @param[in]  u32NvcIdx    Index number of non-volatile version counter. It could be 0, 1, 4, 5.
  * @retval     the version counter
  * @retval     -1      Failed
  * @details    Get non-volatile version counter
  *
  */
int32_t FVC_GetNVC(uint32_t u32NvcIdx)
{
    if((u32NvcIdx == 2) || (u32NvcIdx == 3) || (u32NvcIdx > 5))
        return -1;

    return FVC_NVC_REG(u32NvcIdx);
}

/**@}*/ /* end of group FVC_EXPORTED_FUNCTIONS */

/**@}*/ /* end of group FVC_Driver */

/**@}*/ /* end of group Standard_Driver */
