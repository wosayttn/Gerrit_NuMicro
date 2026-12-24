/**************************************************************************//**
 * @file     pqc.c
 * @version  V1.00
 * @brief    Post-Quantum Cryptography Accelerator driver source file
 *
 * @copyright SPDX-License-Identifier: Apache-2.0
 * @copyright Copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

#include "NuMicro.h"

/** @addtogroup Standard_Driver Standard Driver
    @{
*/

/** @addtogroup PQC_Driver PQC Driver
    @{
*/

/** @addtogroup PQC_EXPORTED_FUNCTIONS PQC Exported Functions
    @{
*/

/**
  * @brief      Set the MLC SEED0 value.
  * @param[in]  pu32In Pointer to eight 32-bit words containing the 256-bit
  *                    randomness or seed. Word 0 is written to MLC_SEED0_0
  *                    and word 7 is written to MLC_SEED0_7.
  * @retval     MLC_OK The SEED0 registers were written.
  * @details    This function writes all eight MLC SEED0 registers. The caller
  *             must provide a valid pointer to at least eight words.
  */
int32_t PQC_Set_SEED0(uint32_t pu32In[8])
{
    PQC->MLC_SEED0_0 = pu32In[0];
    PQC->MLC_SEED0_1 = pu32In[1];
    PQC->MLC_SEED0_2 = pu32In[2];
    PQC->MLC_SEED0_3 = pu32In[3];
    PQC->MLC_SEED0_4 = pu32In[4];
    PQC->MLC_SEED0_5 = pu32In[5];
    PQC->MLC_SEED0_6 = pu32In[6];
    PQC->MLC_SEED0_7 = pu32In[7];


    return MLC_OK;
}

/**
  * @brief      Set the MLC SEED1 value.
  * @param[in]  pu32In Pointer to eight 32-bit words containing the 256-bit
  *                    randomness or seed. Word 0 is written to MLC_SEED1_0
  *                    and word 7 is written to MLC_SEED1_7.
  * @retval     MLC_OK The SEED1 registers were written.
  * @details    This function writes all eight MLC SEED1 registers. The caller
  *             must provide a valid pointer to at least eight words.
  */
int32_t PQC_Set_SEED1(uint32_t pu32In[8])
{
    PQC->MLC_SEED1_0 = pu32In[0];
    PQC->MLC_SEED1_1 = pu32In[1];
    PQC->MLC_SEED1_2 = pu32In[2];
    PQC->MLC_SEED1_3 = pu32In[3];
    PQC->MLC_SEED1_4 = pu32In[4];
    PQC->MLC_SEED1_5 = pu32In[5];
    PQC->MLC_SEED1_6 = pu32In[6];
    PQC->MLC_SEED1_7 = pu32In[7];

    return MLC_OK;
}

/**
  * @brief      Set MLC DMA address 0.
  * @param[in]  u32Addr Start address of the input or output data in system memory.
  * @retval     MLC_OK The MLC_ADDR0 register was written.
  * @details    The address must be aligned on a 32-bit boundary. Address bits
  *             [1:0] are ignored by the hardware.
  */
int32_t PQC_Set_ADDR0(uint32_t u32Addr)
{
    PQC->MLC_ADDR0 = u32Addr;

    return MLC_OK;
}

/**
  * @brief      Set MLC DMA address 1.
  * @param[in]  u32Addr Start address of the input or output data in system memory.
  * @retval     MLC_OK The MLC_ADDR1 register was written.
  * @details    The address must be aligned on a 32-bit boundary. Address bits
  *             [1:0] are ignored by the hardware.
  */
int32_t PQC_Set_ADDR1(uint32_t u32Addr)
{
    PQC->MLC_ADDR1 = u32Addr;

    return MLC_OK;
}

/**
  * @brief      Set MLC DMA address 2.
  * @param[in]  u32Addr Start address of the input or output data in system memory.
  * @retval     MLC_OK The MLC_ADDR2 register was written.
  * @details    The address must be aligned on a 32-bit boundary. Address bits
  *             [1:0] are ignored by the hardware.
  */
int32_t PQC_Set_ADDR2(uint32_t u32Addr)
{
    PQC->MLC_ADDR2 = u32Addr;

    return MLC_OK;
}

/**
  * @brief      Set MLC DMA address 3.
  * @param[in]  u32Addr Start address of the input or output data in system memory.
  * @retval     MLC_OK The MLC_ADDR3 register was written.
  * @details    The address must be aligned on a 32-bit boundary. Address bits
  *             [1:0] are ignored by the hardware.
  */
int32_t PQC_Set_ADDR3(uint32_t u32Addr)
{
    PQC->MLC_ADDR3 = u32Addr;

    return MLC_OK;
}

/**
  * @brief      Configure the MLC operation mode and parameter set.
  * @param[in]  u32Mode MLC operation mode. Select an ML-KEM mode when u32Fips
  *                     is an ML-KEM parameter set, or an ML-DSA mode when
  *                     u32Fips is an ML-DSA parameter set:
  *                     - \ref MLC_MODE_MLKEM_KEYGEN
  *                     - \ref MLC_MODE_MLKEM_ENCAPS
  *                     - \ref MLC_MODE_MLKEM_DECAPS
  *                     - \ref MLC_MODE_MLDSA_KEYGEN
  *                     - \ref MLC_MODE_MLDSA_SIGN
  *                     - \ref MLC_MODE_MLDSA_VERIFY
  * @param[in]  u32Fips MLC parameter-set selection:
  *                     - \ref MLC_FIPS_MLKEM_512
  *                     - \ref MLC_FIPS_MLKEM_768
  *                     - \ref MLC_FIPS_MLKEM_1024
  *                     - \ref MLC_FIPS_MLDSA_44
  *                     - \ref MLC_FIPS_MLDSA_65
  *                     - \ref MLC_FIPS_MLDSA_87
  * @retval     MLC_OK The MODE and FIPS fields were written.
  * @details    This function writes a new MLC_CTL value containing only the
  *             requested MODE and FIPS fields; it does not start the engine.
  *             The function does not validate the mode and parameter-set pair.
  */
int32_t PQC_Set_ModeFips(uint32_t u32Mode, uint32_t u32Fips)
{
    uint32_t mlc_ctl;

    /* The caller is responsible for supplying a compatible mode and FIPS pair. */
    
    mlc_ctl = (u32Mode << PQC_MLC_CTL_MODE_Pos) | (u32Fips << PQC_MLC_CTL_FIPS_Pos);

    /* Starting the MLC engine is intentionally handled by PQC_Start(). */
    
    PQC->MLC_CTL = mlc_ctl;

    return MLC_OK;
}

/**
  * @brief      Start the configured MLC operation.
  * @param[in]  isExternlMU External Mu selection.
  *                         - \ref MLC_USE_EXTERNALMU uses a user-provided Mu.
  *                         - \ref MLC_NOT_EXTERNALMU generates Mu internally.
  * @retval     MLC_OK The START command was written to MLC_CTL.
  * @details    A nonzero isExternlMU value sets both EXTERNALMU and MLAST;
  *             zero clears both fields. The function preserves the other
  *             readable MLC_CTL fields and then writes the START command.
  */
int32_t PQC_Start(uint32_t isExternlMU)
{
    uint32_t mlc_ctl;
    uint32_t fips;
    
    mlc_ctl = PQC->MLC_CTL;

    if(isExternlMU)
    {
        mlc_ctl |= PQC_MLC_CTL_EXTERNALMU_Msk;
        mlc_ctl |= PQC_MLC_CTL_MLAST_Msk;
    }
    else
    {
        mlc_ctl &= ~PQC_MLC_CTL_EXTERNALMU_Msk;
        mlc_ctl &= ~ PQC_MLC_CTL_MLAST_Msk;
    }
    
    mlc_ctl |= PQC_MLC_CTL_START_Msk;
    
    PQC->MLC_CTL = mlc_ctl;

    return MLC_OK;
}

/**
  * @brief      Request the MLC engine to stop.
  * @retval     MLC_OK The STOP command was written to MLC_CTL.
  * @details    This function preserves the readable MLC_CTL fields and sets
  *             the write-only STOP command bit. It does not wait for the
  *             engine to become idle.
  */
int32_t PQC_Stop(void)
{
    uint32_t mlc_ctl;
        
    mlc_ctl = PQC->MLC_CTL;
    
    mlc_ctl |= PQC_MLC_CTL_STOP_Msk;
    
    PQC->MLC_CTL = mlc_ctl;

    return MLC_OK;
}

/**
  * @brief      Set the ML-DSA DMA source-message byte count.
  * @param[in]  u32ByteCnt Source-message length in bytes. The value is stored
  *                        in the 32-bit MLC_MCNT register and must be nonzero.
  * @retval     MLC_OK   The MLC_MCNT register was written.
  * @retval     MLC_FAIL u32ByteCnt was zero; the register was not written.
  * @details    MLC_MCNT supplies the source-message byte count when the ML-DSA
  *             engine reads a message through DMA.
  */
int32_t PQC_Set_MLC_MCNT(uint32_t u32ByteCnt)
{
    if(u32ByteCnt)
        PQC->MLC_MCNT = u32ByteCnt;
    else
        return MLC_FAIL;

    return MLC_OK;
}

/**
  * @brief      Set the ML-KEM/DSA key generation d or ksi source to KS of SRAM.
  * @param[in]  u32KeyCnt  key number of d or ksi in key store.
  * @retval     MLC_OK   The MLC_KSCTL register was written.
  * @details    Set d or ksi read form KS in SRAM.
  */
int32_t PQC_Set_MLC_KSCTL_SRAM(uint32_t u32KeyNum)
{
    
    uint32_t mlksctl;

    mlksctl = u32KeyNum | (MLC_KS_RSRCK_KS<<PQC_MLC_KSCTL_RSRCK_Pos) | (MLC_KS_RSSRCK_SRAM<<PQC_MLC_KSCTL_RSSRCK_Pos);

    PQC->MLC_KSCTL = mlksctl;

    return MLC_OK;
}


/**
  * @brief      Configure and immediately start an MLC operation.
  * @param[in]  u32Mode MLC operation mode. Use the ML-KEM mode constants with
  *                     an ML-KEM parameter set and the ML-DSA mode constants
  *                     with an ML-DSA parameter set.
  * @param[in]  u32Fips MLC parameter-set selection. Use one of
  *                     \ref MLC_FIPS_MLKEM_512, \ref MLC_FIPS_MLKEM_768,
  *                     \ref MLC_FIPS_MLKEM_1024, \ref MLC_FIPS_MLDSA_44,
  *                     \ref MLC_FIPS_MLDSA_65, or \ref MLC_FIPS_MLDSA_87.
  * @param[in]  isMLast Last-cascade selection. A nonzero value marks the
  *                     operation as the final message cascade; zero clears
  *                     the MLAST field.
  * @param[in]  isExternlMU External Mu selection. A nonzero value uses a
  *                         user-provided Mu; zero generates Mu internally.
  * @retval     MLC_OK The control value and START command were written.
  * @details    This function constructs MLC_CTL from MODE, FIPS, MLAST, and
  *             EXTERNALMU, sets START, and writes the result in one operation.
  *             It does not validate the mode and parameter-set pair or wait
  *             for the operation to complete.
  */
int32_t PQC_Run(uint32_t u32Mode, uint32_t u32Fips, uint32_t isMLast, uint32_t isExternlMU)
{
    uint32_t mlc_ctl;

    /* The caller is responsible for supplying a compatible mode and FIPS pair. */
    
    mlc_ctl = (u32Mode << PQC_MLC_CTL_MODE_Pos) | (u32Fips << PQC_MLC_CTL_FIPS_Pos);

    if(isMLast) /* Mark the final message-cascade round. */
    {
        mlc_ctl |= PQC_MLC_CTL_MLAST_Msk;
    }
    else
    {
        mlc_ctl &= ~ PQC_MLC_CTL_MLAST_Msk;
    }
    
    if(isExternlMU)
    {
        mlc_ctl |= PQC_MLC_CTL_EXTERNALMU_Msk;
    }
    else
    {
        mlc_ctl &= ~PQC_MLC_CTL_EXTERNALMU_Msk;
    }
    

    mlc_ctl |= PQC_MLC_CTL_START_Msk;
    
    PQC->MLC_CTL = mlc_ctl;

    return MLC_OK;
}

/**
  * @brief      Get the MLC_STS0 register content.
  * @retval     The content of the MLC_STS0 register.
  */
uint32_t PQC_Get_MLCSTS0()
{

    /* Get MLC_STS0 register content. */
    return PQC->MLC_STS0;
   
}


/** @} end of group PQC_EXPORTED_FUNCTIONS */
/** @} end of group PQC_Driver */
/** @} end of group Standard_Driver */
