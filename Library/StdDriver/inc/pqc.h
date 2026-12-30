/**************************************************************************//**
 * @file     pqc.h
 * @version  V0.10
 * @brief    Post-Quantum Cryptography Accelerator driver header file
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 ******************************************************************************/

#ifndef __PQC_H__
#define __PQC_H__

#ifdef __cplusplus
extern "C"
{
#endif

/** @addtogroup Standard_Driver Standard Driver
  @{
*/

/** @addtogroup PQC_Driver PQC Driver
  @{
*/

/** @addtogroup PQC_EXPORTED_CONSTANTS PQC Exported Constants
  @{
*/

#define MLC_MODE_MLKEM_KEYGEN       0UL    /*!< MLC operation mode for the ML-KEM internal key-generation algorithm. \hideinitializer */
#define MLC_MODE_MLKEM_ENCAPS       1UL    /*!< MLC operation mode for the ML-KEM internal encapsulation algorithm.  \hideinitializer */
#define MLC_MODE_MLKEM_DECAPS       2UL    /*!< MLC operation mode for the ML-KEM internal decapsulation algorithm.  \hideinitializer */

#define MLC_MODE_MLDSA_KEYGEN       0UL    /*!< MLC operation mode for the ML-DSA internal key-generation algorithm. \hideinitializer */
#define MLC_MODE_MLDSA_SIGN         1UL    /*!< MLC operation mode for the ML-DSA internal signing algorithm.        \hideinitializer */
#define MLC_MODE_MLDSA_VERIFY       2UL    /*!< MLC operation mode for the ML-DSA internal verification algorithm.   \hideinitializer */

#define MLC_FIPS_MLKEM_512          0UL    /*!< Selects the FIPS 203 ML-KEM-512 parameter set.  \hideinitializer */
#define MLC_FIPS_MLKEM_768          1UL    /*!< Selects the FIPS 203 ML-KEM-768 parameter set.  \hideinitializer */
#define MLC_FIPS_MLKEM_1024         2UL    /*!< Selects the FIPS 203 ML-KEM-1024 parameter set. \hideinitializer */
#define MLC_FIPS_MLDSA_44           4UL    /*!< Selects the FIPS 204 ML-DSA-44 parameter set.   \hideinitializer */
#define MLC_FIPS_MLDSA_65           5UL    /*!< Selects the FIPS 204 ML-DSA-65 parameter set.   \hideinitializer */
#define MLC_FIPS_MLDSA_87           6UL    /*!< Selects the FIPS 204 ML-DSA-87 parameter set.   \hideinitializer */

#define MLC_KS_OWNER_AES            0UL    /*!< Selects AES as the key-store owner.  \hideinitializer */
#define MLC_KS_OWNER_HMAC           1UL    /*!< Selects HMAC as the key-store owner. \hideinitializer */
#define MLC_KS_OWNER_ECC            4UL    /*!< Selects ECC as the key-store owner.  \hideinitializer */
#define MLC_KS_OWNER_CPU            5UL    /*!< Selects the CPU as the key-store owner. \hideinitializer */

#define MLC_KS_WSDST_SRAM           0UL    /*!< Selects key-store SRAM as the write destination. \hideinitializer */
#define MLC_KS_WSDST_FLASH          1UL    /*!< Selects key-store Flash as the write destination. \hideinitializer */
#define MLC_KS_WSDST_OTP            2UL    /*!< Selects key-store OTP as the write destination.   \hideinitializer */

#define MLC_KS_RSSRCK_SRAM          0UL    /*!< Selects key-store read d or ksi from SRAM.  \hideinitializer */
#define MLC_KS_RSSRCK_FLASH         1UL    /*!< Selects key-store read d or ksi from FLASH. \hideinitializer */
#define MLC_KS_RSSRCK_OTP           2UL    /*!< Selects key-store read d or ksi from OTP.   \hideinitializer */

#define MLC_KS_RSRCK_SEED0          0UL    /*!< Selects d or ksi read source is from SEED0 register.  \hideinitializer */
#define MLC_KS_RSRCK_KS             1UL    /*!< Selects d or ksi read source is from key-store.       \hideinitializer */

#define MLC_OK                    ( 0L)    /*!< MLC driver operation completed successfully. */
#define MLC_FAIL                  (-1L)    /*!< MLC driver operation failed. */
#define MLC_TIMEOUT               (-2L)    /*!< MLC driver operation was aborted because of a timeout. */

#define MLC_USE_EXTERNALMU        (1U)     /*!< Uses a user-provided Mu value for an ML-DSA operation. */
#define MLC_NOT_EXTERNALMU        (0L)     /*!< Generates the Mu value internally for an ML-DSA operation. */

#define MLC_IS_MLAST              (1U)     /*!< Set MLAST for an ML-DSA operation. */
#define MLC_NOT_MLAST             (0L)     /*!< Not set MLAST an ML-DSA operation. */




/** @} end of group PQC_EXPORTED_CONSTANTS */



/** @addtogroup PQC_EXPORTED_MACROS
  @{
*/

/* No function-like PQC driver macros are currently exported. */
/** @} end of group PQC_EXPORTED_MACROS */


/** @addtogroup PQC_EXPORTED_VARIABLES
  @{
*/
/* No PQC driver variables are currently exported. */
/** @} end of group PQC_EXPORTED_VARIABLES */


/** @addtogroup PQC_EXPORTED_FUNCTIONS
  @{
*/
/**************************************************************************//**
 * @brief    PQC driver function declarations
 * @details  The functions below configure the MLC seed, DMA addresses,
 *           operation parameters, message length, and engine control.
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

int32_t PQC_Set_SEED0(uint32_t pu32In[8]);
int32_t PQC_Set_SEED1(uint32_t pu32In[8]);
int32_t PQC_Set_ADDR0(uint32_t u32Addr);
int32_t PQC_Set_ADDR1(uint32_t u32Addr);
int32_t PQC_Set_ADDR2(uint32_t u32Addr);
int32_t PQC_Set_ADDR3(uint32_t u32Addr);
int32_t PQC_Set_MLC_MCNT(uint32_t u32ByteCnt);
int32_t PQC_Set_MLC_KSCTL_SRAM(uint32_t u32KeyNum);
int32_t PQC_Set_ModeFips(uint32_t u32Mode, uint32_t u32Fips);//will phase out in future releases, use PQC_Run() instead
int32_t PQC_Start(uint32_t isExternlMU);//will phase out in future releases, use PQC_Run() instead
int32_t PQC_Run(uint32_t u32Mode, uint32_t u32Fips, uint32_t isMLast, uint32_t isExternlMU);
int32_t PQC_Stop(void);
uint32_t PQC_Get_MLCSTS0(void);

/** @} end of group PQC_EXPORTED_FUNCTIONS */
/** @} end of group PQC_Driver */
/** @} end of group Standard_Driver */

/** @} end of group PQC_EXPORTED_FUNCTIONS */

/** @} end of group PQC_Driver */

/** @} end of group Standard_Driver */

#ifdef __cplusplus
}
#endif

#endif  /* __PQC_H__ */
