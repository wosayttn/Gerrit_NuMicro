/**************************************************************************//**
 * @file     scu.h
 * @version  V1.00
 * @brief    Secure Configuration Unit Driver Header
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/
#ifndef __SCU_H__
#define __SCU_H__

#ifdef __cplusplus
extern "C"
{
#endif


/** @addtogroup Standard_Driver Standard Driver
  @{
*/

/** @addtogroup SCU_Driver SCU Driver
  @{
*/

/** @addtogroup SCU_EXPORTED_CONSTANTS SCU Exported Constants
  @{
*/

#define SRAM0_BASE          ((uint32_t) 0x20000000UL)
#define SRAM0_SIZE          ((uint32_t) 0x00008000UL)
#define SRAM1_BASE          (SRAM0_BASE + SRAM0_SIZE)
#define SRAM1_SIZE          ((uint32_t) 0x00038000UL)
#define SRAM2_BASE          (SRAM1_BASE + SRAM1_SIZE)
#define SRAM2_SIZE          ((uint32_t) 0x00040000UL)
#define EBI_MEM_BASE        ((uint32_t) 0x60000000UL)
#define EBI_MEM_SIZE        ((uint32_t) 0x00100000UL)
#define EBI0_MEM_BASE       (EBI_MEM_BASE)
#define EBI1_MEM_BASE       (EBI0_MEM_BASE + EBI_MEM_SIZE)
#define EBI2_MEM_BASE       (EBI1_MEM_BASE + EBI_MEM_SIZE)

enum {
    MASTER_ID_CPU = 0,
    MASTER_ID_CRYPTO,
    MASTER_ID_PDMA0,
    MASTER_ID_PDMA1,
    MASTER_ID_SDH,
    MASTER_ID_HSUSBD,
    MASTER_ID_HSUSBH,
    MASTER_ID_CRC,
    MASTER_ID_EMAC,
    MASTER_ID_PQC,
    MASTER_ID_CNT
};

#define BBE_IDAUANS_WVERY_CODE  0x59475A00

#define DEF_SRAM_MAX_SEC_IDX            36
#define DEF_SRAM_SEC_8KB_START_ADDR     SRAM0_BASE
#define DEF_SRAM_SEC_8KB_SIZE           0x20000UL   // 8 KB * 16
#define DEF_SRAM_SEC_8KB_END_ADDR       (DEF_SRAM_SEC_8KB_START_ADDR + DEF_SRAM_SEC_8KB_SIZE)
#define DEF_SRAM_SEC_16KB_START_ADDR    (DEF_SRAM_SEC_8KB_END_ADDR)
#define DEF_SRAM_SEC_16KB_SIZE          0x40000UL   // 16 KB * 16
#define DEF_SRAM_SEC_16KB_END_ADDR      (DEF_SRAM_SEC_16KB_START_ADDR + DEF_SRAM_SEC_16KB_SIZE)
#define DEF_SRAM_SEC_32KB_START_ADDR    (DEF_SRAM_SEC_16KB_END_ADDR)
#define DEF_SRAM_SEC_32KB_SIZE          0x20000UL   // 32 KB * 4
#define DEF_SRAM_SEC_32KB_END_ADDR      (DEF_SRAM_SEC_32KB_START_ADDR + DEF_SRAM_SEC_32KB_SIZE)

#define DEF_REG_OFFSET      0x20000
#define DEF_BIT_OFFSET      0x1000

#define PVSRC_NULL          (0UL)
#define PVSRC_FLASH         (SCU_BASE + 0x40)           // 0
#define PVSRC_SRAM0         (SCU_BASE + 0x48)           // 1
#define PVSRC_SRAM1         (SCU_BASE + 0x50)           // 2
#define PVSRC_SRAM2         (SCU_BASE + 0x58)           // 3
#define PVSRC_APB0          (SCU_BASE + 0x60)           // 4
#define PVSRC_APB1          (SCU_BASE + 0x68)           // 5
#define PVSRC_EBI           (SCU_BASE + 0x70)           // 6
#define PVSRC_SYS           (SCU_BASE + 0x78)           // 7
#define PVSRC_GPIO          (SCU_BASE + 0x80)           // 8
#define PVSRC_FMC           (SCU_BASE + 0x88)           // 9
#define PVSRC_PDMA0         (SCU_BASE + 0x90)           // 10
#define PVSRC_PDMA1         (SCU_BASE + 0x98)           // 11
#define PVSRC_HSUSBH        (SCU_BASE + 0xA0)           // 12
#define PVSRC_HSUSBD        (SCU_BASE + 0xA8)           // 13
#define PVSRC_SDH0          (SCU_BASE + 0xB0)           // 14
#define PVSRC_EMAC0         (SCU_BASE + 0xB8)           // 15
#define PVSRC_CRC           (SCU_BASE + 0xC0)           // 16
#define PVSRC_CACHE         (SCU_BASE + 0xC8)           // 17
#define PVSRC_CANFD0        (SCU_BASE + 0xD0)           // 18
#define PVSRC_CANFD1        (SCU_BASE + 0xD8)           // 19
#define PVSRC_PQC           (SCU_BASE + 0xE0)           // 20
#define PVSRC_CRYPTO        (SCU_BASE + 0xE8)           // 21
#define PVSRC_SCU           (SCU_BASE + 0xF0)           // 22
#define PVSRC_KS            (SCU_BASE + 0xF8)           // 23
#define PVSRC_KDF           (SCU_BASE + 0x100)          // 24

#define PVA_NULL            (0UL)
#define PVA_ADDR(u32Addr)   ((u32Addr) + 0x4)  
#define PVA_FLASH           PVA_ADDR(PVSRC_FLASH)       // 0
#define PVA_SRAM0           PVA_ADDR(PVSRC_SRAM0)       // 1
#define PVA_SRAM1           PVA_ADDR(PVSRC_SRAM1)       // 2
#define PVA_SRAM2           PVA_ADDR(PVSRC_SRAM2)       // 3
#define PVA_APB0            PVA_ADDR(PVSRC_APB0)        // 4
#define PVA_APB1            PVA_ADDR(PVSRC_APB1)        // 5
#define PVA_EBI             PVA_ADDR(PVSRC_EBI)         // 6
#define PVA_SYS             PVA_ADDR(PVSRC_SYS)         // 7
#define PVA_GPIO            PVA_ADDR(PVSRC_GPIO)        // 8
#define PVA_FMC             PVA_ADDR(PVSRC_FMC)         // 9
#define PVA_PDMA0           PVA_ADDR(PVSRC_PDMA0)       // 10
#define PVA_PDMA1           PVA_ADDR(PVSRC_PDMA1)       // 11
#define PVA_HSUSBH          PVA_ADDR(PVSRC_HSUSBH)      // 12
#define PVA_HSUSBD          PVA_ADDR(PVSRC_HSUSBD)      // 13
#define PVA_SDH0            PVA_ADDR(PVSRC_SDH0)        // 14
#define PVA_EMAC0           PVA_ADDR(PVSRC_EMAC0)       // 15
#define PVA_CRC             PVA_ADDR(PVSRC_CRC)         // 16
#define PVA_CACHE           PVA_ADDR(PVSRC_CACHE)       // 17
#define PVA_CANFD0          PVA_ADDR(PVSRC_CANFD0)      // 18
#define PVA_CANFD1          PVA_ADDR(PVSRC_CANFD1)      // 19
#define PVA_PQC             PVA_ADDR(PVSRC_PQC)         // 20
#define PVA_CRYPTO          PVA_ADDR(PVSRC_CRYPTO)      // 21
#define PVA_SCU             PVA_ADDR(PVSRC_SCU)         // 22
#define PVA_KS              PVA_ADDR(PVSRC_KS)          // 23
#define PVA_KDF             PVA_ADDR(PVSRC_KDF)         // 24

/**
 * @details  Non-secure Attribution Definition.
 */
typedef enum NSATTR
{
    /******  PNNSET0 **********************************************************************************/
    PDMA0_Attr  =  8,
    SDH_Attr    = 13,
    EMAC_Attr   = 18,
    PDMA1_Attr  = 24,
    HSUSBD_Attr = 25,
    HSUSBH_Attr = 26,
    CRC_Attr    = 28,
    CACHE_Attr  = 29,


    /******  PNNSET1 **********************************************************************************/
    CANFD0_Attr = 32,
    CANFD1_Attr = 32 +  4,
    PQC_Attr    = 32 + 11,
    CRYPTO_Attr = 32 + 12,
    KDF_Attr    = 32 + 14,
    EBI_Attr    = 32 + 16,

    /******  PNNSET2 **********************************************************************************/
    RTC_Attr    = 64 +  1,
    WDT1_Attr   = 64 +  2,
    EADC0_Attr  = 64 +  3,
    ACMP01_Attr = 64 +  5,
    DAC_Attr    = 64 +  7,
    HSOTC_Attr  = 64 + 15,
    TMR01_Attr  = 64 + 16,
    TMR23_Attr  = 64 + 17,
    EPWM0_Attr  = 64 + 24,
    EPWM1_Attr  = 64 + 25,
    BPWM0_Attr  = 64 + 26,

    /******  PNNSET3 **********************************************************************************/
    QSPI0_Attr  = 96,
    SPI0_Attr   = 96 +  1,
    SPI1_Attr   = 96 +  2,
    SPI2_Attr   = 96 +  3,
    QSPI1_Attr  = 96 +  9,
    UART0_Attr  = 96 + 16,
    UART1_Attr  = 96 + 17,
    UART2_Attr  = 96 + 18,
    UART3_Attr  = 96 + 19,
    UART4_Attr  = 96 + 20,

    /******  PNNSET4 **********************************************************************************/
    I2C0_Attr   = 128,
    I2C1_Attr   = 128 +  1,
    I3C0_Attr   = 128 +  6,
    I3C1_Attr   = 128 +  7,
    LLSI0_Attr  = 128 +  8,
    LLSI1_Attr  = 128 +  9,
    ELLSI0_Attr = 128 + 10,
    ELLSI1_Attr = 128 + 11,
    SC_Attr     = 128 + 16,
    WWDT1_Attr  = 128 + 24,

    /******  PNNSET5 **********************************************************************************/
    ECAP0_Attr  = 160 + 20,
    ECAP1_Attr  = 160 + 21,
    TRNG_Attr   = 160 + 25,
    LCD_Attr    = 160 + 25,

    /******  PNNSET6 **********************************************************************************/
    PSIO_Attr   = 192 +  3,
    USCI0_Attr  = 192 + 16
} NSATTR_T;


/** @} end of group SCU_EXPORTED_CONSTANTS */


/** @addtogroup SCU_EXPORTED_FUNCTIONS SCU Exported Functions
  @{
*/

/**
  * @brief      Set peripheral non-secure attribution
  *
  * @param[in]  nsattr     The secure/non-secure attribution of specified module.
                           The possible value could be refer to \ref NSATTR.
  *
  * @return     None
  *
  * @details    This macro is used to set a peripheral to be non-secure peripheral.
  *
  */
#define SCU_SET_PNSSET(nsattr)   { SCU->PNSSET[(nsattr)/32] |= (1 << ((nsattr) & 0x1fUL)); }

/**
 * @brief       Get peripheral secure/non-secure attribution
 *
  * @param[in]  nsattr     The secure/non-secure attribution of specified module.
                           The possible value could be refer to \ref NSATTR.
 *
 * @return      The secure/non-secure attribution of specified peripheral.
 * @retval      0 The peripheral is secure
 * @retval      1 The peripheral is non-secure
 *
 * @details     This macro gets the peripheral secure/non-secure attribution.
 */
#define SCU_GET_PNSSET(nsattr)   ((SCU->PNSSET[(nsattr)/32] >> ((nsattr) & 0x1fUL)) & 1UL)


/**
 * @brief       Set secure/non-secure attribution of specified GPIO pin
 *
 * @param[in]   port        GPIO Port. It could be PA, PB, PC, PD, PE, PF, PG and PH.
 * @param[in]   bitmask     Bit mask of each bit. 0 is secure. 1 is non-secure.
 *
 * @return      None
 *
 * @details     This macro sets GPIO pin secure/non-secure attribution.
 */
#define SCU_SET_IONSSET(port, bitmask)   (SCU->IONSSET[((uint32_t)(port)-(GPIOA_BASE))/0x40] = (bitmask))


/**
 * @brief       Get secure/non-secure attribution of specified GPIO port
 *
 * @param[in]   port        GPIO Port. It could be PA, PB, PC, PD, PE, PF, PG and PH.
 *
 * @return      The secure/non-secure attribution of the port.
 * @retval      0 The relative bit of specified IO port is secure
 * @retval      1 The relative bit of specified IO port is non-secure
 *
 * @details     This macro gets IO secure/non-secure attribution of specified IO port.
 */
#define SCU_GET_IONSSET(port)   (SCU->IONSSET[((uint32_t)(port) - (GPIOA_BASE))/0x40])


/**
 * @brief       Enable sercure violation interrupts
 *
 * @param[in]   mask    The mask of each secure violation interrupt source
 *              - \ref SCU_SVIEN_FLASHIEN_Msk
 *              - \ref SCU_SVIEN_SRAM0IEN_Msk
 *              - \ref SCU_SVIEN_SRAM1IEN_Msk
 *              - \ref SCU_SVIEN_SRAM2IEN_Msk
 *              - \ref SCU_SVIEN_APB0IEN_Msk
 *              - \ref SCU_SVIEN_APB1IEN_Msk
 *              - \ref SCU_SVIEN_EBIIEN_Msk
 *              - \ref SCU_SVIEN_SYSIEN_Msk
 *              - \ref SCU_SVIEN_GPIOIEN_Msk
 *              - \ref SCU_SVIEN_FMCIEN_Msk
 *              - \ref SCU_SVIEN_PDMA0IEN_Msk
 *              - \ref SCU_SVIEN_PDMA1IEN_Msk
 *              - \ref SCU_SVIEN_HSUSBHIEN_Msk
 *              - \ref SCU_SVIEN_HSUSBDIEN_Msk
 *              - \ref SCU_SVIEN_SDHIEN_Msk
 *              - \ref SCU_SVIEN_EMACIEN_Msk
 *              - \ref SCU_SVIEN_CRCIEN_Msk
 *              - \ref SCU_SVIEN_CACHEIEN_Msk
 *              - \ref SCU_SVIEN_CANFD0IEN_Msk
 *              - \ref SCU_SVIEN_CANFD1IEN_Msk
 *              - \ref SCU_SVIEN_PQCIEN_Msk
 *              - \ref SCU_SVIEN_CRYPTOIEN_Msk
 *              - \ref SCU_SVIEN_SCUIEN_Msk
 *              - \ref SCU_SVIEN_KSIEN_Msk
 *              - \ref SCU_SVIEN_KDFIEN_Msk
 *
 * @return      None
 *
 * @details     This macro is used to enable secure violation interrupt of SCU.
 *              The secure violation interrupt could be used to detect attack of secure elements.
 */
#define SCU_ENABLE_INT(mask)    (SCU->SVIEN |= (mask))


/**
 * @brief       Disable sercure violation interrupts
 *
 * @param[in]   mask    The mask of each secure violation interrupt source
 *              - \ref SCU_SVIEN_FLASHIEN_Msk
 *              - \ref SCU_SVIEN_SRAM0IEN_Msk
 *              - \ref SCU_SVIEN_SRAM1IEN_Msk
 *              - \ref SCU_SVIEN_SRAM2IEN_Msk
 *              - \ref SCU_SVIEN_APB0IEN_Msk
 *              - \ref SCU_SVIEN_APB1IEN_Msk
 *              - \ref SCU_SVIEN_EBIIEN_Msk
 *              - \ref SCU_SVIEN_SYSIEN_Msk
 *              - \ref SCU_SVIEN_GPIOIEN_Msk
 *              - \ref SCU_SVIEN_FMCIEN_Msk
 *              - \ref SCU_SVIEN_PDMA0IEN_Msk
 *              - \ref SCU_SVIEN_PDMA1IEN_Msk
 *              - \ref SCU_SVIEN_HSUSBHIEN_Msk
 *              - \ref SCU_SVIEN_HSUSBDIEN_Msk
 *              - \ref SCU_SVIEN_SDHIEN_Msk
 *              - \ref SCU_SVIEN_EMACIEN_Msk
 *              - \ref SCU_SVIEN_CRCIEN_Msk
 *              - \ref SCU_SVIEN_CACHEIEN_Msk
 *              - \ref SCU_SVIEN_CANFD0IEN_Msk
 *              - \ref SCU_SVIEN_CANFD1IEN_Msk
 *              - \ref SCU_SVIEN_PQCIEN_Msk
 *              - \ref SCU_SVIEN_CRYPTOIEN_Msk
 *              - \ref SCU_SVIEN_SCUIEN_Msk
 *              - \ref SCU_SVIEN_KSIEN_Msk
 *              - \ref SCU_SVIEN_KDFIEN_Msk
 *
 * @return      None
 *
 * @details     This macro is used to disable secure violation interrupt of SCU.
 *
 */
#define SCU_DISABLE_INT(mask)    (SCU->SVIEN &= (~(mask)))


/**
  * @brief    Get secure violation interrupt status
  *
  * @param    mask  The interrupt flag mask bit
  *
  * @return   The value of SCU_SVINTSTS register
  *
  * @details  Return interrupt flag of SCU_SVINTSTS register.
  *
  */
#define SCU_GET_INT_FLAG(mask)         (SCU->SVINTSTS&(mask))

/**
 * @brief      Clear secure violation interrupt flag
 *
 * @param[in]  flag The combination of the specified interrupt flags.
 *             Each bit corresponds to a interrupt source.
 *             This parameter decides which interrupt flags will be cleared.
 *              - \ref SCU_SVINTSTS_FLASHIF_Msk
 *              - \ref SCU_SVINTSTS_SRAM0IF_Msk
 *              - \ref SCU_SVINTSTS_SRAM1IF_Msk
 *              - \ref SCU_SVINTSTS_SRAM2IF_Msk
 *              - \ref SCU_SVINTSTS_APB0IF_Msk
 *              - \ref SCU_SVINTSTS_APB1IF_Msk
 *              - \ref SCU_SVINTSTS_EBIIF_Msk
 *              - \ref SCU_SVINTSTS_SYSIF_Msk
 *              - \ref SCU_SVINTSTS_GPIOIF_Msk
 *              - \ref SCU_SVINTSTS_FMCIF_Msk
 *              - \ref SCU_SVINTSTS_PDMA0IF_Msk
 *              - \ref SCU_SVINTSTS_PDMA1IF_Msk
 *              - \ref SCU_SVINTSTS_HSUSBHIF_Msk
 *              - \ref SCU_SVINTSTS_HSUSBDIF_Msk
 *              - \ref SCU_SVINTSTS_SDHIF_Msk
 *              - \ref SCU_SVINTSTS_EMACIF_Msk
 *              - \ref SCU_SVINTSTS_CRCIF_Msk
 *              - \ref SCU_SVINTSTS_CACHEIF_Msk
 *              - \ref SCU_SVINTSTS_CANFD0IF_Msk
 *              - \ref SCU_SVINTSTS_CANFD1IF_Msk
 *              - \ref SCU_SVINTSTS_PQCIF_Msk
 *              - \ref SCU_SVINTSTS_CRYPTOIF_Msk
 *              - \ref SCU_SVINTSTS_SCUIF_Msk
 *              - \ref SCU_SVINTSTS_KSIF_Msk
 *              - \ref SCU_SVINTSTS_KDFIF_Msk
  *
  * @return     None
  *
  * @details    Clear SCU related interrupt flags specified by flag parameter.
  *
  */
#define SCU_CLR_INT_FLAG(flag)     (SCU->SVINTSTS = (flag))


/**
  * @brief      Control the behavior of non-secure monitor when CPU is in idle state.
  *
  * @param[in]  opt Option for behavior control of non-secure monitor when CPU in idle.
  *              - true     The counter keeps counting when CPU is in idle.
                 - false    The counter will stop when CPU is in idle.
  *
  * @return     None
  *
  * @details    To control non-secure monitor counter when CPU is in idle.
  *
  */
#define SCU_NSM_IDLE_ON(opt)    ((opt)?(SCU->NSMCTL |= SCU_NSMCTL_IDLEON_Msk):(SCU->NSMCTL &= ~SCU_NSMCTL_IDLEON_Msk))

/**
  * @brief      Control the behavior of non-secure monitor when CPU is in debug state.
  *
  * @param[in]  opt Option for behavior control of non-secure monitor when CPU in debug.
  *              - true     The counter keeps counting when CPU is in debug.
                 - false    The counter will stop when CPU is in debug.
  *
  * @return     None
  *
  * @details    To control non-secure monitor counter when CPU is in debug.
  *
  */
#define SCU_NSM_DBG_ON(opt)    ((opt)?(SCU->NSMCTL |= SCU_NSMCTL_DBGON_Msk):(SCU->NSMCTL &= ~SCU_NSMCTL_DBGON_Msk))

/**
 * @brief       Check CPU is in secure or non-secure state
 *
 * @param[in]   psSCU   SCU or SCU_NS
 *
 * @return      The secure/non-secure state of CPU.
 * @retval      0 CPU is secure
 * @retval      1 CPU is non-secure
 *
 * @details     This macro returns CPU is in secure or non-secure state.
 */
#define SCU_IS_CPU_NS(psSCU)        (((psSCU)->NSMSTS & SCU_NSMSTS_CURRNS_Msk) >> SCU_NSMSTS_CURRNS_Pos)

/**
 * @brief Retrieve the non-secure flash base address.
 * @return The non-secure flash base address.
 */
#define SCU_GET_FLASH_NS_BASE()     (SCU->FNSADDR)

/* Declare these inline functions here to avoid MISRA C 2004 rule 8.1 error */
__STATIC_INLINE void SCU_NSMConfig(uint32_t u32Ticks, uint32_t u32Prescale);
__STATIC_INLINE void SCU_TimerConfig(uint32_t u32Ticks, uint32_t u32Prescale);


/**
  * @brief      Config non-secure monitor to detect timeout in non-secure state.
  *
  * @param[in]  u32Ticks       A specified period for timeout in non-secure state
  * @param[in]  u32Prescale    A pre-scale divider to non-secure monitor clock

  *
  * @return     None
  *
  * @details    This function is used to configure non-secure monitor. If the CPU state stay in non-secure state for
  *             a specified period. The non-secure monitor will timeout and assert an interrupt. Otherwise, the
  *             non-secure monitor will auto clear whenever returning to secure state. This could be used to avoid
  *             CPU state in non-secure state too long time for security purpose. User must enable SCU_IRQn if interrupt
  *             is necessary.
  *
  */
__STATIC_INLINE void SCU_NSMConfig(uint32_t u32Ticks, uint32_t u32Prescale)
{

    SCU->NSMLOAD = u32Ticks;
    SCU->NSMVAL  = 0ul;
    SCU->NSMCTL  = SCU_NSMCTL_AUTORLD_Msk | SCU_NSMCTL_NSMIEN_Msk | (u32Prescale & 0xffUL);
}


/**
  * @brief      Config non-secure monitor to be a timer.
  *
  * @param[in]  u32Ticks       A specified period for timer interrupt.
  * @param[in]  u32Prescale    A pre-scale divider to timer clock source.

  *
  * @return     None
  *
  * @details    This function is used to configure non-secure monitor as a timer. In other words, the timer counter
  *             keeps counting even CPU is in secure state.
  *
  */
__STATIC_INLINE void SCU_TimerConfig(uint32_t u32Ticks, uint32_t u32Prescale)
{

    SCU->NSMLOAD = u32Ticks;
    SCU->NSMVAL  = 0ul;
    SCU->NSMCTL  = SCU_NSMCTL_AUTORLD_Msk | SCU_NSMCTL_NSMIEN_Msk | SCU_NSMCTL_TMRMOD_Msk | (u32Prescale & 0xffUL);
}

/* Return and consume the accumulated security status captured by SCU_IRQHandler. */
__NONSECURE_ENTRY void GetSVINTSTS(uint32_t *pu32IntSts);
/* Return and consume the accumulated privilege status captured by SCU_IRQHandler. */
__NONSECURE_ENTRY uint32_t GetPVINTSTS(void);
__NONSECURE_ENTRY void GetScuIntInfo(uint32_t *pu32IntNum);
__NONSECURE_ENTRY uint32_t GetPVA(void);
__NONSECURE_ENTRY uint32_t GetPVSRC(void);
__NONSECURE_ENTRY uint32_t GetMVA(void);
__NONSECURE_ENTRY uint32_t GetScuIntCnt(void);
__NONSECURE_ENTRY uint32_t IsBusErrorBlock(void);
__NONSECURE_ENTRY int32_t SetBusErrorBlock(uint32_t bEnable);
__NONSECURE_ENTRY uint32_t ClrScuIntCnt(void);
__NONSECURE_ENTRY int32_t SetIDAUAllNonSecure(uint32_t bEnable);
__NONSECURE_ENTRY int32_t NSC_SetPeriSecureAttr(uint32_t u32ModuleBase, uint32_t  bSecure);
__NONSECURE_ENTRY int32_t NSC_IsPeriSecure(uint32_t u32ModuleBase);
__NONSECURE_ENTRY int32_t NSC_SetPeriPriv(uint32_t u32ModuleBase, uint32_t bPriv);
__NONSECURE_ENTRY int32_t NSC_IsPeriPriv(uint32_t u32ModuleBase);
__NONSECURE_ENTRY uint32_t IsSRAMSectionPriv(uint32_t u32SramAddr);
__NONSECURE_ENTRY int32_t NSC_SetSramPrivAttr(uint32_t u32SramAddr, uint32_t  bPriv);
__NONSECURE_ENTRY int32_t NSC_SetSramSecureAttr(uint32_t u32SramAddr, uint32_t  bSecure);
__NONSECURE_ENTRY uint32_t IsSRAMSectionSecure(uint32_t u32SramAddr);

/** @} end of group SCU_EXPORTED_FUNCTIONS */
/** @} end of group SCU_Driver */
/** @} end of group Standard_Driver */

#ifdef __cplusplus
}
#endif

#endif /* __SCU_H__ */
