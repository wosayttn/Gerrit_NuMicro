/**************************************************************************//**
 * @file     system_M3360.c
 * @version  V1.00
 * @brief    CMSIS Device System Source File for NuMicro M3360
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

#if defined (__ARMCC_VERSION) && (__ARMCC_VERSION >= 6010050)       // ARM Compiler 6
    #include <arm_cmse.h>
#endif

#include "NuMicro.h"

#ifndef FMC_INIT_MIRROR_BOUND
    #define FMC_INIT_MIRROR_BOUND       0x0UL
#endif

/*----------------------------------------------------------------------------
  Exception / Interrupt Vector table
 *----------------------------------------------------------------------------*/
extern const VECTOR_TABLE_Type __VECTOR_TABLE[FMC_VECMAP_SIZE / 4U];

/*----------------------------------------------------------------------------
  System Core Clock Variable
 *----------------------------------------------------------------------------*/
uint32_t SystemCoreClock = __HSI;                /*!< System Clock Frequency (Core Clock) */
uint32_t CyclesPerUs     = (__HSI / 1000000UL);  /*!< Cycles per micro second             */
uint32_t PllClock        = __HSI;                /*!< PLL Output Clock Frequency          */

void TZ_SAU_Setup(void);
void FMC_NSCBA_Setup(void);
void SCU_Setup(void);
void NSC_Init(uint32_t u32RegionIdx);

/*----------------------------------------------------------------------------
  System Core Clock update function
 *----------------------------------------------------------------------------*/
void SystemCoreClockUpdate(void)
{
    /* Update PLL Clock */
    PllClock = CLK_GetPLLClockFreq();

    /* Update System Core Clock */
    SystemCoreClock = CLK_GetCPUFreq();

    /* Update Cycles per micro second */
    CyclesPerUs = (SystemCoreClock + 500000UL) / 1000000UL;
}

#if !defined(NVT_CMSE_NON_SECURE) && !defined(NVT_DBG_UART_OFF)
/**
 * @brief  Set debug UART multi-function pins
 *
 * @param  None
 *
 * @return None
 */
__WEAK void SetDebugUartMFP(void)
{
#if (!defined(DEBUG_ENABLE_SEMIHOST) || (DEBUG_ENABLE_SEMIHOST == 1)) && !defined(OS_USE_SEMIHOSTING)

#if (DEBUG_PORT_UART_IDX == 0)
    /* Set PB12 as UART0 RXD and PB13 as UART0 TXD */
    SET_UART0_RXD_PB12();
    SET_UART0_TXD_PB13();
#else
#warning Need to define UART pins for DEBUG_PORT
#endif

#endif
}

/**
 * @brief    Set debug UART clock source and enable module clock
 *
 * @param    None
 *
 * @return   None
 */
__WEAK void SetDebugUartCLK(void)
{
#if (!defined(DEBUG_ENABLE_SEMIHOST) || (DEBUG_ENABLE_SEMIHOST == 1)) && !defined(OS_USE_SEMIHOSTING)

#if(DEBUG_PORT_UART_IDX  == 0)
    /* Select UART0 clock source from HIRC */
    CLK_SetModuleClock(DEBUG_PORT_MODULE, DEBUG_PORT_CLKSEL, CLK_CLKDIV0_UART0((uint32_t)0x1U));

    /* Enable UART clock */
    CLK_EnableModuleClock(DEBUG_PORT_MODULE);

    /* Reset UART module */
    SYS_ResetModule(DEBUG_PORT_RST);
#else
#warning Need to config UART clock for DEBUG_PORT
#endif

#endif
}

/**
 * @brief    Initialize debug UART to 115200-8n1
 *
 * @param    None
 *
 * @return   None
 */
__WEAK void InitDebugUart(void)
{
#ifdef __PLDM_EMU__

    /* Configure UART Baudrate */
    DEBUG_PORT->LINE = (UART_WORD_LEN_8 | UART_PARITY_NONE | UART_STOP_BIT_1);
    // The setting is for Palladium
    DEBUG_PORT->BAUD = (UART_BAUD_MODE2 | UART_BAUD_MODE2_DIVIDER(153600, 38400));

#else

#if (!defined(DEBUG_ENABLE_SEMIHOST) || (DEBUG_ENABLE_SEMIHOST == 1)) && !defined(OS_USE_SEMIHOSTING)
    /* Init UART to 115200-8n1 for print message */
    UART_Open(DEBUG_PORT, 115200);
#endif

#endif
}
#endif /* NVT_DBG_UART_OFF */

/**
 * @brief    Init MPU Region
 *
 * @param    psMPURegion        User defined MPU region configuration table
 * @param    u32RegionCnt       Region count of psMPURegion
 *
 * @return   0: Init success
 *           < 0: Init failed
 * @details  Initialize MPU Region according to mpu_config_M3360.h and user defined table
 */
__WEAK int32_t InitPreDefMPURegion(const ARM_MPU_Region_t *psMPURegion, uint32_t u32RegionCnt)
{
    int32_t  i32RetCode   = 0;
    uint32_t u32RegionIdx = 0U;
    const uint8_t WTRA    = ARM_MPU_ATTR_MEMORY_(1U, 0U, 1U, 0U); // Non-transient, Write-Through, Read-allocate, Not Write-allocate
    const uint8_t WBWARA  = ARM_MPU_ATTR_MEMORY_(1U, 1U, 1U, 1U); // Non-transient, Write-Back, Read-allocate, Write-allocate

    NVT_UNUSED(WTRA);
    NVT_UNUSED(WBWARA);

#if ((MPU_INIT_MEM_ATTRS & BIT0) == BIT0)
    ARM_MPU_SetMemAttr((uint8_t)eMPU_ATTR_DEV_nGnRnE,        ARM_MPU_ATTR(ARM_MPU_ATTR_DEVICE_nGnRnE, ARM_MPU_ATTR_DEVICE_nGnRnE));
#endif

#if ((MPU_INIT_MEM_ATTRS & BIT1) == BIT1)
    ARM_MPU_SetMemAttr((uint8_t)eMPU_ATTR_DEV_nGnRE,         ARM_MPU_ATTR(ARM_MPU_ATTR_DEVICE_nGnRE,  ARM_MPU_ATTR_DEVICE_nGnRnE));
#endif

#if ((MPU_INIT_MEM_ATTRS & BIT2) == BIT2)
    ARM_MPU_SetMemAttr((uint8_t)eMPU_ATTR_DEV_nGRE,          ARM_MPU_ATTR(ARM_MPU_ATTR_DEVICE_nGRE,   ARM_MPU_ATTR_DEVICE_nGRE));
#endif

#if ((MPU_INIT_MEM_ATTRS & BIT3) == BIT3)
    ARM_MPU_SetMemAttr((uint8_t)eMPU_ATTR_DEV_GRE,           ARM_MPU_ATTR(ARM_MPU_ATTR_DEVICE_GRE,    ARM_MPU_ATTR_DEVICE_GRE));
#endif

#if ((MPU_INIT_MEM_ATTRS & BIT4) == BIT4)
    ARM_MPU_SetMemAttr((uint8_t)eMPU_ATTR_NON_CACHEABLE,     ARM_MPU_ATTR(ARM_MPU_ATTR_NON_CACHEABLE, ARM_MPU_ATTR_NON_CACHEABLE));
#endif

#if ((MPU_INIT_MEM_ATTRS & BIT5) == BIT5)
    ARM_MPU_SetMemAttr((uint8_t)eMPU_ATTR_CACHEABLE_WTRA,    ARM_MPU_ATTR(WTRA, WTRA));
#endif

#if ((MPU_INIT_MEM_ATTRS & BIT6) == BIT6)
    ARM_MPU_SetMemAttr((uint8_t)eMPU_ATTR_CACHEABLE_WBWARA,  ARM_MPU_ATTR(WBWARA, WBWARA));
#endif

    u32RegionIdx = 0U;

#if (MPU_INIT_REGIONS != 0U)

#if (MPU_INIT_REGION0 != 0U)
    {
        ARM_MPU_SetRegion(u32RegionIdx, MPU_INIT_RBAR(0, MPU_INIT_BASE(0)), ARM_MPU_RLAR(MPU_INIT_LIMIT(0), MPU_MEM_ATTR(0)));
        u32RegionIdx++;
    }
#endif

#if (MPU_INIT_REGION1 != 0U)
    {
        ARM_MPU_SetRegion(u32RegionIdx, MPU_INIT_RBAR(1, MPU_INIT_BASE(1)), ARM_MPU_RLAR(MPU_INIT_LIMIT(1), MPU_MEM_ATTR(1)));
        u32RegionIdx++;
    }
#endif

#if (MPU_INIT_REGION2 != 0U)
    {
        ARM_MPU_SetRegion(u32RegionIdx, MPU_INIT_RBAR(2, MPU_INIT_BASE(2)), ARM_MPU_RLAR(MPU_INIT_LIMIT(2), MPU_MEM_ATTR(2)));
        u32RegionIdx++;
    }
#endif

#if (MPU_INIT_REGION3 != 0U)
    {
        ARM_MPU_SetRegion(u32RegionIdx, MPU_INIT_RBAR(3, MPU_INIT_BASE(3)), ARM_MPU_RLAR(MPU_INIT_LIMIT(3), MPU_MEM_ATTR(3)));
        u32RegionIdx++;
    }
#endif

#if (MPU_INIT_REGION4 != 0U)
    {
        ARM_MPU_SetRegion(u32RegionIdx, MPU_INIT_RBAR(4, MPU_INIT_BASE(4)), ARM_MPU_RLAR(MPU_INIT_LIMIT(4), MPU_MEM_ATTR(4)));
        u32RegionIdx++;
    }
#endif

#if (MPU_INIT_REGION5 != 0U)
    {
        ARM_MPU_SetRegion(u32RegionIdx, MPU_INIT_RBAR(5, MPU_INIT_BASE(5)), ARM_MPU_RLAR(MPU_INIT_LIMIT(5), MPU_MEM_ATTR(5)));
        u32RegionIdx++;
    }
#endif

#if (MPU_INIT_REGION6 != 0U)
    {
        ARM_MPU_SetRegion(u32RegionIdx, MPU_INIT_RBAR(6, MPU_INIT_BASE(6)), ARM_MPU_RLAR(MPU_INIT_LIMIT(6), MPU_MEM_ATTR(6)));
        u32RegionIdx++;
    }
#endif

#if (MPU_INIT_REGION7 != 0U)
    {
        ARM_MPU_SetRegion(u32RegionIdx, MPU_INIT_RBAR(7, MPU_INIT_BASE(7)), ARM_MPU_RLAR(MPU_INIT_LIMIT(7), MPU_MEM_ATTR(7)));
        u32RegionIdx++;
    }
#endif

#endif  // (MPU_INIT_REGIONS != 0)

    if (psMPURegion != (const ARM_MPU_Region_t *)NULL)
    {
        if (u32RegionCnt < (uint32_t)(MPU_REGIONS_MAX - u32RegionIdx - 1UL))
        {
            ARM_MPU_Load(u32RegionIdx, psMPURegion, u32RegionCnt);
        }
        else
        {
            return -1;
        }
    }

    if ((psMPURegion != (const ARM_MPU_Region_t *)NULL) || (u32RegionIdx != 0))
    {
        // Enable MPU with default priv access to all other regions
        ARM_MPU_Enable(MPU_CTRL_PRIVDEFENA_Msk);
    }

    return i32RetCode;
}

/*----------------------------------------------------------------------------
  System initialization function
 *----------------------------------------------------------------------------*/
#ifdef __MICROLIB
__attribute__((constructor))
#endif
void SystemInit(void)
{
#if defined (__VTOR_PRESENT) && (__VTOR_PRESENT == 1U)
    SCB->VTOR = (uint32_t)(&__VECTOR_TABLE);
#endif

#ifdef UNALIGNED_SUPPORT_DISABLE
    SCB->CCR |= SCB_CCR_UNALIGN_TRP_Msk;
#endif

#if defined (__ARM_FEATURE_CMSE) && (__ARM_FEATURE_CMSE == 3U)
    TZ_SAU_Setup();
    SCU_Setup();
    FMC_NSCBA_Setup();
#endif

    /* Initialize MPU setting and use default configurations. */
    (void)InitPreDefMPURegion(NULL, 0U);
}

#if defined (__ARM_FEATURE_CMSE) && (__ARM_FEATURE_CMSE == 3U)
/**
 * @brief    Setup Non-secure boundary
 *
 * @details  This function is used to set Non-secure boundary according to
 *           the configuration of partition header file
 */
void FMC_NSCBA_Setup(void)
{
    uint32_t u32TimeOutCnt;
    uint32_t bForceReset = FALSE;
    uint32_t bUpdateNSCBA = FALSE;

    /* Skip NSCBA Setup according config */
#if (FMC_INIT_NSCBA == 0)
    {
        return;
    }
#endif

    /* Check if NSCBA value with current active NSCBA */
    bUpdateNSCBA = (SCU->FNSADDR != FMC_SECURE_END) ? TRUE : FALSE;

    if (bUpdateNSCBA == FALSE)
    {
        bUpdateNSCBA = ((FMC->ISPSTS & FMC_ISPSTS_MIRBOUND_Msk) != (FMC_INIT_MIRROR_BOUND << FMC_ISPSTS_MIRBOUND_Pos)) ? TRUE : FALSE;
    }

    if (bUpdateNSCBA != FALSE)
    {
        /* Unlock Protected Register */
        SYS_UnlockReg();

        /* Enable FMC ISP and config update */
        FMC->ISPCTL = FMC_ISPCTL_ISPEN_Msk | FMC_ISPCTL_CFGUEN_Msk;

        /* Config Base of NSCBA */
        FMC->ISPADDR = FMC_NSCBA_BASE;

        /* Read Non-secure base address config */
        FMC->ISPCMD = FMC_ISPCMD_READ;
        FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;

        u32TimeOutCnt = FMC_TIMEOUT_READ;

        while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL)
        {
            if (u32TimeOutCnt == 0UL)
            {
                return ;
            }
            u32TimeOutCnt--;
        }

        /* Setting NSCBA when it is empty */
        if (FMC->ISPDAT != 0xFFFFFFFFUL)
        {
            /* Erase old setting */
            FMC->ISPCMD = FMC_ISPCMD_CFG_ERASE;
            FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;

            u32TimeOutCnt = FMC_TIMEOUT_ERASE;

            while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL)
            {
                if (u32TimeOutCnt == 0UL)
                {
                    return ;
                }
                u32TimeOutCnt--;
            }
        }

        /* Set new base */
        FMC->ISPDAT = ((uint32_t)(FMC_INIT_MIRROR_BOUND << 31) | FMC_SECURE_END);
        FMC->ISPCMD = FMC_ISPCMD_PROGRAM;
        FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;

        u32TimeOutCnt = FMC_TIMEOUT_WRITE;

        while ((FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk) != 0UL)
        {
            if (u32TimeOutCnt == 0UL)
            {
                return ;
            }
            u32TimeOutCnt--;
        }

        bForceReset = TRUE;
    }

    if (bForceReset == TRUE)
    {
        /* Force Chip Reset to valid new setting */
        SYS->IPRST0 = SYS_IPRST0_CHIPRST_Msk;
    }
}

/* IRQn MUST be a valid interrupt number except for system exceptions. */
#define NVIC_ITNS_CONF(IRQn)    (NVIC->ITNS[((uint32_t)(IRQn) / 32U)] |= (1UL << ((uint32_t)(IRQn) % 32U)))

/**
 * @brief    Setup Security Configuration Unit
 */
void SCU_Setup(void)
{
    //SYS_ResetModule(SYS_SCU0RST);
    SCU->PNSSET[0] = SCU_INIT_PNSSET0_VAL;
    SCU->PNSSET[1] = SCU_INIT_PNSSET1_VAL;
    SCU->PNSSET[2] = SCU_INIT_PNSSET2_VAL;
    SCU->PNSSET[3] = SCU_INIT_PNSSET3_VAL;
    SCU->PNSSET[4] = SCU_INIT_PNSSET4_VAL;
    SCU->PNSSET[5] = SCU_INIT_PNSSET5_VAL;
    SCU->PNSSET[6] = SCU_INIT_PNSSET6_VAL;

    SCU->IONSSET[0] = SCU_INIT_IONSSET0_VAL;
    SCU->IONSSET[1] = SCU_INIT_IONSSET1_VAL;
    SCU->IONSSET[2] = SCU_INIT_IONSSET2_VAL;
    SCU->IONSSET[3] = SCU_INIT_IONSSET3_VAL;
    SCU->IONSSET[4] = SCU_INIT_IONSSET4_VAL;
    SCU->IONSSET[5] = SCU_INIT_IONSSET5_VAL;
    SCU->IONSSET[6] = SCU_INIT_IONSSET6_VAL;
    SCU->IONSSET[7] = SCU_INIT_IONSSET7_VAL;

    /* Set Secure/Non-secure SRAM region. 
     *
     * SCU_SRAMNSSET0:
     *   For bit 0  to bit 15, it configures the size per section is  8 Kbytes, ranging from 0x2000_0000 to 0x2002_0000 (0x2000_0000 + 16 * 0x2000 - 1).
     *   For bit 16 to bit 31, it configures the size per section is 16 Kbytes, ranging from 0x2002_0000 to 0x2006_0000 (0x2002_0000 + 16 * 0x4000 - 1).
     * SCU_SRAMNSSET1:
     *   For bit 0  to bit  3, it configures the size per section is 32 Kbytes, ranging from 0x2006_0000 to 0x2008_0000 (0x2006_0000 +  4 * 0x8000 - 1).
     */
#if ((SCU_SECURE_SRAM_SIZE < 0x2000UL) || (SCU_SECURE_SRAM_SIZE > 0x80000UL))
    #error "SCU_SECURE_SRAM_SIZE >= 0x2000UL and <= 0x80000UL."
#else 
    if (SCU_SECURE_SRAM_SIZE < DEF_SRAM_SEC_8KB_SIZE)
    {
        SCU->SRAMNSSET0 = 0xFFFF0000UL | ((0xFFFFUL << (SCU_SECURE_SRAM_SIZE / 0x2000)) & 0xFFFFUL);
        SCU->SRAMNSSET1 = 0xFUL;
    }
    else if (SCU_SECURE_SRAM_SIZE < (DEF_SRAM_SEC_8KB_SIZE + DEF_SRAM_SEC_16KB_SIZE))
    {
        SCU->SRAMNSSET0 = 0x0UL | (((0xFFFFUL << ((SCU_SECURE_SRAM_SIZE - DEF_SRAM_SEC_8KB_SIZE) / 0x4000)) & 0xFFFFUL) << 16);
        SCU->SRAMNSSET1 = 0xFUL;
    }
    else
    {
        SCU->SRAMNSSET0 = 0x0UL;
        SCU->SRAMNSSET1 = 0x0UL | ((0xFUL << ((SCU_SECURE_SRAM_SIZE - DEF_SRAM_SEC_8KB_SIZE - DEF_SRAM_SEC_16KB_SIZE) / 0x8000)) & 0xFUL);
    }
#endif

    /* Set interrupt to Non-secure according to PNSSETx settings */
#if ((SCU_INIT_PNSSET0_VAL & SCU_PNSSET0_PDMA0_Msk) == SCU_PNSSET0_PDMA0_Msk)
    {
        NVIC_ITNS_CONF(PDMA0_IRQn);     /* Int of PDMA0_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET0_VAL & SCU_PNSSET0_SDH0_Msk) == SCU_PNSSET0_SDH0_Msk)
    {
        NVIC_ITNS_CONF(SDH0_IRQn);       /* Int of SDH_IRQn          */
    }
#endif

#if ((SCU_INIT_PNSSET0_VAL & SCU_PNSSET0_EMAC_Msk) == SCU_PNSSET0_EMAC_Msk)
    {
        NVIC_ITNS_CONF(EMAC_IRQn);      /* Int of EMAC_INT          */
    }
#endif

#if ((SCU_INIT_PNSSET0_VAL & SCU_PNSSET0_PDMA1_Msk) == SCU_PNSSET0_PDMA1_Msk)
    {
        NVIC_ITNS_CONF(PDMA1_IRQn);     /* Int of PDMA1_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET0_VAL & SCU_PNSSET0_HSUSBD_Msk) == SCU_PNSSET0_HSUSBD_Msk)
    {
        NVIC_ITNS_CONF(HSUSBD_IRQn);     /* Int of HSUSBD_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET0_VAL & SCU_PNSSET0_HSUSBH_Msk) == SCU_PNSSET0_HSUSBH_Msk)
    {
        NVIC_ITNS_CONF(HSUSBH_IRQn);     /* Int of HSUSBH_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET0_VAL & SCU_PNSSET0_CRC_Msk) == SCU_PNSSET0_CRC_Msk)
    {
        NVIC_ITNS_CONF(CRC_IRQn);       /* Int of CRC_INT           */
    }
#endif

#if ((SCU_INIT_PNSSET0_VAL & SCU_PNSSET0_CACHE_Msk) == SCU_PNSSET0_CACHE_Msk)
    {
        NVIC_ITNS_CONF(CACHE_IRQn);     /* Int of CACHE_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET1_VAL & SCU_PNSSET1_CANFD0_Msk) == SCU_PNSSET1_CANFD0_Msk)
    {
        NVIC_ITNS_CONF(CANFD00_IRQn);   /* Int of CANFD0_INT0       */
        NVIC_ITNS_CONF(CANFD01_IRQn);   /* Int of CANFD0_INT1       */
    }
#endif

#if ((SCU_INIT_PNSSET1_VAL & SCU_PNSSET1_CANFD1_Msk) == SCU_PNSSET1_CANFD1_Msk)
    {
        NVIC_ITNS_CONF(CANFD10_IRQn);   /* Int of CANFD1_INT0       */
        NVIC_ITNS_CONF(CANFD11_IRQn);   /* Int of CANFD1_INT1       */
    }
#endif

#if ((SCU_INIT_PNSSET1_VAL & SCU_PNSSET1_PQC_Msk) == SCU_PNSSET1_PQC_Msk)
    {
        NVIC_ITNS_CONF(PQC_IRQn);       /* Int of PQC_INT           */
    }
#endif

#if ((SCU_INIT_PNSSET1_VAL & SCU_PNSSET1_CRYPTO_Msk) == SCU_PNSSET1_CRYPTO_Msk)
    {
        NVIC_ITNS_CONF(CRYPTO_IRQn);       /* Int of CRYPTO_INT           */
    }
#endif

#if ((SCU_INIT_PNSSET1_VAL & SCU_PNSSET1_KS_Msk) == SCU_PNSSET1_KS_Msk)
    {
        NVIC_ITNS_CONF(KS_IRQn);       /* Int of KS_INT           */
    }
#endif

#if ((SCU_INIT_PNSSET1_VAL & SCU_PNSSET1_KDF_Msk) == SCU_PNSSET1_KDF_Msk)
    {
        NVIC_ITNS_CONF(KDF_IRQn);       /* Int of KDF_INT           */
    }
#endif

#if ((SCU_INIT_PNSSET1_VAL & SCU_PNSSET1_EBI_Msk) == SCU_PNSSET1_EBI_Msk)
    {
        /* EBI does not have IRQ */
    }
#endif

#if ((SCU_INIT_PNSSET2_VAL & SCU_PNSSET2_RTC_Msk) == SCU_PNSSET2_RTC_Msk)
    {
        NVIC_ITNS_CONF(RTC_IRQn);       /* Int of RTC_INT           */
    }
#endif

#if ((SCU_INIT_PNSSET2_VAL & SCU_PNSSET2_WDT1_Msk) == SCU_PNSSET2_WDT1_Msk)
    {
        NVIC_ITNS_CONF(WDT1_IRQn);      /* Int of WDT1_INT          */
    }
#endif

#if ((SCU_INIT_PNSSET2_VAL & SCU_PNSSET2_EADC0_Msk) == SCU_PNSSET2_EADC0_Msk)
    {
        NVIC_ITNS_CONF(EADC00_IRQn);    /* Int of EADC0_INT0        */
        NVIC_ITNS_CONF(EADC01_IRQn);    /* Int of EADC0_INT1        */
        NVIC_ITNS_CONF(EADC02_IRQn);    /* Int of EADC0_INT2        */
        NVIC_ITNS_CONF(EADC03_IRQn);    /* Int of EADC0_INT3        */
    }
#endif

#if ((SCU_INIT_PNSSET2_VAL & SCU_PNSSET2_ACMP01_Msk) == SCU_PNSSET2_ACMP01_Msk)
    {
        NVIC_ITNS_CONF(ACMP01_IRQn);    /* Int of ACMP01_INT        */
    }
#endif

#if ((SCU_INIT_PNSSET2_VAL & SCU_PNSSET2_DAC_Msk) == SCU_PNSSET2_DAC_Msk)
    {
        NVIC_ITNS_CONF(DAC0_IRQn);      /* Int of DAC0_INT          */
    }
#endif

#if ((SCU_INIT_PNSSET2_VAL & SCU_PNSSET2_HSOTG_Msk) == SCU_PNSSET2_HSOTG_Msk)
    {
        NVIC_ITNS_CONF(HSOTG_IRQn);    /* Int of HSOTG_INT        */
    }
#endif

#if ((SCU_INIT_PNSSET2_VAL & SCU_PNSSET2_TIMER01_Msk) == SCU_PNSSET2_TIMER01_Msk)
    {
        NVIC_ITNS_CONF(TIMER0_IRQn);    /* Int of TMR0_INT          */
        NVIC_ITNS_CONF(TIMER1_IRQn);    /* Int of TMR1_INT          */
    }
#endif

#if ((SCU_INIT_PNSSET2_VAL & SCU_PNSSET2_TIMER23_Msk) == SCU_PNSSET2_TIMER23_Msk)
    {
        NVIC_ITNS_CONF(TIMER2_IRQn);    /* Int of TMR2_INT          */
        NVIC_ITNS_CONF(TIMER3_IRQn);    /* Int of TMR3_INT          */
    }
#endif

#if ((SCU_INIT_PNSSET2_VAL & SCU_PNSSET2_EPWM0_Msk) == SCU_PNSSET2_EPWM0_Msk)
    {
        NVIC_ITNS_CONF(EPWM0_IRQn);     /* Int of EPWM0_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET2_VAL & SCU_PNSSET2_EPWM1_Msk) == SCU_PNSSET2_EPWM1_Msk)
    {
        NVIC_ITNS_CONF(EPWM1_IRQn);     /* Int of EPWM1_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET2_VAL & SCU_PNSSET2_BPWM0_Msk) == SCU_PNSSET2_BPWM0_Msk)
    {
        NVIC_ITNS_CONF(BPWM0_IRQn);     /* Int of BPWM0_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET3_VAL & SCU_PNSSET3_QSPI0_Msk) == SCU_PNSSET3_QSPI0_Msk)
    {
        NVIC_ITNS_CONF(QSPI0_IRQn);     /* Int of QSPI0_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET3_VAL & SCU_PNSSET3_SPI0_Msk) == SCU_PNSSET3_SPI0_Msk)
    {
        NVIC_ITNS_CONF(SPI0_IRQn);      /* Int of SPI0_INT          */
    }
#endif

#if ((SCU_INIT_PNSSET3_VAL & SCU_PNSSET3_SPI1_Msk) == SCU_PNSSET3_SPI1_Msk)
    {
        NVIC_ITNS_CONF(SPI1_IRQn);      /* Int of SPI1_INT          */
    }
#endif

#if ((SCU_INIT_PNSSET3_VAL & SCU_PNSSET3_SPI2_Msk) == SCU_PNSSET3_SPI2_Msk)
    {
        NVIC_ITNS_CONF(SPI2_IRQn);      /* Int of SPI2_INT          */
    }
#endif

#if ((SCU_INIT_PNSSET3_VAL & SCU_PNSSET3_QSPI1_Msk) == SCU_PNSSET3_QSPI1_Msk)
    {
        NVIC_ITNS_CONF(QSPI1_IRQn);     /* Int of QSPI1_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET3_VAL & SCU_PNSSET3_UART0_Msk) == SCU_PNSSET3_UART0_Msk)
    {
        NVIC_ITNS_CONF(UART0_IRQn);     /* Int of UART0_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET3_VAL & SCU_PNSSET3_UART1_Msk) == SCU_PNSSET3_UART1_Msk)
    {
        NVIC_ITNS_CONF(UART1_IRQn);     /* Int of UART1_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET3_VAL & SCU_PNSSET3_UART2_Msk) == SCU_PNSSET3_UART2_Msk)
    {
        NVIC_ITNS_CONF(UART2_IRQn);     /* Int of UART2_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET3_VAL & SCU_PNSSET3_UART3_Msk) == SCU_PNSSET3_UART3_Msk)
    {
        NVIC_ITNS_CONF(UART3_IRQn);     /* Int of UART3_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET3_VAL & SCU_PNSSET3_UART4_Msk) == SCU_PNSSET3_UART4_Msk)
    {
        NVIC_ITNS_CONF(UART4_IRQn);     /* Int of UART4_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET4_VAL & SCU_PNSSET4_I2C0_Msk) == SCU_PNSSET4_I2C0_Msk)
    {
        NVIC_ITNS_CONF(I2C0_IRQn);      /* Int of I2C0_INT          */
    }
#endif

#if ((SCU_INIT_PNSSET4_VAL & SCU_PNSSET4_I2C1_Msk) == SCU_PNSSET4_I2C1_Msk)
    {
        NVIC_ITNS_CONF(I2C1_IRQn);      /* Int of I2C1_INT          */
    }
#endif

#if ((SCU_INIT_PNSSET4_VAL & SCU_PNSSET4_I3C0_Msk) == SCU_PNSSET4_I3C0_Msk)
    {
        NVIC_ITNS_CONF(I3C0_IRQn);      /* Int of I3C0_INT          */
    }
#endif

#if ((SCU_INIT_PNSSET4_VAL & SCU_PNSSET4_I3C1_Msk) == SCU_PNSSET4_I3C1_Msk)
    {
        NVIC_ITNS_CONF(I3C1_IRQn);      /* Int of I3C1_INT          */
    }
#endif

#if ((SCU_INIT_PNSSET4_VAL & SCU_PNSSET4_LLSI0_Msk) == SCU_PNSSET4_LLSI0_Msk)
    {
        NVIC_ITNS_CONF(LLSI0_IRQn);     /* Int of LLSI0_INT         */
        NVIC_ITNS_CONF(LLSI2_IRQn);     /* Int of LLSI2_INT         */
        NVIC_ITNS_CONF(LLSI4_IRQn);     /* Int of LLSI4_INT         */
        NVIC_ITNS_CONF(LLSI6_IRQn);     /* Int of LLSI6_INT         */
        NVIC_ITNS_CONF(LLSI8_IRQn);     /* Int of LLSI8_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET4_VAL & SCU_PNSSET4_LLSI1_Msk) == SCU_PNSSET4_LLSI1_Msk)
    {
        NVIC_ITNS_CONF(LLSI1_IRQn);     /* Int of LLSI1_INT         */
        NVIC_ITNS_CONF(LLSI3_IRQn);     /* Int of LLSI3_INT         */
        NVIC_ITNS_CONF(LLSI5_IRQn);     /* Int of LLSI5_INT         */
        NVIC_ITNS_CONF(LLSI7_IRQn);     /* Int of LLSI7_INT         */
        NVIC_ITNS_CONF(LLSI9_IRQn);     /* Int of LLSI9_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET4_VAL & SCU_PNSSET4_ELLSI0_Msk) == SCU_PNSSET4_ELLSI0_Msk)
    {
        NVIC_ITNS_CONF(ELLSI0_IRQn);    /* Int of ELLSI0_INT        */
    }
#endif

#if ((SCU_INIT_PNSSET4_VAL & SCU_PNSSET4_ELLSI1_Msk) == SCU_PNSSET4_ELLSI1_Msk)
    {
        NVIC_ITNS_CONF(ELLSI1_IRQn);    /* Int of ELLSI1_INT        */
    }
#endif

#if ((SCU_INIT_PNSSET4_VAL & SCU_PNSSET4_SC_Msk) == SCU_PNSSET4_SC_Msk)
    {
        NVIC_ITNS_CONF(SC0_IRQn);        /* Int of SC0_INT            */
    }
#endif

#if ((SCU_INIT_PNSSET4_VAL & SCU_PNSSET4_WWDT1_Msk) == SCU_PNSSET4_WWDT1_Msk)
    {
        NVIC_ITNS_CONF(WWDT1_IRQn);     /* Int of WWDT1_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET5_VAL & SCU_PNSSET5_ECAP0_Msk) == SCU_PNSSET5_ECAP0_Msk)
    {
        NVIC_ITNS_CONF(ECAP0_IRQn);     /* Int of ECAP0_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET5_VAL & SCU_PNSSET5_ECAP1_Msk) == SCU_PNSSET5_ECAP1_Msk)
    {
        NVIC_ITNS_CONF(ECAP1_IRQn);     /* Int of ECAP1_INT         */
    }
#endif

#if ((SCU_INIT_PNSSET5_VAL & SCU_PNSSET5_TRNG_Msk) == SCU_PNSSET5_TRNG_Msk)
    {
        NVIC_ITNS_CONF(TRNG_IRQn);      /* Int of TRNG_INT          */
    }
#endif

#if ((SCU_INIT_PNSSET5_VAL & SCU_PNSSET5_LCD_Msk) == SCU_PNSSET5_LCD_Msk)
    {
        NVIC_ITNS_CONF(LCD_IRQn);      /* Int of LCD_INT          */
    }
#endif

#if ((SCU_INIT_PNSSET6_VAL & SCU_PNSSET6_PSIO_Msk) == SCU_PNSSET6_PSIO_Msk)
    {
        NVIC_ITNS_CONF(PSIO_IRQn);      /* Int of PSIO_INT          */
    }
#endif

#if ((SCU_INIT_PNSSET6_VAL & SCU_PNSSET6_USCI0_Msk) == SCU_PNSSET6_USCI0_Msk)
    {
        NVIC_ITNS_CONF(USCI0_IRQn);     /* Int of USCI0_INT         */
    }
#endif

#if ((SCU_INIT_IONSSET_VAL & BIT0) == BIT0)
    {
        NVIC_ITNS_CONF(GPA_IRQn);       /* Int of PA                */
    }
#endif

#if ((SCU_INIT_IONSSET_VAL & BIT1) == BIT1)
    {
        NVIC_ITNS_CONF(GPB_IRQn);       /* Int of PB                */
    }
#endif

#if ((SCU_INIT_IONSSET_VAL & BIT2) == BIT2)
    {
        NVIC_ITNS_CONF(GPC_IRQn);       /* Int of PC                */
    }
#endif

#if ((SCU_INIT_IONSSET_VAL & BIT3) == BIT3)
    {
        NVIC_ITNS_CONF(GPD_IRQn);       /* Int of PD                */
    }
#endif

#if ((SCU_INIT_IONSSET_VAL & BIT4) == BIT4)
    {
        NVIC_ITNS_CONF(GPE_IRQn);       /* Int of PE                */
    }
#endif

#if ((SCU_INIT_IONSSET_VAL & BIT5) == BIT5)
    {
        NVIC_ITNS_CONF(GPF_IRQn);       /* Int of PF                */
    }
#endif

#if ((SCU_INIT_IONSSET_VAL & BIT6) == BIT6)
    {
        NVIC_ITNS_CONF(GPG_IRQn);       /* Int of PG                */
    }
#endif

#if ((SCU_INIT_IONSSET_VAL & BIT7) == BIT7)
    {
        NVIC_ITNS_CONF(GPH_IRQn);       /* Int of PH                */
    }
#endif

#if ((SCU_INIT_EINTNS_VAL & BIT0) == BIT0)
    {
        NVIC_ITNS_CONF(EINT0_IRQn);     /* Int of EINT0             */
    }
#endif

#if ((SCU_INIT_EINTNS_VAL & BIT1) == BIT1)
    {
        NVIC_ITNS_CONF(EINT1_IRQn);     /* Int of EINT1             */
    }
#endif

#if ((SCU_INIT_EINTNS_VAL & BIT2) == BIT2)
    {
        NVIC_ITNS_CONF(EINT2_IRQn);     /* Int of EINT2             */
    }
#endif

#if ((SCU_INIT_EINTNS_VAL & BIT3) == BIT3)
    {
        NVIC_ITNS_CONF(EINT3_IRQn);     /* Int of EINT3             */
    }
#endif

#if ((SCU_INIT_EINTNS_VAL & BIT4) == BIT4)
    {
        NVIC_ITNS_CONF(EINT4_IRQn);     /* Int of EINT4             */
    }
#endif

#if ((SCU_INIT_EINTNS_VAL & BIT5) == BIT5)
    {
        NVIC_ITNS_CONF(EINT5_IRQn);     /* Int of EINT5             */
    }
#endif

#if ((SCU_INIT_EINTNS_VAL & BIT6) == BIT6)
    {
        NVIC_ITNS_CONF(EINT6_IRQn);     /* Int of EINT6             */
    }
#endif

#if ((SCU_INIT_EINTNS_VAL & BIT7) == BIT7)
    {
        NVIC_ITNS_CONF(EINT7_IRQn);     /* Int of EINT7             */
    }
#endif

    /* Enable SCU Int status */
    SCU->SVIEN = (uint32_t)(-1);
    NVIC_EnableIRQ(SCU_IRQn);
}

/**
 * @brief   Setup a Nonsecure callable Region
 *
 * @details The base and limit of Nonsecure callable region is dependent on the
 *          application code size.
 */
void NSC_Init(uint32_t u32RegionIdx)
{
    uint32_t u32Base  = 0;
    uint32_t u32Limit = 0;

#if defined (__ICCARM__)
# pragma section = "Veneer$$CMSE"
    u32Base  = (uint32_t)__section_begin("Veneer$$CMSE");
    u32Limit = (uint32_t)__section_end("Veneer$$CMSE");
#elif defined(__ARMCC_VERSION)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdollar-in-identifier-extension"
    extern uint32_t Image$$NSC_ROM$$XO$$Base [];
    extern uint32_t Image$$NSC_ROM$$XO$$Limit[];
    u32Base  = (uint32_t)Image$$NSC_ROM$$XO$$Base;
    u32Limit = (uint32_t)Image$$NSC_ROM$$XO$$Limit;
#pragma clang diagnostic pop
#else
    extern uint32_t __start_NSC[];
    extern uint32_t __end_NSC[];
    u32Base  = (uint32_t)__start_NSC;
    u32Limit = (uint32_t)__end_NSC;
#endif

    if (u32Limit > 0UL)
    {
        SAU->RNR  = (u32RegionIdx & SAU_RNR_REGION_Msk);
        SAU->RBAR = (u32Base & SAU_RBAR_BADDR_Msk);
        SAU->RLAR = (u32Limit & SAU_RLAR_LADDR_Msk) |
                    (SAU_RLAR_NSC_Msk | 1UL);
    }
}

/**
 * @brief   Setup a SAU Region
 *
 * @details Writes the region information contained in SAU_Region to the
 *          registers SAU_RNR, SAU_RBAR, and SAU_RLAR
 */
void TZ_SAU_Setup(void)
{
#if defined (__SAUREGION_PRESENT) && (__SAUREGION_PRESENT == 1UL)

#if (SAU_INIT_CTRL == 1) && (SAU_INIT_CTRL_ENABLE == 1)
#if defined (SAU_INIT_REGION0) && (SAU_INIT_REGION0 == 1UL)
    SAU_INIT_REGION(0);
#endif

#if defined (SAU_INIT_REGION1) && (SAU_INIT_REGION1 == 1UL)
    SAU_INIT_REGION(1);
#endif

#if defined (SAU_INIT_REGION2) && (SAU_INIT_REGION2 == 1UL)
    SAU_INIT_REGION(2);
#endif

#if defined (SAU_INIT_REGION3) && (SAU_INIT_REGION3 == 1UL)
    SAU_INIT_REGION(3);
#endif

#if defined (SAU_INIT_REGION4) && (SAU_INIT_REGION4 == 1UL)
    SAU_INIT_REGION(4);
#endif

#if defined (SAU_INIT_REGION5) && (SAU_INIT_REGION5 == 1UL)
    SAU_INIT_REGION(5);
#endif

#if defined (SAU_INIT_REGION6) && (SAU_INIT_REGION6 == 1UL)
    SAU_INIT_REGION(6);
#endif

#if defined (SAU_INIT_REGION7) && (SAU_INIT_REGION7 == 1UL)
    SAU_INIT_REGION(7);
#endif
#endif

#endif /* defined (__SAUREGION_PRESENT) && (__SAUREGION_PRESENT == 1UL) */

#if defined (SAU_INIT_CTRL) && (SAU_INIT_CTRL == 1UL)
    SAU->CTRL = ((SAU_INIT_CTRL_ENABLE << SAU_CTRL_ENABLE_Pos) & SAU_CTRL_ENABLE_Msk) |
                ((SAU_INIT_CTRL_ALLNS  << SAU_CTRL_ALLNS_Pos)  & SAU_CTRL_ALLNS_Msk)   ;
#endif

#if defined (SCB_CSR_AIRCR_INIT) && (SCB_CSR_AIRCR_INIT == 1UL)
    SCB->SCR   = (SCB->SCR   & ~(SCB_SCR_SLEEPDEEPS_Msk)) |
                 ((SCB_CSR_DEEPSLEEPS_VAL     << SCB_SCR_SLEEPDEEPS_Pos)     & SCB_SCR_SLEEPDEEPS_Msk);

    SCB->AIRCR = (0x05FAUL << SCB_AIRCR_VECTKEY_Pos) |
                 ((SCB_AIRCR_SYSRESETREQS_VAL << SCB_AIRCR_SYSRESETREQS_Pos) & SCB_AIRCR_SYSRESETREQS_Msk) |
                 ((SCB_AIRCR_BFHFNMINS_VAL    << SCB_AIRCR_BFHFNMINS_Pos)    & SCB_AIRCR_BFHFNMINS_Msk)    |
                 ((SCB_AIRCR_PRIS_VAL         << SCB_AIRCR_PRIS_Pos)         & SCB_AIRCR_PRIS_Msk);

#endif /* defined (SCB_CSR_AIRCR_INIT) && (SCB_CSR_AIRCR_INIT == 1UL) */

#if (((defined (__FPU_USED) && (__FPU_USED == 1UL))              || \
      (defined (__ARM_FEATURE_MVE) && (__ARM_FEATURE_MVE > 0))) && \
      (defined (TZ_FPU_NS_USAGE) && (TZ_FPU_NS_USAGE == 1UL)))

    SCB->NSACR = (SCB->NSACR & ~(SCB_NSACR_CP10_Msk | SCB_NSACR_CP11_Msk)) |
                 ((SCB_NSACR_CP10_11_VAL << SCB_NSACR_CP10_Pos) & (SCB_NSACR_CP10_Msk | SCB_NSACR_CP11_Msk));

    FPU->FPCCR = (FPU->FPCCR & ~(FPU_FPCCR_TS_Msk | FPU_FPCCR_CLRONRETS_Msk | FPU_FPCCR_CLRONRET_Msk)) |
                 ((FPU_FPCCR_TS_VAL        << FPU_FPCCR_TS_Pos) & FPU_FPCCR_TS_Msk) |
                 ((FPU_FPCCR_CLRONRETS_VAL << FPU_FPCCR_CLRONRETS_Pos) & FPU_FPCCR_CLRONRETS_Msk) |
                 ((FPU_FPCCR_CLRONRET_VAL  << FPU_FPCCR_CLRONRET_Pos) & FPU_FPCCR_CLRONRET_Msk);
#endif

#if defined (SCB_ICSR_INIT) && (SCB_ICSR_INIT == 1UL)
    SCB->ICSR  = (SCB->ICSR  & ~(SCB_ICSR_STTNS_Msk)) |
                 ((SCB_ICSR_STTNS_VAL         << SCB_ICSR_STTNS_Pos)         & SCB_ICSR_STTNS_Msk);
#endif /* defined (SCB_ICSR_INIT) && (SCB_ICSR_INIT == 1UL) */

    /* Repeat this for all possible ITNS elements */

    /* Initial NonSecure Callable region */
    NSC_Init(4);    /* SAU region 4 is dedicated for NSC */
}

#else


#endif /* defined (__ARM_FEATURE_CMSE) && (__ARM_FEATURE_CMSE == 3U) */
