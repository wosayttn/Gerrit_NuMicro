/**************************************************************************//**
 * @file     startup_M3360.c
 * @version  V1.00
 * @brief    CMSIS Device Startup File for NuMicro M3360
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
*****************************************************************************/


#include <inttypes.h>
#include "NuMicro.h"
#include "debug_printf.h"

/*----------------------------------------------------------------------------
  External References
 *----------------------------------------------------------------------------*/
extern uint32_t __INITIAL_SP;
extern uint32_t __STACK_LIMIT;

#if defined (__ARM_FEATURE_CMSE) && (__ARM_FEATURE_CMSE == 3U)
    extern uint32_t __STACK_SEAL;
#endif

extern __NO_RETURN void __PROGRAM_START(void);

/*----------------------------------------------------------------------------
  Internal References
 *----------------------------------------------------------------------------*/
__NO_RETURN void Reset_Handler(void);
void Reset_Handler_PreInit(void);
void Default_Handler(void);

/*----------------------------------------------------------------------------
  Exception / Interrupt Handler
 *----------------------------------------------------------------------------*/
/* Exceptions */
void NMI_Handler        (void) __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler  (void) __attribute__((weak));
#ifdef _RTE_
    void MemManage_Handler(void) __attribute__((weak));
#else
    void MemManage_Handler(void) __attribute__((weak, alias("Default_Handler")));
#endif
void BusFault_Handler   (void) __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler (void) __attribute__((weak, alias("Default_Handler")));
void SecureFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SVC_Handler        (void) __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler   (void) __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler     (void) __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler    (void) __attribute__((weak, alias("Default_Handler")));

void BODOUT_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void IRC_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));
void PWRWU_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void SRAMPE_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void CKFAIL_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void ISP_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));
void RTC_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));
void RTC_TAMPER_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void WDT0_IRQHandler    (void) __attribute__((weak, alias("Default_Handler")));
void WWDT0_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));

void EINT0_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void EINT1_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void EINT2_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void EINT3_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void EINT4_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void EINT5_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void GPA_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));
void GPB_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));
void GPC_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));
void GPD_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));

void GPE_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));
void GPF_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));
void QSPI0_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void SPI0_IRQHandler    (void) __attribute__((weak, alias("Default_Handler")));
void EBRAKE0_IRQHandler (void) __attribute__((weak, alias("Default_Handler")));
void EPWM0_P0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EPWM0_P1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EPWM0_P2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EBRAKE1_IRQHandler (void) __attribute__((weak, alias("Default_Handler")));
void EPWM1_P0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EPWM1_P1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EPWM1_P2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));

void TIMER0_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void TIMER1_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void TIMER2_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void TIMER3_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void UART0_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void UART1_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void I2C0_IRQHandler    (void) __attribute__((weak, alias("Default_Handler")));
void I2C1_IRQHandler    (void) __attribute__((weak, alias("Default_Handler")));

void PDMA0_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void DAC0_IRQHandler    (void) __attribute__((weak, alias("Default_Handler")));
void EADC00_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void EADC01_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void ACMP01_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void EADC02_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void EADC03_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void UART2_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void UART3_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void QSPI1_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void SPI1_IRQHandler    (void) __attribute__((weak, alias("Default_Handler")));
void SPI2_IRQHandler    (void) __attribute__((weak, alias("Default_Handler")));

void ETI_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));
void CRC0_IRQHandler    (void) __attribute__((weak, alias("Default_Handler")));
void SC0_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));
void NS_ISP_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void SCU_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));
void SDH0_IRQHandler    (void) __attribute__((weak, alias("Default_Handler")));
void HSUSBD_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void EMAC_IRQHandler    (void) __attribute__((weak, alias("Default_Handler")));
void WDT1_IRQHandler    (void) __attribute__((weak, alias("Default_Handler")));

void PQC_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));
void CRYPTO_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void GPG_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));
void EINT6_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void UART4_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void USCI0_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void USCI1_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void BPWM0_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void BPWM1_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));

void ECAP0_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void ECAP1_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void GPH_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));
void EINT7_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));

void PSIO_IRQHandler    (void) __attribute__((weak, alias("Default_Handler")));
void WWDT1_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void HSUSBH_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void HSOTG_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void NS_SRAMPE_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void CACHE_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));

void PDMA1_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void LCD_IRQHandler     (void) __attribute__((weak, alias("Default_Handler")));
void TRNG_IRQHandler    (void) __attribute__((weak, alias("Default_Handler")));
void I3C0_IRQHandler    (void) __attribute__((weak, alias("Default_Handler")));
void I3C1_IRQHandler    (void) __attribute__((weak, alias("Default_Handler")));
void KS_IRQHandler      (void) __attribute__((weak, alias("Default_Handler")));
void TAMPER_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));

void CANFD00_IRQHandler (void) __attribute__((weak, alias("Default_Handler")));
void CANFD01_IRQHandler (void) __attribute__((weak, alias("Default_Handler")));
void CANFD10_IRQHandler (void) __attribute__((weak, alias("Default_Handler")));
void CANFD11_IRQHandler (void) __attribute__((weak, alias("Default_Handler")));

void LLSI0_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void LLSI1_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));

void LLSI2_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void LLSI3_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void LLSI4_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void LLSI5_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void LLSI6_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void LLSI7_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void LLSI8_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void LLSI9_IRQHandler   (void) __attribute__((weak, alias("Default_Handler")));
void ELLSI0_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));
void ELLSI1_IRQHandler  (void) __attribute__((weak, alias("Default_Handler")));

/*----------------------------------------------------------------------------
  Exception / Interrupt Vector table
 *----------------------------------------------------------------------------*/
#if defined ( __GNUC__ )
    #pragma GCC diagnostic push
    #pragma GCC diagnostic ignored "-Wpedantic"
#endif

/* Add dummy definitions to suppress MISRA-C config error.
 * (Copied from Library/CMSIS/Core/Include/m-profile/cmsis_armclang_m.h)
 */
#ifndef __VECTOR_TABLE_ATTRIBUTE
#define __VECTOR_TABLE_ATTRIBUTE  __attribute__((used, section("RESET")))
#endif

const VECTOR_TABLE_Type SYS_RESET_VECTOR[] __attribute__((section("SYS-RESET-VTOR"))) =
{
    (VECTOR_TABLE_Type)(&__INITIAL_SP),       /*       Initial Stack Pointer                            */
    Reset_Handler,                            /*       Reset Handler                                    */
    NMI_Handler,                              /*   -14 NMI Handler                                      */
    HardFault_Handler,                        /*   -13 Hard Fault Handler                               */
    MemManage_Handler,                        /*   -12 MPU Fault Handler                                */
    BusFault_Handler,                         /*   -11 Bus Fault Handler                                */
    UsageFault_Handler,                       /*   -10 Usage Fault Handler                              */
    SecureFault_Handler,                      /*    -9 Secure Fault Handler                             */
    0,                                        /*       Reserved                                         */
    0,                                        /*       Reserved                                         */
    0,                                        /*       Reserved                                         */
    SVC_Handler,                              /*    -5 SVC Handler                                      */
    DebugMon_Handler,                         /*    -4 Debug Monitor Handler                            */
    0,                                        /*       Reserved                                         */
    PendSV_Handler,                           /*    -2 PendSV Handler Handler                           */
    Default_Handler,                          /*    -1 SysTick Handler                                  */
};

/* Static vector table */
const VECTOR_TABLE_Type __VECTOR_TABLE[FMC_VECMAP_SIZE / 4U] __VECTOR_TABLE_ATTRIBUTE =
{
    (VECTOR_TABLE_Type)(&__INITIAL_SP),       /*!<      Initial Stack Pointer                            */
    Reset_Handler,                            /*!<      Reset Handler                                    */
    NMI_Handler,                              /*!<  -14 NMI Handler                                      */
    HardFault_Handler,                        /*!<  -13 Hard Fault Handler                               */
    MemManage_Handler,                        /*!<  -12 MPU Fault Handler                                */
    BusFault_Handler,                         /*!<  -11 Bus Fault Handler                                */
    UsageFault_Handler,                       /*!<  -10 Usage Fault Handler                              */
    SecureFault_Handler,                      /*!<   -9 Secure Fault Handler                             */
    NULL,                                     /*!<   -8 Reserved                                         */
    NULL,                                     /*!<   -7 Reserved                                         */
    NULL,                                     /*!<   -6 Reserved                                         */
    SVC_Handler,                              /*!<   -5 SVC Handler                                      */
    DebugMon_Handler,                         /*!<   -4 Debug Monitor Handler                            */
    NULL,                                     /*!<   -3 Reserved                                         */
    PendSV_Handler,                           /*!<   -2 PendSV Handler Handler                           */
    SysTick_Handler,                          /*!<   -1 SysTick Handler                                  */

    BODOUT_IRQHandler,                        /*!<    0 Brown-Out Low Voltage Detected Interrupt Handler */
    IRC_IRQHandler,                           /*!<    1 IRC TRIM Interrupt Handler                       */
    PWRWU_IRQHandler,                         /*!<    2 Power Mode Controller Interrupt Handler          */
    SRAMPE_IRQHandler,                        /*!<    3 SRAM Parity Check Error Interrupt Handler        */
    CKFAIL_IRQHandler,                        /*!<    4 Clock Fail Detected Interrupt Handler            */
    ISP_IRQHandler,                           /*!<    5 FMC ISP Interrupt Handler                        */
    RTC_IRQHandler,                           /*!<    6 RTC Interrupt Handler                            */
    RTC_TAMPER_IRQHandler,                    /*!<    7 RTC Tamper Interrupt Handler                     */
    WDT0_IRQHandler,                          /*!<    8 Watchdog Timer 0 Interrupt Handler               */
    WWDT0_IRQHandler,                         /*!<    9 Window Watchdog Timer 0 Interrupt Handler        */

    EINT0_IRQHandler,                         /*!<   10 External Input 0 Interrupt Handler               */
    EINT1_IRQHandler,                         /*!<   11 External Input 1 Interrupt Handler               */
    EINT2_IRQHandler,                         /*!<   12 External Input 2 Interrupt Handler               */
    EINT3_IRQHandler,                         /*!<   13 External Input 3 Interrupt Handler               */
    EINT4_IRQHandler,                         /*!<   14 External Input 4 Interrupt Handler               */
    EINT5_IRQHandler,                         /*!<   15 External Input 5 Interrupt Handler               */
    GPA_IRQHandler,                           /*!<   16 GPIO Port A Interrupt Handler                    */
    GPB_IRQHandler,                           /*!<   17 GPIO Port B Interrupt Handler                    */
    GPC_IRQHandler,                           /*!<   18 GPIO Port C Interrupt Handler                    */
    GPD_IRQHandler,                           /*!<   19 GPIO Port D Interrupt Handler                    */

    GPE_IRQHandler,                           /*!<   20 GPIO Port E Interrupt Handler                    */
    GPF_IRQHandler,                           /*!<   21 GPIO Port F Interrupt Handler                    */
    QSPI0_IRQHandler,                         /*!<   22 QSPI0 Interrupt Handler                          */
    SPI0_IRQHandler,                          /*!<   23 SPI0 Interrupt Handler                           */
    EBRAKE0_IRQHandler,                       /*!<   24 EBRAKE0 Interrupt Handler                        */
    EPWM0_P0_IRQHandler,                      /*!<   25 EPWM0_P0 Interrupt Handler                       */
    EPWM0_P1_IRQHandler,                      /*!<   26 EPWM0_P1 Interrupt Handler                       */
    EPWM0_P2_IRQHandler,                      /*!<   27 EPWM0_P2 Interrupt Handler                       */
    EBRAKE1_IRQHandler,                       /*!<   28 EBRAKE1 Interrupt Handler                        */
    EPWM1_P0_IRQHandler,                      /*!<   29 EPWM1_P0 Interrupt Handler                       */

    EPWM1_P1_IRQHandler,                      /*!<   30 EPWM1_P1 Interrupt Handler                       */
    EPWM1_P2_IRQHandler,                      /*!<   31 EPWM1_P2 Interrupt Handler                       */
    TIMER0_IRQHandler,                        /*!<   32 Timer0 Interrupt Handler                         */
    TIMER1_IRQHandler,                        /*!<   33 Timer1 Interrupt Handler                         */
    TIMER2_IRQHandler,                        /*!<   34 Timer2 Interrupt Handler                         */
    TIMER3_IRQHandler,                        /*!<   35 Timer3 Interrupt Handler                         */
    UART0_IRQHandler,                         /*!<   36 UART0 Interrupt Handler                          */
    UART1_IRQHandler,                         /*!<   37 UART1 Interrupt Handler                          */
    I2C0_IRQHandler,                          /*!<   38 I2C0 Interrupt Handler                           */
    I2C1_IRQHandler,                          /*!<   39 I2C1 Interrupt Handler                           */

    PDMA0_IRQHandler,                         /*!<   40 PDMA0 Interrupt Handler                          */
    DAC0_IRQHandler,                          /*!<   41 DAC0 Interrupt Handler                           */
    EADC00_IRQHandler,                        /*!<   42 EADC0 Interrupt 0 Handler                        */
    EADC01_IRQHandler,                        /*!<   43 EADC0 Interrupt 1 Handler                        */
    ACMP01_IRQHandler,                        /*!<   44 ACMP0 and ACMP1 Interrupt Handler                */
    NULL,                                     /*!<   45 Reserved                                         */
    EADC02_IRQHandler,                        /*!<   46 EADC0 Interrupt 2 Handler                        */
    EADC03_IRQHandler,                        /*!<   47 EADC0 Interrupt 3 Handler                        */
    UART2_IRQHandler,                         /*!<   48 UART2 Interrupt Handler                          */
    UART3_IRQHandler,                         /*!<   49 UART3 Interrupt Handler                          */

    QSPI1_IRQHandler,                         /*!<   50 QSPI1 Interrupt Handler                          */
    SPI1_IRQHandler,                          /*!<   51 SPI1 Interrupt Handler                           */
    SPI2_IRQHandler,                          /*!<   52 SPI2 Interrupt Handler                           */
    NULL,                                     /*!<   53 Reserved                                         */
    NULL,                                     /*!<   54 Reserved                                         */
    NULL,                                     /*!<   55 Reserved                                         */
    ETI_IRQHandler,                           /*!<   56 ETI Interrupt Handler                            */
    CRC0_IRQHandler,                          /*!<   57 CRC0 Interrupt Handler                           */
    SC0_IRQHandler,                           /*!<   58 SC0 Interrupt Handler                            */
    NS_ISP_IRQHandler,                        /*!<   59 NS FMC ISP Interrupt Handler                     */

    SCU_IRQHandler,                           /*!<   60 SCU Interrupt Handler                            */
    NULL,                                     /*!<   61 Reserved                                         */
    NULL,                                     /*!<   62 Reserved                                         */
    NULL,                                     /*!<   63 Reserved                                         */
    SDH0_IRQHandler,                          /*!<   64 SDH Interrupt Handler                            */
    HSUSBD_IRQHandler,                        /*!<   65 HSUSBD Interrupt Handler                         */
    EMAC_IRQHandler,                          /*!<   66 EMAC Interrupt Handler                           */
    WDT1_IRQHandler,                          /*!<   67 Watchdog Timer 1 Interrupt Handler               */
    NULL,                                     /*!<   68 Reserved                                         */
    NULL,                                     /*!<   69 Reserved                                         */

    PQC_IRQHandler,                           /*!<   70 PQC Interrupt Handler                            */
    CRYPTO_IRQHandler,                        /*!<   71 CRYPTO Interrupt Handler                         */
    GPG_IRQHandler,                           /*!<   72 GPIO Port G Interrupt Handler                    */
    EINT6_IRQHandler,                         /*!<   73 External Input 6 Interrupt Handler               */
    UART4_IRQHandler,                         /*!<   74 UART4 Interrupt Handler                          */
    NULL,                                     /*!<   75 Reserved                                         */
    USCI0_IRQHandler,                         /*!<   76 USCI0 Interrupt Handler                          */
    NULL,                                     /*!<   77 Reserved                                         */
    BPWM0_IRQHandler,                         /*!<   78 BPWM0 Interrupt Handler                          */
    NULL,                                     /*!<   79 Reserved                                         */

    NULL,                                     /*!<   80 Reserved                                         */
    NULL,                                     /*!<   81 Reserved                                         */
    NULL,                                     /*!<   82 Reserved                                         */
    NULL,                                     /*!<   83 Reserved                                         */
    NULL,                                     /*!<   84 Reserved                                         */
    NULL,                                     /*!<   85 Reserved                                         */
    ECAP0_IRQHandler,                         /*!<   86 ECAP0 Interrupt Handler                          */
    ECAP1_IRQHandler,                         /*!<   87 ECAP1 Interrupt Handler                          */
    GPH_IRQHandler,                           /*!<   88 GPIO Port H Interrupt Handler                    */
    EINT7_IRQHandler,                         /*!<   89 External Input 7 Interrupt Handler               */

    PSIO_IRQHandler,                          /*!<   90 PSIO Interrupt Handler                           */
    WWDT1_IRQHandler,                         /*!<   91 Window Watchdog Timer 1 Interrupt Handler        */
    HSUSBH_IRQHandler,                        /*!<   92 HSUSBH Interrupt Handler                         */
    HSOTG_IRQHandler,                         /*!<   93 HSOTG Interrupt Handler                          */
    NULL,                                     /*!<   94 Reserved                                         */
    NULL,                                     /*!<   95 Reserved                                         */
    NS_SRAMPE_IRQHandler,                     /*!<   96 NS SRAM parity check failed Interrupt Handler    */
    CACHE_IRQHandler,                         /*!<   97 CACHE Interrupt Handler                          */
    PDMA1_IRQHandler,                         /*!<   98 PDMA1 Interrupt Handler                          */
    NULL,                                     /*!<   99 Reserved                                         */

    LCD_IRQHandler,                           /*!<  100 LCD Interrupt Handler                            */
    TRNG_IRQHandler,                          /*!<  101 TRNG Interrupt Handler                           */
    NULL,                                     /*!<  102 Reserved                                         */
    NULL,                                     /*!<  103 Reserved                                         */
    NULL,                                     /*!<  104 Reserved                                         */
    NULL,                                     /*!<  105 Reserved                                         */
    NULL,                                     /*!<  106 Reserved                                         */
    NULL,                                     /*!<  107 Reserved                                         */
    I3C0_IRQHandler,                          /*!<  108 I3C0 Interrupt Handler                           */
    KS_IRQHandler,                            /*!<  109 KS Interrupt Handler                             */

    TAMPER_IRQHandler,                        /*!<  110 TAMPER Interrupt Handler                         */
    I3C1_IRQHandler,                          /*!<  111 I3C1 Interrupt Handler                           */
    CANFD00_IRQHandler,                       /*!<  112 CANFD00 Interrupt Handler                        */
    CANFD01_IRQHandler,                       /*!<  113 CANFD01 Interrupt Handler                        */
    CANFD10_IRQHandler,                       /*!<  114 CANFD10 Interrupt Handler                        */
    CANFD11_IRQHandler,                       /*!<  115 CANFD11 Interrupt Handler                        */
    NULL,                                     /*!<  116 Reserved                                         */
    NULL,                                     /*!<  117 Reserved                                         */
    NULL,                                     /*!<  118 Reserved                                         */
    NULL,                                     /*!<  119 Reserved                                         */

    NULL,                                     /*!<  120 Reserved                                         */
    NULL,                                     /*!<  121 Reserved                                         */
    NULL,                                     /*!<  122 Reserved                                         */
    NULL,                                     /*!<  123 Reserved                                         */
    NULL,                                     /*!<  124 Reserved                                         */
    NULL,                                     /*!<  125 Reserved                                         */
    NULL,                                     /*!<  126 Reserved                                         */
    NULL,                                     /*!<  127 Reserved                                         */
    LLSI0_IRQHandler,                         /*!<  128 LLSI0 Interrupt Handler                          */
    LLSI1_IRQHandler,                         /*!<  129 LLSI1 Interrupt Handler                          */

    LLSI2_IRQHandler,                         /*!<  130 LLSI2 Interrupt Handler                          */
    LLSI3_IRQHandler,                         /*!<  131 LLSI3 Interrupt Handler                          */
    LLSI4_IRQHandler,                         /*!<  132 LLSI4 Interrupt Handler                          */
    LLSI5_IRQHandler,                         /*!<  133 LLSI5 Interrupt Handler                          */
    LLSI6_IRQHandler,                         /*!<  134 LLSI6 Interrupt Handler                          */
    LLSI7_IRQHandler,                         /*!<  135 LLSI7 Interrupt Handler                          */
    LLSI8_IRQHandler,                         /*!<  136 LLSI8 Interrupt Handler                          */
    LLSI9_IRQHandler,                         /*!<  137 LLSI9 Interrupt Handler                          */
    ELLSI0_IRQHandler,                        /*!<  138 ELLSI0 Interrupt Handler                         */
    ELLSI1_IRQHandler,                        /*!<  139 ELLSI1 Interrupt Handler                         */
};

#if defined ( __GNUC__ )
    #pragma GCC diagnostic pop
#endif

/* If some peripherals (e.g. Hyper RAM) must be initialized before startup routine
 *   user can implement its own Reset_Handler_PreInit to do early initialization.
 *
 * All code in Reset_Handler_PreInit must have the same load address and execution address;
 * otherwise, users need to provide their own implementation of Reset_Handler_PreInit.
 */
__WEAK void Reset_Handler_PreInit(void)
{
    /* Prevent using C runtime library functions (e.g. printf)
     * or reading global variables in this function.
     */
#ifndef NVT_CMSE_NON_SECURE
    /* SystemCoreClock is not initialized at this stage,
       so initialize it manually to ensure correct timeout checks. */
    SystemCoreClock = __HSI;
    /* Clock Setting is only available in secure mode */
    /* Unlock protected registers */
    SYS_UnlockReg();
    /* Set PCLK0 to HCLK/2 */
    CLK_SET_PCLK0DIV(CLK_PCLKDIV_APB0DIV_DIV2);
    /* Set PCLK1 to HCLK/2 */
    CLK_SET_PCLK1DIV(CLK_PCLKDIV_APB1DIV_DIV2);
    /* Set core clock */
    (void)CLK_SetCoreClock(FREQ_180MHZ);
    /* Update System Core Clock */
    SystemCoreClockUpdate();
    /* Lock protected registers */
    SYS_LockReg();
#endif
}

/*----------------------------------------------------------------------------
  Reset Handler called on controller reset
 *----------------------------------------------------------------------------*/
#ifdef MKROM_MSP_PSP_CHECK
uint32_t CHECK_MSPLIM  __attribute__((section(".bss.NoInit")));
uint32_t CHECK_PSPLIM  __attribute__((section(".bss.NoInit")));
#endif

#if defined (__GNUC__) && !defined(__ARMCC_VERSION)
    __attribute__((naked))
#else
    __NO_RETURN
#endif
void Reset_Handler(void)
{
    __set_PSP((uint32_t)(&__INITIAL_SP));

#if defined(__ARM_ARCH_8M_MAIN__) || defined(__ARM_ARCH_8M_BASE__) || \
    defined(__ARM_ARCH_8_1M_MAIN__)
    __set_MSPLIM((uint32_t)(&__STACK_LIMIT));
    __set_PSPLIM((uint32_t)(&__STACK_LIMIT));
#endif

#if (defined (__FPU_USED) && (__FPU_USED == 1U))
    SCB->CPACR |= ((3UL << (10UL * 2UL)) |      /* set CP10 Full Access */
                   (3UL << (11UL * 2UL)));      /* set CP11 Full Access */
#endif

#if defined (__ARM_FEATURE_CMSE) && (__ARM_FEATURE_CMSE == 3U)
    __TZ_set_STACKSEAL_S((uint32_t *)(&__STACK_SEAL));
#endif

    /* Enable CACHE only in secure mode because CACHE is secure by default. */
    if (SCU_IS_CPU_NS(SCU_NS) == 0U)
    {
#if 0   //ndef __PLDM_EMU__
        Reset_Handler_PreInit();
        /* When CACHE is enabled, data coherence must be care about when updaing flash. */
        CACHE_Flush();
        CACHE_Enable();
#endif
    }

#ifdef __MICROLIB /* or SystemInit is copied from Flash to SRAM to execute. */
    /* SystemInit is declared as __attribute__((constructor)) */
#else
    SystemInit();
#endif
    __PROGRAM_START();      /* Enter PreMain (C library entry point) */
}


#if defined(__ARMCC_VERSION) && (__ARMCC_VERSION >= 6010050)
    #pragma clang diagnostic push
    #pragma clang diagnostic ignored "-Wmissing-noreturn"
#endif

/*----------------------------------------------------------------------------
  Hard Fault Handler
 *----------------------------------------------------------------------------*/
extern void ProcessHardFault(uint32_t *pu32StackFrame);

__WEAK void HardFault_Handler(void)
{
    uint32_t u32IRQ = 0;
    uint32_t *pu32StackFrame = (uint32_t *)NULL;

    /*
        r0  = pu32StackFrame[0]
        r1  = pu32StackFrame[1]
        r2  = pu32StackFrame[2]
        r3  = pu32StackFrame[3]
        r12 = pu32StackFrame[4]
        lr  = pu32StackFrame[5]
        pc  = pu32StackFrame[6]
        psr = pu32StackFrame[7]
    */

    (void)u32IRQ;

    __ASM volatile("mrs %0, ipsr            \n" // Read IPSR (Exception number)
                   "sub %0, #16             \n" // Get it into IRQn_Type range
                   "tst lr, #4              \n" // Select the stack which was in use
                   "ite eq                  \n"
                   "mrseq %1, msp           \n"
                   "mrsne %1, psp           \n"
                   : "=r"(u32IRQ), "=r"(pu32StackFrame));

    // Get the instruction caused the hardfault
    ProcessHardFault(pu32StackFrame);
}

#ifdef _RTE_
__WEAK void MemManage_Handler(void)
{
    // 1. Check the fault status register
    uint32_t u32MMFSR = SCB->CFSR & 0xFF; // Memory Management Fault Status Register (lower 8 bits of CFSR)

    // 2. Analyze the fault
    if (u32MMFSR & SCB_CFSR_IACCVIOL_Msk)
    {
        // Instruction Access Violation (e.g., executing from a non-executable region)
        // Log or handle the error
    }

    if (u32MMFSR & SCB_CFSR_DACCVIOL_Msk)
    {
        // Data Access Violation (e.g., accessing privileged memory in unprivileged mode)
        // Log or handle the error
        debug_printf("* Please set Default Processor mode for Thread execution to Privileged mode in RTX_Config.h !");
    }

    if (u32MMFSR & SCB_CFSR_MUNSTKERR_Msk)
    {
        // Unstacking fault during exception return
        if (MPU->CTRL & MPU_CTRL_ENABLE_Msk)
        {
            uint32_t control = __get_CONTROL();

            if (control & CONTROL_nPRIV_Msk)
            {
                debug_printf(" * Please set Default Processor mode for Thread execution to Privileged mode in RTX_Config.h !");
            }
        }
    }

    if (u32MMFSR & SCB_CFSR_MSTKERR_Msk)
    {
        // Stacking fault during exception entry
    }

    // 3. Get the faulting address (if available)
    if (u32MMFSR & SCB_CFSR_MMARVALID_Msk)
    {
        //uint32_t fault_address = SCB->MMFAR; // Memory Management Fault Address Register
        // Use this address for debugging
    }

    for (;;) {} // Fallback infinite loop (for debugging)
}
#endif  // _RTE_

/*----------------------------------------------------------------------------
  Default Handler for Exceptions / Interrupts
 *----------------------------------------------------------------------------*/
void Default_Handler(void)
{
#if 1   // Uncomment to check unhandle IRQ
    uint32_t u32IPSR;

    PA0 = 1;
    u32IPSR = __get_IPSR();
    printf("\nUnexpected IRQ: %d\n", u32IPSR - 16);
#endif

    for (;;) {}
}

#if defined(__ARMCC_VERSION) && (__ARMCC_VERSION >= 6010050)
    #pragma clang diagnostic pop
#endif
