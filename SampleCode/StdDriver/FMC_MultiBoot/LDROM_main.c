/**************************************************************************//**
 * @file    main.c
 * @version V1.00
 * @brief   A multi-boot system to boot different applications from different address.
 *          This sample code implemented 1 LDROM code and 4 APROM code.
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2023 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include "NuMicro.h"

#if defined (__GNUC__) && !defined(__ARMCC_VERSION)
/* Empty function to reduce code size for GCC */
void ProcessHardFault(uint32_t *pu32StackFrame) {}
#endif

#ifdef __PICOLIBC__
/* LDROM runs from 8 KiB of Flash. picolibc's default printf (vfprintf)
   pulls in the double-precision Ryu dtoa engine (~4 KiB), which does not
   fit in LDROM. All output in this file is integer-only, so print through
   the integer-only __i_vfprintf variant instead. Do NOT use %f/%e/%g/%a
   here: the integer variant does not implement floating-point formats.
   (newlib, used by GCC, provides iprintf natively; AC6's library does
   not, so iprintf maps back to printf there.) */
__attribute__((format(printf, 1, 2)))
int iprintf(const char *fmt, ...)
{
    va_list ap;
    int ret;
    va_start(ap, fmt);
    ret = __i_vfprintf(stdout, fmt, ap);
    va_end(ap);
    return ret;
}
#elif defined(__ARMCC_VERSION)
/* AC6's C library has no integer-only printf: use the full printf. */
#define iprintf printf
#endif
/* newlib (GCC) provides iprintf natively: nothing to define. */

void SYS_Init(void)
{
    /* Unlock protected registers */
    SYS_UnlockReg();

    /* Update System Core Clock */
    /* User can use SystemCoreClockUpdate() to calculate SystemCoreClock. */
    SystemCoreClockUpdate();

    /* Enable UART module clock */
    SetDebugUartCLK();

    /*---------------------------------------------------------------------------------------------------------*/
    /* Init I/O Multi-function                                                                                 */
    /*---------------------------------------------------------------------------------------------------------*/
    SetDebugUartMFP();

    /* Lock protected registers */
    SYS_LockReg();
}

int main(void)
{

    /* Init System, IP clock and multi-function I/O */
    SYS_Init();
    /* Init Debug UART for print message */
    InitDebugUart();

    /*
        This sample code shows how to boot with different firmware images in APROM.
        In the code, VECMAP is used to implement multi-boot function. Software set VECMAP
        to remap page of VECMAP to 0x0 ~ 0x3FF.
        NOTE: VECMAP only valid when CBS = 00'b or 10'b.

        To use this sample code, please:
        1. Build all targets and download to device individually. The targets are:
            FMC_MultiBoot_0x100000, RO=0x100000
            FMC_MultiBoot_0x160000, RO=0x160000
            FMC_MultiBoot_0x1C0000, RO=0x1C0000
            FMC_MultiBoot_0x220000, RO=0x220000
            FMC_MultiBoot_0x280000, RO=0x280000
            FMC_MultiBoot_LDROM,    RO=0xF100000
        2. Reset MCU to execute FMC_MultiBoot.

    */

    iprintf("\nVECMAP: 0x%08X\n", FMC_GetVECMAP());
    iprintf("PC    : 0x%08X\n", __PC());
    iprintf("Press any key to Boot from 0x100000.\n");
    getchar();
    SYS_UnlockReg();    /* Unlock protected registers */
    FMC_Open();         /* Enable FMC ISP function */
    FMC_SetVectorPageAddr(0x100000);

    if (g_FMC_i32ErrCode != 0)
    {
        iprintf("FMC_SetVectorPageAddr failed !\n");
        goto lexit;
    }

    /* Use reset CPU only or reset system to reset to new vector page */
#if 0
    iprintf("SYS_ResetCPU\n");
    UART_WAIT_TX_EMPTY(DEBUG_PORT);
    /* Reset CPU only to reset to new vector page */
    SYS_ResetCPU();
#else
    iprintf("NVIC_SystemReset\n");
    UART_WAIT_TX_EMPTY(DEBUG_PORT);
    /* Reset System to reset to new vector page. */
    NVIC_SystemReset();
#endif

lexit:

    while (1);
}

/*** (C) COPYRIGHT 2023 Nuvoton Technology Corp. ***/
