/**************************************************************************//**
 * @file    xomlib_LLVM.c
 * @version V3.00
 * @brief   Function pointer for XOM APIs.
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2024 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

/* XOM function entry points of the LLVM-built XOMLib_Code image.
   The XOM functions live in the .xom section at 0x00104000; their addresses
   depend on the compiler (each compiler lays out xom.c differently), so each
   compiler has its own file (see xomlib_GNUC.c / xomlib_ARMCLANG.c).
   Addresses below are from the LLVM XOMLib_Code link map; xom.c itself is
   built with optimize: none, so these do not change with the .text
   optimization level. */

#include "NuMicro.h"

/*------------------------------*/
/*  XOMLib address definitions  */
/*------------------------------*/
#define XOM_ADD_ADDR    0x00104001
#define XOM_SUB_ADDR    0x00104015
#define XOM_MUL_ADDR    0x00104029
#define XOM_DIV_ADDR    0x0010403D
#define XOM_SUM_ADDR    0x00104055

int32_t (*XOM_Add)(int32_t a,     int32_t b) = (int32_t (*)(int32_t a,     int32_t b))(XOM_ADD_ADDR);
int32_t (*XOM_Sub)(int32_t a,     int32_t b) = (int32_t (*)(int32_t a,     int32_t b))(XOM_SUB_ADDR);
int32_t (*XOM_Mul)(int32_t a,     int32_t b) = (int32_t (*)(int32_t a,     int32_t b))(XOM_MUL_ADDR);
int32_t (*XOM_Div)(int32_t a,     int32_t b) = (int32_t (*)(int32_t a,     int32_t b))(XOM_DIV_ADDR);
int32_t (*XOM_Sum)(int32_t *pbuf, int32_t n) = (int32_t (*)(int32_t *pbuf, int32_t n))(XOM_SUM_ADDR);
