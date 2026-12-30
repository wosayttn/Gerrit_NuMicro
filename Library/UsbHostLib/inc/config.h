/**************************************************************************//**
 * @file     config.h
 * @version  V1.00
 * @brief    This header file defines the configuration of USB Host library.
 *
 * @copyright SPDX-License-Identifier: Apache-2.0
 * @copyright Copyright (C) 2021 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

#ifndef  _USBH_CONFIG_H_
#define  _USBH_CONFIG_H_

#include <stdarg.h>

#define USBNULL                ((void*)0)                 ///< For USB Library Usage: USBNULL pointer
extern int usbh_printf(const char *fmt, ...);        ///< For USB Library Usage: debug print function

/// @cond HIDDEN_SYMBOLS

/*----------------------------------------------------------------------------------------*/
/*   Hardware settings                                                                    */
/*----------------------------------------------------------------------------------------*/
#define HCLK_MHZ               220       /* used for loop-delay. must be larger than
                                            true HCLK clock MHz                        */

//#define ENABLE_OHCI0                      /* Enable OHCI host controller                */
//#define ENABLE_OHCI1
//#define ENABLE_EHCI                       /* Enable EHCI host controller                */
#define ENABLE_DWC                          /* Enable DWC host controller                */

#define ENABLE_OHCI0_IRQ()      NVIC_EnableIRQ(USBH0_IRQn)
#define DISABLE_OHCI0_IRQ()     NVIC_DisableIRQ(USBH0_IRQn)
#define ENABLE_OHCI1_IRQ()      NVIC_EnableIRQ(USBH1_IRQn)
#define DISABLE_OHCI1_IRQ()     NVIC_DisableIRQ(USBH1_IRQn)
#define ENABLE_EHCI_IRQ()       NVIC_EnableIRQ(HSUSBH_IRQn)
#define DISABLE_EHCI_IRQ()      NVIC_DisableIRQ(HSUSBH_IRQn)

#define ENABLE_DWC0_IRQ()       NVIC_EnableIRQ(HSUSBH_IRQn)
#define DISABLE_DWC0_IRQ()      NVIC_DisableIRQ(HSUSBH_IRQn)

#define DWC_PORT_CNT           1            /* HSUSBH0 exposes one DWC root port          */
#define DWC2_MAX_CHANNELS      16U          /* HSUSBH0 channel register entries           */
#define DWC2_MAX_PIPES         16U          /* Fixed software pipe pool for the MVP       */
#define DWC2_ACTIVE_CHANNELS   16U          /* Static HSUSBH0 channel contract            */
#define DWC2_PERIODIC_CHANNEL_LIMIT 15U     /* Leave one channel for non-periodic work    */
#define DWC2_SOF_MAX_ACTIONS    4U          /* Bounded periodic starts per SOF IRQ         */
#define DWC2_SOF_MAX_CYCLES 22000U          /* CPU-cycle guard when DWT cycle count runs  */
#define DWC2_SOF_FALLBACK_ACTIONS 2U        /* Bounded actions when DWT is unavailable     */
#define DWC2_PERIODIC_PROFILE_ENABLED 1U    /* Direct-route 60 MHz admission profile       */
#define DWC2_SOF_CYCLE_COUNTER_PROVEN 0U    /* DWT is not assumed enabled by this BSP      */
#define DWC2_PERIODIC_BUDGET_PERCENT 80U    /* Conservative USB periodic allocation limit  */
#define DWC2_PERIODIC_HS_MAX_PACKET 1024U   /* USB 2.0 HS interrupt maximum packet         */
#define DWC2_PERIODIC_FS_MAX_PACKET 64U     /* USB 2.0 FS interrupt maximum packet         */
#define DWC2_PERIODIC_LS_MAX_PACKET 8U      /* USB 2.0 LS interrupt maximum packet         */
#define DWC2_PERIODIC_FIXED_PROTOCOL_BITS 768U /* Token/handshake/EOP/IPD upper envelope   */
#define DWC2_PERIODIC_PROGRAM_PHY_CLOCKS 600U /* 10 us start guard at 60 MHz                */
#define DWC2_PERIODIC_GUARD_DIVISOR 4U      /* Reserve final quarter of a root tick         */
#define DWC2_FIFO_RX_WORDS     256U         /* Fixed RX FIFO size in 32-bit words         */
#define DWC2_FIFO_NPTX_WORDS   256U         /* Fixed non-periodic TX FIFO size             */
#define DWC2_FIFO_PTX_WORDS    256U         /* Fixed periodic TX FIFO size                 */
#define DWC2_DFIFO_WORDS      2736U         /* HSUSBH0 integration DFIFO capacity         */
#define DWC2_TIMING_CLOCK_HZ  60000000U     /* Verified DWC2 timing clock, independent of link speed */
#define DWC2_HFIR_VALUE       60000U        /* 60 MHz / 1 kHz FS/LS root SOF period        */
#define DWC2_HCFG_VALUE          0U         /* HS/FS/LS enumeration, not FS/LS-only       */
#define DWC2_AHB_BURST_LENGTH    3U         /* INCR4                                      */
#define DWC2_RH_DEBUG            0U         /* Do not call blocking UART printf from IRQ  */
#define DWC2_XFER_DEBUG          0U
#define DWC2_PORT_ENABLE_TIMEOUT_TICKS 10U  /* 100 ms at the 10 ms USB Host tick         */
#ifndef __PLDM_EMU__
#define DWC2_XFER_TIMEOUT_TICKS  500U
#else
#define DWC2_XFER_TIMEOUT_TICKS  500U
#endif
#define DWC2_MAX_RETRIES         256U

#if (DWC2_ACTIVE_CHANNELS > DWC2_MAX_CHANNELS)
    #error "DWC2_ACTIVE_CHANNELS exceeds the HSUSBH channel register count"
#endif
#if ((DWC2_PERIODIC_CHANNEL_LIMIT == 0U) || \
     (DWC2_PERIODIC_CHANNEL_LIMIT >= DWC2_ACTIVE_CHANNELS))
    #error "DWC2_PERIODIC_CHANNEL_LIMIT must leave a non-periodic channel"
#endif
#if ((DWC2_FIFO_RX_WORDS + DWC2_FIFO_NPTX_WORDS + DWC2_FIFO_PTX_WORDS) > DWC2_DFIFO_WORDS)
    #error "DWC2 fixed FIFO allocation exceeds the HSUSBH0 DFIFO capacity"
#endif

#define EHCI_PORT_CNT          1            /* Number of EHCI roothub ports               */
#define OHCI_PORT_CNT          2            /* Number of OHCI roothub ports               */
#define OHCI_PER_PORT_POWER                 /* OHCI root hub per port powered             */

#define OHCI_ISO_DELAY         4            /* preserved number frames while scheduling
                                               OHCI isochronous transfer                  */

#define EHCI_ISO_DELAY         2            /* preserved number of frames while
                                               scheduling EHCI isochronous transfer       */

#define EHCI_ISO_RCLM_RANGE    32           /* When inspecting activated iTD/siTD,
                                               unconditionally reclaim iTD/isTD scheduled
                                               in just elapsed EHCI_ISO_RCLM_RANGE ms.    */

#define MAX_DESC_BUFF_SIZE     4096          /* To hold the configuration descriptor, USB
                                               core will allocate a buffer with this size
                                               for each connected device. USB core does
                                               not release it until device disconnected.  */

/*----------------------------------------------------------------------------------------*/
/*   Memory allocation settings                                                           */
/*----------------------------------------------------------------------------------------*/

#define STATIC_MEMORY_ALLOC    0       /* pre-allocate static memory blocks. No dynamic memory aloocation.
                                          But the maximum number of connected devices and transfers are
                                          limited.  */

#define MAX_UDEV_DRIVER        8       /*!< Maximum number of registered drivers                      */
#ifndef MAX_ALT_PER_IFACE
    #define MAX_ALT_PER_IFACE      8       /*!< maximum number of alternative interfaces per interface    */
#endif
#ifndef MAX_EP_PER_IFACE
    #define MAX_EP_PER_IFACE       8       /*!< maximum number of endpoints per interface                 */
#endif
#define MAX_HUB_DEVICE         8       /*!< Maximum number of hub devices                             */

/* Host controller hardware transfer descriptors memory pool. ED/TD/ITD of OHCI and QH/QTD of EHCI
   are all allocated from this pool. Allocated unit size is determined by MEM_POOL_UNIT_SIZE.
   May allocate one or more units depend on hardware descriptor type.                                 */

#define HW_MEM_UNIT_SIZE       64       /*!< A fixed hard coding setting. Do not change it!            */
#define HW_MEM_UNIT_NUM        128      /*!< Increase this or heap size if memory allocate failed.     */

/* USB transfer memory pool. For non-cache DMA memory allocation. */

#define DMA_MEM_UNIT_SIZE    1024      /*!< A fixed hard coding setting. Do not change it!            */
#define DMA_MEM_UNIT_NUM       64      /*!< Increase this or heap size if memory allocate failed.     */

/*----------------------------------------------------------------------------------------*/
/*   Re-defined staff for various compiler                                                */
/*----------------------------------------------------------------------------------------*/
#ifdef __ICCARM__
    #define   __inline    inline
#endif

/*----------------------------------------------------------------------------------------*/
/*   Debug settings                                                                       */
/*----------------------------------------------------------------------------------------*/
#define ENABLE_ERROR_MSG                    /* enable debug messages                      */
#define ENABLE_DEBUG_MSG                    /* enable debug messages                      */
//#define ENABLE_VERBOSE_DEBUG              /* verbos debug messages                      */
//#define DUMP_DESCRIPTOR                   /* dump descriptors                           */

#ifdef ENABLE_ERROR_MSG
    #define USB_error            (void)usbh_printf
#else
    #define USB_error(...)
#endif

#ifdef ENABLE_DEBUG_MSG
    #define USB_debug            (void)usbh_printf
    #ifdef ENABLE_VERBOSE_DEBUG
        #define USB_vdebug         (void)usbh_printf
    #else
        #define USB_vdebug(...)
    #endif
#else
    #define USB_debug(...)
    #define USB_vdebug(...)
#endif

/// @endcond HIDDEN_SYMBOLS

#endif  /* _USBH_CONFIG_H_ */
