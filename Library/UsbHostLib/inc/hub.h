/**************************************************************************//**
 * @file     hub.h
 * @version  V1.00
 * @brief    USB Host hub class driver header file.
 *
 * @copyright SPDX-License-Identifier: Apache-2.0
 * @copyright Copyright (C) 2021-2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

#ifndef _USBH_HUB_H_
#define _USBH_HUB_H_

#include <stddef.h>

/// @cond HIDDEN_SYMBOLS

/*--------------------------------------------------------------------------*/
/*   Hub class feature selectors (Table 11-17)                              */
/*--------------------------------------------------------------------------*/
#define FS_C_HUB_LOCAL_POWER           0
#define FS_C_HUB_OVER_CURRENT          1

#define FS_PORT_CONNECTION             0
#define FS_PORT_ENABLE                 1
#define FS_PORT_SUSPEND                2
#define FS_PORT_OVER_CURRENT           3
#define FS_PORT_RESET                  4
#define FS_PORT_POWER                  8
#define FS_C_PORT_CONNECTION           16
#define FS_C_PORT_ENABLE               17
#define FS_C_PORT_SUSPEND              18
#define FS_C_PORT_OVER_CURRENT         19
#define FS_C_PORT_RESET                20

/*--------------------------------------------------------------------------*/
/*   Hub/Port staus and change bits                                         */
/*--------------------------------------------------------------------------*/
#define HUB_S_LOCAL_POWER              (1UL << 0)
#define HUB_S_OVERCURRENT              (1UL << 1)

#define HUB_C_LOCAL_POWER              (1UL << 0)
#define HUB_C_OVERCURRENT              (1UL << 1)

#define PORT_S_CONNECTION              (1UL << 0)
#define PORT_S_ENABLE                  (1UL << 1)
#define PORT_S_SUSPEND                 (1UL << 2)
#define PORT_S_OVERCURRENT             (1UL << 3)
#define PORT_S_RESET                   (1UL << 4)
#define PORT_S_PORT_POWER              (1UL << 8)
#define PORT_S_LOW_SPEED               (1UL << 9)
#define PORT_S_HIGH_SPEED              (1UL << 10)
#define PORT_S_TEST                    (1UL << 11)
#define PORT_S_INDICATOR               (1UL << 12)

#define PORT_C_CONNECTION              (1UL << 0)
#define PORT_C_ENABLE                  (1UL << 1)
#define PORT_C_SUSPEND                 (1UL << 2)
#define PORT_C_OVERCURRENT             (1UL << 3)
#define PORT_C_RESET                   (1UL << 4)

/*--------------------------------------------------------------------------*/
/*   Hub descriptor                                                         */
/*--------------------------------------------------------------------------*/
#define HUB_STATUS_MAX_BYTE             (32U)
#define HUB_STATUS_BITMAP_BYTES(ports) \
    ((((uint32_t)(ports) + 1U) + 7U) / 8U)

#ifdef __ICCARM__
typedef struct
{
    __packed uint8_t  bDescLength;
    __packed uint8_t  bDescriptorType;
    __packed uint8_t  bNbrPorts;
    __packed uint16_t wHubCharacteristics;
    __packed uint8_t  bPwrOn2PwrGood;
    __packed uint8_t  bHubContrCurrent;
    __packed uint8_t  bDeviceRemovble[HUB_STATUS_MAX_BYTE];
    __packed uint8_t  PortPwrCtrlMask[HUB_STATUS_MAX_BYTE];
}  DESC_HUB_T;
#else
typedef struct __attribute__((__packed__))
{
    uint8_t  bDescLength;
    uint8_t  bDescriptorType;
    uint8_t  bNbrPorts;
    uint16_t wHubCharacteristics;
    uint8_t  bPwrOn2PwrGood;
    uint8_t  bHubContrCurrent;
    uint8_t  bDeviceRemovble[HUB_STATUS_MAX_BYTE];
    uint8_t  PortPwrCtrlMask[HUB_STATUS_MAX_BYTE];
}
DESC_HUB_T;
#endif

/*
 *   wHubCharacteristics bit field mask
 */
#define HUB_CHAR_LPSM                  0x0003   /* 00b: global port power, 01b: per port power, 1x: reserved */
#define HUB_CHAR_COMPOUND              0x0004   /* 1: is part of a compond device, 0: is not.       */
#define HUB_CHAR_OCPM                  0x0018   /* 00b: global over-current protection, 01b: per port, 1x: reserved  */
#define HUB_CHAR_TTTT                  0x0060   /* TT think time. 00b: 8FS, 01b: 16FS, 10b: 24FS, 11b: 32FS  */
#define HUB_CHAR_TTTT_Pos              5U
#define HUB_CHAR_PORTIND               0x0080   /* 1: port indicator (LED) supported, 0: not      */
#define HUB_DESC_METADATA_MIN_LENGTH   ((uint32_t)offsetof(DESC_HUB_T, bHubContrCurrent))
#define HUB_DESC_STATUS_LENGTH(ports) \
    ((uint32_t)offsetof(DESC_HUB_T, bDeviceRemovble) + \
     (2U * HUB_STATUS_BITMAP_BYTES(ports)))

#define HUB_IF_PROTOCOL_SINGLE_TT      1U
#define HUB_IF_PROTOCOL_MULTI_TT       2U

#define HUB_TT_MODE_UNKNOWN            0U
#define HUB_TT_MODE_SINGLE             1U
#define HUB_TT_MODE_MULTI              2U

/* port indicator status selectors */
#define HUB_LED_AUTO                   0
#define HUB_LED_AMBER                  1
#define HUB_LED_GREEN                  2
#define HUB_LED_OFF                    3

/*--------------------------------------------------------------------------*/
/*   Port reset retry and time-out settings                                 */
/*--------------------------------------------------------------------------*/
#ifndef __PLDM_EMU__
#define HUB_DEBOUNCE_TIME              500      /* Hub connect/disconnect de-bounce time in ms     */
#define PORT_RESET_RETRY               3        /* port reset retry times                          */
#define PORT_RESET_TIME_MS             50       /* port reset time (ms)                            */
#define PORT_RESET_RETRY_INC_MS        250      /* increased reset time (ms) after reset failed    */
#else
#define HUB_DEBOUNCE_TIME              50      /* Hub connect/disconnect de-bounce time in ms     */
#define PORT_RESET_RETRY               3        /* port reset retry times                          */
#define PORT_RESET_TIME_MS             10       /* port reset time (ms)                            */
#define PORT_RESET_RETRY_INC_MS        100      /* increased reset time (ms) after reset failed    */

#endif

typedef struct hub_dev_t
{
    IFACE_T    *iface;                 /*!< Interface device of this hub          \hideinitializer */
    UTR_T      *utr;                   /*!< Interrupt in UTR of this hub          \hideinitializer */
    uint8_t    buff[HUB_STATUS_MAX_BYTE];   /*!< Interrupt in buffer              \hideinitializer */
    uint8_t    status_change[HUB_STATUS_MAX_BYTE]; /*!< Status-change snapshot       \hideinitializer */
    uint8_t    status_change_bytes;    /*!< Required status-change bytes          \hideinitializer */
    uint8_t    status_change_length;   /*!< Valid snapshot bytes                  \hideinitializer */
    uint8_t    bNbrPorts;              /*!< Number of ports                       \hideinitializer */
    uint8_t    bPwrOn2PwrGood;         /*!< Hub power on to power good time       \hideinitializer */
    uint16_t   wHubCharacteristics;    /*!< Raw hub characteristics descriptor field \hideinitializer */
    uint8_t    hub_address;            /*!< Address assigned to this hub          \hideinitializer */
    uint8_t    link_speed;             /*!< Link speed of this hub                \hideinitializer */
    uint8_t    interface_protocol;     /*!< Hub interface protocol descriptor field \hideinitializer */
    uint8_t    tt_mode;                /*!< Raw protocol-derived TT mode          \hideinitializer */
    uint8_t    tt_think_time_raw;      /*!< Raw wHubCharacteristics.TTTT code    \hideinitializer */
    uint8_t    tt_metadata_valid;      /*!< HS-hub TT metadata is structurally valid \hideinitializer */
    uint32_t   tt_metadata_generation; /*!< Hub-owned nonzero per-slot revision, not HCD epoch \hideinitializer */
    uint8_t    int_xfer_active;        /*!< Interrupt transfer is submitted       \hideinitializer */
    uint8_t    int_resubmit_pending;   /*!< Interrupt transfer needs resubmission \hideinitializer */
    uint8_t    disconnecting;          /*!< Hub disconnect is in progress         \hideinitializer */
    char       pos_id[MAX_HUB_DEVICE + 1]; /*!< Hub position identifier           \hideinitializer */
    int (*port_reset)(struct hub_dev_t *hub, int port);              /*!< Port reset function                   \hideinitializer */
    UDEV_T     *children;              /*!< Child device list.                    \hideinitializer */
} HUB_DEV_T;

/// @endcond

#endif  /* _USBH_HUB_H_ */
