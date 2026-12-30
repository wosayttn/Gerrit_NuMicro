/**************************************************************************//**
 * @file     hid_core.c
 * @version  V1.00
 * @brief    USB Host library HID core driver.
 *
 * @copyright SPDX-License-Identifier: Apache-2.0
 * @copyright Copyright (C) 2023 Nuvoton Technology Corp. All rights reserved.
*****************************************************************************/

#include <string.h>
#include <stdlib.h>

#include "NuMicro.h"

#include "usb.h"
#include "usbh_lib.h"
#include "usbh_hid.h"

/// @cond HIDDEN_SYMBOLS

static HID_MOUSE_FUNC *_mouse_callback = USBNULL;
static HID_KEYBOARD_FUNC  *_keyboard_callback = USBNULL;

typedef struct
{
    HID_DEV_T *hdev;
    UTR_T *utr;
    uint8_t *buffer;
    uint32_t buffer_length;
    uint8_t endpoint_address;
    uint8_t registered;
    uint8_t callback_active;
    uint8_t stop_pending;
} HID_READ_LEASE_T;

static HID_READ_LEASE_T s_hid_read_lease[CONFIG_HID_MAX_DEV * CONFIG_HID_DEV_MAX_PIPE];

//#include "hid_parser.c"

#define USB_CTRL_TIMEOUT_MS        100

static void hid_read_lease_settle(HID_READ_LEASE_T *lease);

static int get_free_utr_slot(const HID_DEV_T *hdev)
{
    int    i;

    for (i = 0; i < CONFIG_HID_DEV_MAX_PIPE; i++)
    {
        if (hdev->utr_list[i] == USBNULL)
        {
            return i;
        }
    }

    return -1;
}

static HID_READ_LEASE_T *hid_read_lease_find(const UTR_T *utr)
{
    uint32_t i;

    if (utr == USBNULL)
    {
        return USBNULL;
    }
    for (i = 0U; i < (CONFIG_HID_MAX_DEV * CONFIG_HID_DEV_MAX_PIPE); i++)
    {
        if (s_hid_read_lease[i].utr == utr)
        {
            return &s_hid_read_lease[i];
        }
    }
    return USBNULL;
}

static HID_READ_LEASE_T *hid_read_lease_alloc(void)
{
    uint32_t i;

    for (i = 0U; i < (CONFIG_HID_MAX_DEV * CONFIG_HID_DEV_MAX_PIPE); i++)
    {
        if (s_hid_read_lease[i].utr == USBNULL)
        {
            return &s_hid_read_lease[i];
        }
    }
    return USBNULL;
}

static int hid_read_lease_cancel(HID_READ_LEASE_T *lease)
{
    UTR_T *utr;
    int ret;

    if ((lease == USBNULL) || (lease->utr == USBNULL))
    {
        return USBH_ERR_NOT_FOUND;
    }

    utr = lease->utr;
    lease->registered = 0U;
    lease->stop_pending = 1U;
    utr->status = USBH_ERR_ABORT;
    ret = ((utr->bIsTransferDone != 0U) && (usbh_utr_is_owned(utr) == 0)) ?
          USBH_OK : usbh_quit_utr(utr);
    if ((lease->callback_active == 0U) &&
        (ret == USBH_OK) && (usbh_utr_is_owned(utr) == 0))
    {
        hid_read_lease_settle(lease);
    }
    return ret;
}

static void hid_read_lease_settle(HID_READ_LEASE_T *lease)
{
    HID_DEV_T *hdev;
    UTR_T *utr;
    int i;

    if ((lease == USBNULL) || (lease->utr == USBNULL))
    {
        return;
    }

    hdev = lease->hdev;
    utr = lease->utr;
    if (hdev != USBNULL)
    {
        for (i = 0; i < CONFIG_HID_DEV_MAX_PIPE; i++)
        {
            if (hdev->utr_list[i] == utr)
            {
                hdev->utr_list[i] = USBNULL;
                break;
            }
        }
    }

    (void)memset(lease, 0, sizeof(*lease));
    free_utr(utr);
}

/**
 * @brief Check HID-local registration before reusing a request.
 * @param[in] utr Request with live local storage.
 * @return Nonzero when registered and not stopped.
 * @details Controller admission and callback ownership are checked separately.
 */
static int hid_read_resubmit_allowed(const UTR_T *utr)
{
    HID_READ_LEASE_T *lease = hid_read_lease_find(utr);

    if ((lease == USBNULL) || (lease->callback_active == 0U) ||
        (lease->registered == 0U) || (lease->stop_pending != 0U) ||
        (lease->buffer == USBNULL) || (lease->buffer != utr->buff) ||
        (lease->buffer_length < utr->data_len) ||
        (usbh_utr_release_requested(utr) != 0))
    {
        return 0;
    }
    return 1;
}

/**
 * @brief Retire local streaming leases before releasing the HID context.
 * @param[in,out] hdev Live class context.
 * @return USBH_OK after retirement, otherwise BUSY or the cancel failure.
 * @details Failed retirement preserves the lease and its context for retry.
 */
int hid_read_lease_disconnect(HID_DEV_T *hdev)
{
    HID_READ_LEASE_T *lease;
    UTR_T *utr;
    int i;
    int ret;

    if (hdev == USBNULL)
    {
        return USBH_OK;
    }

    for (i = 0; i < CONFIG_HID_DEV_MAX_PIPE; i++)
    {
        utr = hdev->utr_list[i];
        lease = hid_read_lease_find(utr);
        if (lease != USBNULL)
        {
            ret = hid_read_lease_cancel(lease);
            if (ret != USBH_OK)
            {
                return ret;
            }
            if (lease->utr != USBNULL)
            {
                return USBH_ERR_BUSY;
            }
        }
    }
    return USBH_OK;
}

/// @endcond

/**
 *  @brief  Read report descriptor from HID device.
 *  @param[in]  hdev         HID device pointer
 *  @param[out] desc_buf     Data buffer for report descriptor read from HID device.
 *  @param[in]  buf_max_len  The maximum length of desc_buf.
 *  @return   Report descriptor length or error code.
 *  @retval   <0        Failed
 *  @retval   Otherwise  Length of report descriptor read.
 */
int32_t  usbh_hid_get_report_descriptor(HID_DEV_T *hdev, uint8_t *desc_buf, uint16_t buf_max_len)
{
    IFACE_T    *iface;
    uint32_t   xfer_len;
    int        ret;

    if (buf_max_len < 9U)
    {
        return HID_RET_INVALID_PARAMETER;
    }

    if ((hdev == USBNULL) || (hdev->iface == USBNULL))
    {
        return USBH_ERR_NOT_FOUND;
    }

    iface = (IFACE_T *)hdev->iface;

    ret = usbh_ctrl_xfer(iface->udev,
                         REQ_TYPE_IN | REQ_TYPE_STD_DEV | REQ_TYPE_TO_IFACE,    /* bmRequestType */
                         USB_REQ_GET_DESCRIPTOR,        /* bRequest                              */
                         (uint16_t)0x2200U,             /* wValue: HID Report Descriptor         */
                         iface->if_num,                 /* wIndex                                */
                         buf_max_len,                   /* wLength                               */
                         desc_buf, &xfer_len, USB_CTRL_TIMEOUT_MS);

    if ((ret < 0) || (xfer_len == 0U))
    {
        HID_DBGMSG("failed to get HID descriptor.\n");
        return HID_RET_IO_ERR;
    }

    return (int)xfer_len;
}

/**
 * @brief  Issue a HID class GET_REPORT request.
 *
 * @param[in] hdev       HID device pointer
 * @param[in] rtp_typ    Report type. Valid values are:
 *                       - \ref RT_INPUT
 *                       - \ref RT_OUTPUT
 *                       - \ref RT_FEATURE
 * @param[in] rtp_id     Report ID
 * @param[out] data      Buffer to store data retrieved from this report ID.
 * @param[in] len        Report length.
 * @return   Report length or error code.
 * @retval   >=0         The actual length of data obtained from this report ID.
 * @retval   Otherwise   Failed
 */
int32_t  usbh_hid_get_report(HID_DEV_T *hdev, int rtp_typ, int rtp_id,
                             uint8_t *data, uint16_t len)
{
    IFACE_T    *iface;
    uint32_t   xfer_len;
    int        ret;

    if ((hdev == USBNULL) || (hdev->iface == USBNULL))
    {
        return USBH_ERR_NOT_FOUND;
    }

    iface = (IFACE_T *)hdev->iface;

    ret = usbh_ctrl_xfer(iface->udev,
                         REQ_TYPE_IN | REQ_TYPE_CLASS_DEV | REQ_TYPE_TO_IFACE,  /* bmRequestType */
                         HID_REPORT_GET,                /* bRequest                              */
                         (uint16_t)((uint32_t)rtp_id + ((uint32_t)rtp_typ << 8U)),       /* wValue                                */
                         iface->if_num,                 /* wIndex                                */
                         len,                           /* wLength                               */
                         data, &xfer_len, USB_CTRL_TIMEOUT_MS);

    if (ret < 0)
    {
        HID_DBGMSG("failed to get report!\n");
        return HID_RET_IO_ERR;
    }

    return (int)xfer_len;
}

/**
 * @brief  Issue a HID class SET_REPORT request. The Set_Report
 *         request allows the host to send a report to the device, possibly
 *         setting the state of input, output, or feature controls.
 *
 * @param[in] hdev       HID device pointer
 * @param[in] rtp_typ    Report type. Valid values are:
 *                       - \ref RT_INPUT
 *                       - \ref RT_OUTPUT
 *                       - \ref RT_FEATURE
 * @param[in] rtp_id     Report ID
 * @param[out] data      Buffer store data to be send.
 * @param[in] len        Report length.
 * @return   Written length or error code.
 * @retval   >=0         The actual length of data written to this report ID.
 * @retval   Otherwise   Failed
 */
int32_t  usbh_hid_set_report(HID_DEV_T *hdev, int rtp_typ, int rtp_id,
                             uint8_t *data, uint16_t len)
{
    IFACE_T    *iface;
    uint32_t   xfer_len;
    int        ret;

    if ((hdev == USBNULL) || (hdev->iface == USBNULL))
    {
        return USBH_ERR_NOT_FOUND;
    }

    iface = (IFACE_T *)hdev->iface;

    ret = usbh_ctrl_xfer(iface->udev,
                         REQ_TYPE_OUT | REQ_TYPE_CLASS_DEV | REQ_TYPE_TO_IFACE, /* bmRequestType */
                         HID_REPORT_SET,                /* bRequest                              */
                         (uint16_t)((uint32_t)rtp_id + ((uint32_t)rtp_typ << 8U)),       /* wValue                                */
                         iface->if_num,                 /* wIndex                                */
                         len,                           /* wLength                               */
                         data, &xfer_len, USB_CTRL_TIMEOUT_MS);

    if (ret < 0)
    {
        HID_DBGMSG("failed to set report!\n");
        return HID_RET_IO_ERR;
    }

    return (int)xfer_len;
}

/// @cond HIDDEN_SYMBOLS

static void  led_ctrl_irq(UTR_T *utr)
{
    // HID_DBGMSG("Set LED control xfer done.\n");
    utr->bIsTransferDone = 1;
}

int32_t  usbh_hid_set_report_non_blocking(HID_DEV_T *hdev, int rtp_typ, int rtp_id,
                                          uint8_t *data, uint16_t len)
{
    IFACE_T    *iface;
    UTR_T      *utr;
    int        status;

    if ((hdev == USBNULL) || (hdev->iface == USBNULL))
    {
        return USBH_ERR_NOT_FOUND;
    }

    iface = (IFACE_T *)hdev->iface;

    utr = hdev->rpd.utr_led;

    if (utr == USBNULL)
    {
        utr = alloc_utr(iface->udev);

        if (utr == USBNULL)
        {
            return USBH_ERR_MEMORY_OUT;
        }

        hdev->rpd.utr_led = utr;
    }
    else
    {
        if (utr->bIsTransferDone == 0U)
        {
            return HID_RET_IO_ERR;        /* unlikely! the last LED control trnasfer is not completed */
        }
    }

    uint32_t u32ReqRequestType_tmp = (uint32_t)REQ_TYPE_OUT | (uint32_t)REQ_TYPE_CLASS_DEV | (uint32_t)REQ_TYPE_TO_IFACE;
    utr->setup.bmRequestType = (uint8_t)u32ReqRequestType_tmp;
    utr->setup.bRequest   = HID_REPORT_SET;
    utr->setup.wValue     = (uint16_t)((uint16_t)rtp_id + ((uint16_t)rtp_typ << 8U));
    utr->setup.wIndex     = iface->if_num;
    utr->setup.wLength    = len;

    utr->buff = data;
    utr->data_len = (uint32_t)len;
    utr->func = led_ctrl_irq;
    utr->bIsTransferDone = 0;

    status = iface->udev->hc_driver->ctrl_xfer(utr);

    if (status < 0)
    {
        return status;
    }

    return 0;
}

/// @endcond HIDDEN_SYMBOLS

/**
 * @brief  Issue a HID class GET_IDLE request. The GET_IDLE request
 *         reads the current idle rate for a particular Input report.
 *
 * @param[in] hdev       HID device pointer
 * @param[in] rtp_id     Report ID
 * @param[out] idle_rate An one byte buffer holds the reported idle rate.
 * @return   Success or not.
 * @retval   0           Success
 * @retval   Otherwise   Failed
 */
int32_t  usbh_hid_get_idle(HID_DEV_T *hdev, int rtp_id, uint8_t *idle_rate)
{
    IFACE_T    *iface;
    uint32_t   xfer_len;
    int        ret;

    if ((hdev == USBNULL) || (hdev->iface == USBNULL))
    {
        return USBH_ERR_NOT_FOUND;
    }

    iface = (IFACE_T *)hdev->iface;

    ret = usbh_ctrl_xfer(iface->udev,
                         REQ_TYPE_IN | REQ_TYPE_CLASS_DEV | REQ_TYPE_TO_IFACE,  /* bmRequestType */
                         HID_GET_IDLE,                  /* bRequest                              */
                         (uint16_t)(rtp_id),            /* wValue                                */
                         iface->if_num,                 /* wIndex                                */
                         1,                             /* wLength                               */
                         idle_rate, &xfer_len, USB_CTRL_TIMEOUT_MS);

    if ((ret < 0) || (xfer_len != 1U))
    {
        HID_DBGMSG("failed to get idle rate! %d\n", ret);
        return HID_RET_IO_ERR;
    }

    return HID_RET_OK;
}

/**
 * @brief  Issue a HID class SET_IDLE request. The SET_IDLE request
 *         silences a particular report on the Interrupt In pipe until a
 *         new event occurs or the specified amount of time passes.
 *
 * @param[in] hdev       HID device
 * @param[in] rtp_id     Report ID
 * @param[out] idle_rate The idle rate to be set.
 * @return   Success or not.
 * @retval   0           Success
 * @retval   Otherwise   Failed
 */
int32_t  usbh_hid_set_idle(HID_DEV_T *hdev, int rtp_id, uint8_t idle_rate)
{
    IFACE_T    *iface;
    uint32_t   xfer_len;
    uint16_t   wValue = idle_rate;
    int        ret;

    if ((hdev == USBNULL) || (hdev->iface == USBNULL))
    {
        return USBH_ERR_NOT_FOUND;
    }

    iface = (IFACE_T *)hdev->iface;

    ret = usbh_ctrl_xfer(iface->udev,
                         REQ_TYPE_OUT | REQ_TYPE_CLASS_DEV | REQ_TYPE_TO_IFACE, /* bmRequestType */
                         HID_SET_IDLE,                  /* bRequest                              */
                         (uint16_t)((uint32_t)rtp_id + ((uint32_t)wValue << 8U)),        /* wValue                                */
                         iface->if_num,                 /* wIndex                                */
                         0,                             /* wLength                               */
                         USBNULL, &xfer_len, USB_CTRL_TIMEOUT_MS);

    if (ret < 0)
    {
        HID_DBGMSG("failed to set idle rate! %d\n", ret);
        return HID_RET_IO_ERR;
    }

    return HID_RET_OK;
}

/**
 * @brief  Issue a HID class GET_PROTOCOL request. The GET_PROTOCOL
 *         request reads which protocol is currently active (either the boot
 *         protocol or the report protocol.)
 *
 * @param[in] hdev       HID device pointer
 * @param[out] protocol  An one byte buffer holds the protocol code.
 * @return   Success or not.
 * @retval   0           Success
 * @retval   Otherwise   Failed
 */
int32_t  usbh_hid_get_protocol(HID_DEV_T *hdev, uint8_t *protocol)
{
    IFACE_T     *iface;
    uint32_t    xfer_len;
    int         ret;

    if ((hdev == USBNULL) || (hdev->iface == USBNULL))
    {
        return USBH_ERR_NOT_FOUND;
    }

    iface = (IFACE_T *)hdev->iface;

    ret = usbh_ctrl_xfer(iface->udev,
                         REQ_TYPE_IN | REQ_TYPE_CLASS_DEV | REQ_TYPE_TO_IFACE,  /* bmRequestType */
                         HID_GET_PROTOCOL,              /* bRequest                              */
                         0,                             /* wValue                                */
                         iface->if_num,                 /* wIndex                                */
                         1,                             /* wLength                               */
                         protocol, &xfer_len, USB_CTRL_TIMEOUT_MS);

    if ((ret < 0) || (xfer_len != 1U))
    {
        HID_DBGMSG("failed to get idle rate! %d\n", ret);
        return HID_RET_IO_ERR;
    }

    return HID_RET_OK;
}

/**
 * @brief  Issue a HID class SET_PROTOCOL request. The SET_PROTOCOL
 *         switches between the boot protocol and the report protocol (or
 *         vice versa).
 *
 * @param[in] hdev       HID device pointer.
 * @param[in] protocol   The protocol to be set.
 * @return   Success or not.
 * @retval   0           Success
 * @retval   Otherwise   Failed
 */
int32_t  usbh_hid_set_protocol(HID_DEV_T *hdev, uint8_t protocol)
{
    IFACE_T    *iface;
    uint32_t   xfer_len;
    int        ret;

    if ((hdev == USBNULL) || (hdev->iface == USBNULL))
    {
        return USBH_ERR_NOT_FOUND;
    }

    iface = (IFACE_T *)hdev->iface;

    ret = usbh_ctrl_xfer(iface->udev,
                         REQ_TYPE_OUT | REQ_TYPE_CLASS_DEV | REQ_TYPE_TO_IFACE, /* bmRequestType */
                         HID_SET_PROTOCOL,              /* bRequest                              */
                         protocol,                      /* wValue                                */
                         iface->if_num,                 /* wIndex                                */
                         0,                             /* wLength                               */
                         USBNULL, &xfer_len, USB_CTRL_TIMEOUT_MS);

    if (ret < 0)
    {
        HID_DBGMSG("failed to set idle rate! %d\n", ret);
        return HID_RET_IO_ERR;
    }

    return HID_RET_OK;
}

/// @cond HIDDEN_SYMBOLS

/*
 * HID int-in complete function
 */
static void  hid_read_irq(UTR_T *utr)
{
    HID_READ_LEASE_T *lease;
    HID_DEV_T   *hdev;
    int         ret;

    lease = hid_read_lease_find(utr);
    if (lease == USBNULL)
    {
        return;
    }
    lease->callback_active = 1U;
    if (utr->status == USBH_ERR_ABORT)
    {
        hid_read_lease_settle(lease);
        return;
    }

    //HID_DBGMSG("hid_read_irq. %d\n", utr->xfer_len);

    hdev = (HID_DEV_T *)utr->context;

    if (utr->status != 0)
    {
        HID_DBGMSG("hid_read_irq - has error: 0x%x\n", utr->status);

        if (hdev->read_func)
        {
            hdev->read_func(hdev, utr->ep->bEndpointAddress, utr->status, utr->buff, 0);
        }

        hid_read_lease_settle(lease);
        return;
    }

    if (hdev->bSubClassCode == (uint8_t)HID_SUBCLASS_BOOT_DEVICE)
    {
        if (hdev->bProtocolCode == (uint8_t)HID_PROTOCOL_MOUSE)
        {
            if (utr->xfer_len <= 0x7FFFFFFFU)
            {
                int parsed_len;

                parsed_len = (int)utr->xfer_len;
                (void)hid_parse_mouse_reports(hdev, utr->buff, parsed_len);
            }
        }

        if (hdev->bProtocolCode == (uint8_t)HID_PROTOCOL_KEYBOARD)
        {
            if (utr->xfer_len <= 0x7FFFFFFFU)
            {
                int parsed_len;

                parsed_len = (int)utr->xfer_len;
                (void)hid_parse_keyboard_reports(hdev, utr->buff, parsed_len);
            }
        }
    }

    if ((hdev->read_func != USBNULL) && (utr->xfer_len != 0U))
    {
        hdev->read_func(hdev, utr->ep->bEndpointAddress, utr->status, utr->buff, utr->xfer_len);
    }

    if (hid_read_resubmit_allowed(utr) != 0)
    {
        utr->xfer_len = 0U;
        ret = usbh_int_xfer(utr);
        if (ret == USBH_OK)
        {
            lease->callback_active = 0U;
            return;
        }
        HID_DBGMSG("hid_read_irq - failed to submit interrupt-in request (%d)", ret);

        if (hdev->read_func)
        {
            hdev->read_func(hdev, utr->ep->bEndpointAddress, ret, utr->buff, 0);
        }
    }
    hid_read_lease_settle(lease);
}

/*
 * HID int-out complete function
 */
static void  hid_write_irq(UTR_T *utr)
{
    HID_READ_LEASE_T *lease;
    HID_DEV_T     *hdev;
    int           ret;

    lease = hid_read_lease_find(utr);
    if (lease == USBNULL)
    {
        return;
    }
    lease->callback_active = 1U;

    if (utr->status == USBH_ERR_ABORT)
    {
        hid_read_lease_settle(lease);
        return;
    }

    hdev = (HID_DEV_T *)utr->context;

    if (utr->status)
    {
        HID_DBGMSG("hid_write_irq - has error: 0x%x\n", utr->status);
        hdev->write_func(hdev, utr->ep->bEndpointAddress, utr->status, utr->buff, &(utr->data_len));
        hid_read_lease_settle(lease);
        return;
    }

    if (hdev->write_func)
    {
        utr->data_len = (uint32_t)utr->ep->wMaxPacketSize;
        hdev->write_func(hdev, utr->ep->bEndpointAddress, utr->status, utr->buff, &(utr->data_len));
    }

    if (hid_read_resubmit_allowed(utr) == 0)
    {
        hid_read_lease_settle(lease);
        return;
    }
    utr->xfer_len = 0;
    ret = usbh_int_xfer(utr);

    if (ret)
    {
        HID_DBGMSG("hid_write_irq - failed to submit interrupt-out request (%d)", ret);
        hdev->write_func(hdev, utr->ep->bEndpointAddress, ret, utr->buff, &(utr->data_len));
        hid_read_lease_settle(lease);
        return;
    }
    lease->callback_active = 0U;
}

/// @endcond HIDDEN_SYMBOLS

/**
 *  @brief  Start purge the USB interrupt in transfer.
 *  @param[in] hdev       HID device pointer.
 *  @param[in] ep_addr    Endpoint address. If ep_addr is 0, it will use the first found interrupt-in
 *                        endpoint. If ep_addr is not 0, it will use the specified endpoint if found.
 *  @param[in] func       The interrupt in data receiver callback function.
 *  @return   Success or not.
 *  @retval    0          Success
 *  @retval    Otherwise  Failed
 */
int32_t usbh_hid_start_int_read(HID_DEV_T *hdev, uint8_t ep_addr, HID_IR_FUNC *func)
{
    IFACE_T *iface = (IFACE_T *)hdev->iface;
    HID_READ_LEASE_T *lease;
    UTR_T *utr;
    EP_INFO_T *ep;
    int i;
    int ret;

    if ((iface == USBNULL) || (iface->udev == USBNULL))
    {
        return HID_RET_DEV_NOT_FOUND;
    }
    if (func == USBNULL)
    {
        return HID_RET_INVALID_PARAMETER;
    }

    for (i = 0; i < CONFIG_HID_DEV_MAX_PIPE; i++)
    {
        utr = hdev->utr_list[i];
        if ((utr != USBNULL) && (utr->ep != USBNULL) &&
            (utr->ep->bEndpointAddress == ep_addr))
        {
            return HID_RET_XFER_IS_RUNNING;
        }
    }

    ep = (ep_addr == 0U) ?
         usbh_iface_find_ep(iface, 0, EP_ADDR_DIR_IN | EP_ATTR_TT_INT) :
         usbh_iface_find_ep(iface, ep_addr, 0);
    if (ep == USBNULL)
    {
        return USBH_ERR_EP_NOT_FOUND;
    }
    i = get_free_utr_slot(hdev);
    lease = hid_read_lease_alloc();
    if ((i < 0) || (lease == USBNULL))
    {
        return USBH_ERR_MEMORY_OUT;
    }

    utr = alloc_utr(iface->udev);
    if (utr == USBNULL)
    {
        return USBH_ERR_MEMORY_OUT;
    }
    utr->buff = usbh_alloc_mem(ep->wMaxPacketSize);
    if (utr->buff == USBNULL)
    {
        free_utr(utr);
        return USBH_ERR_MEMORY_OUT;
    }

    hdev->read_func = func;
    utr->context = hdev;
    utr->ep = ep;
    utr->data_len = (uint32_t)ep->wMaxPacketSize;
    usbh_utr_own_buffer(utr, utr->data_len);
    utr->xfer_len = 0U;
    utr->func = hid_read_irq;
    lease->hdev = hdev;
    lease->utr = utr;
    lease->buffer = utr->buff;
    lease->buffer_length = utr->data_len;
    lease->endpoint_address = ep->bEndpointAddress;
    lease->registered = 1U;
    hdev->utr_list[i] = utr;

    ret = usbh_int_xfer(utr);
    if (ret != USBH_OK)
    {
        hid_read_lease_settle(lease);
        return HID_RET_IO_ERR;
    }
    return HID_RET_OK;
}

int32_t usbh_hid_stop_int_read(HID_DEV_T *hdev, uint8_t ep_addr)
{
    const IFACE_T *iface = (const IFACE_T *)hdev->iface;
    HID_READ_LEASE_T *lease;
    UTR_T *utr = USBNULL;
    int i;
    int ret;

    if ((iface == USBNULL) || (iface->udev == USBNULL))
    {
        return HID_RET_DEV_NOT_FOUND;
    }
    for (i = 0; i < CONFIG_HID_DEV_MAX_PIPE; i++)
    {
        utr = hdev->utr_list[i];
        if ((utr != USBNULL) && (utr->ep != USBNULL) &&
            (((ep_addr == 0U) && ((utr->ep->bEndpointAddress & EP_ADDR_DIR_MASK) == EP_ADDR_DIR_IN)) ||
             ((ep_addr != 0U) && (utr->ep->bEndpointAddress == ep_addr))))
        {
            break;
        }
        utr = USBNULL;
    }
    if ((utr == USBNULL) || (i >= CONFIG_HID_DEV_MAX_PIPE))
    {
        return HID_RET_DEV_NOT_FOUND;
    }

    lease = hid_read_lease_find(utr);
    if (lease == USBNULL)
    {
        return USBH_ERR_NOT_FOUND;
    }
    ret = hid_read_lease_cancel(lease);
    return ret;
}

/**
 *  @brief  Start purge the USB interrupt out transfer.
 *  @param[in] hdev       HID device pointer.
 *  @param[in] ep_addr    Endpoint address. If ep_addr is 0, it will use the first found interrupt-out
 *                        endpoint. If ep_addr is not 0, it will use the specified endpoint if found.
 *  @param[in] func       The interrupt in data transfer callback function.
 *  @return   Success or not.
 *  @retval   0           Success
 *  @retval   Otherwise   Failed
 */
int32_t usbh_hid_start_int_write(HID_DEV_T *hdev, uint8_t ep_addr, HID_IW_FUNC *func)
{
    IFACE_T    *iface = (IFACE_T *)hdev->iface;
    HID_READ_LEASE_T *lease;
    UTR_T      *utr;
    EP_INFO_T  *ep;
    int        i;
    int        ret;

    if ((iface == USBNULL) || (iface->udev == USBNULL))
    {
        return HID_RET_DEV_NOT_FOUND;
    }

    if (func == USBNULL)
    {
        return HID_RET_INVALID_PARAMETER;
    }

    for (i = 0; i < CONFIG_HID_DEV_MAX_PIPE; i++)
    {
        utr = hdev->utr_list[i];

        if ((utr != USBNULL) && (utr->ep != USBNULL) && (utr->ep->bEndpointAddress == ep_addr))
        {
            return HID_RET_XFER_IS_RUNNING;      /* transfer of this pipe is running      */
        }
    }

    if (ep_addr == 0U)
    {
        ep = usbh_iface_find_ep(iface, 0, EP_ADDR_DIR_OUT | EP_ATTR_TT_INT);
    }
    else
    {
        ep = usbh_iface_find_ep(iface, ep_addr, 0);
    }

    if (ep == USBNULL)
    {
        return USBH_ERR_EP_NOT_FOUND;
    }

    utr = alloc_utr(iface->udev);

    if (utr == USBNULL)
    {
        return USBH_ERR_MEMORY_OUT;
    }

    utr->buff = usbh_alloc_mem(ep->wMaxPacketSize);

    if (utr->buff == USBNULL)
    {
        free_utr(utr);
        return USBH_ERR_MEMORY_OUT;
    }

    i = get_free_utr_slot(hdev);
    lease = hid_read_lease_alloc();
    if ((i < 0) || (lease == USBNULL))
    {
        (void)usbh_free_mem(utr->buff, ep->wMaxPacketSize);
        free_utr(utr);
        return USBH_ERR_MEMORY_OUT;
    }
    hdev->write_func = func;
    usbh_utr_own_buffer(utr, ep->wMaxPacketSize);

    utr->context = hdev;
    utr->ep = ep;
    utr->data_len = (uint32_t)ep->wMaxPacketSize;
    utr->xfer_len = 0;
    utr->func = hid_write_irq;
    lease->hdev = hdev;
    lease->utr = utr;
    lease->buffer = utr->buff;
    lease->buffer_length = ep->wMaxPacketSize;
    lease->endpoint_address = ep->bEndpointAddress;
    lease->registered = 1U;
    hdev->utr_list[i] = utr;

    /* first time interrupt write call-back to get first data packet */
    utr->bIsTransferDone = 1U;
    lease->callback_active = 1U;
    func(hdev, ep->bEndpointAddress, 0, utr->buff, &(utr->data_len));
    if (hid_read_resubmit_allowed(utr) == 0)
    {
        hid_read_lease_settle(lease);
        return HID_RET_IO_ERR;
    }
    lease->callback_active = 0U;
    ret = usbh_int_xfer(utr);

    if (ret < 0)
    {
        HID_DBGMSG("Error - failed to submit interrupt read request (%d)", ret);
        hid_read_lease_settle(lease);
        return HID_RET_IO_ERR;
    }

    return HID_RET_OK;
}

/**
 *  @brief  stop purge the USB interrupt out transfer.
 *  @param[in] hdev       HID device pointer
 *  @param[in] ep_addr    Endpoint address. If ep_addr is 0, it will use the first found interrupt-out
 *                        endpoint. If ep_addr is not 0, it will use the specified endpoint if found.
 *  @return   Success or not.
 *  @retval    0          Success
 *  @retval    Otherwise  Failed
 */
int32_t usbh_hid_stop_int_write(HID_DEV_T *hdev, uint8_t ep_addr)
{
    const IFACE_T    *iface = (const IFACE_T *)hdev->iface;
    UTR_T      *utr = USBNULL;
    int        i;
    int        ret;

    if ((iface == USBNULL) || (iface->udev == USBNULL))
    {
        return HID_RET_DEV_NOT_FOUND;
    }

    for (i = 0; i < CONFIG_HID_DEV_MAX_PIPE; i++)
    {
        utr = hdev->utr_list[i];

        if ((utr != USBNULL) && (utr->ep != USBNULL) &&
                (((ep_addr == 0U) && ((utr->ep->bEndpointAddress & EP_ADDR_DIR_MASK) == EP_ADDR_DIR_OUT)) ||
                 ((ep_addr != 0U) && (utr->ep->bEndpointAddress == ep_addr))))
        {
            break;
        }

        utr = USBNULL;
    }

    if ((utr == USBNULL) || (i >= CONFIG_HID_DEV_MAX_PIPE))
    {
        return HID_RET_DEV_NOT_FOUND;
    }

    ret = usbh_hid_stop_int_read(hdev, utr->ep->bEndpointAddress);
    return ret;
}

/**
 * @brief  Register the mouse event callback function to HID class driver.
 *         Any mouse reports will be sent to user application via this callback.
 *
 * @param[in] func       Mouse event callback function
 * @return   None
 */
void  usbh_hid_regitser_mouse_callback(HID_MOUSE_FUNC *func)
{
    _mouse_callback = func;
}

/**
 * @brief Get the mouse event callback function registered to HID class driver.
 *
 * @return HID_MOUSE_FUNC pointer to the mouse event callback function
 */

HID_MOUSE_FUNC *usbh_hid_get_mouse_callback(void)
{
    return _mouse_callback;
}

/**
 * @brief  Register the keyboard event callback function to HID class driver.
 *         Any keyboard reports will be sent to user application via this callback.
 *
 * @param[in] func     Keyboard event callback function
 * @return   None
 */
void  usbh_hid_regitser_keyboard_callback(HID_KEYBOARD_FUNC *func)
{
    _keyboard_callback = func;
}


/**
 * @brief Get the keyboard event callback function registered to HID class driver.
 *
 * @return HID_KEYBOARD_FUNC pointer to the keyboard event callback function
 */
HID_KEYBOARD_FUNC *usbh_hid_get_keyboard_callback(void)
{
    return _keyboard_callback;
}