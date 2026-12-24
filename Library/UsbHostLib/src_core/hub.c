/**************************************************************************//**
 * @file     hub.c
 * @version  V1.00
 * @brief    USB Host library hub class driver.
 *
 * @copyright SPDX-License-Identifier: Apache-2.0
 * @copyright Copyright (C) 2023-2026 Nuvoton Technology Corp. All rights reserved.
*****************************************************************************/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "NuMicro.h"

#include "usb.h"
#include "usbh_lib.h"
#include "hub.h"

/// @cond HIDDEN_SYMBOLS

#if defined(ENABLE_HUB_DBGMSG)
    #define HUB_DBGMSG     (void)usbh_printf
#else
    #define HUB_DBGMSG(...)
#endif

#if (NVT_DCACHE_ON == 1)
    /* Hub device arrary are placed in a non-cacheable region */
    NVT_NONCACHEABLE static HUB_DEV_T  g_hub_dev[MAX_HUB_DEVICE];
#else
    static HUB_DEV_T  g_hub_dev[MAX_HUB_DEVICE];
#endif

#define HUB_STATUS_RETRY_LIMIT        (3U)
#define HUB_STATUS_RETRY_DELAY_TICKS  (1U)

typedef struct
{
    uint8_t  retry_count;
    uint32_t retry_due_tick;
    uint8_t  au8ConnectPending[HUB_STATUS_MAX_BYTE];
    uint8_t  u8PollDeferred;
} HUB_STATUS_RETRY_T;

static HUB_STATUS_RETRY_T g_hub_status_retry[MAX_HUB_DEVICE];
/* Survives slot allocation/free; reset only after the Core reinit barrier. */
static uint32_t s_au32HubRevision[MAX_HUB_DEVICE];
static volatile uint8_t  g_usbh_pooling_active = 0U;
static volatile uint8_t  g_usbh_pooling_pending = 0U;

static int do_port_reset(HUB_DEV_T *hub, int port);
static int hub_status_change_bit(const HUB_DEV_T *hub, uint32_t bit);

static uint32_t hub_status_enter_critical(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

static void hub_status_exit_critical(uint32_t primask)
{
    if (primask == 0U)
    {
        __enable_irq();
    }
}

static HUB_STATUS_RETRY_T *hub_status_retry_state(const HUB_DEV_T *hub)
{
    int index;

    for (index = 0; index < MAX_HUB_DEVICE; index++)
    {
        if (hub == &g_hub_dev[index])
        {
            return &g_hub_status_retry[index];
        }
    }
    return USBNULL;
}

static void hub_status_retry_defer(HUB_DEV_T *hub,
                                   HUB_STATUS_RETRY_T *retry,
                                   uint32_t now)
{
    if (retry->retry_count < HUB_STATUS_RETRY_LIMIT)
    {
        retry->retry_count++;
        retry->retry_due_tick = now + HUB_STATUS_RETRY_DELAY_TICKS;
        hub->int_resubmit_pending = 1U;
    }
    else
    {
        hub->int_resubmit_pending = 0U;
    }
}

static int hub_status_retry_due(uint32_t now, uint32_t retry_due_tick)
{
    return ((uint32_t)(now - retry_due_tick) < 0x80000000UL) ? 1 : 0;
}

static int hub_status_change_bit(const HUB_DEV_T *hub, uint32_t bit)
{
    uint32_t byte_index;

    if (hub == USBNULL)
    {
        return 0;
    }
    byte_index = bit / 8U;
    if (byte_index >= hub->status_change_length)
    {
        return 0;
    }
    return ((hub->status_change[byte_index] & (1U << (bit % 8U))) != 0U) ? 1 : 0;
}

/**
 * @brief Read a port's deferred connection-change work.
 * @param[in] psRetry Hub-owned foreground retry state.
 * @param[in] u32Port One-based downstream port, up to 255.
 * @return One when connection processing must be retried, otherwise zero.
 * @details The fixed 32-byte bitmap survives hardware change acknowledgement.
 */
static int hub_port_connect_pending(const HUB_STATUS_RETRY_T *psRetry, uint32_t u32Port)
{
    if ((psRetry == USBNULL) || (u32Port == 0U) ||
        ((u32Port / 8U) >= HUB_STATUS_MAX_BYTE))
    {
        return 0;
    }
    return ((psRetry->au8ConnectPending[u32Port / 8U] &
             (1U << (u32Port % 8U))) != 0U) ? 1 : 0;
}

/**
 * @brief Set or retire foreground connection-change work for one port.
 * @param[in,out] psRetry Hub-owned foreground retry state.
 * @param[in] u32Port One-based downstream port, up to 255.
 * @param[in] u8Pending Nonzero retains work; zero retires successful work.
 * @return None.
 * @details No allocation, IRQ output, delay, or interrupt retry timing is added.
 */
static void hub_port_connect_defer(HUB_STATUS_RETRY_T *psRetry,
                                   uint32_t u32Port, uint8_t u8Pending)
{
    uint8_t u8Mask;

    if ((psRetry == USBNULL) || (u32Port == 0U) ||
        ((u32Port / 8U) >= HUB_STATUS_MAX_BYTE))
    {
        return;
    }
    u8Mask = (uint8_t)(1U << (u32Port % 8U));
    if (u8Pending != 0U)
    {
        psRetry->au8ConnectPending[u32Port / 8U] |= u8Mask;
    }
    else
    {
        psRetry->au8ConnectPending[u32Port / 8U] &= (uint8_t)~u8Mask;
    }
}

static HUB_DEV_T *alloc_hub_device(void)
{
    int     i;

    for (i = 0; i < MAX_HUB_DEVICE; i++)
    {
        if (g_hub_dev[i].iface == USBNULL)
        {
            (void)memset((char *)&g_hub_dev[i], 0, sizeof(HUB_DEV_T));
            (void)memset(&g_hub_status_retry[i], 0,
                         sizeof(g_hub_status_retry[i]));
            g_hub_dev[i].port_reset = do_port_reset;
            return &g_hub_dev[i];
        }
    }

    return USBNULL;
}

static void  free_hub_device(const HUB_DEV_T *hub_dev)
{
    int     i;

    for (i = 0; i < MAX_HUB_DEVICE; i++)
    {
        if (g_hub_dev[i].iface == hub_dev->iface)
        {
            (void)memset((char *)&g_hub_dev[i], 0, sizeof(HUB_DEV_T));
        }
    }
}
#if 0
/*
 *  Hub Class-specific Request -  "Set Hub Feature"
 */
static int  set_hub_feature(HUB_DEV_T *hub, int feature_selector, int port)
{
    UDEV_T     *udev = hub->iface->udev;
    uint32_t   read_len;

    return usbh_ctrl_xfer(udev, REQ_TYPE_OUT | REQ_TYPE_CLASS_DEV | REQ_TYPE_TO_DEV,
                          USB_REQ_SET_FEATURE, feature_selector, 0, 0,
                          USBNULL, &read_len, 200);
}
#endif

/*
 *  Hub Class-specific Request -  "Clear Hub Feature"
 */
static int  clear_hub_feature(HUB_DEV_T *hub, int feature_selector)
{
    UDEV_T     *udev = hub->iface->udev;
    uint32_t   read_len;

    return usbh_ctrl_xfer(udev, REQ_TYPE_OUT | REQ_TYPE_CLASS_DEV | REQ_TYPE_TO_DEV,
                          USB_REQ_CLEAR_FEATURE, feature_selector, 0, 0,
                          USBNULL, &read_len, 200);
}

/*
 *  Hub Class-specific Request -  "Get Hub Status"
 */
static int  get_hub_status(HUB_DEV_T *hub, uint16_t *wHubStatus, uint16_t *wHubChange)
{
    UDEV_T     *udev = hub->iface->udev;
    uint8_t    buff[4];
    uint32_t   read_len;
    int        ret;

    ret =  usbh_ctrl_xfer(udev, REQ_TYPE_IN | REQ_TYPE_CLASS_DEV | REQ_TYPE_TO_DEV,
                          USB_REQ_GET_STATUS, 0,  0, 4,
                          buff, &read_len, 200);

    if (ret < 0)
    {
        return ret;
    }

    if (read_len != 4U)
    {
        return USBH_ERR_DATA_UNDERRUN;
    }

    *wHubStatus = (buff[1] << 8) | buff[0];
    *wHubChange = (buff[3] << 8) | buff[2];
    return 0;
}

/*
 *  Hub Class-specific Request -  "Set Port Feature"
 */
static int  set_port_feature(HUB_DEV_T *hub, int feature_selector, int port)
{
    UDEV_T     *udev = hub->iface->udev;
    uint32_t   read_len;

    return usbh_ctrl_xfer(udev, REQ_TYPE_OUT | REQ_TYPE_CLASS_DEV | REQ_TYPE_TO_OTHER,
                          USB_REQ_SET_FEATURE, feature_selector, port, 0,
                          USBNULL, &read_len, 200);
}

/*
 *  Hub Class-specific Request -  "Clear Port Feature"
 */
static int  clear_port_feature(HUB_DEV_T *hub, int feature_selector, int port)
{
    UDEV_T     *udev = hub->iface->udev;
    uint32_t   read_len;

    return usbh_ctrl_xfer(udev, REQ_TYPE_OUT | REQ_TYPE_CLASS_DEV | REQ_TYPE_TO_OTHER,
                          USB_REQ_CLEAR_FEATURE, feature_selector, port, 0,
                          USBNULL, &read_len, 200);
}

/*
 *  Hub Class-specific Request -  "Get Port Status"
 */
static int  get_port_status(HUB_DEV_T *hub, int port, uint16_t *wPortStatus, uint16_t *wPortChange)
{
    UDEV_T     *udev = hub->iface->udev;
    uint8_t    buff[4];
    uint32_t   read_len;
    int        ret;

    ret =  usbh_ctrl_xfer(udev, REQ_TYPE_IN | REQ_TYPE_CLASS_DEV | REQ_TYPE_TO_OTHER,
                          USB_REQ_GET_STATUS, 0, port, 4,
                          buff, &read_len, 200);

    if (ret < 0)
    {
        return ret;
    }

    if (read_len != 4U)
    {
        USB_error("HUB [%s] get_port_status read_len!=4. (%d).\n", hub->pos_id, read_len);
        return USBH_ERR_DATA_UNDERRUN;
    }

    *wPortStatus = (buff[1] << 8) | buff[0];
    *wPortChange = (buff[3] << 8) | buff[2];
    return 0;
}

static void hub_status_irq(UTR_T *utr)
{
    HUB_DEV_T   *hub;
    HUB_STATUS_RETRY_T *retry;
    uint32_t    snapshot_length;
    uint32_t    primask;

    hub = (HUB_DEV_T *)utr->context;
    primask = hub_status_enter_critical();
    if ((hub == USBNULL) || (hub->iface == USBNULL) ||
            (hub->utr != utr) || (hub->disconnecting != 0U))
    {
        hub_status_exit_critical(primask);
        return;
    }

    retry = hub_status_retry_state(hub);
    hub->int_xfer_active = 0U;
    if ((utr->status == USBH_OK) &&
        (utr->xfer_len <= hub->status_change_bytes) &&
        (utr->xfer_len <= sizeof(hub->status_change)))
    {
        snapshot_length = utr->xfer_len;
        (void)memset(hub->status_change, 0, sizeof(hub->status_change));
        if (snapshot_length != 0U)
        {
            (void)memcpy(hub->status_change, utr->buff, snapshot_length);
        }
        hub->status_change_length = (uint8_t)snapshot_length;
        if (retry != USBNULL)
        {
            retry->retry_count = 0U;
            retry->retry_due_tick = 0U;
            hub->int_resubmit_pending = 1U;
        }
    }
    else if (retry != USBNULL)
    {
        hub_status_retry_defer(hub, retry, get_ticks());
    }
    else
    {
        hub->int_resubmit_pending = 0U;
    }
    hub_status_exit_critical(primask);
}

/**
 * @brief Publish validated Hub metadata after controller topology preflight.
 * @param[in,out] psHub Allocated Hub with its interface still alive.
 * @param[in] psDescriptor Validated descriptor, not yet published.
 * @param[in] u32StatusBytes Validated interrupt bitmap size.
 * @return Hook error without publication, or USBH_OK after atomic publication.
 * @details Per-slot revisions survive free/reuse, wrap to one, and are unrelated
 *          to controller epochs. The hook invalidates idle old routes before
 *          wrap can reuse a revision. NULL legacy hooks are explicitly skipped.
 */
static int hub_publish_metadata(HUB_DEV_T *psHub, const DESC_HUB_T *psDescriptor,
                                uint32_t u32StatusBytes)
{
    USBH_TOPOLOGY_EVENT_T sEvent = {0};
    UDEV_T *psDevice;
    uint32_t u32Slot;
    uint32_t u32Candidate;
    uint32_t u32Primask;
    uint8_t u8Mode = HUB_TT_MODE_UNKNOWN;
    uint8_t u8Valid = 0U;
    int i32Ret;

    if ((psHub == USBNULL) || (psDescriptor == USBNULL) ||
        (psHub->iface == USBNULL) || (psHub->iface->udev == USBNULL) ||
        (psHub->iface->context != psHub) ||
        (psHub->iface->udev->hc_driver == USBNULL))
    {
        return USBH_ERR_INVALID_PARAM;
    }
    for (u32Slot = 0U; u32Slot < MAX_HUB_DEVICE; u32Slot++)
    {
        if (psHub == &g_hub_dev[u32Slot])
        {
            break;
        }
    }
    if (u32Slot == MAX_HUB_DEVICE)
    {
        return USBH_ERR_INVALID_PARAM;
    }
    psDevice = psHub->iface->udev;
    if (psDevice->speed == SPEED_HIGH)
    {
        if (psDevice->descriptor.bDeviceProtocol == HUB_IF_PROTOCOL_SINGLE_TT)
        {
            u8Mode = HUB_TT_MODE_SINGLE;
            u8Valid = 1U;
        }
        else if (psDevice->descriptor.bDeviceProtocol == HUB_IF_PROTOCOL_MULTI_TT)
        {
            u8Mode = HUB_TT_MODE_MULTI;
            u8Valid = 1U;
        }
    }
    u32Candidate = s_au32HubRevision[u32Slot] + 1U;
    if (u32Candidate == 0U)
    {
        u32Candidate = 1U;
    }
    sEvent.kind = USBH_TOPOLOGY_HUB_METADATA_READY;
    sEvent.hub = psDevice;
    sEvent.iface = psHub->iface;
    sEvent.metadata_generation = u32Candidate;
    if (psDevice->hc_driver->topology_changed != USBNULL)
    {
        i32Ret = usbh_hc_topology_changed(psDevice->hc_driver, &sEvent);
        if (i32Ret != USBH_OK)
        {
            return i32Ret;
        }
    }

    /* No callback or submission between successful preflight and publication. */
    u32Primask = hub_status_enter_critical();
    psHub->bNbrPorts = psDescriptor->bNbrPorts;
    psHub->status_change_bytes = (uint8_t)u32StatusBytes;
    psHub->bPwrOn2PwrGood = (uint8_t)(psDescriptor->bPwrOn2PwrGood * 2U);
    psHub->wHubCharacteristics = psDescriptor->wHubCharacteristics;
    psHub->hub_address = psDevice->dev_num;
    psHub->link_speed = (uint8_t)psDevice->speed;
    psHub->interface_protocol = psDevice->descriptor.bDeviceProtocol;
    psHub->tt_think_time_raw = (uint8_t)((psDescriptor->wHubCharacteristics &
                                         HUB_CHAR_TTTT) >> HUB_CHAR_TTTT_Pos);
    psHub->tt_mode = u8Mode;
    psHub->tt_metadata_valid = u8Valid;
    psHub->tt_metadata_generation = u32Candidate;
    s_au32HubRevision[u32Slot] = u32Candidate;
    hub_status_exit_critical(u32Primask);
    return USBH_OK;
}

static int hub_probe(IFACE_T *iface)
{
    UDEV_T      *udev = iface->udev;
    ALT_IFACE_T *aif = iface->aif;
    EP_INFO_T   *ep = USBNULL;
    HUB_DEV_T   *hub;
    UTR_T       *utr;
    uint32_t    read_len;
    uint32_t    status_change_bytes;
    uint32_t    descriptor_status_length;
    uint16_t    descriptor_request_length;
    uint16_t    endpoint_max_packet;
    uint16_t    i;
    int         ret;
    DESC_HUB_T  desc_hub;
    char        str[2] = { '0', '\0' };

    /* Is this interface HID class? */
    if (aif->ifd->bInterfaceClass != USB_CLASS_HUB)
    {
        return USBH_ERR_NOT_MATCHED;
    }

    /*
     *  Try to find an interrupt endpoint
     */
    for (i = 0; i < aif->ifd->bNumEndpoints; i++)
    {
        if (((aif->ep[i].bmAttributes & EP_ATTR_TT_MASK) == EP_ATTR_TT_INT) &&
                ((aif->ep[i].bEndpointAddress & EP_ADDR_DIR_MASK) == EP_ADDR_DIR_IN))
        {
            ep = &aif->ep[i];
            break;
        }
    }

    if (ep == USBNULL)
    {
        return USBH_ERR_NOT_MATCHED;        /* no INT-in endpoints, Ignore this interface */
    }

    hub = alloc_hub_device();               /* allocate hub device                        */

    if (hub == USBNULL)
    {
        return USBH_ERR_MEMORY_OUT;         /* out of memory                              */
    }

    hub->iface = iface;                     /* assign interface device pointer            */
    iface->context = (void *)hub;

    str[0] += udev->port_num;

    if (udev->parent == USBNULL)
    {
        /* is connected under the root hub?           */
        (void)strcpy(hub->pos_id, str);           /* create hub position identifier string      */
    }
    else
    {
        (void)strcpy(hub->pos_id, udev->parent->pos_id);
        (void)strcat(hub->pos_id, str);
    }

    HUB_DBGMSG("hub found is:[%s] - device (vid=0x%x, pid=0x%x), interface %d.\n", hub->pos_id,
               udev->descriptor.idVendor, udev->descriptor.idProduct, iface->if_num);

    /*------------------------------------------------------------------------------------*/
    /* Get Hub descriptor and parse to get information                                    */
    /*------------------------------------------------------------------------------------*/
    (void)memset(&desc_hub, 0, sizeof(desc_hub));
    descriptor_request_length = HUB_DESC_METADATA_MIN_LENGTH;
    ret = usbh_ctrl_xfer(udev, REQ_TYPE_IN | REQ_TYPE_CLASS_DEV | REQ_TYPE_TO_DEV,
                         USB_REQ_GET_DESCRIPTOR,
                         (uint16_t)(((uint32_t)USB_DT_CLASS | (uint32_t)0x9U) << 8U),  /* Hub descriptor type: 29H   */
                         0, descriptor_request_length,
                         (uint8_t *)&desc_hub, &read_len, 200);

    if (ret < 0)
    {
        USB_error("Failed to get hub descriptor header! ret=%d req=%u actual=%lu\n",
                  ret, (unsigned int)descriptor_request_length,
                  (unsigned long)read_len);
        iface->context = USBNULL;
        free_hub_device(hub);
        return ret;
    }
    if ((read_len < HUB_DESC_METADATA_MIN_LENGTH) ||
        ((uint32_t)desc_hub.bDescLength < HUB_DESC_METADATA_MIN_LENGTH) ||
        ((uint32_t)desc_hub.bDescLength > sizeof(desc_hub)))
    {
        USB_error("Hub descriptor header is invalid! actual=%lu desc_len=%u\n",
                  (unsigned long)read_len,
                  (unsigned int)desc_hub.bDescLength);
        iface->context = USBNULL;
        free_hub_device(hub);
        return USBH_ERR_DATA_UNDERRUN;
    }
    descriptor_request_length = desc_hub.bDescLength;
    if (descriptor_request_length > HUB_DESC_METADATA_MIN_LENGTH)
    {
        ret = usbh_ctrl_xfer(udev, REQ_TYPE_IN | REQ_TYPE_CLASS_DEV | REQ_TYPE_TO_DEV,
                             USB_REQ_GET_DESCRIPTOR,
                             (uint16_t)(((uint32_t)USB_DT_CLASS | (uint32_t)0x9U) << 8U),
                             0, descriptor_request_length,
                             (uint8_t *)&desc_hub, &read_len, 200);
        if (ret < 0)
        {
            USB_error("Failed to get full hub descriptor! ret=%d req=%u actual=%lu\n",
                      ret, (unsigned int)descriptor_request_length,
                      (unsigned long)read_len);
            iface->context = USBNULL;
            free_hub_device(hub);
            return ret;
        }
    }
    status_change_bytes = HUB_STATUS_BITMAP_BYTES(desc_hub.bNbrPorts);
    descriptor_status_length = HUB_DESC_STATUS_LENGTH(desc_hub.bNbrPorts);
    endpoint_max_packet = ep->wMaxPacketSize & 0x07FFU;
    if ((read_len < descriptor_request_length) ||
        (status_change_bytes > HUB_STATUS_MAX_BYTE) ||
        (descriptor_status_length > read_len) ||
        (descriptor_status_length > (uint32_t)desc_hub.bDescLength) ||
        (endpoint_max_packet < status_change_bytes))
    {
        USB_error("Hub descriptor or interrupt endpoint status bitmap is invalid! req=%u actual=%lu desc_len=%u ports=%u ep_mps=%u\n",
                  (unsigned int)descriptor_request_length,
                  (unsigned long)read_len,
                  (unsigned int)desc_hub.bDescLength,
                  (unsigned int)desc_hub.bNbrPorts,
                  (unsigned int)endpoint_max_packet);
        iface->context = USBNULL;
        free_hub_device(hub);
        return USBH_ERR_DATA_UNDERRUN;
    }
    ret = hub_publish_metadata(hub, &desc_hub, status_change_bytes);
    if (ret != USBH_OK)
    {
        iface->context = USBNULL;
        free_hub_device(hub);
        return ret;
    }
    HUB_DBGMSG("Hub has %d ports, power-to-power-good time is %d ms.\n", hub->bNbrPorts, hub->bPwrOn2PwrGood);

    /*------------------------------------------------------------------------------------*/
    /* Enable all hub port power                                                          */
    /*------------------------------------------------------------------------------------*/
    for (i = 1; i <= hub->bNbrPorts; i++)
    {
#if defined(ENABLE_HUB_DBGMSG)
        ret = set_port_feature(hub, FS_PORT_POWER, i);

        if (ret == 0)
        {
            HUB_DBGMSG("Hub [%s] port %d power enabled.\n", hub->pos_id, i);
        }
        else
        {
            HUB_DBGMSG("Hub [%s] port %d power enabling failed!\n", hub->pos_id, i);
        }

#else
        (void)set_port_feature(hub, FS_PORT_POWER, i);  /* ignore error for power enabling failure, just try best to enable it. */
#endif
    }

    delay_us((((uint32_t)hub->bPwrOn2PwrGood * 1000U) + 100000U));   /* delay to wait hub power ready     */

    utr = alloc_utr(udev);                  /* allocate an UTR for INT-in transfer        */

    if (utr == USBNULL)
    {
        iface->context = USBNULL;
        free_hub_device(hub);
        return USBH_ERR_MEMORY_OUT;         /* out of memory                              */
    }

    hub->utr = utr;
    utr->context = hub;                     /* hook backward link to hub device           */
    utr->ep = ep;                           /* the INT-in endpoint found earlier          */
    utr->buff = hub->buff;                  /* INT-in data receiving buffer               */
    utr->data_len = hub->status_change_bytes;
    utr->xfer_len = 0;
    utr->func = hub_status_irq;             /* interrupt in transfer done callback        */

    hub->int_xfer_active = 1U;
    ret = usbh_int_xfer(utr);               /* submit the INT-in transfer                 */

    if (ret < 0)
    {
        hub->int_xfer_active = 0U;
        HUB_DBGMSG("Error - failed to submit interrupt read request (%d)", ret);
        iface->context = USBNULL;
        free_utr(utr);
        free_hub_device(hub);
        return ret;
    }

    HUB_DBGMSG("hub_probe OK.\n");
    return 0;
}
static void hub_disconnect(IFACE_T *iface)
{
    HUB_DEV_T   *hub = USBNULL;
    HUB_STATUS_RETRY_T *retry;
    int         port;
    uint32_t    primask;

    /* find the hub device by inface device       */
    for (int i = 0; i < MAX_HUB_DEVICE; i++)
    {
        if (g_hub_dev[i].iface == iface)
        {
            hub = &g_hub_dev[i];
            break;
        }
    }

    if (hub == USBNULL)
    {
        HUB_DBGMSG("hub_disconnect - hub not found!\n");
        return;
    }

    /* Clear the interface back-link before releasing hub-owned resources. */
    primask = hub_status_enter_critical();
    iface->context = USBNULL;
    hub->disconnecting = 1U;
    hub->int_resubmit_pending = 0U;
    hub->int_xfer_active = 0U;
    retry = hub_status_retry_state(hub);
    if (retry != USBNULL)
    {
        retry->retry_count = 0U;
        retry->retry_due_tick = 0U;
        (void)memset(retry->au8ConnectPending, 0, sizeof(retry->au8ConnectPending));
    }
    hub_status_exit_critical(primask);

    /*
     *  disconnect all device under this hub
     */

    if (hub->utr)
    {
        HUB_DBGMSG("[HUB] quit utr\n");
        EP_INFO_T *ep = hub->utr->ep;

        if (ep && ep->hw_pipe)
        {
            (void)usbh_quit_xfer(hub->iface->udev, ep);
        }

        free_utr(hub->utr);
    }

    /* Checked Core teardown has already released the complete child subtree. */
    if ((usbh_device_is_offline(iface->udev) == 0) &&
        (usbh_device_cleanup_active() == 0))
    {
        for (port = 1; port <= ((int)hub->bNbrPorts); port++)
        {
            UDEV_T      *udev;
            udev = usbh_find_device(hub->pos_id, port);

            if (udev != USBNULL)
            {
                HUB_DBGMSG("Disconnect HUB [%s] port %d device 0x%x:0x%x\n", hub->pos_id, port, udev->descriptor.idVendor, udev->descriptor.idProduct);
                disconnect_device(udev);
            }
        }
    }

    HUB_DBGMSG("Disconnect HUB [%s].\n", hub->pos_id);
    free_hub_device(hub);
}

static int  hub_status_change(HUB_DEV_T *hub, uint16_t status_bitmap)
{
    uint16_t    wHubStatus;
    uint16_t    wHubChange;
    int         ret;

    HUB_DBGMSG("Hub [%s] hub status change 0x%x.\n", hub->pos_id, status_bitmap);

    ret = get_hub_status(hub, &wHubStatus, &wHubChange);

    if (ret < 0)
    {
        USB_error("Failed to get Hub [%s] status! (%d)\n", hub->pos_id, ret);
        return ret;
    }

    HUB_DBGMSG("Hub [%s] status: 0x%x, change: 0x%x\n", hub->pos_id, wHubStatus, wHubChange);

    if (wHubChange & HUB_C_LOCAL_POWER)     /* has local power change?                    */
    {
        ret = clear_hub_feature(hub, FS_C_HUB_LOCAL_POWER); /* clear local power change   */

        if (ret < 0)
        {
            return ret;                     /* class command failed                       */
        }
    }

    if (wHubChange & HUB_C_OVERCURRENT)     /* has over-current change?                   */
    {
        ret = clear_hub_feature(hub, FS_C_HUB_OVER_CURRENT); /* clear change              */

        if (ret < 0)
        {
            return ret;                     /* class command failed                       */
        }
    }

    return 0;
}

static int do_port_reset(HUB_DEV_T *hub, int port)
{
    USBH_TOPOLOGY_EVENT_T sEvent = {0};
    int         retry;
    int         reset_time;
    int         ret;
    uint32_t    reset_ticks;
    uint32_t    t0;
    uint16_t    wPortStatus;
    uint16_t    wPortChange;

    if ((hub == USBNULL) || (hub->iface == USBNULL) ||
        (hub->iface->udev == USBNULL) || (port < 1) ||
        (port > (int)hub->bNbrPorts) ||
        (hub->iface->udev->hc_driver == USBNULL))
    {
        return USBH_ERR_INVALID_PARAM;
    }
    /* One event per invocation, never once per hardware reset retry. */
    sEvent.kind = USBH_TOPOLOGY_PORT_RESET_BEGIN;
    sEvent.hub = hub->iface->udev;
    sEvent.port = (uint8_t)port;
    if (hub->iface->udev->hc_driver->topology_changed != USBNULL)
    {
        ret = usbh_hc_topology_changed(hub->iface->udev->hc_driver, &sEvent);
        if (ret != USBH_OK)
        {
            return ret;
        }
    }
    reset_time = PORT_RESET_TIME_MS;        /* initial reset time                         */

    for (retry = 0; retry < PORT_RESET_RETRY; retry++)
    {
        ret = set_port_feature(hub, FS_PORT_RESET, port);  /* submit a port reset         */

        if (ret < 0)
        {
            return ret;                     /* class command failed                       */
        }

        t0 = get_ticks();                   /* get start time                             */
        reset_ticks = (uint32_t)reset_time / 10U;

        while ((get_ticks() - t0) < (reset_ticks + 1U)) /* time-out?                      */
        {
            delay_us(12000);

            ret = get_port_status(hub, port, &wPortStatus, &wPortChange);

            if (ret < 0)
            {
                USB_error("Failed to get Hub [%s] port %d status! (%d)\n", hub->pos_id, port, ret);
                return ret;
            }

            /*
             *  If device is disconnected or port enabled, we can stop port reset.
             */
            if (((wPortStatus & PORT_S_CONNECTION) == 0U) ||
                    ((wPortStatus & (PORT_S_CONNECTION | PORT_S_ENABLE)) == (PORT_S_CONNECTION | PORT_S_ENABLE)))
            {
                (void)clear_port_feature(hub, FS_C_PORT_ENABLE, port); /* clear port enable change */
                return USBH_OK;
            }
        }

        reset_time += PORT_RESET_RETRY_INC_MS;   /* increase reset time                   */
    }

    USB_debug("HUB [%s] port %d - port reset failed!\n", hub->pos_id, port);
    return USBH_ERR_PORT_RESET;
}

static int  port_connect_change(HUB_DEV_T *hub, int port, uint16_t wPortStatus)
{
    UDEV_T     *udev;
    uint16_t   wPortChange;
    int        i32Ret;

    if (wPortStatus & PORT_S_CONNECTION)
    {
        /*--------------------------------------------------------------------------------*/
        /*  First of all, check if there's any previously connected device.               */
        /*--------------------------------------------------------------------------------*/
        udev = usbh_find_device(hub->pos_id, port);

        if (udev != USBNULL)
        {
            i32Ret = disconnect_device_checked(udev);
            if (i32Ret != USBH_OK)
            {
                return i32Ret;
            }
        }

        /*
         * New device connected. Do a port reset first.
         */
        i32Ret = do_port_reset(hub, port);

        if (i32Ret < 0)
        {
            return i32Ret;
        }

        i32Ret = get_port_status(hub, port, &wPortStatus, &wPortChange);

        if (i32Ret < 0)
        {
            USB_error("Failed to get Hub [%s] port %d status! (%d)\n", hub->pos_id, port, i32Ret);
            return i32Ret;
        }

        HUB_DBGMSG("Hub [%s] port %d, status: 0x%x, change: 0x%x\n", hub->pos_id, port, wPortStatus, wPortChange);

        /*
         *  Port reset success. Create and enumerate this device.
         */
        udev = alloc_device();

        if (udev == USBNULL)
        {
            return USBH_ERR_MEMORY_OUT;     /* unlikely, out of memory                    */
        }

        udev->parent = hub;
        udev->port_num = port;

        if (wPortStatus & PORT_S_HIGH_SPEED)
        {
            udev->speed = SPEED_HIGH;
        }
        else if (wPortStatus & PORT_S_LOW_SPEED)
        {
            udev->speed = SPEED_LOW;
        }
        else
        {
            udev->speed = SPEED_FULL;
        }

        udev->hc_driver = hub->iface->udev->hc_driver;

        i32Ret = connect_device(udev);

        if (i32Ret < 0)
        {
            USB_error("connect_device error! [%d]\n", i32Ret);
            /* A failed drain retains this identity and the pending port bit. */
            return disconnect_device_checked(udev);
        }
    }
    else
    {
        /*
         *  Device disconnected
         */
        udev = usbh_find_device(hub->pos_id, port);

        if (udev != USBNULL)
        {
            return disconnect_device_checked(udev);
        }
    }

    return 0;
}

static int  port_status_change(HUB_DEV_T *hub, int port)
{
    HUB_STATUS_RETRY_T *psRetry;
    uint16_t    wPortStatus;
    uint16_t    wPortChange;
    int         ret;

    psRetry = hub_status_retry_state(hub);
    if ((psRetry == USBNULL) || (port < 1) || (port > (int)hub->bNbrPorts))
    {
        return USBH_ERR_INVALID_PARAM;
    }
    ret = get_port_status(hub, port, &wPortStatus, &wPortChange);

    if (ret < 0)
    {
        USB_error("Failed to get Hub [%s] port %d status! (%d)\n", hub->pos_id, port, ret);
        return ret;
    }

    HUB_DBGMSG("Hub [%s] port %d, status: 0x%x, change: 0x%x\n", hub->pos_id, port, wPortStatus, wPortChange);

    if (wPortChange & PORT_C_CONNECTION)    /* have port connection change?               */
    {
        /* Record work BEFORE acknowledgement; a failed cleanup must be retried. */
        hub_port_connect_defer(psRetry, (uint32_t)port, 1U);
        ret = clear_port_feature(hub, FS_C_PORT_CONNECTION, port); /* clear port change   */

        if (ret < 0)
        {
            return ret;                     /* class command failed                       */
        }

    }

    if (hub_port_connect_pending(psRetry, (uint32_t)port) != 0)
    {
        ret = port_connect_change(hub, port, wPortStatus);
        if (ret != USBH_OK)
        {
            return ret;
        }
        hub_port_connect_defer(psRetry, (uint32_t)port, 0U);
    }

    if (wPortChange & PORT_C_ENABLE)        /* have port enable change?                   */
    {
        ret = clear_port_feature(hub, FS_C_PORT_ENABLE, port);     /* clear port change   */

        if (ret < 0)
        {
            return ret;                     /* class command failed                       */
        }
    }

    if (wPortChange & PORT_C_SUSPEND)       /* have port suspend change?                  */
    {
        ret = clear_port_feature(hub, FS_C_PORT_SUSPEND, port);    /* clear port change   */

        if (ret < 0)
        {
            return ret;                     /* class command failed                       */
        }
    }

    if (wPortChange & PORT_C_OVERCURRENT)   /* have port over-current change?             */
    {
        ret = clear_port_feature(hub, FS_C_PORT_OVER_CURRENT, port); /* clear port change */

        if (ret < 0)
        {
            return ret;                     /* class command failed                       */
        }
    }

    if (wPortChange & PORT_C_RESET)         /* have port reset change?                    */
    {
        ret = clear_port_feature(hub, FS_C_PORT_RESET, port);        /* clear port change */

        if (ret < 0)
        {
            return ret;                     /* class command failed                       */
        }
    }

    return 0;
}

/**
 * @brief Service hub snapshots and deferred connection work in foreground.
 * @return One for consumed snapshots, otherwise zero.
 * @details Failed hubs retain their snapshot/pending bits and are tried only once
 *          per public polling invocation, not repeatedly by its do-while loop.
 */
static int  hub_polling(void)
{
    static volatile uint8_t  _hub_polling_mutex = 0;
    HUB_DEV_T   *hub;
    HUB_STATUS_RETRY_T *retry;
    UTR_T       *utr;
    uint32_t    now;
    uint32_t    primask;
    uint8_t     submit_interrupt;
    uint8_t     u8SnapshotLength;
    uint8_t     u8StatusFailed;
    int         i;
    int         ret;
    int         i32Port;
    int         change = 0;

    if (_hub_polling_mutex)/* do nothing                                 */
    {
        return 0;
    }

    _hub_polling_mutex = 1;

    for (i = 0; i < MAX_HUB_DEVICE; i++)
    {
        hub = &g_hub_dev[i];
        if ((hub->iface != USBNULL) && (hub->disconnecting == 0U) &&
            (usbh_device_can_submit(hub->iface->udev) != 0))
        {
            /* Query BEFORE consuming status, pending work, or retry allowance.
             * Root polling remains independent so physical loss is serviced. */
            if (usbh_hc_can_poll(hub->iface->udev->hc_driver) == 0)
            {
                continue;
            }
            retry = hub_status_retry_state(hub);
            if ((retry == USBNULL) || (retry->u8PollDeferred != 0U))
            {
                continue;
            }
            ret = 0;
            u8SnapshotLength = hub->status_change_length;
            u8StatusFailed = 0U;
            if (hub_status_change_bit(hub, 0U) != 0)
            {
                ret = hub_status_change(hub, 0U);
                if (ret == USBH_OK)
                {
                    hub->status_change[0] &= (uint8_t)~1U;
                }
                else
                {
                    u8StatusFailed = 1U;
                }
            }
            for (i32Port = 1; i32Port <= (int)hub->bNbrPorts; i32Port++)
            {
                if ((hub_status_change_bit(hub, (uint32_t)i32Port) != 0) ||
                    (hub_port_connect_pending(retry, (uint32_t)i32Port) != 0))
                {
                    /* Re-read actual status even after C_CONNECTION was acked. */
                    ret = port_status_change(hub, i32Port);
                    if (ret == USBH_OK)
                    {
                        if (((uint32_t)i32Port / 8U) < hub->status_change_length)
                        {
                            hub->status_change[(uint32_t)i32Port / 8U] &=
                                (uint8_t)~(1U << ((uint32_t)i32Port % 8U));
                        }
                    }
                    else
                    {
                        u8StatusFailed = 1U;
                    }
                }
            }
            if (u8StatusFailed != 0U)
            {
                /* Keep unconsumed bits and do not advertise endless new work. */
                retry->u8PollDeferred = 1U;
                continue;
            }
            if (u8SnapshotLength != 0U)
            {
                change = 1;
                hub->status_change_length = 0U;
                (void)memset(hub->status_change, 0,
                             sizeof(hub->status_change));
            }

            submit_interrupt = 0U;
            utr = USBNULL;
            now = get_ticks();
            primask = hub_status_enter_critical();
            retry = hub_status_retry_state(hub);
            if ((retry != USBNULL) &&
                (hub->int_resubmit_pending != 0U) &&
                (hub->int_xfer_active == 0U) &&
                (hub->utr != USBNULL) &&
                (hub_status_retry_due(now, retry->retry_due_tick) != 0))
            {
                utr = hub->utr;
                hub->int_resubmit_pending = 0U;
                hub->int_xfer_active = 1U;
                submit_interrupt = 1U;
            }
            hub_status_exit_critical(primask);
            if (submit_interrupt != 0U)
            {
                utr->xfer_len = 0U;
                ret = usbh_int_xfer(utr);

                if (ret != USBH_OK)
                {
                    primask = hub_status_enter_critical();
                    hub->int_xfer_active = 0U;
                    hub_status_retry_defer(hub, retry, get_ticks());
                    hub_status_exit_critical(primask);
                    USB_error("Failed to re-submit HUB [%s] interrupt-in request (%d)\n", hub->pos_id, ret);
                }
            }
        }
    }

    _hub_polling_mutex = 0;
    return change;
}

/**
  * @brief    Initialize USB Hub Class device driver.
  * @return   None
  */
void usbh_hub_init(void)
{
    static UDEV_DRV_T  hub_driver =
    {
        hub_probe,
        hub_disconnect,
        USBNULL,
        USBNULL
    };

    (void)memset((char *)&g_hub_dev[0], 0, sizeof(g_hub_dev));
    (void)memset(s_au32HubRevision, 0, sizeof(s_au32HubRevision));
    (void)usbh_register_driver(&hub_driver);
}

/// @endcond HIDDEN_SYMBOLS

/**
  * @brief    Let USB stack polls all root hubs and downstream hubs. If there's any hub port
  *           change found, USB stack will manage the hub events in this function call.
  *           In this function, USB stack enumerates newly connected devices and remove staff
  *           of disconnected devices. User's application should periodically invoke this
  *           function.
  * @return   There's hub port change or not.
  * @retval   0   No any hub port status changes found.
  * @retval   1   There's hub port status changes.
  */
int  usbh_pooling_hubs(void)
{
    int   ret;
    int   change = 0;
    uint32_t u32Index;

    /* A cleanup callback must not poll roots, allocate, or queue recursive work. */
    if (usbh_device_cleanup_active() != 0)
    {
        return 0;
    }

    if (g_usbh_pooling_active != 0U)
    {
        g_usbh_pooling_pending = 1U;
        return 0;
    }

    g_usbh_pooling_active = 1U;
    for (u32Index = 0U; u32Index < MAX_HUB_DEVICE; u32Index++)
    {
        g_hub_status_retry[u32Index].u8PollDeferred = 0U;
    }

    do
    {
        g_usbh_pooling_pending = 0U;

#ifdef ENABLE_EHCI

        do
        {
            ret = ehci_driver.rthub_polling();

            if (ret)
            {
                change = 1;
            }
        } while (ret == 1);

#endif

#ifdef ENABLE_OHCI1

        do
        {
            ret = ohci1_driver.rthub_polling();

            if (ret)
            {
                change = 1;
            }
        } while (ret == 1);

#endif

#ifdef ENABLE_OHCI0

        do
        {
            ret = ohci0_driver.rthub_polling();

            if (ret)
            {
                change = 1;
            }
        } while (ret == 1);

#endif

#ifdef ENABLE_DWC
        do
        {
            ret = dwc2_driver.rthub_polling();

            if (ret)
            {
                change = 1;
            }
        } while (ret == 1);

#endif

        do
        {
            ret = hub_polling();

            if (ret)
            {
                change = 1;
            }
        } while (ret == 1);
    } while (g_usbh_pooling_pending != 0U);

    g_usbh_pooling_active = 0U;
    return change;
}

/**
  * @brief    Find the device under the specified hub port.
  * @param[in]  hub_id    Hub identify ID
  * @param[in]  port      Port number of the specified ub.
  * @retval   USBNULL   Not found. There's no valid device connected under that hub port.
  * @retval   Otherwise  An UDEV_T pointer reference to the device under specified hub and port.
  */
UDEV_T *usbh_find_device(const char *hub_id, int port)
{
    int         i;
    const HUB_DEV_T   *hub = USBNULL;
    UDEV_T      *udev;

    for (i = 0; i < MAX_HUB_DEVICE; i++)
    {
        if ((g_hub_dev[i].iface != USBNULL) && (strcmp(g_hub_dev[i].pos_id, hub_id) == 0))
        {
            hub = &g_hub_dev[i];
            break;
        }
    }

    if (hub == USBNULL)
    {
        return USBNULL;
    }

    udev = g_udev_list;

    while (udev != USBNULL)
    {
        if ((udev->parent == hub) && (udev->port_num == (uint8_t)port))
        {
            return udev;
        }

        udev = udev->next;
    }

    return USBNULL;
}
