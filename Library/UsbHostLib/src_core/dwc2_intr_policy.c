/**************************************************************************//**
 * @file     dwc2_intr_policy.c
 * @brief    DWC2 Interrupt endpoint policy scaffold.
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

#include "dwc2_internal.h"
#include <string.h>

#define DWC2_INTR_PID_DATA0           (0U)
#define DWC2_INTR_PID_DATA1           (2U)
#define DWC2_INTR_PACKET_COUNT        (1U)
#define DWC2_INTR_XACTERR_LIMIT       (3U)

static int dwc2_intr_validate_utr(const UTR_T *utr);
static int dwc2_intr_service(DWC2_PIPE_T *pipe, uint16_t now_uf);
static int dwc2_intr_start(DWC2_PIPE_T *pipe, uint16_t now_uf);
static int dwc2_intr_prepare_desc(DWC2_PIPE_T *pipe,
                                  DWC2_XFER_DESC_T *desc);
static void dwc2_intr_complete(DWC2_CHANNEL_T *ch, int status);
static void dwc2_intr_reschedule(DWC2_PIPE_T *pipe, uint16_t now_uf);
static void dwc2_intr_missed(DWC2_PIPE_T *pipe, uint16_t now_uf);
static void dwc2_intr_cancel_pipe(DWC2_PIPE_T *pipe);
static uint32_t dwc2_intr_hcchar(const DWC2_PIPE_T *pipe);
static void dwc2_intr_finish(DWC2_PIPE_T *pipe, int status,
                             uint8_t queue_callback);
static void dwc2_intr_update_toggle(DWC2_PIPE_T *pipe,
                                    const DWC2_CHANNEL_T *ch);

static const DWC2_PERIODIC_OPS_T g_intr_periodic_ops =
{
    .service = dwc2_intr_service,
    .missed = dwc2_intr_missed,
    .cancel = dwc2_intr_cancel_pipe
};

/**
 * @brief Submit one interrupt UTR with an atomic callback ownership handoff.
 * @param[in] utr Valid interrupt request or the current HID callback lease.
 * @return DWC2_OK or the existing validation/resource error.
 * @details DMA validation is outside the publication lock. Queue visibility,
 *          lease consumption and scheduler enqueue share one short IRQ window.
 */
int dwc2_intr_submit(UTR_T *utr)
{
    DWC2_PIPE_T *pipe;
    uint32_t interval_uf;
    uint32_t primask;
    uint8_t callback_lease;
    uint8_t queued;
    int ret;
    
    ret = dwc2_intr_validate_utr(utr);
    if (ret != DWC2_OK)
    {
        return ret;
    }

    pipe = dwc2_pipe_get(utr->udev, utr->ep);
    if (pipe == USBNULL)
    {
        return DWC2_ERR_NO_RESOURCE;
    }
    ret = dwc2_pipe_admit_direct(pipe);
    if (ret != DWC2_OK)
    {
        dwc2_pipe_put(pipe);
        return ret;
    }
    /* Split IN is CPU-copied from a full-capacity DMA bounce buffer. */
    if ((dwc2_split_required(pipe) == 0) || (pipe->direction != REQ_TYPE_IN))
    {
        ret = dwc2_dma_buffer_validate(utr->buff, utr->data_len,
                                       (uintptr_t)utr->buff,
                                       utr->ep->bEndpointAddress & EP_ADDR_DIR_MASK);
        if (ret != DWC2_OK)
        {
            dwc2_pipe_put(pipe);
            return DWC2_ERR_INVALID_PARAM;
        }
    }
    queued = (uint8_t)dwc2_queue_contains(pipe, utr);
    if ((pipe->active_utr == utr) || (queued != 0U))
    {
        USB_error("INT_SUBMIT_INVALID reason=duplicate utr=0x%x active=0x%x queued=%u\n",
               (uint32_t)(uintptr_t)utr,
               (uint32_t)(uintptr_t)pipe->active_utr,
               (uint32_t)queued);
        return DWC2_ERR_INVALID_PARAM;
    }

    interval_uf = dwc2_interval_to_uf(utr->udev->speed,
                                       EP_ATTR_TT_INT,
                                       utr->ep->bInterval);
    if (interval_uf == 0U)
    {
        USB_error("INT_SUBMIT_INVALID reason=interval speed=%u bInt=%u\n",
               (uint32_t)utr->udev->speed,
               (uint32_t)utr->ep->bInterval);
        return DWC2_ERR_INVALID_PARAM;
    }

    pipe->interval_uf = interval_uf;
    ret = dwc2_periodic_reserve(pipe, (uint16_t)utr->data_len);
    if (ret != DWC2_OK)
    {
        dwc2_pipe_put(pipe);
        return ret;
    }
    ret = dwc2_periodic_register(pipe, &g_intr_periodic_ops);
    if (ret != DWC2_OK)
    {
        dwc2_periodic_release(pipe);
        return ret;
    }

    /* Consume the old callback lease before the scheduler can see this UTR.
     * Nested queue/enqueue locks must not expose a half-published submission. */
    primask = dwc2_enter_critical();
    callback_lease = ((g_dwc2_hcd.callback_scope_active != 0U) &&
                      (g_dwc2_hcd.callback_scope_resubmitted == 0U) &&
                      (g_dwc2_hcd.callback_scope_utr == utr) &&
                      (dwc2_callback_resubmit_allowed(utr) != 0)) ?
                     1U : 0U;
    if ((utr->hcd_free_pending != 0U) ||
        (utr->hcd_transfer_owned != 0U) || (utr->hcd_control_owned != 0U) ||
        ((utr->hcd_callback_active != 0U) && (callback_lease == 0U)) ||
        ((utr->hcd_callback_pending != 0U) && (callback_lease == 0U)) ||
        (g_dwc2_hcd.transfer_faulted != 0U) ||
        (g_dwc2_hcd.faulted_utr != USBNULL) ||
        (usbh_device_can_submit(utr->udev) == 0) ||
        (pipe->in_use == 0U) || (utr->ep->hw_pipe != pipe) ||
        (pipe->active_utr == utr) || (dwc2_queue_contains(pipe, utr) != 0))
    {
        dwc2_exit_critical(primask);
        dwc2_pipe_put(pipe);
        return DWC2_ERR_INVALID_PARAM;
    }
    if (callback_lease != 0U)
    {
        utr->hcd_callback_pending = 0U;
        g_dwc2_hcd.callback_scope_resubmitted = 1U;
    }
    utr->xfer_len = 0U;
    utr->status = USBH_ERR_TRANSFER;
    utr->bIsTransferDone = 0U;
    ret = dwc2_queue_push(pipe, utr);
    if (ret != DWC2_OK)
    {
        if (callback_lease != 0U)
        {
            utr->hcd_callback_pending = 1U;
            g_dwc2_hcd.callback_scope_resubmitted = 0U;
        }
        dwc2_exit_critical(primask);
        dwc2_periodic_unregister(pipe);
        dwc2_periodic_release(pipe);
        dwc2_pipe_put(pipe);
        return ret;
    }

    utr->hcd_transfer_owned = 1U;
    dwc2_periodic_enqueue(pipe, utr);
    dwc2_exit_critical(primask);
    return DWC2_OK;
}

void dwc2_intr_on_channel_irq(DWC2_CHANNEL_T *ch, uint32_t hcint,
                              uint8_t split_xacterr_retry)
{
    DWC2_PIPE_T *pipe;
    int status;

    if ((ch == USBNULL) || (ch->pipe == USBNULL) ||
        (ch->utr == USBNULL) ||
        ((hcint & HSUSBH_HCINT_ChHltd_Msk) == 0U))
    {
        return;
    }

    pipe = ch->pipe;
    if ((((hcint & HSUSBH_HCINT_NAK_Msk) != 0U) ||
         ((dwc2_split_required(pipe) != 0) &&
          ((hcint & HSUSBH_HCINT_NYET_Msk) != 0U))) &&
        ((hcint & HSUSBH_HCINT_XferCompl_Msk) == 0U))
    {
        pipe->intr_xacterr_count = 0U;
        dwc2_intr_reschedule(pipe, g_dwc2_hcd.periodic.now_uf);
        return;
    }

    if (split_xacterr_retry != 0U)
    {
        if (pipe->intr_xacterr_count < DWC2_INTR_XACTERR_LIMIT)
        {
            pipe->intr_xacterr_count++;
        }
        if (pipe->intr_xacterr_count < DWC2_INTR_XACTERR_LIMIT)
        {
//            USB_debug("DWC2_SPLIT_INTR_XACT_RETRY count=%u hcint=0x%08lx\n",
//                      (unsigned int)pipe->intr_xacterr_count,
//                      (unsigned long)hcint);
            dwc2_intr_reschedule(pipe, g_dwc2_hcd.periodic.now_uf);
            return;
        }
    }

    status = dwc2_channel_status_to_usbh(hcint);
    if (status != USBH_OK)
    {
        dwc2_intr_finish(pipe, status, 1U);
        return;
    }
    if ((hcint & HSUSBH_HCINT_XferCompl_Msk) != 0U)
    {
        pipe->intr_xacterr_count = 0U;
        dwc2_intr_finish(pipe, USBH_OK, 1U);
        return;
    }

    dwc2_intr_finish(pipe, USBH_ERR_TRANSFER, 1U);
}

int dwc2_intr_cancel(UTR_T *utr, EP_INFO_T *ep)
{
    DWC2_PIPE_T *pipe;
    UTR_T *queued_utr;
    uint32_t u32Scan;
    int ret;

    if ((utr == USBNULL) && (ep == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if ((ep == USBNULL) && (utr != USBNULL))
    {
        ep = utr->ep;
    }
    if ((ep == USBNULL) || (ep->hw_pipe == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }

    pipe = (DWC2_PIPE_T *)ep->hw_pipe;
    if (pipe->ep_type != EP_ATTR_TT_INT)
    {
        return DWC2_ERR_INVALID_PARAM;
    }

    if ((pipe->active_utr != USBNULL) &&
        ((utr == USBNULL) || (pipe->active_utr == utr)))
    {
        if (pipe->channel != USBNULL)
        {
            ret = dwc2_channel_halt(pipe->channel, DWC2_HALT_CANCEL);
            if (ret != DWC2_OK)
            {
                g_dwc2_hcd.transfer_faulted = 1U;
                g_dwc2_hcd.faulted_utr = pipe->active_utr;
                return ret;
            }
        }
        dwc2_intr_finish(pipe, USBH_ERR_ABORT, 0U);
        if (pipe->active_utr != USBNULL)
        {
            return USBH_ERR_BUSY;
        }
        if (utr != USBNULL)
        {
            return dwc2_completion_cancel_interrupt(utr, ep);
        }
    }

    if (utr != USBNULL)
    {
        ret = dwc2_queue_remove(pipe, utr, 0U);
        if ((ret != DWC2_OK) && (pipe->active_utr != utr))
        {
            return ret;
        }
    }
    else
    {
        for (u32Scan = 0U; u32Scan < DMA_MEM_UNIT_NUM; u32Scan++)
        {
            queued_utr = dwc2_queue_pop(pipe);
            if (queued_utr == USBNULL)
            {
                break;
            }
            dwc2_complete_utr_ex(queued_utr, USBH_ERR_ABORT, 0U, 0U);
        }
        if (pipe->queue_head != USBNULL)
        {
            return USBH_ERR_BUSY;
        }
    }

    if ((pipe->active_utr == USBNULL) && (pipe->queue_head == USBNULL))
    {
        dwc2_periodic_unregister(pipe);
        dwc2_periodic_release(pipe);
        dwc2_pipe_put(pipe);
    }
    return dwc2_completion_cancel_interrupt(utr, ep);
}

static int dwc2_intr_validate_utr(const UTR_T *utr)
{
    const EP_INFO_T *ep;
    uint32_t interval_uf;
    uint16_t max_packet;
    uint8_t callback_lease;

    callback_lease = ((g_dwc2_hcd.callback_scope_active != 0U) &&
                      (g_dwc2_hcd.callback_scope_resubmitted == 0U) &&
                      (g_dwc2_hcd.callback_scope_utr == utr) &&
                      (dwc2_callback_resubmit_allowed(utr) != 0)) ?
                     1U : 0U;
    if (utr == USBNULL)
    {
        USB_error("INT_VALIDATE reason=null_utr\n");
        return DWC2_ERR_INVALID_PARAM;
    }
    if ((utr->udev == USBNULL) || (utr->ep == USBNULL))
    {
        USB_error("INT_VALIDATE reason=null_owner utr=0x%x udev=0x%x ep=0x%x\n",
               (uint32_t)(uintptr_t)utr,
               (uint32_t)(uintptr_t)utr->udev,
               (uint32_t)(uintptr_t)utr->ep);
        return DWC2_ERR_INVALID_PARAM;
    }
    if ((utr->hcd_free_pending != 0U) ||
        (utr->hcd_transfer_owned != 0U) || (utr->hcd_control_owned != 0U) ||
        ((utr->hcd_callback_active != 0U) && (callback_lease == 0U)) ||
        ((utr->hcd_callback_pending != 0U) && (callback_lease == 0U)))
    {
        USB_error("INT_VALIDATE reason=lifecycle utr=0x%x cb_pending=%u free_pending=%u lease=%u\n",
               (uint32_t)(uintptr_t)utr,
               (uint32_t)utr->hcd_callback_pending,
               (uint32_t)utr->hcd_free_pending,
               (uint32_t)callback_lease);
        return DWC2_ERR_INVALID_PARAM;
    }

    ep = utr->ep;
    max_packet = ep->wMaxPacketSize & 0x07FFU;
    interval_uf = dwc2_interval_to_uf(utr->udev->speed, EP_ATTR_TT_INT,
                                      ep->bInterval);
    if (((ep->bmAttributes & EP_ATTR_TT_MASK) != EP_ATTR_TT_INT) ||
        (max_packet == 0U) || (utr->data_len > max_packet) ||
        (interval_uf == 0U))
    {
        USB_error("INT_VALIDATE reason=endpoint attr=0x%x len=%u mps=%u speed=%u bInt=%u int=%u\n",
               (uint32_t)ep->bmAttributes,
               (uint32_t)utr->data_len,
               (uint32_t)max_packet,
               (uint32_t)utr->udev->speed,
               (uint32_t)ep->bInterval,
               interval_uf);
        return DWC2_ERR_INVALID_PARAM;
    }
    if (((utr->data_len != 0U) && (utr->buff == USBNULL)) ||
        ((uintptr_t)utr->buff > (UINTPTR_MAX - (uintptr_t)utr->data_len)))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if (g_dwc2_hcd.dma_enabled == 0U)
    {
        return DWC2_ERR_HW_CONFIG;
    }
    return DWC2_OK;
}

static int dwc2_intr_service(DWC2_PIPE_T *pipe, uint16_t now_uf)
{
    return dwc2_intr_start(pipe, now_uf);
}

int dwc2_intr_service_from_sof(DWC2_PIPE_T *pipe, uint16_t now_uf)
{
    if ((pipe == USBNULL) || (pipe->ep_type != EP_ATTR_TT_INT) ||
        ((pipe->direction != REQ_TYPE_IN) &&
         (pipe->direction != REQ_TYPE_OUT)))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    return dwc2_intr_start(pipe, now_uf);
}

static int dwc2_intr_start(DWC2_PIPE_T *pipe, uint16_t now_uf)
{
    DWC2_CHANNEL_T *ch;
    DWC2_XFER_DESC_T desc;
    UTR_T *utr;
    uint32_t primask;
    int ret;

    (void)now_uf;
    if ((pipe == USBNULL) || (pipe->queue_head == USBNULL) ||
        (pipe->active_utr != USBNULL) || (_dwc0 == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if (usbh_device_can_submit(pipe->udev) == 0)
    {
        return DWC2_ERR_NO_RESOURCE;
    }
    if ((_dwc0->HPRT & (HSUSBH_HPRT_PrtConnSts_Msk |
                         HSUSBH_HPRT_PrtEna_Msk)) !=
        (HSUSBH_HPRT_PrtConnSts_Msk | HSUSBH_HPRT_PrtEna_Msk))
    {
        return DWC2_ERR_NO_RESOURCE;
    }
    ret = dwc2_pipe_admit_direct(pipe);
    if (ret != DWC2_OK)
    {
        return ret;
    }

    primask = dwc2_enter_critical();
    if ((pipe->queue_head == USBNULL) || (pipe->active_utr != USBNULL) ||
        (pipe->channel != USBNULL) ||
        (usbh_device_can_submit(pipe->udev) == 0))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    utr = pipe->queue_head;
    pipe->queue_head = utr->next;
    if (pipe->queue_head == USBNULL)
    {
        pipe->queue_tail = USBNULL;
    }
    utr->next = USBNULL;
    pipe->active_utr = utr;
    ch = dwc2_channel_alloc(pipe, utr);
    if (ch == USBNULL)
    {
        pipe->active_utr = USBNULL;
        utr->next = pipe->queue_head;
        pipe->queue_head = utr;
        if (pipe->queue_tail == USBNULL)
        {
            pipe->queue_tail = utr;
        }
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    dwc2_exit_critical(primask);
    pipe->deadline_start = get_ticks();
    pipe->deadline_active = 1U;
    pipe->timeout_pending = 0U;
    ret = dwc2_intr_prepare_desc(pipe, &desc);
    if (ret != DWC2_OK)
    {
        if (dwc2_channel_release_owned(ch, ch->owner_generation) != DWC2_OK)
        {
            g_dwc2_hcd.transfer_faulted = 1U;
            g_dwc2_hcd.faulted_utr = utr;
            return USBH_ERR_BUSY;
        }
        pipe->active_utr = USBNULL;
        (void)dwc2_queue_push_front(pipe, utr);
        return ret;
    }
    if (dwc2_split_required(pipe) != 0)
    {
        return DWC2_OK;
    }
    ret = dwc2_channel_start(ch, &desc);
    if (ret != DWC2_OK)
    {
        if (dwc2_channel_release_owned(ch, ch->owner_generation) != DWC2_OK)
        {
            g_dwc2_hcd.transfer_faulted = 1U;
            g_dwc2_hcd.faulted_utr = utr;
            return USBH_ERR_BUSY;
        }
        pipe->active_utr = USBNULL;
        (void)dwc2_queue_push_front(pipe, utr);
    }
    return ret;
}

static int dwc2_intr_prepare_desc(DWC2_PIPE_T *pipe,
                                  DWC2_XFER_DESC_T *desc)
{
    UTR_T *utr;
    uint8_t pid;
    int ret;

    if ((pipe == USBNULL) || (desc == USBNULL) ||
        (pipe->active_utr == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }

    utr = pipe->active_utr;
    pid = (pipe->data_toggle == 0U) ? DWC2_INTR_PID_DATA0 :
          DWC2_INTR_PID_DATA1;
    (void)memset(desc, 0, sizeof(*desc));
    desc->buffer = utr->buff;
    desc->length = utr->data_len;
    desc->dma_address = (uintptr_t)utr->buff;
    desc->pid = pid;
    desc->direction = pipe->direction;
    desc->hcchar = dwc2_intr_hcchar(pipe);
    desc->hctsiz = (utr->data_len & HSUSBH_HCTSIZ_XferSize_Msk) |
                    (DWC2_INTR_PACKET_COUNT << HSUSBH_HCTSIZ_PktCnt_Pos) |
                    (((uint32_t)pid << HSUSBH_HCTSIZ_Pid_Pos) &
                     HSUSBH_HCTSIZ_Pid_Msk);
    ret = dwc2_split_prepare(pipe, desc);
    if (ret != DWC2_OK)
    {
        return ret;
    }
    pipe->submitted_length = utr->data_len;
    pipe->submitted_packets = DWC2_INTR_PACKET_COUNT;
    if (dwc2_split_required(pipe) != 0)
    {
//        USB_debug("DWC2_SPLIT_INTR_IN_START dev=%u ep=%u length=%u interval_uf=%lu hub=%u port=%u depth=%u gen=%lu\n",
//                  (unsigned int)pipe->udev->dev_num,
//                  (unsigned int)pipe->ep_num,
//                  (unsigned int)utr->data_len,
//                  (unsigned long)pipe->interval_uf,
//                  (unsigned int)pipe->tt.hub_address,
//                  (unsigned int)pipe->tt.port_address,
//                  (unsigned int)pipe->route.depth,
//                  (unsigned long)pipe->route_generation);
    }
    return DWC2_OK;
}

static void dwc2_intr_complete(DWC2_CHANNEL_T *ch, int status)
{
    if ((ch != USBNULL) && (ch->pipe != USBNULL))
    {
        dwc2_intr_finish(ch->pipe, status, 1U);
    }
}

static void dwc2_intr_reschedule(DWC2_PIPE_T *pipe, uint16_t now_uf)
{
    UTR_T *utr;
    int release_ret = DWC2_OK;

    (void)now_uf;
    if ((pipe == USBNULL) || (pipe->active_utr == USBNULL))
    {
        return;
    }

    utr = pipe->active_utr;
    if (pipe->channel != USBNULL)
    {
        release_ret = dwc2_channel_release_owned(
                          pipe->channel, pipe->channel->owner_generation);
    }

    if (release_ret != DWC2_OK)
    {
        g_dwc2_hcd.transfer_faulted = 1U;
        g_dwc2_hcd.faulted_utr = utr;
        return;
    }
    pipe->active_utr = USBNULL;
    pipe->timeout_pending = 0U;
    (void)dwc2_queue_push_front(pipe, utr);
    if (usbh_device_can_submit(pipe->udev) != 0)
    {
        dwc2_periodic_reschedule(pipe);
    }
}

static void dwc2_intr_missed(DWC2_PIPE_T *pipe, uint16_t now_uf)
{
    (void)pipe;
    (void)now_uf;
}

static void dwc2_intr_cancel_pipe(DWC2_PIPE_T *pipe)
{
    if ((pipe != USBNULL) && (pipe->ep != USBNULL))
    {
        (void)dwc2_intr_cancel(USBNULL, pipe->ep);
    }
}

void dwc2_intr_halt_complete(DWC2_CHANNEL_T *ch, int status)
{
    dwc2_intr_complete(ch, status);
}

void dwc2_intr_timeout(DWC2_PIPE_T *pipe)
{
    dwc2_intr_finish(pipe, USBH_ERR_TIMEOUT, 1U);
}

void dwc2_intr_split_failed(DWC2_PIPE_T *pipe, int status)
{
    int ret;

    if ((pipe == USBNULL) || (pipe->active_utr == USBNULL))
    {
        return;
    }
    if (pipe->channel == USBNULL)
    {
        dwc2_intr_finish(pipe, status, 1U);
        return;
    }

    ret = dwc2_channel_halt(pipe->channel, DWC2_HALT_ERROR);
    if (ret == DWC2_OK)
    {
        dwc2_xfer_on_channel_halt(pipe->channel);
    }
    else
    {
        g_dwc2_hcd.transfer_faulted = 1U;
        g_dwc2_hcd.faulted_utr = pipe->active_utr;
    }
}

static uint32_t dwc2_intr_hcchar(const DWC2_PIPE_T *pipe)
{
    uint32_t hcchar;

    hcchar = ((uint32_t)pipe->max_packet << HSUSBH_HCCHAR_MPS_Pos) &
             HSUSBH_HCCHAR_MPS_Msk;
    hcchar |= ((uint32_t)pipe->ep_num << HSUSBH_HCCHAR_EPNum_Pos) &
              HSUSBH_HCCHAR_EPNum_Msk;
    hcchar |= ((uint32_t)EP_ATTR_TT_INT << HSUSBH_HCCHAR_EPType_Pos) &
              HSUSBH_HCCHAR_EPType_Msk;
    hcchar |= (1UL << HSUSBH_HCCHAR_EC_Pos) & HSUSBH_HCCHAR_EC_Msk;
    if (pipe->direction == REQ_TYPE_IN)
    {
        hcchar |= HSUSBH_HCCHAR_EPDir_Msk;
    }
    if (pipe->udev->speed == SPEED_LOW)
    {
        hcchar |= HSUSBH_HCCHAR_LSpdDev_Msk;
    }
    hcchar |= ((uint32_t)pipe->udev->dev_num <<
               HSUSBH_HCCHAR_DevAddr_Pos) & HSUSBH_HCCHAR_DevAddr_Msk;
    return hcchar;
}

static void dwc2_intr_finish(DWC2_PIPE_T *pipe, int status,
                             uint8_t queue_callback)
{
    DWC2_CHANNEL_T *ch;
    UTR_T *utr;
    uint32_t actual;

    if ((pipe == USBNULL) || (pipe->active_utr == USBNULL))
    {
        return;
    }

    ch = pipe->channel;
    utr = pipe->active_utr;
    actual = utr->xfer_len;
    if ((status == USBH_OK) && (ch != USBNULL))
    {
        actual = dwc2_channel_actual_length(ch);
        if (actual > utr->data_len)
        {
            actual = utr->data_len;
        }
        dwc2_intr_update_toggle(pipe, ch);
    }
    if (ch != USBNULL)
    {
        if (dwc2_channel_release_owned(ch, ch->owner_generation) != DWC2_OK)
        {
            g_dwc2_hcd.transfer_faulted = 1U;
            g_dwc2_hcd.faulted_utr = utr;
            return;
        }
    }
    dwc2_split_abort(pipe);
    pipe->intr_xacterr_count = 0U;
    pipe->channel = USBNULL;
    pipe->active_utr = USBNULL;
    pipe->timeout_pending = 0U;
    if (pipe->queue_head == USBNULL)
    {
        dwc2_periodic_unregister(pipe);
        dwc2_periodic_release(pipe);
    }
    else if (usbh_device_can_submit(pipe->udev) != 0)
    {
        dwc2_periodic_reschedule(pipe);
    }

    utr->hcd_transfer_owned = 0U;
    dwc2_complete_utr_ex(utr, status, actual, queue_callback);
    if (pipe->queue_head == USBNULL)
    {
        dwc2_pipe_put(pipe);
    }
}

static void dwc2_intr_update_toggle(DWC2_PIPE_T *pipe,
                                    const DWC2_CHANNEL_T *ch)
{
    uint16_t completed_packets;

    if ((pipe == USBNULL) || (ch == USBNULL) ||
        (ch->completion_valid == 0U))
    {
        return;
    }

    completed_packets = (pipe->submitted_packets >=
                         ch->completion_remaining_packets) ?
                        (uint16_t)(pipe->submitted_packets -
                                   ch->completion_remaining_packets) : 0U;
    if ((completed_packets & 1U) != 0U)
    {
        pipe->data_toggle ^= 1U;
        if (pipe->ep != USBNULL)
        {
            pipe->ep->bToggle = pipe->data_toggle;
        }
    }
}
