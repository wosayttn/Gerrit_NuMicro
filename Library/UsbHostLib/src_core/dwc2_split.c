/**************************************************************************//**
 * @file     dwc2_split.c
 * @brief    DWC2 SSPLIT/CSPLIT transport-wrapper scaffold.
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *
 * @note     This module must never complete a UTR directly.
 *****************************************************************************/

#include "dwc2_internal.h"
#include "hub.h"
#include <string.h>

#define DWC2_SPLIT_XACTPOS_ALL      (3UL)
#define DWC2_SPLIT_PID_DATA0         (0U)
#define DWC2_SPLIT_PID_DATA1         (2U)
#define DWC2_SPLIT_PID_SETUP         (3U)
#define DWC2_SPLIT_SETUP_SIZE        (8U)
#define DWC2_SPLIT_ADDRESS_MAX       (127U)
#define DWC2_SPLIT_EP_RESERVED_MASK  (0x70U)
#define DWC2_SPLIT_EP_NUMBER_MASK    (0x0FU)
#define DWC2_SPLIT_RAW_MPS_MASK      (0x07FFU)
#define DWC2_SPLIT_PACKET_COUNT_MAX  (1023U)
#define DWC2_SPLIT_ACTION_START      (1U)
#define DWC2_SPLIT_ACTION_COMPLETE   (2U)
#define DWC2_SPLIT_UF_PER_FRAME      (8U)
#define DWC2_SPLIT_UF_WRAP_WINDOW    (0x2000U)
#define DWC2_SPLIT_UF_MASK           (0x3FFFU)
#define DWC2_SPLIT_IN_DMA_SIZE        (64U)

typedef struct
{
    DWC2_PIPE_T *pipe;
    uint16_t tt_reservation_key;
    uint16_t due_uf;
    uint32_t topology_generation;
    uint32_t hub_metadata_generation;
    uint32_t owner_generation;
    uint32_t sequence;
    uint8_t root_slot_token;
    uint8_t root_slot_reserved;
    uint8_t tt_reservation_valid;
    uint8_t stage;
    uint8_t in_flight;
} DWC2_SPLIT_ACTION_T;

static DWC2_SPLIT_ACTION_T s_split_actions[DWC2_MAX_PIPES];
static uint8_t s_split_in_dma[DWC2_MAX_PIPES][DWC2_SPLIT_IN_DMA_SIZE]
    __attribute__((aligned(DWC2_SPLIT_IN_DMA_SIZE)));
static uint32_t s_split_sequence;
static uint32_t s_csplit_out_dma_sentinel __attribute__((aligned(4)));

static int dwc2_split_get_tt(const UDEV_T *udev, DWC2_TT_INFO_T *tt);
static int dwc2_split_start(DWC2_CHANNEL_T *ch);
static int dwc2_split_complete(DWC2_CHANNEL_T *ch);
static uint16_t dwc2_split_next_complete_uf(
    const DWC2_PIPE_T *pipe, uint16_t now_uf);
static DWC2_SPLIT_ACTION_T *dwc2_split_find_action(const DWC2_PIPE_T *pipe);
static int dwc2_split_reserve_action(DWC2_PIPE_T *pipe,
                                     DWC2_CHANNEL_T *ch);
static void dwc2_split_release_action(DWC2_PIPE_T *pipe);
static int dwc2_split_due(uint16_t now_uf, uint16_t due_uf);
static int dwc2_split_tt_valid(const DWC2_PIPE_T *pipe,
                               const DWC2_SPLIT_ACTION_T *action);
static int dwc2_split_prepare_segment(DWC2_PIPE_T *pipe,
                                      DWC2_XFER_DESC_T *desc);
static int dwc2_split_account_segment(DWC2_PIPE_T *pipe,
                                      DWC2_CHANNEL_T *ch);
static int dwc2_split_validate_completion(const DWC2_PIPE_T *psPipe,
                                          const DWC2_CHANNEL_T *psChannel);
static int dwc2_split_capture_in(DWC2_PIPE_T *pipe,
                                 DWC2_CHANNEL_T *ch);
static uint8_t *dwc2_split_in_dma_buffer(const DWC2_PIPE_T *pipe);
static int dwc2_split_action_before(const DWC2_SPLIT_ACTION_T *left,
                                    const DWC2_SPLIT_ACTION_T *right);

int dwc2_split_required(const DWC2_PIPE_T *pipe)
{
    if ((pipe == USBNULL) || (pipe->udev == USBNULL) ||
        (pipe->route_generation != g_dwc2_hcd.topology_generation))
    {
        return 0;
    }
    return (pipe->route.route == DWC2_ROUTE_FSLS_SPLIT) ? 1 : 0;
}

/**
 * @brief Check whether all TT actions have retired.
 * @return One when idle; zero while an action still owns a pipe.
 * @details Called with IRQs masked during the PM drain snapshot. A halted
 *          channel can still own a deferred CSPLIT, so channel idle is not enough.
 */
int dwc2_split_is_idle(void)
{
    uint32_t index;

    for (index = 0U; index < DWC2_MAX_PIPES; index++)
    {
        if (s_split_actions[index].pipe != USBNULL)
        {
            return 0;
        }
    }
    return 1;
}

/**
 * @brief Validate a Split pipe using transport fields only.
 * @param[in] psPipe Pipe whose endpoint and TT snapshot are checked.
 * @return DWC2_OK, DWC2_ERR_INVALID_PARAM, DWC2_ERR_TOPOLOGY or USBH_ERR_NOT_SUPPORTED.
 * @details No request, class, configuration descriptor or caller policy is used.
 *          Address zero is legal only for Control; EP0 direction is bidirectional.
 */
int dwc2_split_validate_pipe(const DWC2_PIPE_T *psPipe)
{
    DWC2_TT_INFO_T sCurrentTt;
    const EP_INFO_T *psEndpoint;
    uint16_t u16RawMps;
    int i32Ret;

    if ((psPipe == USBNULL) || (psPipe->udev == USBNULL) ||
        (psPipe->ep == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if ((psPipe->route.route != DWC2_ROUTE_FSLS_SPLIT) ||
        (psPipe->route_generation != g_dwc2_hcd.topology_generation) ||
        (psPipe->route.device_speed != (uint8_t)psPipe->udev->speed))
    {
        return DWC2_ERR_TOPOLOGY;
    }
    psEndpoint = psPipe->ep;
    u16RawMps = psEndpoint->wMaxPacketSize;
    /* Compare raw MPS before any masking can hide reserved/multiplier bits. */
    if ((usbh_device_can_submit(psPipe->udev) == 0) ||
        (psPipe->udev->dev_num > DWC2_SPLIT_ADDRESS_MAX) ||
        ((psEndpoint->bEndpointAddress & DWC2_SPLIT_EP_RESERVED_MASK) != 0U) ||
        ((u16RawMps & ~DWC2_SPLIT_RAW_MPS_MASK) != 0U) ||
        (u16RawMps == 0U) || (psPipe->max_packet != u16RawMps) ||
        (psPipe->ep_num != (psEndpoint->bEndpointAddress & DWC2_SPLIT_EP_NUMBER_MASK)) ||
        (psPipe->direction != (psEndpoint->bEndpointAddress & EP_ADDR_DIR_MASK)) ||
        (psPipe->ep_type != (psEndpoint->bmAttributes & EP_ATTR_TT_MASK)) ||
        (psEndpoint->hw_pipe != psPipe))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if (psPipe->ep_type == EP_ATTR_TT_CTRL)
    {
        if ((psPipe->ep_num != 0U) || (psEndpoint != &psPipe->udev->ep0))
        {
            return DWC2_ERR_INVALID_PARAM;
        }
    }
    else if ((psPipe->ep_num == 0U) || (psEndpoint == &psPipe->udev->ep0) ||
             (psPipe->udev->dev_num == 0U))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if ((psPipe->udev->speed != SPEED_FULL) && (psPipe->udev->speed != SPEED_LOW))
    {
        return USBH_ERR_NOT_SUPPORTED;
    }
    if (psPipe->ep_type == EP_ATTR_TT_CTRL)
    {
        if (((u16RawMps != 8U) && (u16RawMps != 16U) &&
             (u16RawMps != 32U) && (u16RawMps != 64U)) ||
            ((psPipe->udev->speed == SPEED_LOW) && (u16RawMps != 8U)))
        {
            return DWC2_ERR_INVALID_PARAM;
        }
    }
    else if ((psPipe->udev->speed == SPEED_FULL) &&
             (psPipe->ep_type == EP_ATTR_TT_BULK))
    {
        if ((u16RawMps != 8U) && (u16RawMps != 16U) &&
            (u16RawMps != 32U) && (u16RawMps != 64U))
        {
            return DWC2_ERR_INVALID_PARAM;
        }
    }
    else if ((psPipe->ep_type == EP_ATTR_TT_INT) &&
             (((psPipe->udev->speed == SPEED_FULL) && (psPipe->direction == REQ_TYPE_IN)) ||
              (psPipe->udev->speed == SPEED_LOW)))
    {
        if ((u16RawMps > DWC2_SPLIT_IN_DMA_SIZE) ||
            ((psPipe->udev->speed == SPEED_LOW) &&
             ((u16RawMps > 8U) || (psEndpoint->bInterval < 10U))))
        {
            return DWC2_ERR_INVALID_PARAM;
        }
    }
    else
    {
        /* FS Interrupt OUT and Split ISO remain unsupported. */
        return USBH_ERR_NOT_SUPPORTED;
    }

    (void)memset(&sCurrentTt, 0, sizeof(sCurrentTt));
    i32Ret = dwc2_split_get_tt(psPipe->udev, &sCurrentTt);
    if ((i32Ret != DWC2_OK) || (psPipe->tt.metadata_valid == 0U) ||
        (psPipe->tt.topology_generation != g_dwc2_hcd.topology_generation) ||
        (psPipe->tt.hub_metadata_generation != sCurrentTt.hub_metadata_generation) ||
        (psPipe->tt.hub_address != sCurrentTt.hub_address) ||
        (psPipe->tt.port_address != sCurrentTt.port_address) ||
        (psPipe->tt.multi_tt != sCurrentTt.multi_tt) ||
        (psPipe->tt.reservation_key != sCurrentTt.reservation_key) ||
        (sCurrentTt.hub_address == 0U) ||
        (sCurrentTt.hub_address > DWC2_SPLIT_ADDRESS_MAX) ||
        (sCurrentTt.port_address == 0U) ||
        (sCurrentTt.port_address > DWC2_SPLIT_ADDRESS_MAX) ||
        (psPipe->route.tt_hub_address != sCurrentTt.hub_address) ||
        (psPipe->route.tt_port_address != sCurrentTt.port_address))
    {
        return DWC2_ERR_TOPOLOGY;
    }
    return DWC2_OK;
}

/**
 * @brief Validate a logical Split stage before building its DMA packet.
 * @param[in] psPipe Validated pipe with an active UTR.
 * @param[in] psDesc Logical stage descriptor, not the physical bounce descriptor.
 * @return DWC2_OK, DWC2_ERR_INVALID_PARAM, DWC2_ERR_TOPOLOGY or USBH_ERR_NOT_SUPPORTED.
 * @details Check stage direction/PID, raw register fields and declared UTR ranges.
 *          Control data is one packet; Bulk retains its existing packet loop.
 */
int dwc2_split_validate_stage(const DWC2_PIPE_T *psPipe, const DWC2_XFER_DESC_T *psDesc)
{
    const UTR_T *psUtr;
    const uint8_t *pu8Expected;
    uintptr_t uAddress;
    uint32_t u32Offset;
    uint32_t u32Packets;
    uint32_t u32Hcchar;
    uint32_t u32Hctsiz;
    uint8_t u8Direction;
    int i32Ret;

    i32Ret = dwc2_split_validate_pipe(psPipe);
    if (i32Ret != DWC2_OK)
    {
        return i32Ret;
    }
    if ((psDesc == USBNULL) || (psPipe->active_utr == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    psUtr = psPipe->active_utr;
    uAddress = (uintptr_t)psUtr->buff;
    if ((psUtr->udev != psPipe->udev) || (psUtr->ep != psPipe->ep) ||
        ((psDesc->direction != REQ_TYPE_IN) && (psDesc->direction != REQ_TYPE_OUT)) ||
        ((psUtr->data_len != 0U) && (psUtr->buff == USBNULL)) ||
        (uAddress > (UINTPTR_MAX - (uintptr_t)psUtr->data_len)) ||
        (psUtr->xfer_len > psUtr->data_len) || (psDesc->do_ping != 0U) ||
        (psDesc->length > HSUSBH_HCTSIZ_XferSize_Msk))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    u32Offset = psUtr->xfer_len;
    u8Direction = psPipe->direction;
    pu8Expected = USBNULL;
    if (psPipe->ep_type == EP_ATTR_TT_CTRL)
    {
        if ((psUtr->data_len != (uint32_t)psUtr->setup.wLength) ||
            (psPipe->ctrl_offset > psUtr->data_len))
        {
            return DWC2_ERR_INVALID_PARAM;
        }
        u8Direction = psUtr->setup.bmRequestType & REQ_TYPE_IN;
        u32Offset = psPipe->ctrl_offset;
        if (psPipe->ctrl_state == DWC2_CTRL_SETUP)
        {
            if ((psDesc->length != DWC2_SPLIT_SETUP_SIZE) ||
                (psDesc->pid != DWC2_SPLIT_PID_SETUP))
            {
                return DWC2_ERR_INVALID_PARAM;
            }
            pu8Expected = (const uint8_t *)&psUtr->setup;
            u8Direction = REQ_TYPE_OUT;
        }
        else if (psPipe->ctrl_state == DWC2_CTRL_DATA)
        {
            if ((psDesc->length == 0U) || (psDesc->length > psPipe->max_packet) ||
                (psDesc->length > (psUtr->data_len - u32Offset)) ||
                (psUtr->xfer_len != u32Offset) || (psDesc->pid != psPipe->ctrl_data_pid) ||
                ((psDesc->pid != DWC2_SPLIT_PID_DATA0) && (psDesc->pid != DWC2_SPLIT_PID_DATA1)))
            {
                return DWC2_ERR_INVALID_PARAM;
            }
            pu8Expected = &psUtr->buff[u32Offset];
        }
        else if (psPipe->ctrl_state == DWC2_CTRL_STATUS)
        {
            if ((psDesc->length != 0U) || (psDesc->pid != DWC2_SPLIT_PID_DATA1))
            {
                return DWC2_ERR_INVALID_PARAM;
            }
            u8Direction = ((psUtr->data_len == 0U) || (u8Direction == REQ_TYPE_OUT)) ?
                          REQ_TYPE_IN : REQ_TYPE_OUT;
        }
        else
        {
            return DWC2_ERR_INVALID_PARAM;
        }
    }
    else
    {
        if ((psDesc->length > (psUtr->data_len - u32Offset)) ||
            ((psPipe->ep_type == EP_ATTR_TT_INT) && (psDesc->length > psPipe->max_packet)) ||
            (psDesc->pid != ((psPipe->data_toggle == 0U) ? DWC2_SPLIT_PID_DATA0 : DWC2_SPLIT_PID_DATA1)))
        {
            return DWC2_ERR_INVALID_PARAM;
        }
        if (psDesc->length != 0U)
        {
            pu8Expected = &psUtr->buff[u32Offset];
        }
    }
    /* These addresses express UTR range/offset safety, never caller identity. */
    if ((psDesc->direction != u8Direction) ||
        ((psDesc->length != 0U) &&
         ((psDesc->buffer != pu8Expected) ||
          (psDesc->dma_address != (uintptr_t)psDesc->buffer))) ||
        ((psDesc->dma_length != 0U) && (psDesc->dma_length != psDesc->length)))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    u32Packets = (psDesc->length == 0U) ? 1U :
                 ((psDesc->length + psPipe->max_packet - 1U) / psPipe->max_packet);
    if (u32Packets > DWC2_SPLIT_PACKET_COUNT_MAX)
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    u32Hcchar = ((uint32_t)psPipe->max_packet << HSUSBH_HCCHAR_MPS_Pos) |
                ((uint32_t)psPipe->ep_num << HSUSBH_HCCHAR_EPNum_Pos) |
                ((uint32_t)psPipe->ep_type << HSUSBH_HCCHAR_EPType_Pos) |
                ((uint32_t)psPipe->udev->dev_num << HSUSBH_HCCHAR_DevAddr_Pos) |
                (1UL << HSUSBH_HCCHAR_EC_Pos);
    if (u8Direction == REQ_TYPE_IN)
    {
        u32Hcchar |= HSUSBH_HCCHAR_EPDir_Msk;
    }
    if (psPipe->udev->speed == SPEED_LOW)
    {
        u32Hcchar |= HSUSBH_HCCHAR_LSpdDev_Msk;
    }
    u32Hctsiz = psDesc->length | (u32Packets << HSUSBH_HCTSIZ_PktCnt_Pos) |
                ((uint32_t)psDesc->pid << HSUSBH_HCTSIZ_Pid_Pos);
    return ((psDesc->hcchar == u32Hcchar) && (psDesc->hctsiz == u32Hctsiz)) ?
           DWC2_OK : DWC2_ERR_INVALID_PARAM;
}

/**
 * @brief Query whether one pipe retains any Split action or TT reservation.
 * @param[in] psPipe Pipe whose action identity must not be rewritten.
 * @return One only when no action retains this pipe or an unknown owner.
 * @details Caller holds the IRQ lock. Bounded identity scans do not inspect
 *          device ancestry or require an active channel for unrelated owners.
 */
int dwc2_split_pipe_is_idle(const DWC2_PIPE_T *psPipe)
{
    const DWC2_SPLIT_ACTION_T *psAction;
    uint32_t u32Scan;
    uint32_t u32Pool;

    if (psPipe == USBNULL)
    {
        return 0;
    }
    for (u32Scan = 0U; u32Scan < DWC2_MAX_PIPES; u32Scan++)
    {
        psAction = &s_split_actions[u32Scan];
        if (psAction->pipe == psPipe)
        {
            return 0;
        }
        if (psAction->pipe != USBNULL)
        {
            /* Unknown storage cannot be treated as an unrelated live owner. */
            for (u32Pool = 0U; u32Pool < DWC2_MAX_PIPES; u32Pool++)
            {
                if (psAction->pipe == &g_dwc2_hcd.pipe_pool[u32Pool])
                {
                    break;
                }
            }
            if ((u32Pool == DWC2_MAX_PIPES) || (psAction->pipe->in_use != 1U) ||
                (psAction->pipe->udev == USBNULL) || (psAction->pipe->ep == USBNULL))
            {
                return 0;
            }
        }
        else if ((psAction->in_flight != 0U) ||
                 (psAction->root_slot_reserved != 0U) ||
                 (psAction->tt_reservation_valid != 0U) || (psAction->stage != 0U) ||
                 (psAction->sequence != 0U) || (psAction->owner_generation != 0U) ||
                 (psAction->tt_reservation_key != 0U))
        {
            /* Detached action markers retain globally unclassifiable storage. */
            return 0;
        }
    }
    return 1;
}

/**
 * @brief Check all Split action owners against a scoped topology event.
 * @param[in] psEvent Scope, or NULL for whole-controller reset.
 * @return Zero for affected or malformed owners, one for unrelated actions.
 * @details All sixteen actions are inspected under the caller's IRQ lock. An
 *          action remains an owner even between SSPLIT and CSPLIT hardware arms.
 */
int dwc2_split_topology_idle(const USBH_TOPOLOGY_EVENT_T *psEvent)
{
    const DWC2_SPLIT_ACTION_T *psAction;
    uint32_t u32Scan;

    for (u32Scan = 0U; u32Scan < DWC2_MAX_PIPES; u32Scan++)
    {
        psAction = &s_split_actions[u32Scan];
        if (psAction->pipe != USBNULL)
        {
            if (dwc2_topology_pipe_scope(psEvent, psAction->pipe) != 0)
            {
                return 0;
            }
        }
        else if ((psAction->in_flight != 0U) ||
                 (psAction->tt_reservation_valid != 0U) ||
                 (psAction->root_slot_reserved != 0U) || (psAction->stage != 0U) ||
                 (psAction->sequence != 0U) || (psAction->owner_generation != 0U) ||
                 (psAction->tt_reservation_key != 0U))
        {
            return 0;
        }
    }
    return 1;
}

void dwc2_split_pipe_init(DWC2_PIPE_T *pipe)
{
    DWC2_TT_INFO_T tt;
    uint32_t primask;

    if (pipe == USBNULL)
    {
        return;
    }
    (void)memset(&tt, 0, sizeof(tt));
    if (dwc2_split_required(pipe) != 0)
    {
        (void)dwc2_split_get_tt(pipe->udev, &tt);
    }
    primask = dwc2_enter_critical();
    if ((dwc2_pipe_route_idle_locked(pipe) != 0) &&
        (pipe->route_generation == g_dwc2_hcd.topology_generation) &&
        ((dwc2_split_required(pipe) == 0) ||
         (pipe->tt.metadata_valid == 0U) ||
         (pipe->tt.topology_generation != g_dwc2_hcd.topology_generation) ||
         (pipe->tt.hub_address != tt.hub_address) ||
         (pipe->tt.port_address != tt.port_address) ||
         (pipe->tt.hub_metadata_generation != tt.hub_metadata_generation)))
    {
        dwc2_split_release_action(pipe);
        pipe->tt = tt;
        pipe->split_state = DWC2_SPLIT_NONE;
    }
    dwc2_exit_critical(primask);
}

int dwc2_split_prepare(DWC2_PIPE_T *pipe, DWC2_XFER_DESC_T *desc)
{
    uint32_t primask;
    int ret;

    if ((pipe == USBNULL) || (desc == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    desc->hcsplt = 0U;
    if (pipe->route.route != DWC2_ROUTE_FSLS_SPLIT)
    {
        return DWC2_OK;
    }
    ret = dwc2_split_validate_stage(pipe, desc);
    if (ret != DWC2_OK)
    {
        primask = dwc2_enter_critical();
        pipe->split_admission_disabled = 1U;
        if (pipe->error_count != 0xFFFFFFFFUL)
        {
            pipe->error_count++;
        }
        if (pipe->split_admission_reject_count != 0xFFFFFFFFUL)
        {
            pipe->split_admission_reject_count++;
        }
        dwc2_exit_critical(primask);
        return ret;
    }

    desc->hcsplt = HSUSBH_HCSPLT_SpltEna_Msk |
                    (((uint32_t)pipe->tt.hub_address << HSUSBH_HCSPLT_HubAddr_Pos) &
                     HSUSBH_HCSPLT_HubAddr_Msk) |
                    (((uint32_t)pipe->tt.port_address << HSUSBH_HCSPLT_PrtAddr_Pos) &
                     HSUSBH_HCSPLT_PrtAddr_Msk) |
                    ((DWC2_SPLIT_XACTPOS_ALL << HSUSBH_HCSPLT_XactPos_Pos) &
                     HSUSBH_HCSPLT_XactPos_Msk);
    pipe->split_stage_desc = *desc;
    pipe->split_total_length = desc->length;
    pipe->split_offset = 0U;
    ret = dwc2_split_prepare_segment(pipe, &pipe->split_desc);
    if (ret != DWC2_OK)
    {
        return ret;
    }
    primask = dwc2_enter_critical();
    if (dwc2_split_reserve_action(pipe, pipe->channel) != DWC2_OK)
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    pipe->split_admission_disabled = 0U;
    pipe->split_state = DWC2_SPLIT_START;
    dwc2_exit_critical(primask);
    dwc2_periodic_sof_update();
    *desc = pipe->split_desc;
    return DWC2_OK;
}

DWC2_SPLIT_RESULT_E dwc2_split_on_channel_irq(
    DWC2_CHANNEL_T *ch, uint32_t hcint)
{
    DWC2_PIPE_T *pipe;
    DWC2_SPLIT_ACTION_T *action;
    uint16_t now_uf;
    int ret;

    if ((ch == USBNULL) || (ch->pipe == USBNULL) ||
        ((hcint & HSUSBH_HCINT_ChHltd_Msk) == 0U))
    {
        return DWC2_SPLIT_NOT_HANDLED;
    }
    pipe = ch->pipe;
    if (pipe->split_abort_pending != 0U)
    {
        dwc2_split_abort(pipe);
        return DWC2_SPLIT_TRANSACTION_ERROR;
    }
    if (dwc2_split_required(pipe) == 0)
    {
        return DWC2_SPLIT_NOT_HANDLED;
    }
    action = dwc2_split_find_action(pipe);
    if ((action == USBNULL) ||
        (action->owner_generation != ch->owner_generation) ||
        (action->topology_generation != g_dwc2_hcd.topology_generation) ||
        (dwc2_split_tt_valid(pipe, action) == 0))
    {
        dwc2_split_abort(pipe);
        return DWC2_SPLIT_TRANSACTION_ERROR;
    }
    action->in_flight = 0U;
    if (((hcint & (HSUSBH_HCINT_AHBErr_Msk | HSUSBH_HCINT_STALL_Msk |
                   HSUSBH_HCINT_BblErr_Msk | HSUSBH_HCINT_FrmOvrun_Msk |
                   HSUSBH_HCINT_DataTglErr_Msk)) != 0U) ||
        (((hcint & HSUSBH_HCINT_XactErr_Msk) != 0U) &&
         ((hcint & (HSUSBH_HCINT_NAK_Msk | HSUSBH_HCINT_NYET_Msk)) == 0U)))
    {
        dwc2_split_abort(pipe);
        return DWC2_SPLIT_TRANSACTION_ERROR;
    }
    now_uf = g_dwc2_hcd.current_uframe;
    if (pipe->split_state == DWC2_SPLIT_START)
    {
        if ((hcint & (HSUSBH_HCINT_NAK_Msk | HSUSBH_HCINT_NYET_Msk)) != 0U)
        {
            dwc2_split_abort(pipe);
            return DWC2_SPLIT_TRANSACTION_DONE;
        }
        if ((hcint & (HSUSBH_HCINT_ACK_Msk |
                      HSUSBH_HCINT_XferCompl_Msk)) == 0U)
        {
            dwc2_split_abort(pipe);
            return DWC2_SPLIT_TRANSACTION_ERROR;
        }
        pipe->split_state = DWC2_SPLIT_WAIT_COMPLETE;
        action->stage = DWC2_SPLIT_ACTION_COMPLETE;
        action->due_uf = dwc2_split_next_complete_uf(pipe, now_uf);
        pipe->split_due_uf = action->due_uf;
        dwc2_periodic_sof_update();
        return DWC2_SPLIT_WAIT_NEXT;
    }
    if (pipe->split_state == DWC2_SPLIT_COMPLETE)
    {
        if ((hcint & HSUSBH_HCINT_NYET_Msk) != 0U)
        {
            if ((now_uf & (DWC2_SPLIT_UF_PER_FRAME - 1U)) <
                (DWC2_SPLIT_UF_PER_FRAME - 1U))
            {
                pipe->split_state = DWC2_SPLIT_WAIT_COMPLETE;
                action->stage = DWC2_SPLIT_ACTION_COMPLETE;
                action->due_uf = (uint16_t)((now_uf + 1U) & DWC2_SPLIT_UF_MASK);
            }
            else
            {
                dwc2_split_abort(pipe);
                return DWC2_SPLIT_TRANSACTION_DONE;
            }
            pipe->split_due_uf = action->due_uf;
            dwc2_periodic_sof_update();
            return DWC2_SPLIT_WAIT_NEXT;
        }
        if ((hcint & HSUSBH_HCINT_NAK_Msk) != 0U)
        {
            dwc2_split_abort(pipe);
            return DWC2_SPLIT_TRANSACTION_DONE;
        }
        if ((hcint & HSUSBH_HCINT_XferCompl_Msk) == 0U)
        {
            dwc2_split_abort(pipe);
            return DWC2_SPLIT_TRANSACTION_ERROR;
        }
        /* Validate the physical CSPLIT before synthesizing any logical result. */
        ret = dwc2_split_validate_completion(pipe, ch);
        if (ret != DWC2_OK)
        {
            /* Error policy must not account bytes from an invalid snapshot. */
            ch->completion_accounted = 1U;
            dwc2_split_abort(pipe);
            return DWC2_SPLIT_TRANSACTION_ERROR;
        }
        if (pipe->split_stage_desc.direction == REQ_TYPE_OUT)
        {
            ch->completion_actual = pipe->split_segment_length;
            ch->transferred = pipe->split_segment_length;
        }
        ret = dwc2_split_capture_in(pipe, ch);
        if (ret != DWC2_OK)
        {
            /* A rejected IN packet must not be accounted by error policy. */
            ch->completion_accounted = 1U;
            dwc2_split_abort(pipe);
            return DWC2_SPLIT_TRANSACTION_ERROR;
        }
        if ((pipe->split_stage_desc.direction == REQ_TYPE_IN) &&
            (ch->completion_actual < pipe->split_segment_length))
        {
            if (pipe->ep_type == EP_ATTR_TT_BULK)
            {
                ret = dwc2_split_account_segment(pipe, ch);
                if (ret != DWC2_OK)
                {
                    dwc2_split_abort(pipe);
                    return DWC2_SPLIT_TRANSACTION_ERROR;
                }
                pipe->split_bulk_segment_accounted = 1U;
            }
            pipe->submitted_length = pipe->split_segment_length;
            pipe->submitted_packets = (uint16_t)
                ((pipe->split_desc.hctsiz & HSUSBH_HCTSIZ_PktCnt_Msk) >>
                 HSUSBH_HCTSIZ_PktCnt_Pos);
            dwc2_split_abort(pipe);
            return DWC2_SPLIT_TRANSACTION_DONE;
        }
        if ((uint32_t)pipe->split_offset + pipe->split_segment_length <
            pipe->split_total_length)
        {
            ret = dwc2_split_account_segment(pipe, ch);
            if (ret != DWC2_OK)
            {
                dwc2_split_abort(pipe);
                return DWC2_SPLIT_TRANSACTION_ERROR;
            }
            pipe->split_offset += pipe->split_segment_length;
            ret = dwc2_split_prepare_segment(pipe, &pipe->split_desc);
            if (ret != DWC2_OK)
            {
                dwc2_split_abort(pipe);
                return DWC2_SPLIT_TRANSACTION_ERROR;
            }
            pipe->submitted_length = pipe->split_desc.length;
            pipe->submitted_packets = (uint16_t)
                ((pipe->split_desc.hctsiz & HSUSBH_HCTSIZ_PktCnt_Msk) >>
                 HSUSBH_HCTSIZ_PktCnt_Pos);
            pipe->split_state = DWC2_SPLIT_WAIT_COMPLETE;
            action->stage = DWC2_SPLIT_ACTION_START;
            action->due_uf = (uint16_t)((now_uf + 1U) & DWC2_SPLIT_UF_MASK);
            pipe->split_due_uf = action->due_uf;
            dwc2_periodic_sof_update();
            return DWC2_SPLIT_WAIT_NEXT;
        }
        if (pipe->ep_type == EP_ATTR_TT_BULK)
        {
            ret = dwc2_split_account_segment(pipe, ch);
            if (ret != DWC2_OK)
            {
                dwc2_split_abort(pipe);
                return DWC2_SPLIT_TRANSACTION_ERROR;
            }
            pipe->split_bulk_segment_accounted = 1U;
        }
        pipe->submitted_length = pipe->split_segment_length;
        pipe->submitted_packets = (uint16_t)
            ((pipe->split_desc.hctsiz & HSUSBH_HCTSIZ_PktCnt_Msk) >>
             HSUSBH_HCTSIZ_PktCnt_Pos);
        dwc2_split_abort(pipe);
        return DWC2_SPLIT_TRANSACTION_DONE;
    }
    return DWC2_SPLIT_NOT_HANDLED;
}

int dwc2_split_schedule_complete(DWC2_PIPE_T *pipe)
{
    DWC2_SPLIT_ACTION_T *action;

    if (pipe == USBNULL)
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    action = dwc2_split_find_action(pipe);
    if (action == USBNULL)
    {
        return DWC2_ERR_NO_RESOURCE;
    }
    action->stage = DWC2_SPLIT_ACTION_COMPLETE;
    action->due_uf = dwc2_split_next_complete_uf(pipe,
                                                  g_dwc2_hcd.current_uframe);
    pipe->split_state = DWC2_SPLIT_WAIT_COMPLETE;
    pipe->split_due_uf = action->due_uf;
    dwc2_periodic_sof_update();
    return DWC2_OK;
}

void dwc2_split_abort(DWC2_PIPE_T *pipe)
{
    DWC2_SPLIT_ACTION_T *action;
    uint32_t primask;

    if (pipe == USBNULL)
    {
        return;
    }
    primask = dwc2_enter_critical();
    action = dwc2_split_find_action(pipe);
    if ((action != USBNULL) && (action->in_flight != 0U) &&
        (pipe->channel != USBNULL) &&
        (pipe->channel->halt_drained == 0U))
    {
        pipe->split_abort_pending = 1U;
        dwc2_exit_critical(primask);
        return;
    }
    dwc2_split_release_action(pipe);
    pipe->split_state = DWC2_SPLIT_NONE;
    pipe->split_due_uf = 0U;
    pipe->split_abort_pending = 0U;
    dwc2_exit_critical(primask);
    dwc2_periodic_sof_update();
}

void dwc2_split_on_frame_rollover(uint16_t now_uf)
{
    (void)now_uf;
}

void dwc2_split_service(void)
{
    DWC2_SPLIT_ACTION_T *action;
    DWC2_SPLIT_ACTION_T *selected = USBNULL;
    DWC2_CHANNEL_T *ch;
    uint32_t index;
    uint16_t now_uf;
    int ret;

    now_uf = g_dwc2_hcd.current_uframe;
    for (index = 0U; index < DWC2_MAX_PIPES; index++)
    {
        action = &s_split_actions[index];
        if (action->pipe == USBNULL)
        {
            continue;
        }
        if ((action->topology_generation != g_dwc2_hcd.topology_generation) ||
            (dwc2_split_tt_valid(action->pipe, action) == 0))
        {
            DWC2_PIPE_T *failed_pipe = action->pipe;
            dwc2_split_abort(action->pipe);
            if (failed_pipe->ep_type == EP_ATTR_TT_INT)
            {
                dwc2_intr_split_failed(failed_pipe, USBH_ERR_TRANSFER);
            }
            else if (failed_pipe->ep_type == EP_ATTR_TT_BULK)
            {
                dwc2_bulk_split_failed(failed_pipe, USBH_ERR_TRANSFER);
            }
            continue;
        }
        if ((action->in_flight != 0U) ||
            (dwc2_split_due(now_uf, action->due_uf) == 0))
        {
            continue;
        }
        if ((selected == USBNULL) ||
            (dwc2_split_action_before(action, selected) != 0))
        {
            selected = action;
        }
    }
    if (selected == USBNULL)
    {
        return;
    }
    action = selected;
    ch = action->pipe->channel;
    if ((ch == USBNULL) || (ch->owner_generation != action->owner_generation))
    {
        DWC2_PIPE_T *failed_pipe = action->pipe;
        dwc2_split_abort(failed_pipe);
        if (failed_pipe->ep_type == EP_ATTR_TT_INT)
        {
            dwc2_intr_split_failed(failed_pipe, USBH_ERR_TRANSFER);
        }
        else if (failed_pipe->ep_type == EP_ATTR_TT_BULK)
        {
            dwc2_bulk_split_failed(failed_pipe, USBH_ERR_TRANSFER);
        }
        return;
    }
    if ((action->stage == DWC2_SPLIT_ACTION_START) &&
        (((now_uf & (DWC2_SPLIT_UF_PER_FRAME - 1U)) > 5U) ||
         ((action->pipe->ep_type == EP_ATTR_TT_INT) &&
          (action->pipe->route.device_speed == SPEED_LOW) &&
          ((now_uf & (DWC2_SPLIT_UF_PER_FRAME - 1U)) > 1U))))
    {
        action->due_uf = (uint16_t)(((now_uf |
                      (DWC2_SPLIT_UF_PER_FRAME - 1U)) + 1U) & DWC2_SPLIT_UF_MASK);
        action->pipe->split_due_uf = action->due_uf;
        return;
    }
    if ((action->stage == DWC2_SPLIT_ACTION_COMPLETE) &&
            ((now_uf & (DWC2_SPLIT_UF_PER_FRAME - 1U)) < 2U))
    {
        action->due_uf = (uint16_t)((now_uf + 2U -
                      (now_uf & (DWC2_SPLIT_UF_PER_FRAME - 1U))) & DWC2_SPLIT_UF_MASK);
        action->pipe->split_due_uf = action->due_uf;
        return;
    }
    action->in_flight = 1U;
    if (action->stage == DWC2_SPLIT_ACTION_COMPLETE)
    {
        ret = dwc2_split_complete(ch);
    }
    else
    {
        ret = dwc2_split_start(ch);
    }
    if (ret != DWC2_OK)
    {
        DWC2_PIPE_T *failed_pipe = action->pipe;
        action->in_flight = 0U;
        dwc2_split_abort(action->pipe);
        if (failed_pipe->ep_type == EP_ATTR_TT_INT)
        {
            dwc2_intr_split_failed(failed_pipe, USBH_ERR_TRANSFER);
        }
        else if (failed_pipe->ep_type == EP_ATTR_TT_BULK)
        {
            dwc2_bulk_split_failed(failed_pipe, USBH_ERR_TRANSFER);
        }
    }
}

static int dwc2_split_tt_valid(const DWC2_PIPE_T *pipe,
                               const DWC2_SPLIT_ACTION_T *action)
{
    DWC2_TT_INFO_T current_tt;

    if ((pipe == USBNULL) || (action == USBNULL) ||
        (pipe->tt.metadata_valid == 0U) ||
        (action->hub_metadata_generation !=
         pipe->tt.hub_metadata_generation))
    {
        return 0;
    }
    (void)memset(&current_tt, 0, sizeof(current_tt));
    if (dwc2_split_get_tt(pipe->udev, &current_tt) != DWC2_OK)
    {
        return 0;
    }
    return ((current_tt.metadata_valid != 0U) &&
            (current_tt.topology_generation ==
             g_dwc2_hcd.topology_generation) &&
            (current_tt.hub_metadata_generation ==
             action->hub_metadata_generation) &&
            (current_tt.hub_address == pipe->tt.hub_address) &&
            (current_tt.port_address == pipe->tt.port_address)) ? 1 : 0;
}

static int dwc2_split_prepare_segment(DWC2_PIPE_T *pipe,
                                      DWC2_XFER_DESC_T *desc)
{
    uint8_t *dma_buffer;
    uint32_t remaining;
    uint32_t segment_length;
    uint32_t packet_count;

    if ((pipe == USBNULL) || (desc == USBNULL) ||
        (pipe->split_offset > pipe->split_total_length) ||
        ((pipe->split_total_length != 0U) &&
         (pipe->split_stage_desc.buffer == USBNULL)) ||
        (pipe->max_packet == 0U))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    remaining = pipe->split_total_length - pipe->split_offset;
    segment_length = remaining;
    /* Control stages are already single packets; never fragment a stage here. */
    if ((pipe->ep_type == EP_ATTR_TT_CTRL) &&
        ((pipe->split_offset != 0U) || (segment_length > pipe->max_packet)))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    /* A Bulk split completes one FS packet before starting the next one. */
    if ((pipe->ep_type == EP_ATTR_TT_BULK) &&
        (segment_length > pipe->max_packet))
    {
        segment_length = pipe->max_packet;
    }
    if ((segment_length > pipe->max_packet) ||
        (pipe->max_packet > DWC2_SPLIT_IN_DMA_SIZE))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    packet_count = (segment_length == 0U) ? 1U :
                   ((segment_length + pipe->max_packet - 1U) /
                    pipe->max_packet);
    if (packet_count != 1U)
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    *desc = pipe->split_stage_desc;
    desc->dma_length = 0U;
    /* Even logical zero-length IN needs writable physical packet capacity. */
    if (pipe->split_stage_desc.direction == REQ_TYPE_IN)
    {
        dma_buffer = dwc2_split_in_dma_buffer(pipe);
        if ((dma_buffer == USBNULL) ||
            (pipe->max_packet > DWC2_SPLIT_IN_DMA_SIZE))
        {
            return DWC2_ERR_INVALID_PARAM;
        }
        desc->length = pipe->max_packet;
        desc->dma_length = DWC2_SPLIT_IN_DMA_SIZE;
        desc->buffer = dma_buffer;
        desc->dma_address = (uintptr_t)dma_buffer;
    }
    else
    {
        desc->length = segment_length;
        desc->buffer = (segment_length == 0U) ? USBNULL :
                       &pipe->split_stage_desc.buffer[pipe->split_offset];
        desc->dma_address = (segment_length == 0U) ? (uintptr_t)0U :
                            (uintptr_t)desc->buffer;
    }
    desc->hctsiz &= ~(HSUSBH_HCTSIZ_XferSize_Msk | HSUSBH_HCTSIZ_PktCnt_Msk);
    desc->hctsiz |= (desc->length & HSUSBH_HCTSIZ_XferSize_Msk) |
                    ((packet_count << HSUSBH_HCTSIZ_PktCnt_Pos) &
                     HSUSBH_HCTSIZ_PktCnt_Msk);
    /* All supported non-ISO transactions contain a complete FS/LS packet. */
    desc->hcsplt &= ~HSUSBH_HCSPLT_XactPos_Msk;
    desc->hcsplt |= (DWC2_SPLIT_XACTPOS_ALL << HSUSBH_HCSPLT_XactPos_Pos) &
                     HSUSBH_HCSPLT_XactPos_Msk;
    pipe->split_segment_length = segment_length;
    return DWC2_OK;
}

/**
 * @brief Validate a successful physical CSPLIT completion before logical use.
 * @param[in] psPipe Pipe holding the current physical and logical descriptors.
 * @param[in] psChannel Channel holding the submitted values and raw snapshot.
 * @return DWC2_OK for a consistent snapshot; otherwise DWC2_ERR_INVALID_PARAM.
 * @details Called only after CSPLIT completion wins over errors and handshakes.
 *          HCD can normalize impossible residuals to zero actual, so validate
 *          bounds before subtracting. Every supported CSPLIT submits one packet.
 *          CSPLIT-specific residual packet retirement is not established here;
 *          enforce its submitted bound without rewriting the captured count.
 *          OUT CSPLIT has no physical payload; IN, including logical ZLPs, uses
 *          a full-MPS staging buffer and must match its exact residual-derived
 *          length. No captured field or logical state is modified by this check.
 */
static int dwc2_split_validate_completion(const DWC2_PIPE_T *psPipe,
                                          const DWC2_CHANNEL_T *psChannel)
{
    uint8_t *pu8DmaBuffer;

    if ((psPipe == USBNULL) || (psChannel == USBNULL) ||
        (psChannel->completion_valid == 0U) ||
        (psChannel->submitted_packets != 1U) ||
        (psChannel->completion_remaining_xfer > psChannel->requested) ||
        (psChannel->completion_remaining_packets > psChannel->submitted_packets) ||
        (psChannel->direction != psPipe->split_stage_desc.direction) ||
        (psPipe->split_desc.direction != psPipe->split_stage_desc.direction))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if (psPipe->split_stage_desc.direction == REQ_TYPE_IN)
    {
        pu8DmaBuffer = dwc2_split_in_dma_buffer(psPipe);
        if ((pu8DmaBuffer == USBNULL) || (psPipe->max_packet == 0U) ||
            (psPipe->max_packet > DWC2_SPLIT_IN_DMA_SIZE) ||
            (psPipe->split_desc.length != psPipe->max_packet) ||
            (psChannel->requested != psPipe->split_desc.length) ||
            (psChannel->buffer != pu8DmaBuffer) ||
            (psPipe->split_desc.buffer != pu8DmaBuffer) ||
            (psPipe->split_desc.dma_address != (uintptr_t)pu8DmaBuffer) ||
            (psPipe->split_desc.dma_length != DWC2_SPLIT_IN_DMA_SIZE) ||
            (psChannel->completion_actual !=
             (psChannel->requested - psChannel->completion_remaining_xfer)) ||
            (psChannel->completion_actual > psPipe->split_segment_length))
        {
            return DWC2_ERR_INVALID_PARAM;
        }
    }
    else if (psPipe->split_stage_desc.direction == REQ_TYPE_OUT)
    {
        /* dwc2_split_complete submits a zero-byte descriptor for OUT CSPLIT. */
        if ((psChannel->requested != 0U) ||
            (psChannel->completion_remaining_xfer != 0U) ||
            (psChannel->completion_actual != 0U))
        {
            return DWC2_ERR_INVALID_PARAM;
        }
    }
    else
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    return DWC2_OK;
}

static int dwc2_split_capture_in(DWC2_PIPE_T *pipe,
                                 DWC2_CHANNEL_T *ch)
{
    uint8_t *dma_buffer;
    uintptr_t uTarget;
    uintptr_t uBase;

    if ((pipe == USBNULL) || (ch == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if (pipe->split_stage_desc.direction != REQ_TYPE_IN)
    {
        return DWC2_OK;
    }
    /* Keep this helper safe when invoked independently of the IRQ wrapper. */
    if ((dwc2_split_validate_completion(pipe, ch) != DWC2_OK) ||
        (pipe->split_offset > pipe->split_total_length) ||
        (pipe->split_segment_length > (pipe->split_total_length - pipe->split_offset)))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    /* Zero-length DATA and STATUS IN must be actual ZLPs; never copy them. */
    if (pipe->split_segment_length == 0U)
    {
        return DWC2_OK;
    }
    if ((pipe->active_utr == USBNULL) ||
        (pipe->split_stage_desc.buffer == USBNULL) ||
        (pipe->active_utr->buff == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    uBase = (uintptr_t)pipe->active_utr->buff;
    uTarget = (uintptr_t)pipe->split_stage_desc.buffer;
    if ((uBase > (UINTPTR_MAX - (uintptr_t)pipe->active_utr->data_len)) ||
        (uTarget > (UINTPTR_MAX - (uintptr_t)pipe->split_offset)))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    uTarget += (uintptr_t)pipe->split_offset;
    if ((uTarget < uBase) || ((uTarget - uBase) > pipe->active_utr->data_len) ||
        (ch->completion_actual > (pipe->active_utr->data_len - (uint32_t)(uTarget - uBase))))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    dma_buffer = dwc2_split_in_dma_buffer(pipe);
    (void)memcpy(&pipe->split_stage_desc.buffer[pipe->split_offset],
                 dma_buffer, ch->completion_actual);
    return DWC2_OK;
}

static uint8_t *dwc2_split_in_dma_buffer(const DWC2_PIPE_T *pipe)
{
    uint32_t index;

    for (index = 0U; index < DWC2_MAX_PIPES; index++)
    {
        if (pipe == &g_dwc2_hcd.pipe_pool[index])
        {
            return s_split_in_dma[index];
        }
    }
    return USBNULL;
}

static int dwc2_split_account_segment(DWC2_PIPE_T *pipe,
                                      DWC2_CHANNEL_T *ch)
{
    UTR_T *utr;
    uint32_t packet_count;

    if ((pipe == USBNULL) || (ch == USBNULL) ||
        (pipe->active_utr == USBNULL) ||
        (pipe->ep_type != EP_ATTR_TT_BULK) ||
        (ch->completion_valid == 0U) ||
        (ch->completion_accounted != 0U) ||
        (ch->completion_actual > pipe->split_segment_length) ||
        ((pipe->split_stage_desc.direction != REQ_TYPE_IN) &&
         (ch->completion_actual != pipe->split_segment_length)) ||
        (pipe->active_utr->xfer_len > pipe->active_utr->data_len) ||
        (ch->completion_actual > (pipe->active_utr->data_len - pipe->active_utr->xfer_len)))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    utr = pipe->active_utr;
    utr->xfer_len += ch->completion_actual;
    ch->completion_accounted = 1U;
    packet_count = (pipe->split_desc.hctsiz & HSUSBH_HCTSIZ_PktCnt_Msk) >>
                   HSUSBH_HCTSIZ_PktCnt_Pos;
    if ((packet_count & 1U) != 0U)
    {
        pipe->data_toggle ^= 1U;
        if (pipe->ep != USBNULL)
        {
            pipe->ep->bToggle = pipe->data_toggle;
        }
    }
    pipe->split_stage_desc.pid = (pipe->data_toggle == 0U) ?
                                 DWC2_SPLIT_PID_DATA0 : DWC2_SPLIT_PID_DATA1;
    pipe->split_stage_desc.hctsiz &= ~HSUSBH_HCTSIZ_Pid_Msk;
    pipe->split_stage_desc.hctsiz |=
        ((uint32_t)pipe->split_stage_desc.pid << HSUSBH_HCTSIZ_Pid_Pos) &
        HSUSBH_HCTSIZ_Pid_Msk;
    return DWC2_OK;
}

static int dwc2_split_get_tt(const UDEV_T *udev, DWC2_TT_INFO_T *tt)
{
    const UDEV_T *device;
    const UDEV_T *hub_device;
    const HUB_DEV_T *hub;
    const HUB_DEV_T *visited[MAX_HUB_DEVICE];
    uint32_t depth;
    uint32_t index;

    if ((udev == USBNULL) || (tt == USBNULL) ||
        ((udev->speed != SPEED_FULL) && (udev->speed != SPEED_LOW)))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    (void)memset(tt, 0, sizeof(*tt));
    device = udev;
    for (depth = 0U; depth < MAX_HUB_DEVICE; depth++)
    {
        hub = device->parent;
        if ((hub == USBNULL) || (device->port_num == 0U) ||
            (hub->iface == USBNULL) || (hub->iface->udev == USBNULL))
        {
            return DWC2_ERR_TOPOLOGY;
        }
        for (index = 0U; index < depth; index++)
        {
            if (visited[index] == hub)
            {
                return DWC2_ERR_TOPOLOGY;
            }
        }
        visited[depth] = hub;
        hub_device = hub->iface->udev;
        if (hub_device->speed > SPEED_HIGH)
        {
            return DWC2_ERR_TOPOLOGY;
        }
        if (hub_device->speed == SPEED_HIGH)
        {
            if ((hub->tt_metadata_valid == 0U) ||
                (hub->hub_address != hub_device->dev_num) ||
                ((hub->tt_mode != HUB_TT_MODE_SINGLE) &&
                 (hub->tt_mode != HUB_TT_MODE_MULTI)))
            {
                return DWC2_ERR_TOPOLOGY;
            }
            tt->hub_address = hub->hub_address;
            tt->port_address = device->port_num;
            tt->multi_tt = (hub->tt_mode == HUB_TT_MODE_MULTI) ? 1U : 0U;
            tt->interface_protocol = hub->interface_protocol;
            tt->think_time_raw = hub->tt_think_time_raw;
            tt->metadata_valid = 1U;
            tt->downstream_cost_valid = 0U;
            tt->hub_characteristics = hub->wHubCharacteristics;
            tt->reservation_key = ((uint16_t)tt->hub_address << 8U) |
                                  ((tt->multi_tt != 0U) ? tt->port_address : 0U);
            tt->hub_metadata_generation = hub->tt_metadata_generation;
            tt->topology_generation = g_dwc2_hcd.topology_generation;
            return DWC2_OK;
        }
        device = hub_device;
    }
    return DWC2_ERR_TOPOLOGY;
}

static int dwc2_split_start(DWC2_CHANNEL_T *ch)
{
    DWC2_PIPE_T *pipe;
    DWC2_SPLIT_ACTION_T *action;

    if ((ch == USBNULL) || (ch->pipe == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    pipe = ch->pipe;
    action = dwc2_split_find_action(pipe);
    if ((action == USBNULL) || (action->stage != DWC2_SPLIT_ACTION_START))
    {
        return DWC2_ERR_NO_RESOURCE;
    }
    pipe->split_desc.hcsplt &= ~HSUSBH_HCSPLT_CompSplt_Msk;
    pipe->split_desc.hcsplt |= HSUSBH_HCSPLT_SpltEna_Msk;
    pipe->split_state = DWC2_SPLIT_START;
    return dwc2_channel_start(ch, &pipe->split_desc);
}

static int dwc2_split_complete(DWC2_CHANNEL_T *ch)
{
    DWC2_PIPE_T *pipe;
    DWC2_SPLIT_ACTION_T *action;
    DWC2_XFER_DESC_T desc;

    if ((ch == USBNULL) || (ch->pipe == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    pipe = ch->pipe;
    action = dwc2_split_find_action(pipe);
    if ((action == USBNULL) || (action->stage != DWC2_SPLIT_ACTION_COMPLETE))
    {
        return DWC2_ERR_NO_RESOURCE;
    }
    desc = pipe->split_desc;
    desc.hcsplt |= HSUSBH_HCSPLT_SpltEna_Msk |
                   HSUSBH_HCSPLT_CompSplt_Msk;
    if (desc.direction == REQ_TYPE_OUT)
    {
        desc.buffer = (uint8_t *)&s_csplit_out_dma_sentinel;
        desc.length = 0U;
        desc.dma_address = (uintptr_t)&s_csplit_out_dma_sentinel;
        desc.hctsiz &= ~(HSUSBH_HCTSIZ_XferSize_Msk |
                         HSUSBH_HCTSIZ_PktCnt_Msk);
        desc.hctsiz |= (1UL << HSUSBH_HCTSIZ_PktCnt_Pos) &
                       HSUSBH_HCTSIZ_PktCnt_Msk;
    }
    pipe->split_state = DWC2_SPLIT_COMPLETE;
    return dwc2_channel_start(ch, &desc);
}

static uint16_t dwc2_split_next_complete_uf(
    const DWC2_PIPE_T *pipe, uint16_t now_uf)
{
    (void)pipe;
    return (uint16_t)((now_uf + 2U) & DWC2_SPLIT_UF_MASK);
}

static DWC2_SPLIT_ACTION_T *dwc2_split_find_action(const DWC2_PIPE_T *pipe)
{
    uint32_t index;

    for (index = 0U; index < DWC2_MAX_PIPES; index++)
    {
        if (s_split_actions[index].pipe == pipe)
        {
            return &s_split_actions[index];
        }
    }
    return USBNULL;
}

static int dwc2_split_action_before(const DWC2_SPLIT_ACTION_T *left,
                                    const DWC2_SPLIT_ACTION_T *right)
{
    if (left->stage != right->stage)
    {
        return (left->stage == DWC2_SPLIT_ACTION_COMPLETE) ? 1 : 0;
    }
    if (left->due_uf != right->due_uf)
    {
        return (((right->due_uf - left->due_uf) & DWC2_SPLIT_UF_MASK) <
                DWC2_SPLIT_UF_WRAP_WINDOW) ? 1 : 0;
    }
    return (left->sequence < right->sequence) ? 1 : 0;
}

static int dwc2_split_reserve_action(DWC2_PIPE_T *pipe, DWC2_CHANNEL_T *ch)
{
    DWC2_SPLIT_ACTION_T *action;
    uint32_t index;

    if ((pipe == USBNULL) || (ch == USBNULL) ||
        (pipe->tt.metadata_valid == 0U))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    action = dwc2_split_find_action(pipe);
    if (action != USBNULL)
    {
        return (action->owner_generation == ch->owner_generation) ?
               DWC2_OK : DWC2_ERR_NO_RESOURCE;
    }
    for (index = 0U; index < DWC2_MAX_PIPES; index++)
    {
        action = &s_split_actions[index];
        if ((action->pipe != USBNULL) &&
            (action->tt_reservation_valid != 0U) &&
            (action->tt_reservation_key == pipe->tt.reservation_key))
        {
            return DWC2_ERR_NO_RESOURCE;
        }
    }
    for (index = 0U; index < DWC2_MAX_PIPES; index++)
    {
        action = &s_split_actions[index];
        if (action->pipe == USBNULL)
        {
            s_split_sequence++;
            if (s_split_sequence == 0U)
            {
                s_split_sequence = 1U;
            }
            action->pipe = pipe;
            action->tt_reservation_key = pipe->tt.reservation_key;
            action->due_uf = g_dwc2_hcd.current_uframe;
            action->topology_generation = g_dwc2_hcd.topology_generation;
            action->hub_metadata_generation =
                pipe->tt.hub_metadata_generation;
            action->owner_generation = ch->owner_generation;
            action->sequence = s_split_sequence;
            action->root_slot_token = (uint8_t)(action->due_uf &
                                                (DWC2_SPLIT_UF_PER_FRAME - 1U));
            action->root_slot_reserved = 1U;
            action->tt_reservation_valid = 1U;
            action->stage = DWC2_SPLIT_ACTION_START;
            pipe->split_action_generation = action->sequence;
            return DWC2_OK;
        }
    }
    return DWC2_ERR_NO_RESOURCE;
}

static void dwc2_split_release_action(DWC2_PIPE_T *pipe)
{
    DWC2_SPLIT_ACTION_T *action;

    action = dwc2_split_find_action(pipe);
    if (action != USBNULL)
    {
        if ((action->in_flight != 0U) && (pipe->channel != USBNULL) &&
            (pipe->channel->halt_drained == 0U))
        {
            pipe->split_abort_pending = 1U;
            return;
        }
        (void)memset(action, 0, sizeof(*action));
    }
}

static int dwc2_split_due(uint16_t now_uf, uint16_t due_uf)
{
    return (((now_uf - due_uf) & DWC2_SPLIT_UF_MASK) < DWC2_SPLIT_UF_WRAP_WINDOW) ? 1 : 0;
}
/* End of the class-neutral Split transport implementation. */

