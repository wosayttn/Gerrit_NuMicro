/**************************************************************************//**
 * @file     dwc2_hcd.c
 * @brief    DWC2 controller, channel, IRQ and root-hub scaffold.
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/


#include "dwc2_internal.h"
#include "hub.h"
#include <string.h>

#define DWC2_CORE_TIMEOUT_US       (250000U)
#define DWC2_FIFO_TIMEOUT_US       (100000U)
#define DWC2_DEBOUNCE_TICKS        ((uint32_t)HUB_DEBOUNCE_TIME / 10U)
#define DWC2_ENUM_RETRY_TICKS      (100U)
#define DWC2_POLL_CALLBACK_BUDGET  (2U)
#define DWC2_PM_RUNNING            (0U)
#define DWC2_PM_DRAINING           (1U)
#define DWC2_PM_SUSPENDED          (2U)
#define DWC2_PM_RESUMING           (3U)
#define DWC2_PM_DRAIN_TICKS        (10U)
/* get_ticks() has the USB stack's 10-ms tick contract; include one edge margin. */
#define DWC2_PM_SETTLE_TICKS       (2U)
#define DWC2_PM_SIGNAL_TICKS       (4U)
#define DWC2_PM_RECOVERY_TICKS     (2U)
#define DWC2_PM_POLL_LIMIT         (10000000U)
#define DWC2_HPRT_W1C_MASK         (HSUSBH_HPRT_PrtConnDet_Msk | \
                                     HSUSBH_HPRT_PrtEnChng_Msk)
#define DWC2_HCINT_MASK             (HSUSBH_HCINT_XferCompl_Msk | \
                                     HSUSBH_HCINT_ChHltd_Msk | \
                                     HSUSBH_HCINT_AHBErr_Msk | \
                                     HSUSBH_HCINT_STALL_Msk | \
                                     HSUSBH_HCINT_NAK_Msk | \
                                     HSUSBH_HCINT_ACK_Msk | \
                                     HSUSBH_HCINT_NYET_Msk | \
                                     HSUSBH_HCINT_XactErr_Msk | \
                                     HSUSBH_HCINT_BblErr_Msk | \
                                     HSUSBH_HCINT_FrmOvrun_Msk | \
                                     HSUSBH_HCINT_DataTglErr_Msk)
#define DWC2_HCINT_ERROR_MASK       (HSUSBH_HCINT_AHBErr_Msk | \
                                     HSUSBH_HCINT_STALL_Msk | \
                                     HSUSBH_HCINT_XactErr_Msk | \
                                     HSUSBH_HCINT_BblErr_Msk | \
                                     HSUSBH_HCINT_FrmOvrun_Msk | \
                                     HSUSBH_HCINT_DataTglErr_Msk)
#define DWC2_HCINT_TERMINAL_LATCH_MASK \
                                     (HSUSBH_HCINT_XferCompl_Msk | \
                                     HSUSBH_HCINT_NAK_Msk | \
                                     HSUSBH_HCINT_ACK_Msk | \
                                     HSUSBH_HCINT_NYET_Msk | \
                                     DWC2_HCINT_ERROR_MASK)
#define DWC2_PORT_EVENT_MASK        DWC2_HPRT_W1C_MASK
#define DWC2_PID_DATA0              (0U)
#define DWC2_PID_DATA2              (1U)
#define DWC2_PID_DATA1              (2U)
#define DWC2_PID_SETUP              (3U)


static int dwc2_core_soft_reset(DWC2_HCD_T *hcd);
static int dwc2_fifo_calculate(DWC2_HCD_T *hcd, DWC2_FIFO_CFG_T *cfg);
static int dwc2_fifo_init(DWC2_HCD_T *hcd, const DWC2_FIFO_CFG_T *cfg);
static int dwc2_flush_rx_fifo(DWC2_HCD_T *hcd);
static int dwc2_flush_tx_fifo(DWC2_HCD_T *hcd, uint8_t fifo);
static int dwc2_dma_mode_init(DWC2_HCD_T *hcd);
static int dwc2_host_config_init(DWC2_HCD_T *hcd);
static void dwc2_channel_pool_init(DWC2_HCD_T *hcd);
static void dwc2_interrupt_init(DWC2_HCD_T *hcd);
static void dwc2_dump_registers(void);

static void dwc2_channel_program(DWC2_CHANNEL_T *ch,
                                 const DWC2_XFER_DESC_T *desc);
static void dwc2_channel_capture_completion(DWC2_CHANNEL_T *ch,
                                             uint32_t hcint);
static int dwc2_dma_buffer_range(const uint8_t *buffer, uint32_t length,
                                 uintptr_t dma_address,
                                 uint8_t require_in_alignment,
                                 uintptr_t *cache_start,
                                 uint32_t *cache_length);
static int dwc2_dma_cache_clean(const uint8_t *buffer, uint32_t length);
static int dwc2_dma_cache_invalidate(const uint8_t *buffer,
                                     uint32_t length);
static void dwc2_channel_quarantine(DWC2_CHANNEL_T *ch,
                                    uint32_t owner_generation);
static int dwc2_channel_invalidate_terminal_in(DWC2_CHANNEL_T *ch,
                                                uint32_t owner_generation);

static void dwc2_handle_rx_status(DWC2_HCD_T *hcd);
static void dwc2_handle_channel_irq(DWC2_HCD_T *hcd);
static void dwc2_dispatch_channel_result(DWC2_CHANNEL_T *ch,
                                         uint32_t hcint,
                                         uint32_t owner_generation);
static void dwc2_handle_sof_irq(DWC2_HCD_T *hcd);
static void dwc2_handle_port_irq(DWC2_HCD_T *hcd);
static void dwc2_handle_disconnect_irq(DWC2_HCD_T *hcd);
static void dwc2_sof_lease_reconcile_locked(void);
static void dwc2_sof_lease_set_locked(DWC2_PIPE_T *pipe,
                                      uint8_t reason, uint8_t acquire);
static void dwc2_sof_mask_update_locked(void);
static void dwc2_bulk_retry_sof_service(void);
static int dwc2_completion_cancel_udev(UDEV_T *udev, int status);
static int dwc2_prepare_device(UDEV_T *psDevice, USBH_HC_DEVICE_ACTION_E eAction);
static void dwc2_log_port_disable_recovery(uint32_t hprt, uint32_t events);
static void dwc2_rh_set_state(DWC2_HCD_T *hcd, DWC2_RH_STATE_E state);
static void dwc2_rh_mailbox_publish(DWC2_HCD_T *hcd, uint32_t hprt,
                                    uint32_t events, uint8_t disconnect);
static void dwc2_rh_mailbox_snapshot(DWC2_HCD_T *hcd, uint32_t *events,
                                     uint32_t *connect_hprt,
                                     uint32_t *enable_hprt,
                                     uint32_t *disconnect_hprt,
                                     uint8_t *disconnect);
static uint8_t dwc2_rh_port_disable_fault(const DWC2_HCD_T *hcd,
                                          uint32_t hprt, uint32_t events,
                                          uint8_t physical_connected);

#define DWC2_SOF_LEASE_PERIODIC       (1U)
#define DWC2_SOF_LEASE_BULK_RETRY     (2U)
#define DWC2_SOF_LEASE_SPLIT          (4U)
#define DWC2_SOF_LEASE_REASON_MASK    (DWC2_SOF_LEASE_PERIODIC | \
                                       DWC2_SOF_LEASE_BULK_RETRY | \
                                       DWC2_SOF_LEASE_SPLIT)
#define DWC2_HFNUM_MODULO             (0x4000U)
#define DWC2_SOF_EPOCH_HALF_RANGE     (0x80000000UL)


static int dwc2_rh_debounce(DWC2_HCD_T *hcd);
static int dwc2_rh_get_speed(DWC2_HCD_T *hcd);
static int dwc2_rh_device_list_valid(void);
static int dwc2_rh_connect_device(DWC2_HCD_T *hcd);
static void dwc2_rh_disconnect_device(DWC2_HCD_T *hcd);
static void dwc2_hprt_ack_w1c(uint32_t clear_w1c);
static void dwc2_hprt_command(uint32_t set_control,
                              uint32_t clear_control,
                              uint32_t clear_w1c);
static UDEV_T *dwc2_rh_find_device(void);
static int dwc2_pm_context_valid(void);
static int dwc2_pm_port_valid(void);
static int dwc2_pm_interrupt_only(void);
static int dwc2_pm_drained(void);
static int dwc2_pm_wait(uint32_t ticks);
static void dwc2_pm_unfreeze(void);
static void dwc2_pm_disconnected(void);
static int dwc2_prepare_reinit(void);
static int dwc2_reinit_idle_locked(uint8_t u8AllowIso);

DWC2_HCD_T g_dwc2_hcd;
static uint32_t s_u32Dwc2CallbackDepth;

uint32_t dwc2_enter_critical(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

void dwc2_exit_critical(uint32_t primask)
{
    if (primask == 0U)
    {
        __enable_irq();
    }
}


/**
 * @brief Prove absence of per-device hardware, pipe and dispatch ownership.
 * @param[in] psDevice Gated device whose endpoint storage is still alive.
 * @return USBH_OK only when no retained hardware-side identity remains.
 * @details Caller holds the IRQ lock. Split actions are released by pipe_put
 *          only after both forward and reverse channel ownership are quiet.
 */
static int dwc2_device_hardware_idle(const UDEV_T *psDevice)
{
    const DWC2_PIPE_T *psPipe;
    uint32_t u32Scan;

    if ((g_dwc2_hcd.callback_scope_active != 0U) ||
        (g_dwc2_hcd.callback_scope_utr != USBNULL) ||
        (dwc2_device_owns_utr(psDevice,
                            (const UTR_T *)g_dwc2_hcd.faulted_utr) != 0))
    {
        return USBH_ERR_BUSY;
    }
    for (u32Scan = 0U; u32Scan < DWC2_MAX_CHANNELS; u32Scan++)
    {
        if ((dwc2_device_owns_utr(psDevice, g_dwc2_hcd.channel[u32Scan].utr) != 0) ||
            (dwc2_device_owns_pipe(psDevice, g_dwc2_hcd.channel[u32Scan].pipe) != 0))
        {
            return USBH_ERR_BUSY;
        }
    }
    for (u32Scan = 0U; u32Scan < DWC2_MAX_PIPES; u32Scan++)
    {
        if (dwc2_device_owns_pipe(psDevice, &g_dwc2_hcd.pipe_pool[u32Scan]) != 0)
        {
            return USBH_ERR_BUSY;
        }
    }
    psPipe = g_dwc2_hcd.periodic.pipe_list;
    for (u32Scan = 0U; (u32Scan < DWC2_MAX_PIPES) &&
         (psPipe != USBNULL); u32Scan++)
    {
        if ((dwc2_device_owns_pipe(psDevice, psPipe) != 0) ||
            (psPipe->in_use == 0U) || (psPipe->periodic_registered == 0U))
        {
            return USBH_ERR_BUSY;
        }
        psPipe = psPipe->periodic_next;
    }
    return (psPipe == USBNULL) ? USBH_OK : USBH_ERR_BUSY;
}

/**
 * @brief Prove that a deferred request is retired before suppressing/freeing it.
 * @param[in] psUtr Deferred request selected by device/endpoint identity.
 * @return Nonzero only with no channel, pipe, queue, fault or callback owner.
 * @details Pool-bounded scans fail closed; free_pending alone is not retirement.
 */
static int dwc2_utr_is_retired(const UTR_T *psUtr)
{
    const DWC2_PIPE_T *psPipe;
    const UTR_T *psQueued;
    uint32_t u32Pipe;
    uint32_t u32Scan;

    if ((psUtr->bIsTransferDone == 0U) ||
        (psUtr == g_dwc2_hcd.faulted_utr) ||
        (psUtr == g_dwc2_hcd.callback_scope_utr))
    {
        return 0;
    }
    for (u32Scan = 0U; u32Scan < DWC2_MAX_CHANNELS; u32Scan++)
    {
        if (g_dwc2_hcd.channel[u32Scan].utr == psUtr)
        {
            return 0;
        }
    }
    for (u32Pipe = 0U; u32Pipe < DWC2_MAX_PIPES; u32Pipe++)
    {
        psPipe = &g_dwc2_hcd.pipe_pool[u32Pipe];
        if (psPipe->active_utr == psUtr)
        {
            return 0;
        }
        psQueued = psPipe->queue_head;
        for (u32Scan = 0U; (u32Scan < DMA_MEM_UNIT_NUM) &&
             (psQueued != USBNULL); u32Scan++)
        {
            if (psQueued == psUtr)
            {
                return 0;
            }
            psQueued = psQueued->next;
        }
        if (psQueued != USBNULL)
        {
            return 0;
        }
    }
    return 1;
}

/**
 * @brief Validate a pending list before changing links or ownership flags.
 * @param[in] psDevice Gated device being removed or reset.
 * @param[in] psHead List to inspect.
 * @param[in] psOtherHead Other pending list, checked for duplicate membership.
 * @param[in] u8RequireEmpty Reject any matching identity during the postscan.
 * @return USBH_OK for a bounded list containing only safely retired matches.
 * @details Both lists are validated under the same IRQ lock before suppression.
 */
static int dwc2_device_pending_validate(const UDEV_T *psDevice,
                                       const UTR_T *psHead,
                                       const UTR_T *psOtherHead,
                                       uint8_t u8RequireEmpty)
{
    const UTR_T *psUtr;
    const UTR_T *psOther;
    uint32_t u32Scan;
    uint32_t u32Other;

    psUtr = psHead;
    for (u32Scan = 0U; (u32Scan < DMA_MEM_UNIT_NUM) &&
         (psUtr != USBNULL); u32Scan++)
    {
        if (dwc2_device_owns_utr(psDevice, psUtr) != 0)
        {
            if ((u8RequireEmpty != 0U) || (dwc2_utr_is_retired(psUtr) == 0))
            {
                return USBH_ERR_BUSY;
            }
            psOther = psOtherHead;
            for (u32Other = 0U; (u32Other < DMA_MEM_UNIT_NUM) &&
                 (psOther != USBNULL); u32Other++)
            {
                if (psOther == psUtr)
                {
                    return USBH_ERR_BUSY;
                }
                psOther = psOther->next;
            }
            if (psOther != USBNULL)
            {
                return USBH_ERR_BUSY;
            }
        }
        psUtr = psUtr->next;
    }
    return (psUtr == USBNULL) ? USBH_OK : USBH_ERR_BUSY;
}

/**
 * @brief Suppress checked completions and ISO reap owners for one device.
 * @param[in] udev Device whose hardware owners have already drained.
 * @param[in] status Cancellation status for retired requests.
 * @return USBH_OK only after bounded validation and suppression of both lists.
 * @details Matches all endpoint/alternate identities even when UTR udev is NULL.
 *          Deferred free is honored only after proving retirement, never before.
 */
static int dwc2_completion_cancel_udev(UDEV_T *udev, int status)
{
    UTR_T *current;
    UTR_T *previous;
    UTR_T *psNext;
    uint32_t primask;
    uint32_t u32List;
    uint32_t u32Scan;
    int i32Ret;

    primask = dwc2_enter_critical();
    /* A detached tail/count must not hide a retained callback identity. */
    previous = USBNULL;
    current = (UTR_T *)g_dwc2_hcd.completion_head_utr;
    for (u32Scan = 0U; (u32Scan < DMA_MEM_UNIT_NUM) &&
         (current != USBNULL); u32Scan++)
    {
        previous = current;
        current = current->next;
    }
    if ((current != USBNULL) ||
        (previous != g_dwc2_hcd.completion_tail_utr) ||
        (u32Scan != g_dwc2_hcd.completion_count))
    {
        dwc2_exit_critical(primask);
        return USBH_ERR_BUSY;
    }
    i32Ret = dwc2_device_hardware_idle(udev);
    if (i32Ret == USBH_OK)
    {
        i32Ret = dwc2_device_pending_validate(udev,
                    (const UTR_T *)g_dwc2_hcd.completion_head_utr,
                    g_dwc2_hcd.iso_reap_head, 0U);
    }
    if (i32Ret == USBH_OK)
    {
        i32Ret = dwc2_device_pending_validate(udev, g_dwc2_hcd.iso_reap_head,
                    (const UTR_T *)g_dwc2_hcd.completion_head_utr, 0U);
    }
    if (i32Ret != USBH_OK)
    {
        dwc2_exit_critical(primask);
        return i32Ret;
    }
    for (u32List = 0U; u32List < 2U; u32List++)
    {
        previous = USBNULL;
        current = (u32List == 0U) ?
                  (UTR_T *)g_dwc2_hcd.completion_head_utr : g_dwc2_hcd.iso_reap_head;
        for (u32Scan = 0U; (u32Scan < DMA_MEM_UNIT_NUM) &&
             (current != USBNULL); u32Scan++)
        {
            psNext = current->next;
            if (dwc2_device_owns_utr(udev, current) == 0)
            {
                previous = current;
                current = psNext;
                continue;
            }
            if (previous != USBNULL)
            {
                previous->next = psNext;
            }
            else if (u32List == 0U)
            {
                g_dwc2_hcd.completion_head_utr = psNext;
            }
            else
            {
                g_dwc2_hcd.iso_reap_head = psNext;
            }
            if (u32List == 0U)
            {
                if (g_dwc2_hcd.completion_tail_utr == current)
                {
                    g_dwc2_hcd.completion_tail_utr = previous;
                }
                if (g_dwc2_hcd.completion_count != 0U)
                {
                    g_dwc2_hcd.completion_count--;
                }
            }
            current->next = USBNULL;
            current->status = status;
            current->hcd_callback_pending = 0U;
            if (current->hcd_free_pending != 0U)
            {
                current->hcd_free_pending = 0U;
                free_utr(current);
            }
            current = psNext;
        }
    }
    dwc2_exit_critical(primask);
    return USBH_OK;
}

/**
 * @brief Prepare one Core-gated device using the real ISO and non-ISO drains.
 * @param[in] psDevice Device retained by Core until this hook succeeds.
 * @param[in] eAction RESET or REMOVE; neither reopens Core's submit gate.
 * @return Controller-neutral status; BUSY retains every unresolved owner.
 * @details Foreground only, with interrupts unmasked and no callback scope.
 *          PM-frozen REMOVE is permitted; no new hardware transfer is started.
 */
static int dwc2_prepare_device(UDEV_T *psDevice, USBH_HC_DEVICE_ACTION_E eAction)
{
    const DWC2_PIPE_T *psPipe;
    const DWC2_CHANNEL_T *psChannel;
    const IFACE_T *psInterface;
    const UTR_T *psQueued;
    uint32_t u32Primask;
    uint32_t u32Scan;
    uint32_t u32Queued;
    int i32Ret;

    if ((psDevice == USBNULL) || (psDevice->hc_driver != &dwc2_driver) ||
        ((eAction != USBH_HC_DEVICE_RESET) && (eAction != USBH_HC_DEVICE_REMOVE)))
    {
        return USBH_ERR_INVALID_PARAM;
    }
    if ((__get_IPSR() != 0U) || (__get_PRIMASK() != 0U) ||
        (__get_BASEPRI() != 0U) || (s_u32Dwc2CallbackDepth != 0U) ||
        (g_dwc2_hcd.callback_scope_active != 0U) ||
        (g_dwc2_hcd.callback_scope_utr != USBNULL) ||
        (usbh_device_can_submit(psDevice) != 0) ||
        (psDevice->u8HcTransition == USBH_DEVICE_ACTIVE))
    {
        return USBH_ERR_BUSY;
    }
    psInterface = psDevice->iface_list;
    for (u32Scan = 0U; (u32Scan < DMA_MEM_UNIT_NUM) &&
         (psInterface != USBNULL); u32Scan++)
    {
        psInterface = psInterface->next;
    }
    if (psInterface != USBNULL)
    {
        return USBH_ERR_BUSY;
    }
    /* Fault-held requests have no per-caller abandonment proof, including ISO. */
    if (dwc2_device_owns_utr(psDevice,
                           (const UTR_T *)g_dwc2_hcd.faulted_utr) != 0)
    {
        return USBH_ERR_BUSY;
    }
    /* Reject synchronous/fault owners before even the actual ISO policy drains. */
    u32Primask = dwc2_enter_critical();
    for (u32Scan = 0U; u32Scan < DWC2_MAX_PIPES; u32Scan++)
    {
        psPipe = &g_dwc2_hcd.pipe_pool[u32Scan];
        if (dwc2_device_owns_pipe(psDevice, psPipe) == 0)
        {
            continue;
        }
        if ((psPipe->active_utr != USBNULL) &&
            ((psPipe->active_utr->func == USBNULL) ||
             (psPipe->active_utr == g_dwc2_hcd.faulted_utr)))
        {
            dwc2_exit_critical(u32Primask);
            return USBH_ERR_BUSY;
        }
        psQueued = psPipe->queue_head;
        for (u32Queued = 0U; (u32Queued < DMA_MEM_UNIT_NUM) &&
             (psQueued != USBNULL); u32Queued++)
        {
            if ((psQueued->func == USBNULL) ||
                (psQueued == g_dwc2_hcd.faulted_utr))
            {
                dwc2_exit_critical(u32Primask);
                return USBH_ERR_BUSY;
            }
            psQueued = psQueued->next;
        }
        if (psQueued != USBNULL)
        {
            dwc2_exit_critical(u32Primask);
            return USBH_ERR_BUSY;
        }
    }
    for (u32Scan = 0U; u32Scan < DWC2_MAX_CHANNELS; u32Scan++)
    {
        psChannel = &g_dwc2_hcd.channel[u32Scan];
        if (((dwc2_device_owns_utr(psDevice, psChannel->utr) != 0) ||
             (dwc2_device_owns_pipe(psDevice, psChannel->pipe) != 0)) &&
            (psChannel->utr != USBNULL) &&
            ((psChannel->utr->func == USBNULL) ||
             (psChannel->utr == g_dwc2_hcd.faulted_utr)))
        {
            dwc2_exit_critical(u32Primask);
            return USBH_ERR_BUSY;
        }
    }
    dwc2_exit_critical(u32Primask);
    i32Ret = dwc2_iso_disconnect(psDevice);
    if (i32Ret == DWC2_OK)
    {
        i32Ret = dwc2_xfer_prepare_device(psDevice);
    }
    if (i32Ret == DWC2_OK)
    {
        i32Ret = dwc2_completion_cancel_udev(psDevice, USBH_ERR_ABORT);
    }
    if (i32Ret == USBH_OK)
    {
        u32Primask = dwc2_enter_critical();
        i32Ret = dwc2_device_hardware_idle(psDevice);
        if (i32Ret == USBH_OK)
        {
            /* A successful suppression leaves no matching callback/reap link. */
            i32Ret = dwc2_device_pending_validate(psDevice,
                        (const UTR_T *)g_dwc2_hcd.completion_head_utr,
                        g_dwc2_hcd.iso_reap_head, 1U);
        }
        if (i32Ret == USBH_OK)
        {
            i32Ret = dwc2_device_pending_validate(psDevice,
                        g_dwc2_hcd.iso_reap_head,
                        (const UTR_T *)g_dwc2_hcd.completion_head_utr, 1U);
        }
        if ((i32Ret == USBH_OK) &&
            (dwc2_device_owns_utr(psDevice,
                (const UTR_T *)g_dwc2_hcd.completion_tail_utr) != 0))
        {
            i32Ret = USBH_ERR_BUSY;
        }
        dwc2_exit_critical(u32Primask);
    }
    if ((i32Ret == DWC2_ERR_NO_RESOURCE) || (i32Ret == USBH_ERR_BUSY))
    {
        return USBH_ERR_BUSY;
    }
    if (i32Ret == DWC2_ERR_INVALID_PARAM)
    {
        return USBH_ERR_INVALID_PARAM;
    }
    if (i32Ret == DWC2_ERR_NOT_IMPLEMENTED)
    {
        return USBH_ERR_NOT_SUPPORTED;
    }
    if ((i32Ret == DWC2_ERR_HW_CONFIG) || (i32Ret == DWC2_ERR_TOPOLOGY))
    {
        return USBH_ERR_TRANSFER;
    }
    if (i32Ret == DWC2_ERR_DISCONNECTED)
    {
        return USBH_ERR_DISCONNECTED;
    }
    return i32Ret;
}

static void dwc2_log_port_disable_recovery(uint32_t hprt, uint32_t events)
{
    DWC2_CHANNEL_T *channel;
    uint32_t i;

    DWC2_RH_LOG("DWC2 root port recovery: HPRT=0x%08x events=0x%08x "
                "completion=%u\n", hprt, events,
                g_dwc2_hcd.completion_count);
    for (i = 0U; i < DWC2_ACTIVE_CHANNELS; i++)
    {
        channel = &g_dwc2_hcd.channel[i];
        if (channel->state == DWC2_CH_IDLE)
        {
            continue;
        }
        DWC2_RH_LOG("DWC2 root port recovery channel: ch=%u state=%u "
                    "utr=0x%08x irq=0x%08x completion=0x%08x "
                    "actual=%u rem_xfer=%u rem_pkt=%u\n",
                    i, channel->state, (uint32_t)(uintptr_t)channel->utr,
                    channel->irq_status, channel->completion_hcint,
                    channel->completion_actual,
                    channel->completion_remaining_xfer,
                    channel->completion_remaining_packets);
    }
}

static void dwc2_rh_set_state(DWC2_HCD_T *hcd, DWC2_RH_STATE_E state)
{
    if (hcd->rh_state != state)
    {
        DWC2_RH_LOG("DWC2 root state: %u -> %u\n", hcd->rh_state, state);
        hcd->rh_state = state;
    }
}

static void dwc2_rh_mailbox_publish(DWC2_HCD_T *hcd, uint32_t hprt,
                                    uint32_t events, uint8_t disconnect)
{
    uint32_t primask;

    primask = dwc2_enter_critical();
    if ((events & HSUSBH_HPRT_PrtConnDet_Msk) != 0U)
    {
        hcd->port_connect_hprt_snapshot = hprt;
    }
    if ((events & HSUSBH_HPRT_PrtEnChng_Msk) != 0U)
    {
        hcd->port_enable_hprt_snapshot = hprt;
    }
    if (disconnect != 0U)
    {
        hcd->port_disconnect_hprt_snapshot = hprt;
        hcd->port_disconnect_pending = 1U;
    }
    hcd->port_events |= events & DWC2_PORT_EVENT_MASK;
    dwc2_exit_critical(primask);
}

static void dwc2_rh_mailbox_snapshot(DWC2_HCD_T *hcd, uint32_t *events,
                                     uint32_t *connect_hprt,
                                     uint32_t *enable_hprt,
                                     uint32_t *disconnect_hprt,
                                     uint8_t *disconnect)
{
    uint32_t primask;

    primask = dwc2_enter_critical();
    *events = hcd->port_events;
    *connect_hprt = hcd->port_connect_hprt_snapshot;
    *enable_hprt = hcd->port_enable_hprt_snapshot;
    *disconnect_hprt = hcd->port_disconnect_hprt_snapshot;
    *disconnect = hcd->port_disconnect_pending;
    hcd->port_events = 0U;
    hcd->port_disconnect_pending = 0U;
    dwc2_exit_critical(primask);
}

static uint8_t dwc2_rh_port_disable_fault(const DWC2_HCD_T *hcd,
                                          uint32_t hprt, uint32_t events,
                                          uint8_t physical_connected)
{
    if (((hcd->rh_state == DWC2_RH_ENUMERATING) ||
         (hcd->rh_state == DWC2_RH_ACTIVE)) &&
        (physical_connected != 0U) &&
        ((events & HSUSBH_HPRT_PrtEnChng_Msk) != 0U) &&
        ((hprt & HSUSBH_HPRT_PrtEna_Msk) == 0U) &&
        ((hprt & HSUSBH_HPRT_PrtRst_Msk) == 0U) &&
        (hcd->reset_in_progress == 0U))
    {
        return 1U;
    }
    return 0U;
}

/**
 * @brief Query downstream polling permission without changing PM state.
 * @return One only while the controller is running.
 * @details No drain, hardware access, retry or resource reservation is performed.
 */
static int dwc2_can_poll(void)
{
    return (g_dwc2_hcd.suspended == DWC2_PM_RUNNING) ? 1 : 0;
}

/**
 * @brief Query whether a topology transaction is in unmasked foreground.
 * @return One outside ISR, masked caller, and every nested callback dispatch.
 * @details Ordinary non-HID callbacks use the dispatch depth, not the optional
 *          callback-scope UTR lease. Neither source of callback ownership is lost.
 */
int dwc2_topology_context_ready(void)
{
    return ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U) &&
            (__get_BASEPRI() == 0U) && (s_u32Dwc2CallbackDepth == 0U) &&
            (g_dwc2_hcd.callback_scope_active == 0U)) ? 1 : 0;
}

HC_DRV_T dwc2_driver =
{
    .init = dwc2_init,
    .shutdown = dwc2_shutdown,
    .suspend = dwc2_suspend,
    .resume = dwc2_resume,
    .ctrl_xfer = dwc2_ctrl_xfer,
    .bulk_xfer = dwc2_bulk_xfer,
    .int_xfer = dwc2_int_xfer,
    .iso_xfer = dwc2_iso_xfer,
    .quit_xfer = dwc2_quit_xfer,
    .rthub_port_reset = dwc2_rh_port_reset,
    .rthub_polling = dwc2_rh_polling,
    .prepare_reinit = dwc2_prepare_reinit,
    .prepare_device = dwc2_prepare_device,
    .topology_changed = dwc2_topology_changed,
    .can_poll = dwc2_can_poll
};

/**
 * @brief Check ownership without retiring it or invoking callbacks.
 * @param[in] u8AllowIso Allow the existing ISO policy to drain its own owners.
 * @return USBH_OK when the inspected state is admissible, otherwise BUSY.
 * @details Caller holds the IRQ critical section. Non-ISO work is rejected,
 *          not cancelled. Cold initialization never dereferences a NULL base.
 */
static int dwc2_reinit_idle_locked(uint8_t u8AllowIso)
{
    const DWC2_PIPE_T *psPipe;
    const DWC2_CHANNEL_T *psChannel;
    uint32_t u32Index;
    uint8_t u8IsoOwner;

    if ((g_dwc2_hcd.callback_scope_active != 0U) ||
        (g_dwc2_hcd.callback_scope_utr != USBNULL) ||
        (s_u32Dwc2CallbackDepth != 0U) ||
        (g_dwc2_hcd.suspended != DWC2_PM_RUNNING) ||
        (g_dwc2_hcd.reset_in_progress != 0U) ||
        (g_dwc2_hcd.port_enumeration_active != 0U) ||
        (g_dwc2_hcd.port_enumeration_retry_pending != 0U) ||
        (g_dwc2_hcd.port_debounce_active != 0U) ||
        (g_dwc2_hcd.port_disconnect_pending != 0U) ||
        (g_dwc2_hcd.port_events != 0U) ||
        (g_dwc2_hcd.port_faulted != 0U) ||
        (g_dwc2_hcd.transfer_faulted != 0U) ||
        (g_dwc2_hcd.faulted_utr != USBNULL) ||
        (g_dwc2_hcd.sof_kick_pending != 0U) ||
        (g_dwc2_hcd.completion_head_utr != USBNULL) ||
        (g_dwc2_hcd.completion_tail_utr != USBNULL) ||
        (g_dwc2_hcd.completion_count != 0U) ||
        ((g_dwc2_hcd.rh_state != DWC2_RH_DISCONNECTED) &&
         (g_dwc2_hcd.rh_state != DWC2_RH_ACTIVE)) ||
        (dwc2_split_is_idle() == 0))
    {
        return USBH_ERR_BUSY;
    }

    for (u32Index = 0U; u32Index < DWC2_MAX_CHANNELS; u32Index++)
    {
        psChannel = &g_dwc2_hcd.channel[u32Index];
        u8IsoOwner = ((u8AllowIso != 0U) &&
                     (psChannel->pipe != USBNULL) &&
                     (psChannel->pipe->in_use != 0U) &&
                     (psChannel->pipe->ep_type == EP_ATTR_TT_ISO)) ? 1U : 0U;
        if ((u8IsoOwner == 0U) &&
            ((psChannel->state != DWC2_CH_IDLE) ||
             (psChannel->pipe != USBNULL) || (psChannel->utr != USBNULL) ||
             (psChannel->buffer != USBNULL) ||
             (psChannel->owner_generation != 0U) ||
             (psChannel->halt_generation != 0U) ||
             (psChannel->terminal_claimed != 0U) ||
             (psChannel->completion_valid != 0U)))
        {
            return USBH_ERR_BUSY;
        }

        /* A stray enabled channel must not outlive the allocation reset. */
        if ((u8IsoOwner == 0U) && (_dwc0 != USBNULL) &&
            (g_dwc2_hcd.dma_enabled != 0U) &&
            (u32Index < DWC2_ACTIVE_CHANNELS) &&
            ((_dwc0->CH[u32Index].HCCHAR & HSUSBH_HCCHAR_ChEna_Msk) != 0U))
        {
            return USBH_ERR_BUSY;
        }
    }

    for (u32Index = 0U; u32Index < DWC2_MAX_PIPES; u32Index++)
    {
        psPipe = &g_dwc2_hcd.pipe_pool[u32Index];
        if ((u8AllowIso != 0U) && (psPipe->in_use != 0U) &&
            (psPipe->ep_type == EP_ATTR_TT_ISO))
        {
            continue;
        }

        /* Retired Control pipes may retain descriptor pointers, but no work. */
        if ((psPipe->in_use != 0U) || (psPipe->channel != USBNULL) ||
            (psPipe->active_utr != USBNULL) ||
            (psPipe->queue_head != USBNULL) || (psPipe->queue_tail != USBNULL) ||
            (psPipe->retry_pending != 0U) || (psPipe->retry_wait_sof != 0U) ||
            (psPipe->ping_pending != 0U) || (psPipe->deadline_active != 0U) ||
            (psPipe->timeout_pending != 0U) ||
            (psPipe->periodic_registered != 0U) ||
            (psPipe->periodic_reserved != 0U) ||
            (psPipe->periodic_dispatch_refs != 0U) ||
            (psPipe->periodic_unregister_pending != 0U) ||
            (psPipe->periodic_pipe_put_pending != 0U) ||
            (psPipe->sof_lease_reasons != 0U) ||
            (psPipe->split_state != DWC2_SPLIT_NONE) ||
            (psPipe->split_abort_pending != 0U))
        {
            return USBH_ERR_BUSY;
        }
    }

    if ((u8AllowIso == 0U) &&
        ((g_dwc2_hcd.iso_reap_head != USBNULL) ||
         (g_dwc2_hcd.periodic.pipe_list != USBNULL) ||
         (g_dwc2_hcd.sof_lease_count != 0U)))
    {
        return USBH_ERR_BUSY;
    }

    return USBH_OK;
}

/**
 * @brief Preserve the ISO reset barrier behind the common driver interface.
 * @return Common USB status; BUSY preserves ownership instead of resetting it.
 * @details Single foreground caller only. Live non-ISO work and queued
 *          completions are conservatively rejected, not drained in batch A1.
 *          IRQs remain enabled during the existing bounded ISO halt path.
 */
static int dwc2_prepare_reinit(void)
{
    uint32_t u32Primask;
    int i32Ret;

    if ((__get_IPSR() != 0U) || (__get_PRIMASK() != 0U) ||
        (__get_BASEPRI() != 0U))
    {
        return USBH_ERR_BUSY;
    }

    u32Primask = dwc2_enter_critical();
    i32Ret = dwc2_reinit_idle_locked((_dwc0 != USBNULL) ? 1U : 0U);
    dwc2_exit_critical(u32Primask);
    if (i32Ret != USBH_OK)
    {
        return i32Ret;
    }

    i32Ret = dwc2_iso_reset();
    switch (i32Ret)
    {
        case DWC2_OK:
            break;
        case DWC2_ERR_NO_RESOURCE:
            return USBH_ERR_BUSY;
        case DWC2_ERR_INVALID_PARAM:
            return USBH_ERR_INVALID_PARAM;
        case DWC2_ERR_NOT_IMPLEMENTED:
            return USBH_ERR_NOT_SUPPORTED;
        case DWC2_ERR_DISCONNECTED:
            return USBH_ERR_DISCONNECTED;
        case USBH_ERR_TIMEOUT:
            return USBH_ERR_TIMEOUT;
        default:
            return USBH_ERR_TRANSFER;
    }

    /* Success must not hide deferred references left by a partial ISO drain. */
    u32Primask = dwc2_enter_critical();
    i32Ret = dwc2_reinit_idle_locked(0U);
    dwc2_exit_critical(u32Primask);
    return i32Ret;
}

int dwc2_init(void)
{
    DWC2_FIFO_CFG_T fifo_cfg;
    int ret;

    if (_dwc0 == USBNULL)
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    ret = dwc2_iso_reset();
    if (ret != DWC2_OK)
    {
        return ret;
    }

    (void)memset(&g_dwc2_hcd, 0, sizeof(g_dwc2_hcd));
    g_dwc2_hcd.topology_generation = 1U;
    g_dwc2_hcd.sof_lease_generation = 1U;

    ret = dwc2_core_soft_reset(&g_dwc2_hcd);
    if (ret != DWC2_OK)
    {
        USB_error("DWC2 core soft reset failed.[%d]\n", ret);
        return ret;
    }

    ret = dwc2_fifo_calculate(&g_dwc2_hcd, &fifo_cfg);
    if (ret != DWC2_OK)
    {
        USB_error("DWC2 FIFO calculation failed.[%d]\n", ret);
        return ret;
    }

    ret = dwc2_fifo_init(&g_dwc2_hcd, &fifo_cfg);
    if (ret != DWC2_OK)
    {
        USB_error("DWC2 FIFO initialization failed.[%d]\n", ret);
        return ret;
    }

    ret = dwc2_dma_mode_init(&g_dwc2_hcd);
    if (ret != DWC2_OK)
    {
        USB_error("DWC2 DMA mode initialization failed.[%d]\n", ret);
        return ret;
    }

    ret = dwc2_host_config_init(&g_dwc2_hcd);
    if (ret != DWC2_OK)
    {
        USB_error("DWC2 host configuration initialization failed.[%d]\n", ret);
        return ret;
    }
    dwc2_channel_pool_init(&g_dwc2_hcd);
    dwc2_sched_init(&g_dwc2_hcd.periodic);
    g_dwc2_hcd.sof_last_uf = dwc2_periodic_now_uf();
    g_dwc2_hcd.sof_epoch_valid = 1U;
    dwc2_interrupt_init(&g_dwc2_hcd);
    dwc2_hprt_command(HSUSBH_HPRT_PrtPwr_Msk, 0U,
                      _dwc0->HPRT & DWC2_PORT_EVENT_MASK);
    DWC2_RH_LOG("DWC2 root hub init: GINTMSK=0x%x HPRT=0x%x\n",
                _dwc0->GINTMSK, _dwc0->HPRT);
    dwc2_dump_registers();

    return DWC2_OK;
}

void dwc2_shutdown(void)
{
    dwc2_cancel_all(USBH_ERR_ABORT);
    dwc2_sched_deinit(&g_dwc2_hcd.periodic);
    dwc2_sof_lease_reset();
}

/**
 * @brief Suspend an enabled DWC port while preserving Interrupt requests.
 * @return None; a refused or failed transition is reported in foreground.
 * @details Foreground only, outside callbacks and critical sections. Stop new
 *          dispatch first, let bounded Interrupt transactions (including CSPLIT)
 *          retire, then suspend SOF generation. Never cancel or replay payloads.
 *          Active Control/Bulk/ISO work is refused, not silently discarded.
 */
void dwc2_suspend(void)
{
    uint32_t primask;
    uint32_t start;
    uint32_t remaining;
    int drained;

    if (dwc2_pm_context_valid() == 0)
    {
        return;
    }
    primask = dwc2_enter_critical();
    if (g_dwc2_hcd.suspended != DWC2_PM_RUNNING)
    {
        dwc2_exit_critical(primask);
        return;
    }
    if ((dwc2_pm_port_valid() == 0) || (dwc2_pm_interrupt_only() == 0))
    {
        dwc2_exit_critical(primask);
        USB_error("DWC2 suspend refused: port or non-Interrupt transfer busy.\n");
        return;
    }
    g_dwc2_hcd.suspended = DWC2_PM_DRAINING;
    /* Unlike generic sched_suspend(), do not invalidate ISO/profile metadata. */
    g_dwc2_hcd.periodic.suspended = 1U;
    dwc2_exit_critical(primask);

    start = get_ticks();
    remaining = DWC2_PM_POLL_LIMIT;
    drained = 0;
    while (remaining != 0U)
    {
        remaining--;
        primask = dwc2_enter_critical();
        drained = dwc2_pm_drained();
        dwc2_exit_critical(primask);
        if ((drained != 0) || (dwc2_pm_port_valid() == 0) ||
            ((get_ticks() - start) >= DWC2_PM_DRAIN_TICKS))
        {
            break;
        }
    }
    primask = dwc2_enter_critical();
    if ((drained == 0) || (dwc2_pm_port_valid() == 0))
    {
        /* Bus was never suspended. Preserve any still-active split/deadline. */
        g_dwc2_hcd.periodic.suspended = 0U;
        g_dwc2_hcd.suspended = DWC2_PM_RUNNING;
        dwc2_periodic_sof_update();
        dwc2_exit_critical(primask);
        USB_error("DWC2 suspend refused: Interrupt drain did not complete.\n");
        return;
    }
    g_dwc2_hcd.suspended = DWC2_PM_SUSPENDED;
    dwc2_sof_mask_update_locked();
    /* HPRT includes W1C status and write-one-to-disable PrtEna: use the helper. */
    dwc2_hprt_command(HSUSBH_HPRT_PrtSusp_Msk, 0U, 0U);
    dwc2_exit_critical(primask);

    /* Leave PHY/AHB clocks on: this is USB L2 bus suspend, not power-down. */
    if ((dwc2_pm_wait(DWC2_PM_SETTLE_TICKS) != DWC2_OK) ||
        ((_dwc0->HPRT & HSUSBH_HPRT_PrtSusp_Msk) == 0U))
    {
        /* Keep requests frozen; resume() can safely finish recovery. */
        USB_error("DWC2 suspend incomplete; call resume before new transfers.\n");
    }
}

/**
 * @brief Drive USB resume and restart preserved Interrupt schedules.
 * @return None; failed recovery leaves request admission frozen.
 * @details Foreground only. Hold resume for at least 20 ms, then allow at least
 *          10 ms recovery. No reset, re-enumeration or bandwidth reallocation.
 */
void dwc2_resume(void)
{
    uint32_t primask;
    int ret;

    if (dwc2_pm_context_valid() == 0)
    {
        return;
    }
    primask = dwc2_enter_critical();
    if (g_dwc2_hcd.suspended != DWC2_PM_SUSPENDED)
    {
        dwc2_exit_critical(primask);
        return;
    }
    if (dwc2_pm_port_valid() == 0)
    {
        /* Pending events do not prove that the port left Suspend. Keep the
         * gate closed until resume succeeds or root-hub teardown retires it. */
        dwc2_hprt_command(0U, HSUSBH_HPRT_PrtRes_Msk, 0U);
        dwc2_exit_critical(primask);
        return;
    }
    g_dwc2_hcd.suspended = DWC2_PM_RESUMING;
    _dwc0->PCGCCTL &= ~HSUSBH_PCGCCTL_StopPclk_Msk;
    dwc2_hprt_command(HSUSBH_HPRT_PrtRes_Msk,
                      HSUSBH_HPRT_PrtSusp_Msk, 0U);
    dwc2_exit_critical(primask);

    ret = dwc2_pm_wait(DWC2_PM_SIGNAL_TICKS);
    primask = dwc2_enter_critical();
    /* Always release resume signaling, including timeout/disconnect paths. */
    dwc2_hprt_command(0U, HSUSBH_HPRT_PrtRes_Msk, 0U);
    dwc2_exit_critical(primask);
    if (ret == DWC2_OK)
    {
        ret = dwc2_pm_wait(DWC2_PM_RECOVERY_TICKS);
    }
    primask = dwc2_enter_critical();
    if ((ret == DWC2_OK) && (dwc2_pm_port_valid() != 0) &&
        ((_dwc0->HPRT & (HSUSBH_HPRT_PrtSusp_Msk |
                          HSUSBH_HPRT_PrtRes_Msk)) == 0U))
    {
        dwc2_pm_unfreeze();
    }
    else
    {
        g_dwc2_hcd.suspended = DWC2_PM_SUSPENDED;
        dwc2_exit_critical(primask);
        USB_error("DWC2 resume incomplete; requests remain suspended.\n");
        return;
    }
    dwc2_exit_critical(primask);
}

/**
 * @brief Validate the execution context of a blocking PM request.
 * @return One for initialized, unmasked foreground outside USB callbacks.
 * @details The USB timer must keep running. The finite polling watchdog also
 *          handles a stopped timer without programming a replacement timebase.
 */
static int dwc2_pm_context_valid(void)
{
    return ((_dwc0 != USBNULL) && (g_dwc2_hcd.dma_enabled != 0U) &&
            (g_dwc2_hcd.hfir_configured != 0U) && (__get_IPSR() == 0U) &&
            (__get_PRIMASK() == 0U) && (__get_BASEPRI() == 0U) &&
            (g_dwc2_hcd.callback_scope_active == 0U)) ? 1 : 0;
}

/**
 * @brief Check for the same enabled, unfaulted root connection during PM.
 * @return One if the connection can continue; zero on pending port changes.
 * @details Preserve port-event evidence for normal root-hub recovery.
 */
static int dwc2_pm_port_valid(void)
{
    uint32_t hprt;

    hprt = _dwc0->HPRT;
    return ((g_dwc2_hcd.rh_state == DWC2_RH_ACTIVE) &&
            (g_dwc2_hcd.reset_in_progress == 0U) &&
            (g_dwc2_hcd.port_enumeration_active == 0U) &&
            (g_dwc2_hcd.port_faulted == 0U) &&
            (g_dwc2_hcd.transfer_faulted == 0U) &&
            (g_dwc2_hcd.port_disconnect_pending == 0U) &&
            (g_dwc2_hcd.port_events == 0U) &&
            ((_dwc0->GINTSTS & HSUSBH_GINTSTS_DisconnInt_Msk) == 0U) &&
            ((hprt & (HSUSBH_HPRT_PrtConnSts_Msk | HSUSBH_HPRT_PrtEna_Msk |
                       HSUSBH_HPRT_PrtRst_Msk | DWC2_PORT_EVENT_MASK)) ==
             (HSUSBH_HPRT_PrtConnSts_Msk | HSUSBH_HPRT_PrtEna_Msk))) ? 1 : 0;
}

/**
 * @brief Reject PM while a non-Interrupt request owns transport resources.
 * @return One if only Interrupt work can need draining.
 * @details Idle EP0/Bulk pipes are allowed; active ISO is never stopped here.
 */
static int dwc2_pm_interrupt_only(void)
{
    DWC2_PIPE_T *pipe;
    uint32_t index;

    for (index = 0U; index < DWC2_MAX_PIPES; index++)
    {
        pipe = &g_dwc2_hcd.pipe_pool[index];
        if ((pipe->in_use != 0U) && (pipe->ep_type != EP_ATTR_TT_INT) &&
            ((pipe->active_utr != USBNULL) || (pipe->queue_head != USBNULL) ||
             (pipe->channel != USBNULL) || (pipe->periodic_registered != 0U) ||
             (pipe->retry_pending != 0U)))
        {
            return 0;
        }
    }
    return 1;
}

/**
 * @brief Confirm hardware and TT retirement without releasing queued requests.
 * @return One only after every active channel and split action has retired.
 * @details IRQs are masked by the caller. Completed callbacks remain queued.
 */
static int dwc2_pm_drained(void)
{
    uint32_t index;
    DWC2_PIPE_T *pipe;

    for (index = 0U; index < DWC2_MAX_PIPES; index++)
    {
        pipe = &g_dwc2_hcd.pipe_pool[index];
        if ((pipe->active_utr != USBNULL) || (pipe->channel != USBNULL) ||
            (pipe->split_state != DWC2_SPLIT_NONE))
        {
            return 0;
        }
    }
    for (index = 0U; index < DWC2_ACTIVE_CHANNELS; index++)
    {
        if ((g_dwc2_hcd.channel[index].state != DWC2_CH_IDLE) ||
            ((_dwc0->CH[index].HCCHAR & HSUSBH_HCCHAR_ChEna_Msk) != 0U))
        {
            return 0;
        }
    }
    return dwc2_split_is_idle();
}

/**
 * @brief Wait a bounded number of USB ticks while retaining port-change IRQs.
 * @param[in] ticks Number of 10-ms ticks, including minimum-delay edge margin.
 * @return DWC2_OK, disconnected, or USBH_ERR_TIMEOUT on a stopped tick source.
 * @details Unsigned elapsed subtraction handles tick wrap. No callbacks run.
 */
static int dwc2_pm_wait(uint32_t ticks)
{
    uint32_t start;
    uint32_t remaining;

    start = get_ticks();
    remaining = DWC2_PM_POLL_LIMIT;
    while (remaining != 0U)
    {
        remaining--;
        if (dwc2_pm_port_valid() == 0)
        {
            return DWC2_ERR_DISCONNECTED;
        }
        if ((get_ticks() - start) >= ticks)
        {
            return DWC2_OK;
        }
    }
    return USBH_ERR_TIMEOUT;
}

/**
 * @brief Reopen Interrupt dispatch after recovery or a disconnected bus.
 * @return None.
 * @details Called with IRQs masked; keep reservations, queues, PID and topology.
 */
static void dwc2_pm_unfreeze(void)
{
    dwc2_periodic_resume_interrupts();
    g_dwc2_hcd.suspended = DWC2_PM_RUNNING;
    dwc2_periodic_sof_update();
}

/**
 * @brief End a PM transaction after successful destructive device teardown.
 * @return None.
 * @details Root-hub cleanup has retired old requests. Unlike normal resume this
 *          permits fresh enumeration without requiring the old HFIR to be valid.
 */
static void dwc2_pm_disconnected(void)
{
    uint32_t primask;

    primask = dwc2_enter_critical();
    dwc2_hprt_command(0U, HSUSBH_HPRT_PrtRes_Msk |
                      HSUSBH_HPRT_PrtSusp_Msk, 0U);
    g_dwc2_hcd.suspended = DWC2_PM_RUNNING;
    g_dwc2_hcd.periodic.suspended = 0U;
    dwc2_sof_lease_reset();
    dwc2_exit_critical(primask);
}

int dwc2_ctrl_xfer(UTR_T *utr)
{
    if ((utr == USBNULL) || (utr->udev == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if (usbh_device_can_submit(utr->udev) == 0)
    {
        return USBH_ERR_BUSY;
    }
    if (g_dwc2_hcd.suspended != DWC2_PM_RUNNING)
    {
        return DWC2_ERR_NO_RESOURCE;
    }
    return dwc2_ctrl_submit(utr);
}

int dwc2_bulk_xfer(UTR_T *utr)
{
    if ((utr == USBNULL) || (utr->udev == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if (usbh_device_can_submit(utr->udev) == 0)
    {
        return USBH_ERR_BUSY;
    }
    if (g_dwc2_hcd.suspended != DWC2_PM_RUNNING)
    {
        return DWC2_ERR_NO_RESOURCE;
    }
    return dwc2_bulk_submit(utr);
}

int dwc2_int_xfer(UTR_T *utr)
{
    if ((utr == USBNULL) || (utr->udev == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if (usbh_device_can_submit(utr->udev) == 0)
    {
        return USBH_ERR_BUSY;
    }
    if (g_dwc2_hcd.suspended != DWC2_PM_RUNNING)
    {
        return DWC2_ERR_NO_RESOURCE;
    }
    return dwc2_intr_submit(utr);
}

int dwc2_iso_xfer(UTR_T *utr)
{
    if ((utr == USBNULL) || (utr->udev == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if (usbh_device_can_submit(utr->udev) == 0)
    {
        return USBH_ERR_BUSY;
    }
    if (g_dwc2_hcd.suspended != DWC2_PM_RUNNING)
    {
        return DWC2_ERR_NO_RESOURCE;
    }
    return dwc2_iso_submit(utr);
}

int dwc2_quit_xfer(UTR_T *utr, EP_INFO_T *ep)
{
    return dwc2_xfer_cancel(utr, ep);
}

DWC2_CHANNEL_T *dwc2_channel_alloc(DWC2_PIPE_T *pipe, UTR_T *utr)
{
    uint32_t i;
    uint32_t channel_limit;
    uint32_t primask;
    uint32_t pending;
    DWC2_CHANNEL_T *ch;

    if ((pipe == USBNULL) || (utr == USBNULL))
    {
        return USBNULL;
    }

    primask = dwc2_enter_critical();
    if ((pipe->channel != USBNULL) ||
        ((pipe->active_utr != USBNULL) && (pipe->active_utr != utr)))
    {
        dwc2_exit_critical(primask);
        return USBNULL;
    }
    channel_limit = (pipe->periodic_registered != 0U) ?
                    DWC2_PERIODIC_CHANNEL_LIMIT : DWC2_ACTIVE_CHANNELS;
    for (i = 0U; i < channel_limit; i++)
    {
        ch = &g_dwc2_hcd.channel[i];
        if (ch->state == DWC2_CH_IDLE)
        {
            /* A released channel is reusable only after its W1C status is quiet. */
            _dwc0->CH[i].HCINTMSK = 0U;
            _dwc0->HAINTMSK &= ~(1UL << i);
            pending = _dwc0->CH[i].HCINT & DWC2_HCINT_MASK;
            _dwc0->CH[i].HCINT = pending;
            __DMB();
            if ((_dwc0->CH[i].HCINT & DWC2_HCINT_MASK) != 0U)
            {
                ch->stale_irq_count++;
                continue;
            }
            g_dwc2_hcd.channel_owner_generation++;
            if (g_dwc2_hcd.channel_owner_generation == 0U)
            {
                g_dwc2_hcd.channel_owner_generation = 1U;
            }
            ch->pipe = pipe;
            ch->utr = utr;
            ch->buffer = USBNULL;
            ch->requested = 0U;
            ch->transferred = 0U;
            ch->submitted_packets = 0U;
            ch->irq_status = 0U;
            ch->completion_hcint = 0U;
            ch->completion_remaining_xfer = 0U;
            ch->completion_remaining_packets = 0U;
            ch->completion_actual = 0U;
            ch->completion_valid = 0U;
            ch->completion_accounted = 0U;
            ch->channel_num = (uint8_t)i;
            ch->pid = DWC2_PID_DATA0;
            ch->direction = REQ_TYPE_OUT;
            ch->halt_reason = (uint8_t)DWC2_HALT_CANCEL;
            ch->terminal_claimed = 0U;
            ch->halt_drained = 0U;
            ch->owner_generation = g_dwc2_hcd.channel_owner_generation;
            ch->halt_generation = 0U;
            ch->terminal_generation = 0U;
            ch->terminal_cache_generation = 0U;
            ch->terminal_cache_invalidated = 0U;
            ch->halt_hcint = 0U;
            ch->state = DWC2_CH_STARTING;
            pipe->channel = ch;
            dwc2_exit_critical(primask);
            return ch;
        }
    }
    dwc2_exit_critical(primask);
    return (DWC2_CHANNEL_T *)0;
}

/**
 * @brief Validate Buffer DMA buffer ownership and alignment requirements.
 * @param[in] buffer CPU address of the DMA payload buffer.
 * @param[in] length Number of payload bytes.
 * @param[in] dma_address DMA address programmed into HCDMA.
 * @param[in] direction USB transfer direction.
 * @return DWC2_OK for a valid buffer, otherwise DWC2_ERR_INVALID_PARAM.
 * @details A nonzero cached IN buffer must exclusively occupy whole cache
 *          lines because terminal invalidate discards the enclosing lines.
 */
int dwc2_dma_buffer_validate(const uint8_t *buffer, uint32_t length,
                             uintptr_t dma_address, uint8_t direction)
{
    return dwc2_dma_buffer_range(buffer, length, dma_address,
                                 (direction == REQ_TYPE_IN) ? 1U : 0U,
                                 USBNULL, USBNULL);
}

int dwc2_channel_start(DWC2_CHANNEL_T *ch,
                       const DWC2_XFER_DESC_T *desc)
{
    uint32_t hcchar;
    uint32_t channel_bit;
    uint32_t dma_length;
    uint32_t frame_number;
    uint32_t owner_generation;
    uint32_t primask;
    int route_status;

    if ((ch == USBNULL) || (desc == USBNULL) ||
        (ch->channel_num >= DWC2_ACTIVE_CHANNELS))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    dma_length = (desc->dma_length != 0U) ? desc->dma_length : desc->length;
    if (dwc2_dma_buffer_validate(desc->buffer, dma_length,
                                 desc->dma_address,
                                 desc->direction) != DWC2_OK)
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    route_status = dwc2_pipe_admit_direct(ch->pipe);
    if (route_status != DWC2_OK)
    {
        return route_status;
    }

    primask = dwc2_enter_critical();
    owner_generation = ch->owner_generation;
    if ((ch->pipe == USBNULL) ||
        (usbh_device_can_submit(ch->pipe->udev) == 0))
    {
        dwc2_exit_critical(primask);
        return USBH_ERR_BUSY;
    }
    if ((owner_generation == 0U) ||
        ((ch->state != DWC2_CH_STARTING) &&
         ((ch->state != DWC2_CH_ACTIVE) ||
          (ch->terminal_claimed == 0U) ||
          (ch->terminal_generation != owner_generation))) ||
        (ch->pipe == USBNULL) ||
        (ch->utr == USBNULL) || (ch->pipe->channel != ch))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }

    ch->buffer = desc->buffer;
    ch->requested = desc->length;
    ch->transferred = 0U;
    ch->submitted_packets = (uint16_t)((desc->hctsiz &
                                       HSUSBH_HCTSIZ_PktCnt_Msk) >>
                                      HSUSBH_HCTSIZ_PktCnt_Pos);
    ch->completion_hcint = 0U;
    ch->completion_remaining_xfer = 0U;
    ch->completion_remaining_packets = 0U;
    ch->completion_actual = 0U;
    ch->completion_valid = 0U;
    ch->completion_accounted = 0U;
    ch->pid = desc->pid;
    ch->direction = desc->direction;
    ch->terminal_claimed = 0U;
    ch->halt_drained = 0U;
    ch->terminal_generation = 0U;
    ch->terminal_cache_generation = 0U;
    ch->terminal_cache_invalidated = 0U;
    dwc2_exit_critical(primask);

    if (desc->direction == REQ_TYPE_IN)
    {
        /* Discard stale CPU lines before the device becomes the buffer owner. */
        route_status = dwc2_dma_cache_clean(desc->buffer, dma_length);
        if (route_status == DWC2_OK)
        {
            route_status = dwc2_dma_cache_invalidate(desc->buffer,
                                                      dma_length);
        }
    }
    else
    {
        route_status = dwc2_dma_cache_clean(desc->buffer, dma_length);
    }
    if (route_status != DWC2_OK)
    {
        dwc2_channel_quarantine(ch, owner_generation);
        return route_status;
    }

    channel_bit = 1UL << ch->channel_num;
    _dwc0->CH[ch->channel_num].HCINT = DWC2_HCINT_MASK;
    _dwc0->CH[ch->channel_num].HCINTMSK = DWC2_HCINT_MASK;
    dwc2_channel_program(ch, desc);

    primask = dwc2_enter_critical();
    if ((ch->owner_generation != owner_generation) ||
        ((ch->state != DWC2_CH_STARTING) && (ch->state != DWC2_CH_ACTIVE)) ||
        (ch->terminal_claimed != 0U) ||
        (ch->pipe == USBNULL) || (ch->pipe->channel != ch))
    {
        _dwc0->CH[ch->channel_num].HCINTMSK = 0U;
        _dwc0->HAINTMSK &= ~channel_bit;
        _dwc0->CH[ch->channel_num].HCINT = DWC2_HCINT_MASK;
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    /* Final gate check and ChEna commit share one IRQ-atomic window. */
    if (usbh_device_can_submit(ch->pipe->udev) == 0)
    {
        _dwc0->CH[ch->channel_num].HCINTMSK = 0U;
        _dwc0->HAINTMSK &= ~channel_bit;
        dwc2_exit_critical(primask);
        return USBH_ERR_BUSY;
    }
    /* Read-only generation/TT recheck shares the final ownership/ChEna gate.
     * Never refresh a route after publishing channel or Split action ownership. */
    route_status = dwc2_pipe_admit_direct(ch->pipe);
    if (route_status != DWC2_OK)
    {
        _dwc0->CH[ch->channel_num].HCINTMSK = 0U;
        _dwc0->HAINTMSK &= ~channel_bit;
        dwc2_exit_critical(primask);
        return route_status;
    }
    _dwc0->HAINTMSK |= channel_bit;
    __DMB();
    if ((ch->pipe->ep_type == EP_ATTR_TT_ISO) &&
        (dwc2_periodic_iso_arm_ready_locked(ch->pipe,
                                           desc->iso_arm_epoch) == 0))
    {
        _dwc0->CH[ch->channel_num].HCINTMSK = 0U;
        _dwc0->HAINTMSK &= ~channel_bit;
        dwc2_exit_critical(primask);
        return USBH_ERR_SCH_OVERRUN;
    }
    hcchar = desc->hcchar;
    if ((ch->pipe->ep_type == EP_ATTR_TT_INT) ||
        (ch->pipe->ep_type == EP_ATTR_TT_ISO))
    {
        frame_number = _dwc0->HFNUM & HSUSBH_HFNUM_FrNum_Msk;
        if ((frame_number & 1U) == 0U)
        {
            hcchar |= HSUSBH_HCCHAR_OddFrm_Msk;
        }
        else
        {
            hcchar &= ~HSUSBH_HCCHAR_OddFrm_Msk;
        }
    }
    hcchar |= HSUSBH_HCCHAR_ChEna_Msk;
    _dwc0->CH[ch->channel_num].HCCHAR = hcchar;
    ch->state = DWC2_CH_ACTIVE;
    if (ch->pipe->ep_type == EP_ATTR_TT_ISO)
    {
        dwc2_iso_diag_start_locked(ch, hcchar, desc->hctsiz);
    }
    dwc2_exit_critical(primask);
    return DWC2_OK;
}

int dwc2_channel_halt(DWC2_CHANNEL_T *ch, DWC2_HALT_REASON_E reason)
{
    uint32_t hcint;
    uint32_t timeout;
    uint32_t channel_bit;
    uint32_t owner_generation;
    uint32_t primask;
    uint8_t was_starting;
    uint8_t was_halting;
    int cache_status;

    if ((ch == USBNULL) || (ch->channel_num >= DWC2_ACTIVE_CHANNELS))
    {
        return DWC2_ERR_INVALID_PARAM;
    }

    owner_generation = ch->owner_generation;
    channel_bit = 1UL << ch->channel_num;
    primask = dwc2_enter_critical();
    /* A foreground ISO cancel may have been preempted by its terminal IRQ. */
    if ((owner_generation != 0U) && (ch->owner_generation == owner_generation) &&
        (ch->pipe != USBNULL) && (ch->pipe->ep_type == EP_ATTR_TT_ISO) &&
        (ch->terminal_claimed != 0U) &&
        (ch->terminal_generation == owner_generation) &&
        (ch->completion_valid != 0U) && (ch->halt_drained != 0U))
    {
        dwc2_exit_critical(primask);
        return DWC2_OK;
    }
    if ((owner_generation == 0U) ||
        (ch->owner_generation != owner_generation) ||
        (ch->pipe == USBNULL) || (ch->utr == USBNULL) ||
        ((ch->state != DWC2_CH_STARTING) && (ch->state != DWC2_CH_ACTIVE) &&
         (ch->state != DWC2_CH_HALTING)) ||
        ((ch->state != DWC2_CH_HALTING) && (ch->terminal_claimed != 0U)) ||
        ((ch->state == DWC2_CH_HALTING) &&
         (ch->halt_generation != owner_generation)))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_INVALID_PARAM;
    }
    was_starting = (ch->state == DWC2_CH_STARTING) ? 1U : 0U;
    was_halting = (ch->state == DWC2_CH_HALTING) ? 1U : 0U;
    if ((was_halting != 0U) && (ch->terminal_claimed != 0U) &&
        (ch->terminal_generation == owner_generation) &&
        (ch->halt_drained != 0U))
    {
        dwc2_exit_critical(primask);
        return DWC2_OK;
    }
    if (was_halting == 0U)
    {
        ch->state = DWC2_CH_HALTING;
        ch->halt_reason = (uint8_t)reason;
        ch->halt_generation = owner_generation;
        ch->halt_drained = 0U;
    }
    hcint = _dwc0->CH[ch->channel_num].HCINT & DWC2_HCINT_MASK;
    ch->halt_hcint = hcint;
    _dwc0->CH[ch->channel_num].HCINTMSK = 0U;
    _dwc0->HAINTMSK &= ~channel_bit;
    __DMB();
    if (was_starting != 0U)
    {
        _dwc0->CH[ch->channel_num].HCINT = hcint;
        __DMB();
        if (((_dwc0->CH[ch->channel_num].HCINT & DWC2_HCINT_MASK) != 0U) ||
            ((_dwc0->CH[ch->channel_num].HCCHAR &
              HSUSBH_HCCHAR_ChEna_Msk) != 0U))
        {
            dwc2_exit_critical(primask);
            return DWC2_ERR_NO_RESOURCE;
        }
        ch->terminal_claimed = 1U;
        ch->terminal_generation = owner_generation;
        ch->halt_drained = 1U;
        dwc2_exit_critical(primask);
        return DWC2_OK;
    }
    if (was_halting == 0U)
    {
        _dwc0->CH[ch->channel_num].HCCHAR |= HSUSBH_HCCHAR_ChDis_Msk |
                                              HSUSBH_HCCHAR_ChEna_Msk;
    }
    dwc2_exit_critical(primask);
    timeout = DWC2_CORE_TIMEOUT_US;
    hcint = _dwc0->CH[ch->channel_num].HCINT & DWC2_HCINT_MASK;
    while (((hcint & HSUSBH_HCINT_ChHltd_Msk) == 0U) && (timeout > 0U))
    {
        delay_us(1U);
        timeout--;
        hcint = _dwc0->CH[ch->channel_num].HCINT & DWC2_HCINT_MASK;
    }
    if ((hcint & HSUSBH_HCINT_ChHltd_Msk) == 0U)
    {
        USB_error("DWC2 channel %u halt timeout\n", ch->channel_num);
        return DWC2_ERR_HW_CONFIG;
    }
    primask = dwc2_enter_critical();
    if ((ch->owner_generation != owner_generation) ||
        (ch->state != DWC2_CH_HALTING) ||
        (ch->halt_generation != owner_generation))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    hcint = _dwc0->CH[ch->channel_num].HCINT & DWC2_HCINT_MASK;
    if ((hcint & HSUSBH_HCINT_ChHltd_Msk) == 0U)
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    ch->halt_hcint = hcint;
    ch->irq_status |= hcint;
    dwc2_channel_capture_completion(ch, ch->irq_status);
    ch->terminal_claimed = 1U;
    ch->terminal_generation = owner_generation;
    if ((ch->completion_valid != 0U) && (ch->pipe != USBNULL))
    {
        DWC2_RH_LOG("DWC2 HC sync halt: ch=%u ep=%u dir=%u "
                    "raw=0x%08x accumulated=0x%08x rem_xfer=%u actual=%u "
                    "submitted_pkt=%u rem_pkt=%u pid=%u xfer_len=%u "
                    "toggle=%u retry=%u ping=%u\n",
                    ch->channel_num, ch->pipe->ep_num, ch->direction,
                    hcint & DWC2_HCINT_MASK, ch->completion_hcint,
                    ch->completion_remaining_xfer,
                    ch->completion_actual,
                    ch->submitted_packets,
                    ch->completion_remaining_packets,
                    ch->pid,
                    (ch->utr != USBNULL) ? ch->utr->xfer_len : 0U,
                    ch->pipe->data_toggle,
                    ch->pipe->retry_pending,
                    ch->pipe->ping_pending);
    }
    _dwc0->CH[ch->channel_num].HCINT = hcint & DWC2_HCINT_MASK;
    __DMB();
    if ((_dwc0->CH[ch->channel_num].HCINT & HSUSBH_HCINT_ChHltd_Msk) == 0U)
    {
        ch->halt_drained = 1U;
    }
    dwc2_exit_critical(primask);
    cache_status = DWC2_OK;
    if (ch->direction == REQ_TYPE_IN)
    {
        cache_status = dwc2_channel_invalidate_terminal_in(ch,
                                                            owner_generation);
    }
    if (cache_status != DWC2_OK)
    {
        return cache_status;
    }
    return DWC2_OK;
}

int dwc2_channel_halt_async(DWC2_CHANNEL_T *ch, DWC2_HALT_REASON_E reason)
{
    return dwc2_channel_halt(ch, reason);
}

/**
 * @brief Request an ISO channel halt without waiting in interrupt context.
 * @param[in,out] ch Channel whose DMA ownership remains retained.
 * @param[in] reason Halt reason to pass to terminal dispatch.
 * @return DWC2_OK when requested or already halting, otherwise an error.
 * @details Terminal IRQ remains enabled; only ChHltd permits later release.
 */
int dwc2_channel_request_halt(DWC2_CHANNEL_T *ch, DWC2_HALT_REASON_E reason)
{
    uint32_t primask;

    if ((ch == USBNULL) || (_dwc0 == USBNULL) ||
        (ch->channel_num >= DWC2_ACTIVE_CHANNELS))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    primask = dwc2_enter_critical();
    if ((ch->owner_generation == 0U) || (ch->pipe == USBNULL) ||
        (ch->utr == USBNULL) || (ch->pipe->channel != ch) ||
        (ch->pipe->ep_type != EP_ATTR_TT_ISO) ||
        ((ch->state != DWC2_CH_ACTIVE) && (ch->state != DWC2_CH_HALTING)))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_INVALID_PARAM;
    }
    if ((ch->state == DWC2_CH_ACTIVE) && (ch->terminal_claimed == 0U))
    {
        ch->state = DWC2_CH_HALTING;
        ch->halt_reason = (uint8_t)reason;
        ch->halt_generation = ch->owner_generation;
        ch->halt_start_tick = get_ticks();
        _dwc0->CH[ch->channel_num].HCCHAR |= HSUSBH_HCCHAR_ChDis_Msk |
                                             HSUSBH_HCCHAR_ChEna_Msk;
    }
    dwc2_exit_critical(primask);
    return DWC2_OK;
}

void dwc2_channel_release(DWC2_CHANNEL_T *ch)
{
    if (ch != USBNULL)
    {
        (void)dwc2_channel_release_owned(ch, ch->owner_generation);
    }
}

int dwc2_channel_release_owned(DWC2_CHANNEL_T *ch,
                               uint32_t owner_generation)
{
    uint32_t channel_bit;
    uint32_t primask;
    uint32_t pending;
    DWC2_PIPE_T *pipe;

    if ((ch == USBNULL) || (ch->channel_num >= DWC2_ACTIVE_CHANNELS))
    {
        return DWC2_ERR_INVALID_PARAM;
    }

    channel_bit = 1UL << ch->channel_num;
    primask = dwc2_enter_critical();
    if ((owner_generation == 0U) ||
        (ch->owner_generation != owner_generation) ||
        (ch->state == DWC2_CH_IDLE))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    if ((ch->state != DWC2_CH_STARTING) && (ch->halt_drained == 0U))
    {
        pending = _dwc0->CH[ch->channel_num].HCINT & DWC2_HCINT_MASK;
        if ((pending & HSUSBH_HCINT_ChHltd_Msk) != 0U)
        {
            _dwc0->CH[ch->channel_num].HCINT = pending;
            __DMB();
            if ((_dwc0->CH[ch->channel_num].HCINT &
                 HSUSBH_HCINT_ChHltd_Msk) == 0U)
            {
                ch->halt_drained = 1U;
            }
        }
        if (ch->halt_drained == 0U)
        {
            dwc2_exit_critical(primask);
            return DWC2_ERR_NO_RESOURCE;
        }
    }
    _dwc0->CH[ch->channel_num].HCINTMSK = 0U;
    _dwc0->HAINTMSK &= ~channel_bit;
    pending = _dwc0->CH[ch->channel_num].HCINT & DWC2_HCINT_MASK;
    _dwc0->CH[ch->channel_num].HCINT = pending;
    __DMB();
    pipe = ch->pipe;
    if ((pipe != USBNULL) && (pipe->channel == ch))
    {
        pipe->channel = USBNULL;
    }
    ch->pipe = USBNULL;
    ch->utr = USBNULL;
    ch->buffer = USBNULL;
    ch->requested = 0U;
    ch->transferred = 0U;
    ch->submitted_packets = 0U;
    ch->irq_status = 0U;
    ch->completion_hcint = 0U;
    ch->completion_remaining_xfer = 0U;
    ch->completion_remaining_packets = 0U;
    ch->completion_actual = 0U;
    ch->completion_valid = 0U;
    ch->completion_accounted = 0U;
    ch->halt_reason = (uint8_t)DWC2_HALT_CANCEL;
    ch->terminal_claimed = 0U;
    ch->halt_drained = 0U;
    ch->owner_generation = 0U;
    ch->halt_generation = 0U;
    ch->terminal_generation = 0U;
    ch->terminal_cache_generation = 0U;
    ch->terminal_cache_invalidated = 0U;
    ch->halt_hcint = 0U;
    ch->state = DWC2_CH_IDLE;
    dwc2_exit_critical(primask);
    return DWC2_OK;
}

void dwc2_irq_handler(void)
{
    uint32_t pending;

    if (_dwc0 == USBNULL)
    {
        return;
    }

    /* Overcurrent and other global interrupt handling */
    if ((SYS->HSUSBHSTS & SYS_HSUSBHSTS_POAIF_Msk) == SYS_HSUSBHSTS_POAIF_Msk)
    {
        /* Handle overcurrent condition */
        USB_error("overcurrent detected.[0x%x]\n",SYS->HSUSBHSTS);
        SYS->HSUSBHSTS = SYS->HSUSBHSTS;
    }

    pending = _dwc0->GINTSTS & _dwc0->GINTMSK;
    if ((pending & HSUSBH_GINTSTS_DisconnInt_Msk) != 0U)
    {
        dwc2_handle_disconnect_irq(&g_dwc2_hcd);
        _dwc0->GINTSTS = HSUSBH_GINTSTS_DisconnInt_Msk;
    }
    if ((pending & HSUSBH_GINTSTS_PrtInt_Msk) != 0U)
    {
        dwc2_handle_port_irq(&g_dwc2_hcd);
    }
    if ((pending & HSUSBH_GINTSTS_Sof_Msk) != 0U)
    {
        dwc2_handle_sof_irq(&g_dwc2_hcd);
        _dwc0->GINTSTS = HSUSBH_GINTSTS_Sof_Msk;
    }
    if ((pending & HSUSBH_GINTSTS_HChInt_Msk) != 0U)
    {
        dwc2_handle_channel_irq(&g_dwc2_hcd);
    }
}

void HSUSBH_IRQHandler(void)
{
    dwc2_irq_handler();
}

/**
 * @brief Validate one resubmission by the currently executing callback.
 * @param[in] utr Request being submitted.
 * @return Nonzero only for an unconsumed, uncancelled callback lease.
 * @details Class registration and buffer selection remain in the class driver.
 */
int dwc2_callback_resubmit_allowed(const UTR_T *utr)
{
    return ((utr != USBNULL) && (g_dwc2_hcd.callback_scope_active != 0U) &&
            (g_dwc2_hcd.callback_scope_utr == utr) &&
            (utr->hcd_callback_active != 0U) &&
            (g_dwc2_hcd.callback_scope_resubmitted == 0U) &&
            (g_dwc2_hcd.callback_scope_cancelled == 0U) &&
            (g_dwc2_hcd.callback_scope_completed == 0U) &&
            (utr->hcd_transfer_owned == 0U) && (utr->hcd_free_pending == 0U)) ? 1 : 0;
}

void dwc2_complete_utr_ex(UTR_T *utr, int status, uint32_t xfer_len,
                          uint8_t queue_callback)
{
    uint32_t primask;

    if (utr == USBNULL)
    {
        return;
    }
    utr->status = status;
    utr->xfer_len = xfer_len;
    utr->hcd_transfer_owned = 0U;
    utr->bIsTransferDone = 1U;
    if ((queue_callback != 0U) && (utr->func != USBNULL))
    {
        utr->next = USBNULL;
        primask = dwc2_enter_critical();
        if (g_dwc2_hcd.completion_tail_utr == USBNULL)
        {
            g_dwc2_hcd.completion_head_utr = utr;
        }
        else
        {
            g_dwc2_hcd.completion_tail_utr->next = utr;
        }
        g_dwc2_hcd.completion_tail_utr = utr;
        g_dwc2_hcd.completion_count++;
        utr->hcd_callback_pending = 1U;
        if ((g_dwc2_hcd.callback_scope_active != 0U) &&
            (g_dwc2_hcd.callback_scope_utr == utr))
        {
            g_dwc2_hcd.callback_scope_completed = 1U;
        }
        dwc2_exit_critical(primask);
    }
}

void dwc2_complete_utr(UTR_T *utr, int status, uint32_t xfer_len)
{
    dwc2_complete_utr_ex(utr, status, xfer_len, 1U);
}

void dwc2_complete_iso_packet(UTR_T *utr, uint8_t index,
                              int status, uint16_t length)
{
    if ((utr == USBNULL) || (index >= IF_PER_UTR) ||
        (utr->iso_status[index] != USBH_ERR_NOT_ACCESS0) || (utr->td_cnt <= 0))
    {
        return;
    }
    utr->iso_status[index] = status;
    utr->iso_xlen[index] = (status == USBH_OK) ? length : 0U;
    utr->td_cnt--;
    if (status == USBH_OK)
    {
        utr->xfer_len += length;
    }
    else if (utr->status == USBH_OK)
    {
        utr->status = status;
    }
}

/**
 * @brief Suppress deferred ISO callbacks by request or endpoint identity.
 * @param[in,out] utr One request, or NULL for all endpoint completions.
 * @param[in] ep Endpoint identity; never requires a live udev pointer.
 * @param[in] status Termination status for suppressed completions.
 * @return DWC2_OK.
 * @details The completion queue is bounded by outstanding allocated UTRs.
 *          A running callback retains its pending/free guard until it returns.
 */
int dwc2_completion_cancel_iso(UTR_T *utr, EP_INFO_T *ep, int status)
{
    UTR_T *current;
    UTR_T *previous = USBNULL;
    UTR_T *next;
    uint32_t primask;
    uint32_t remaining;

    primask = dwc2_enter_critical();
    remaining = g_dwc2_hcd.completion_count;
    current = (UTR_T *)g_dwc2_hcd.completion_head_utr;
    while ((remaining != 0U) && (current != USBNULL))
    {
        next = current->next;
        remaining--;
        if (((utr != USBNULL) && (current == utr)) ||
            ((utr == USBNULL) && (current->ep == ep)))
        {
            if (previous == USBNULL)
            {
                g_dwc2_hcd.completion_head_utr = next;
            }
            else
            {
                previous->next = next;
            }
            if (g_dwc2_hcd.completion_tail_utr == current)
            {
                g_dwc2_hcd.completion_tail_utr = previous;
            }
            current->next = USBNULL;
            current->status = status;
            if (g_dwc2_hcd.completion_count != 0U)
            {
                g_dwc2_hcd.completion_count--;
            }
            if (!((g_dwc2_hcd.callback_scope_active != 0U) &&
                  (g_dwc2_hcd.callback_scope_iso != 0U) &&
                  (g_dwc2_hcd.callback_scope_utr == current)))
            {
                dwc2_completion_retire_iso(current);
            }
        }
        else
        {
            previous = current;
        }
        current = next;
    }
    current = g_dwc2_hcd.callback_scope_utr;
    if ((g_dwc2_hcd.callback_scope_active != 0U) &&
        (g_dwc2_hcd.callback_scope_iso != 0U) && (current != USBNULL) &&
        (((utr != USBNULL) && (current == utr)) ||
         ((utr == USBNULL) && (current->ep == ep))))
    {
        g_dwc2_hcd.callback_scope_cancelled = 1U;
        g_dwc2_hcd.callback_scope_resubmitted = 0U;
        g_dwc2_hcd.callback_scope_completed = 0U;
    }
    dwc2_exit_critical(primask);
    return DWC2_OK;
}

/**
 * @brief Suppress retired Interrupt completions without a pipe mapping.
 * @param[in,out] utr Exact request, or NULL for all completions of ep.
 * @param[in] ep Live endpoint identity.
 * @return BUSY for retained DMA or malformed lists, otherwise DWC2_OK.
 * @details A running callback keeps its execution reference until return.
 */
int dwc2_completion_cancel_interrupt(UTR_T *utr, EP_INFO_T *ep)
{
    UTR_T *psCurrent;
    UTR_T *psPrevious = USBNULL;
    UTR_T *psNext;
    uint32_t u32Scan;
    uint32_t u32Primask;

    if (ep == USBNULL)
    {
        return USBH_ERR_BUSY;
    }
    u32Primask = dwc2_enter_critical();
    if ((g_dwc2_hcd.transfer_faulted != 0U) || ((utr != USBNULL) &&
        ((utr->hcd_transfer_owned != 0U) || (utr->hcd_control_owned != 0U))))
    {
        dwc2_exit_critical(u32Primask);
        return USBH_ERR_BUSY;
    }
    psCurrent = (UTR_T *)g_dwc2_hcd.completion_head_utr;
    for (u32Scan = 0U; (psCurrent != USBNULL) && (u32Scan < DMA_MEM_UNIT_NUM); u32Scan++)
    {
        if ((psCurrent->hcd_transfer_owned != 0U) ||
            (psCurrent->hcd_control_owned != 0U))
        {
            dwc2_exit_critical(u32Primask);
            return USBH_ERR_BUSY;
        }
        psPrevious = psCurrent;
        psCurrent = psCurrent->next;
    }
    if ((psCurrent != USBNULL) || (u32Scan != g_dwc2_hcd.completion_count) ||
        (psPrevious != g_dwc2_hcd.completion_tail_utr))
    {
        dwc2_exit_critical(u32Primask);
        return USBH_ERR_BUSY;
    }
    psPrevious = USBNULL;
    psCurrent = (UTR_T *)g_dwc2_hcd.completion_head_utr;
    for (u32Scan = 0U; (psCurrent != USBNULL) && (u32Scan < DMA_MEM_UNIT_NUM); u32Scan++)
    {
        psNext = psCurrent->next;
        if (((utr != USBNULL) && (psCurrent == utr)) ||
            ((utr == USBNULL) && (psCurrent->ep == ep)))
        {
            if (psPrevious == USBNULL)
            {
                g_dwc2_hcd.completion_head_utr = psNext;
            }
            else
            {
                psPrevious->next = psNext;
            }
            if (g_dwc2_hcd.completion_tail_utr == psCurrent)
            {
                g_dwc2_hcd.completion_tail_utr = psPrevious;
            }
            psCurrent->next = USBNULL;
            psCurrent->hcd_callback_pending = 0U;
            psCurrent->status = USBH_ERR_ABORT;
            g_dwc2_hcd.completion_count--;
        }
        else
        {
            psPrevious = psCurrent;
        }
        psCurrent = psNext;
    }
    psCurrent = g_dwc2_hcd.callback_scope_utr;
    if ((psCurrent != USBNULL) && (g_dwc2_hcd.callback_scope_active != 0U) &&
        (((utr != USBNULL) && (psCurrent == utr)) ||
         ((utr == USBNULL) && (psCurrent->ep == ep))))
    {
        g_dwc2_hcd.callback_scope_cancelled = 1U;
        g_dwc2_hcd.callback_scope_completed = 0U;
    }
    dwc2_exit_critical(u32Primask);
    return DWC2_OK;
}

/**
 * @brief Transfer a safely detached ISO request to foreground deferred free.
 * @param[in,out] utr Request with no DMA, policy metadata or queued callback.
 * @return Nothing.
 * @details Called only after proven retirement. A running callback keeps its
 *          own lease. Duplicate retirement cannot insert the same UTR twice.
 */
void dwc2_completion_retire_iso(UTR_T *utr)
{
    UTR_T *current;
    uint32_t primask;
    uint32_t count;

    if (utr == USBNULL)
    {
        return;
    }
    primask = dwc2_enter_critical();
    if ((g_dwc2_hcd.callback_scope_active != 0U) &&
        (g_dwc2_hcd.callback_scope_iso != 0U) &&
        (g_dwc2_hcd.callback_scope_utr == utr))
    {
        dwc2_exit_critical(primask);
        return;
    }
    if (utr->hcd_free_pending == 0U)
    {
        utr->hcd_callback_pending = 0U;
        dwc2_exit_critical(primask);
        return;
    }
    current = g_dwc2_hcd.iso_reap_head;
    for (count = 0U; (count < DMA_MEM_UNIT_NUM) && (current != USBNULL); count++)
    {
        if (current == utr)
        {
            dwc2_exit_critical(primask);
            return;
        }
        current = current->next;
    }
    if (current == USBNULL)
    {
        utr->hcd_callback_pending = 1U;
        utr->next = g_dwc2_hcd.iso_reap_head;
        g_dwc2_hcd.iso_reap_head = utr;
    }
    dwc2_exit_critical(primask);
}

void dwc2_poll(void)
{
    UTR_T *utr;
    uint32_t primask;
    uint32_t callback_count = 0U;
    uint8_t sof_kick_pending;
    uint8_t iso_callback;
    uint8_t iso_free;
    int iso_cancel_ret;

    if ((g_dwc2_hcd.suspended != DWC2_PM_RUNNING) ||
        (s_u32Dwc2CallbackDepth != 0U) ||
        (g_dwc2_hcd.callback_scope_active != 0U))
    {
        return;
    }
    /* Suppressed completions can still own a deferred free request. */
    while (callback_count < DWC2_POLL_CALLBACK_BUDGET)
    {
        primask = dwc2_enter_critical();
        utr = g_dwc2_hcd.iso_reap_head;
        if (utr != USBNULL)
        {
            g_dwc2_hcd.iso_reap_head = utr->next;
            utr->next = USBNULL;
            utr->hcd_callback_pending = 0U;
            utr->hcd_free_pending = 0U;
        }
        dwc2_exit_critical(primask);
        if (utr == USBNULL)
        {
            break;
        }
        free_utr(utr);
        callback_count++;
    }
    dwc2_timeout_service();
    primask = dwc2_enter_critical();
    sof_kick_pending = g_dwc2_hcd.sof_kick_pending;
    g_dwc2_hcd.sof_kick_pending = 0U;
    dwc2_exit_critical(primask);
    if (sof_kick_pending != 0U)
    {
        dwc2_nonperiodic_kick();
    }
    while (callback_count < DWC2_POLL_CALLBACK_BUDGET)
    {
        primask = dwc2_enter_critical();
        if (g_dwc2_hcd.completion_head_utr != USBNULL)
        {
            utr = (UTR_T *)g_dwc2_hcd.completion_head_utr;
            g_dwc2_hcd.completion_head_utr = utr->next;
            if (g_dwc2_hcd.completion_head_utr == USBNULL)
            {
                g_dwc2_hcd.completion_tail_utr = USBNULL;
            }
            utr->next = USBNULL;
            if (g_dwc2_hcd.completion_count != 0U)
            {
                g_dwc2_hcd.completion_count--;
            }
        }
        else
        {
            utr = USBNULL;
        }
        dwc2_exit_critical(primask);
        if (utr == USBNULL)
        {
            break;
        }
        iso_callback = ((utr->ep != USBNULL) &&
                ((utr->ep->bmAttributes & EP_ATTR_TT_MASK) ==
                 EP_ATTR_TT_ISO)) ? 1U : 0U;
        primask = dwc2_enter_critical();
        utr->hcd_callback_active = 1U;
        {
            g_dwc2_hcd.callback_scope_utr = utr;
            g_dwc2_hcd.callback_scope_generation++;
            g_dwc2_hcd.callback_scope_active = 1U;
            g_dwc2_hcd.callback_scope_resubmitted = 0U;
            g_dwc2_hcd.callback_scope_iso = iso_callback;
            g_dwc2_hcd.callback_scope_completed = 0U;
            g_dwc2_hcd.callback_scope_cancelled = 0U;
        }
        dwc2_exit_critical(primask);
        if (utr->func != USBNULL)
        {
            /* Callback depth also guards application-initiated initialization. */
            s_u32Dwc2CallbackDepth++;
            utr->func(utr);
            s_u32Dwc2CallbackDepth--;
        }
        if (iso_callback != 0U)
        {
            iso_cancel_ret = DWC2_OK;
            if (utr->hcd_free_pending != 0U)
            {
                iso_cancel_ret = dwc2_iso_cancel(utr, utr->ep);
            }
            primask = dwc2_enter_critical();
            iso_free = 0U;
            if (iso_cancel_ret == DWC2_OK)
            {
                if ((g_dwc2_hcd.callback_scope_resubmitted == 0U) &&
                    (g_dwc2_hcd.callback_scope_completed == 0U))
                {
                    utr->hcd_callback_pending = 0U;
                    iso_free = utr->hcd_free_pending;
                    utr->hcd_free_pending = 0U;
                }
                else if (g_dwc2_hcd.callback_scope_completed == 0U)
                {
                    /* New DMA ownership replaces the running callback lease. */
                    utr->hcd_callback_pending = 0U;
                }
            }
            g_dwc2_hcd.callback_scope_utr = USBNULL;
            g_dwc2_hcd.callback_scope_active = 0U;
            g_dwc2_hcd.callback_scope_resubmitted = 0U;
            g_dwc2_hcd.callback_scope_iso = 0U;
            g_dwc2_hcd.callback_scope_completed = 0U;
            g_dwc2_hcd.callback_scope_cancelled = 0U;
            utr->hcd_callback_active = 0U;
            dwc2_exit_critical(primask);
            if (iso_free != 0U)
            {
                free_utr(utr);
            }
        }
        else
        {
            primask = dwc2_enter_critical();
            if (g_dwc2_hcd.callback_scope_completed == 0U)
            {
                utr->hcd_callback_pending = 0U;
            }
            g_dwc2_hcd.callback_scope_utr = USBNULL;
            g_dwc2_hcd.callback_scope_active = 0U;
            g_dwc2_hcd.callback_scope_resubmitted = 0U;
            g_dwc2_hcd.callback_scope_completed = 0U;
            g_dwc2_hcd.callback_scope_cancelled = 0U;
            utr->hcd_callback_active = 0U;
            iso_free = ((utr->hcd_free_pending != 0U) &&
                        (usbh_utr_is_owned(utr) == 0)) ? 1U : 0U;
            dwc2_exit_critical(primask);
            if (iso_free != 0U)
            {
                free_utr(utr);
            }
        }
        callback_count++;
    }
}

int dwc2_rh_port_reset(int port)
{
    DWC2_HCD_T *hcd = &g_dwc2_hcd;
    DWC2_RH_STATE_E previous_state;
    uint32_t reset_time_ms;
    uint32_t start_tick;
    uint32_t hprt;
    uint32_t retry;
    int ret = USBH_ERR_PORT_RESET;
    int i32TopologyRet;

    if ((port != 0) || (_dwc0 == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }

    i32TopologyRet = dwc2_topology_invalidate();
    if (i32TopologyRet != USBH_OK)
    {
        return i32TopologyRet;
    }
    previous_state = hcd->rh_state;
    hcd->hfir_configured = 0U;
    hcd->reset_in_progress = 1U;
    dwc2_rh_set_state(hcd, DWC2_RH_RESETTING);

    for (retry = 0U; retry < PORT_RESET_RETRY; retry++)
    {
        reset_time_ms = (uint32_t)PORT_RESET_TIME_MS +
                        (retry * (uint32_t)PORT_RESET_RETRY_INC_MS);
        hprt = _dwc0->HPRT;
        if ((hprt & HSUSBH_HPRT_PrtConnSts_Msk) == 0U)
        {
            dwc2_hprt_ack_w1c(hprt & DWC2_PORT_EVENT_MASK);
            ret = USBH_ERR_DISCONNECTED;
            break;
        }

        DWC2_RH_LOG("DWC2 root port reset assert: retry=%u time=%u HPRT=0x%x\n",
                retry, reset_time_ms, hprt);
        dwc2_hprt_command(HSUSBH_HPRT_PrtRst_Msk, 0U,
                  hprt & DWC2_PORT_EVENT_MASK);
        start_tick = get_ticks();
        while ((get_ticks() - start_tick) < ((reset_time_ms / 10U) + 1U))
        {
            if ((_dwc0->HPRT & HSUSBH_HPRT_PrtConnSts_Msk) == 0U)
            {
                hprt = _dwc0->HPRT;
                dwc2_hprt_ack_w1c(hprt & DWC2_PORT_EVENT_MASK);
                ret = USBH_ERR_DISCONNECTED;
                break;
            }
        }

        if (ret == USBH_ERR_DISCONNECTED)
        {
            break;
        }

        hprt = _dwc0->HPRT;
    dwc2_hprt_command(0U, HSUSBH_HPRT_PrtRst_Msk,
              hprt & DWC2_PORT_EVENT_MASK);
        start_tick = get_ticks();
        while ((get_ticks() - start_tick) < DWC2_PORT_ENABLE_TIMEOUT_TICKS)
        {
            hprt = _dwc0->HPRT;
            if ((hprt & HSUSBH_HPRT_PrtConnSts_Msk) == 0U)
            {
                ret = USBH_ERR_DISCONNECTED;
                break;
            }
            if ((hprt & HSUSBH_HPRT_PrtEna_Msk) != 0U)
            {
                dwc2_hprt_ack_w1c(HSUSBH_HPRT_PrtEnChng_Msk);
                DWC2_RH_LOG("DWC2 root port enabled: retry=%u HPRT=0x%x\n",
                            retry, hprt);
                ret = USBH_OK;
                break;
            }
        }
        if (ret == USBH_OK)
        {
            //For Debug Using
            USB_debug("DWC2 root port reset complete: retry=%u HPRT=0x%x\n",
                      retry, hprt);
            break;
        }
        if (ret == USBH_ERR_DISCONNECTED)
        {
            break;
        }
        DWC2_RH_LOG("DWC2 root port enable timeout: retry=%u HPRT=0x%x\n",
                    retry, _dwc0->HPRT);
    }

    if (ret == USBH_OK)
    {
        ret = dwc2_rh_get_speed(hcd);
        if (ret == DWC2_OK)
        {
            USB_debug("DWC2 root port speed: %s\n",
                      (hcd->port_speed == SPEED_HIGH) ? "high" :
                      (hcd->port_speed == SPEED_FULL) ? "full" :
                      (hcd->port_speed == SPEED_LOW) ? "low" : "unknown");

            _dwc0->HFIR = (hcd->port_speed == SPEED_HIGH) ?
                          (DWC2_TIMING_CLOCK_HZ / 8000U) :
                          (DWC2_TIMING_CLOCK_HZ / 1000U);
            hcd->hfir_configured = 1U;
            dwc2_periodic_reset_timebase();
        }
    }

    if (ret != USBH_OK)
    {
        DWC2_RH_LOG("DWC2 root port reset failed: HPRT=0x%x\n", _dwc0->HPRT);
    }
    hcd->reset_in_progress = 0U;
    dwc2_rh_set_state(hcd, previous_state);
    return ret;
}

int dwc2_rh_polling(void)
{
    uint32_t hprt;
    uint32_t event_hprt;
    uint32_t events;
    uint32_t connect_hprt;
    uint32_t enable_hprt;
    uint32_t disconnect_hprt;
    uint8_t disconnect_pending;
    uint8_t physical_connected;
    uint8_t previous_physical_connected;
    uint8_t retry_without_reset;
    uint8_t reset_event;
    int ret;

    if (_dwc0 == USBNULL)
    {
        return DWC2_ERR_INVALID_PARAM;
    }

    hprt = _dwc0->HPRT;
    if ((hprt & DWC2_PORT_EVENT_MASK) != 0U)
    {
        dwc2_rh_mailbox_publish(&g_dwc2_hcd, hprt,
                                hprt & DWC2_PORT_EVENT_MASK, 0U);
        dwc2_hprt_ack_w1c(hprt & DWC2_PORT_EVENT_MASK);
    }
    dwc2_rh_mailbox_snapshot(&g_dwc2_hcd, &events, &connect_hprt,
                             &enable_hprt, &disconnect_hprt,
                             &disconnect_pending);

    hprt = _dwc0->HPRT;
    previous_physical_connected = g_dwc2_hcd.port_physical_connected;
    physical_connected = (uint8_t)((hprt & HSUSBH_HPRT_PrtConnSts_Msk) != 0U);
    g_dwc2_hcd.port_physical_connected = physical_connected;
    retry_without_reset = 0U;
    event_hprt = hprt;
    if ((events & HSUSBH_HPRT_PrtEnChng_Msk) != 0U)
    {
        event_hprt = enable_hprt;
    }
    else if ((events & HSUSBH_HPRT_PrtConnDet_Msk) != 0U)
    {
        event_hprt = connect_hprt;
    }
    else if (disconnect_pending != 0U)
    {
        event_hprt = disconnect_hprt;
    }
    if (physical_connected != previous_physical_connected)
    {
        events |= HSUSBH_HPRT_PrtConnDet_Msk;
        if ((physical_connected == 0U) && (disconnect_pending == 0U))
        {
        }
    }

    reset_event = (uint8_t)(((events & HSUSBH_HPRT_PrtEnChng_Msk) != 0U) &&
                            ((enable_hprt & HSUSBH_HPRT_PrtEna_Msk) == 0U));
    if ((reset_event != 0U) &&
        ((g_dwc2_hcd.rh_state == DWC2_RH_RESETTING) ||
         (g_dwc2_hcd.reset_in_progress != 0U) ||
         ((enable_hprt & HSUSBH_HPRT_PrtRst_Msk) != 0U)))
    {
        DWC2_RH_LOG("DWC2 root reset event: HPRT=0x%x events=0x%x\n",
                    event_hprt, events);
    }

    if (g_dwc2_hcd.port_faulted != 0U)
    {
        dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_FAULTED);
    }
    else if ((disconnect_pending != 0U) ||
             ((physical_connected == 0U) &&
              (g_dwc2_hcd.rh_state != DWC2_RH_DISCONNECTED) &&
              (g_dwc2_hcd.rh_state != DWC2_RH_RECOVERING)))
    {
        dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_RECOVERING);
    }
    else if (dwc2_rh_port_disable_fault(&g_dwc2_hcd, enable_hprt, events,
                                         physical_connected) != 0U)
    {
        dwc2_log_port_disable_recovery(event_hprt, events);
        dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_RECOVERING);
    }
    /* Checked teardown owns fault/recovery cleanup; do not reap ahead of it. */
    if ((g_dwc2_hcd.rh_state != DWC2_RH_FAULTED) &&
        (g_dwc2_hcd.rh_state != DWC2_RH_RECOVERING))
    {
        dwc2_poll();
    }

    switch (g_dwc2_hcd.rh_state)
    {
    case DWC2_RH_DISCONNECTED:
        if (physical_connected != 0U)
        {
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_DEBOUNCE);
        }
        break;

    case DWC2_RH_DEBOUNCE:
        ret = dwc2_rh_debounce(&g_dwc2_hcd);
        if (ret == DWC2_OK)
        {
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_RESETTING);
        }
        else if (ret == DWC2_ERR_DISCONNECTED)
        {
            dwc2_rh_disconnect_device(&g_dwc2_hcd);
            if (g_dwc2_hcd.port_faulted != 0U)
            {
                return 0;
            }
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_DISCONNECTED);
            return 1;
        }
        break;

    case DWC2_RH_RESETTING:
        ret = dwc2_rh_port_reset(0);
        if (ret == USBH_OK)
        {
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_ENUMERATING);
        }
        else if (ret == USBH_ERR_DISCONNECTED)
        {
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_RECOVERING);
        }
        else
        {
            g_dwc2_hcd.port_debounce_active = 0U;
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_DEBOUNCE);
        }
        break;

    case DWC2_RH_ENUMERATING:
        g_dwc2_hcd.port_enumeration_active = 1U;
        ret = dwc2_rh_connect_device(&g_dwc2_hcd);
        g_dwc2_hcd.port_enumeration_active = 0U;
        if (ret == DWC2_OK)
        {
            g_dwc2_hcd.port_connected = 1U;
            g_dwc2_hcd.port_physical_connected = 1U;
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_ACTIVE);
            return 1;
        }
        if (g_dwc2_hcd.port_faulted != 0U)
        {
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_FAULTED);
        }
        else if ((ret == DWC2_ERR_NO_RESOURCE) || (ret == USBH_ERR_MEMORY_OUT))
        {
            g_dwc2_hcd.port_enumeration_retry_pending = 1U;
            g_dwc2_hcd.port_retry_start = get_ticks();
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_RETRY_WAIT);
            DWC2_RH_LOG("DWC2 root enumeration resource retry pending\n");
        }
        else
        {
            g_dwc2_hcd.port_debounce_active = 0U;
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_DEBOUNCE);
        }
        break;

    case DWC2_RH_ACTIVE:
        break;

    case DWC2_RH_RECOVERING:
        dwc2_rh_disconnect_device(&g_dwc2_hcd);
        if (g_dwc2_hcd.port_faulted != 0U)
        {
            return 0;
        }
        g_dwc2_hcd.port_physical_connected = physical_connected;
        if (physical_connected != 0U)
        {
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_DEBOUNCE);
        }
        else
        {
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_DISCONNECTED);
        }
        return 1;

    case DWC2_RH_RETRY_WAIT:
        if ((get_ticks() - g_dwc2_hcd.port_retry_start) <
            DWC2_ENUM_RETRY_TICKS)
        {
            return 0;
        }
        g_dwc2_hcd.port_enumeration_retry_pending = 0U;
        retry_without_reset = g_dwc2_hcd.port_retry_without_reset;
        g_dwc2_hcd.port_retry_without_reset = 0U;
        if (retry_without_reset != 0U)
        {
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_ENUMERATING);
        }
        else
        {
            g_dwc2_hcd.port_debounce_active = 0U;
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_DEBOUNCE);
        }
        break;

    case DWC2_RH_FAULTED:
        /* A fault-held UTR needs separate recovery/abandonment evidence. */
        dwc2_rh_disconnect_device(&g_dwc2_hcd);
        if (g_dwc2_hcd.port_faulted != 0U)
        {
            return 0;
        }
        g_dwc2_hcd.port_physical_connected = physical_connected;
        if (physical_connected != 0U)
        {
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_DEBOUNCE);
        }
        else
        {
            dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_DISCONNECTED);
        }
        return 1;

    default:
        dwc2_rh_set_state(&g_dwc2_hcd, DWC2_RH_FAULTED);
        return 0;
    }

    return 0;
}

static int dwc2_core_soft_reset(DWC2_HCD_T *hcd)
{
    uint32_t timeout = DWC2_CORE_TIMEOUT_US;
    uint32_t grstctl;

    (void)hcd;
    while (((_dwc0->GRSTCTL & HSUSBH_GRSTCTL_AHBIdle_Msk) == 0U) &&
           (timeout > 0U))
    {
        delay_us(1);
        timeout--;
    }
    if ((_dwc0->GRSTCTL & HSUSBH_GRSTCTL_AHBIdle_Msk) == 0U)
    {
        USB_error("DWC2 core soft reset failed: AHB not idle\n");
        return DWC2_ERR_HW_CONFIG;
    }

    _dwc0->GRSTCTL = HSUSBH_GRSTCTL_CSftRstDone_Msk;
    _dwc0->GRSTCTL = HSUSBH_GRSTCTL_CSftRst_Msk;
    timeout = DWC2_CORE_TIMEOUT_US;
    while (((_dwc0->GRSTCTL & HSUSBH_GRSTCTL_CSftRstDone_Msk) == 0U) &&
           (timeout > 0U))
    {
        delay_us(1);
        timeout--;
    }
    if ((_dwc0->GRSTCTL & HSUSBH_GRSTCTL_CSftRstDone_Msk) == 0U)
    {
        USB_error("DWC2 core soft reset failed: CSftRstDone not set\n");
        return DWC2_ERR_HW_CONFIG;
    }

    _dwc0->GRSTCTL = HSUSBH_GRSTCTL_CSftRstDone_Msk;
    timeout = DWC2_CORE_TIMEOUT_US;
    while ((((grstctl = _dwc0->GRSTCTL) &
             (HSUSBH_GRSTCTL_CSftRst_Msk |
              HSUSBH_GRSTCTL_CSftRstDone_Msk)) != 0U) &&
           (timeout > 0U))
    {
        delay_us(1);
        timeout--;
    }
    return ((grstctl & (HSUSBH_GRSTCTL_CSftRst_Msk |
                        HSUSBH_GRSTCTL_CSftRstDone_Msk)) == 0U) ?
           DWC2_OK : DWC2_ERR_HW_CONFIG;
}

static int dwc2_fifo_calculate(DWC2_HCD_T *hcd, DWC2_FIFO_CFG_T *cfg)
{
    if ((hcd == USBNULL) || (cfg == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }

    cfg->rx_words = DWC2_FIFO_RX_WORDS;
    cfg->nonperiodic_tx_words = DWC2_FIFO_NPTX_WORDS;
    cfg->periodic_tx_words = DWC2_FIFO_PTX_WORDS;
    return DWC2_OK;
}

static int dwc2_fifo_init(DWC2_HCD_T *hcd,
                          const DWC2_FIFO_CFG_T *cfg)
{
    uint32_t total;

    if ((hcd == USBNULL) || (cfg == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    total = (uint32_t)cfg->rx_words + cfg->nonperiodic_tx_words +
            cfg->periodic_tx_words;
    if ((cfg->rx_words == 0U) || (cfg->nonperiodic_tx_words == 0U) ||
        (cfg->periodic_tx_words == 0U) || (total > DWC2_DFIFO_WORDS))
    {
        return DWC2_ERR_HW_CONFIG;
    }

    _dwc0->GRXFSIZ = cfg->rx_words;
    _dwc0->GNPTXFSIZ = ((uint32_t)cfg->rx_words << HSUSBH_GNPTXFSIZ_NPTxFStAddr_Pos) |
                       ((uint32_t)cfg->nonperiodic_tx_words << HSUSBH_GNPTXFSIZ_NPTxFDep_Pos);
    _dwc0->HPTXFSIZ = (((uint32_t)cfg->rx_words + cfg->nonperiodic_tx_words) <<
                       HSUSBH_HPTXFSIZ_PTxFStAddr_Pos) |
                      ((uint32_t)cfg->periodic_tx_words << HSUSBH_HPTXFSIZ_PTxFSize_Pos);
    if (dwc2_flush_rx_fifo(hcd) != DWC2_OK)
    {
        return DWC2_ERR_HW_CONFIG;
    }
    if (dwc2_flush_tx_fifo(hcd, 0U) != DWC2_OK)
    {
        return DWC2_ERR_HW_CONFIG;
    }
    if (dwc2_flush_tx_fifo(hcd, 1U) != DWC2_OK)
    {
        return DWC2_ERR_HW_CONFIG;
    }
    return DWC2_OK;
}

static int dwc2_flush_rx_fifo(DWC2_HCD_T *hcd)
{
    uint32_t timeout = DWC2_FIFO_TIMEOUT_US;

    if (hcd == USBNULL)
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    _dwc0->GRSTCTL = HSUSBH_GRSTCTL_RxFFlsh_Msk;
    while (((_dwc0->GRSTCTL & HSUSBH_GRSTCTL_RxFFlsh_Msk) != 0U) &&
           (timeout > 0U))
    {
        delay_us(1);
        timeout--;
    }
    if (timeout == 0U)
    {
        USB_error("DWC2 RX FIFO flush timeout\n");
        return DWC2_ERR_HW_CONFIG;
    }
    return DWC2_OK;
}

static int dwc2_flush_tx_fifo(DWC2_HCD_T *hcd, uint8_t fifo)
{
    uint32_t timeout = DWC2_FIFO_TIMEOUT_US;

    if (hcd == USBNULL)
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    _dwc0->GRSTCTL = HSUSBH_GRSTCTL_TxFFlsh_Msk |
                     (((uint32_t)fifo << HSUSBH_GRSTCTL_TxFNum_Pos) &
                      HSUSBH_GRSTCTL_TxFNum_Msk);
    while (((_dwc0->GRSTCTL & HSUSBH_GRSTCTL_TxFFlsh_Msk) != 0U) &&
           (timeout > 0U))
    {
        delay_us(1);
        timeout--;
    }
    if (timeout == 0U)
    {
        USB_error("DWC2 TX FIFO %u flush timeout\n", fifo);
        return DWC2_ERR_HW_CONFIG;
    }
    return DWC2_OK;
}

static int dwc2_dma_mode_init(DWC2_HCD_T *hcd)
{
    uint32_t gahbcfg;

    if (hcd == USBNULL)
    {
        return DWC2_ERR_HW_CONFIG;
    }
    gahbcfg = _dwc0->GAHBCFG;
    gahbcfg &= ~(HSUSBH_GAHBCFG_GlblIntrMsk_Msk |
                 HSUSBH_GAHBCFG_DMAEn_Msk |
                 HSUSBH_GAHBCFG_HBstLen_Msk);
    gahbcfg |= HSUSBH_GAHBCFG_GlblIntrMsk_Msk |
               HSUSBH_GAHBCFG_DMAEn_Msk |
               ((DWC2_AHB_BURST_LENGTH << HSUSBH_GAHBCFG_HBstLen_Pos) &
                HSUSBH_GAHBCFG_HBstLen_Msk);
    _dwc0->GAHBCFG = gahbcfg;
    hcd->dma_enabled = 1U;
    return DWC2_OK;
}

static int dwc2_host_config_init(DWC2_HCD_T *hcd)
{
    if (hcd == USBNULL)
    {
        return DWC2_ERR_HW_CONFIG;
    }
    //_dwc0->HCFG = DWC2_HCFG_VALUE;
    //_dwc0->HFIR = DWC2_HFIR_VALUE;
    USB_debug("DWC2 HCFG=0x%x\n", _dwc0->HCFG);
    return DWC2_OK;
}

static void dwc2_channel_pool_init(DWC2_HCD_T *hcd)
{
    uint32_t i;

    (void)memset(hcd->channel, 0, sizeof(hcd->channel));
    (void)memset(hcd->pipe_pool, 0, sizeof(hcd->pipe_pool));
    for (i = 0U; i < DWC2_ACTIVE_CHANNELS; i++)
    {
        hcd->channel[i].channel_num = (uint8_t)i;
        hcd->channel[i].state = DWC2_CH_IDLE;
    }
}

static void dwc2_interrupt_init(DWC2_HCD_T *hcd)
{
    uint32_t i;
    uint32_t global_w1c;

    (void)hcd;
    _dwc0->HAINTMSK = 0U;
    for (i = 0U; i < DWC2_ACTIVE_CHANNELS; i++)
    {
        _dwc0->CH[i].HCINT = DWC2_HCINT_MASK;
        _dwc0->CH[i].HCINTMSK = 0U;
    }
    global_w1c = HSUSBH_GINTSTS_Sof_Msk |
                 HSUSBH_GINTSTS_DisconnInt_Msk;
    _dwc0->GINTSTS = global_w1c;
    _dwc0->GINTMSK = HSUSBH_GINTMSK_PrtIntMsk_Msk |
                     HSUSBH_GINTMSK_HChIntMsk_Msk |
                     HSUSBH_GINTMSK_DisconnIntMsk_Msk;
}

static void dwc2_dump_registers(void)
{
    uint32_t i;

    DWC2_RH_LOG("DWC2 Host register dump begin\n");
    DWC2_RH_LOG("  GAHBCFG  = 0x%08x\n", _dwc0->GAHBCFG);
    DWC2_RH_LOG("  GRSTCTL  = 0x%08x\n", _dwc0->GRSTCTL);
    DWC2_RH_LOG("  GINTSTS  = 0x%08x\n", _dwc0->GINTSTS);
    DWC2_RH_LOG("  GINTMSK  = 0x%08x\n", _dwc0->GINTMSK);
    DWC2_RH_LOG("  GRXSTSR  = 0x%08x\n", _dwc0->GRXSTSR);
    DWC2_RH_LOG("  GRXFSIZ  = 0x%08x\n", _dwc0->GRXFSIZ);
    DWC2_RH_LOG("  GNPTXFSIZ= 0x%08x\n", _dwc0->GNPTXFSIZ);
    DWC2_RH_LOG("  GNPTXSTS = 0x%08x\n", _dwc0->GNPTXSTS);
    DWC2_RH_LOG("  HPTXFSIZ = 0x%08x\n", _dwc0->HPTXFSIZ);
    DWC2_RH_LOG("  HCFG     = 0x%08x\n", _dwc0->HCFG);
    DWC2_RH_LOG("  HFIR     = 0x%08x\n", _dwc0->HFIR);
    DWC2_RH_LOG("  HFNUM    = 0x%08x\n", _dwc0->HFNUM);
    DWC2_RH_LOG("  HPTXSTS  = 0x%08x\n", _dwc0->HPTXSTS);
    DWC2_RH_LOG("  HAINT    = 0x%08x\n", _dwc0->HAINT);
    DWC2_RH_LOG("  HAINTMSK = 0x%08x\n", _dwc0->HAINTMSK);
    DWC2_RH_LOG("  HPRT     = 0x%08x\n", _dwc0->HPRT);
    DWC2_RH_LOG("  PCGCCTL  = 0x%08x\n", _dwc0->PCGCCTL);

    for (i = 0U; i < DWC2_ACTIVE_CHANNELS; i++)
    {
        DWC2_RH_LOG("  CH[%u]: HCCHAR=0x%08x HCSPLT=0x%08x "
                    "HCINT=0x%08x HCINTMSK=0x%08x\n",
                    i, _dwc0->CH[i].HCCHAR, _dwc0->CH[i].HCSPLT,
                    _dwc0->CH[i].HCINT, _dwc0->CH[i].HCINTMSK);
        DWC2_RH_LOG("        HCTSIZ=0x%08x HCDMA=0x%08x\n",
                    _dwc0->CH[i].HCTSIZ, _dwc0->CH[i].HCDMA);
    }

    DWC2_RH_LOG("DWC2 Host register dump end\n");
}

static void dwc2_channel_program(DWC2_CHANNEL_T *ch,
                                 const DWC2_XFER_DESC_T *desc)
{
    uint32_t channel_num;

    if ((ch == USBNULL) || (desc == USBNULL) ||
        (ch->channel_num >= DWC2_ACTIVE_CHANNELS))
    {
        return;
    }
    channel_num = ch->channel_num;
    _dwc0->CH[channel_num].HCSPLT = desc->hcsplt;
    _dwc0->CH[channel_num].HCTSIZ = desc->hctsiz;
    _dwc0->CH[channel_num].HCDMA = (uint32_t)desc->dma_address;
    _dwc0->CH[channel_num].HCCHAR = desc->hcchar &
                                    ~HSUSBH_HCCHAR_ChEna_Msk;
}

static int dwc2_dma_buffer_range(const uint8_t *buffer, uint32_t length,
                                 uintptr_t dma_address,
                                 uint8_t require_in_alignment,
                                 uintptr_t *cache_start,
                                 uint32_t *cache_length)
{
    uintptr_t start;

    if (length == 0U)
    {
        return DWC2_OK;
    }
    if ((buffer == USBNULL) || ((dma_address & 0x3U) != 0U))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    start = (uintptr_t)buffer;
    if ((start > (UINTPTR_MAX - (uintptr_t)length)) ||
        (dma_address > (UINTPTR_MAX - (uintptr_t)length)))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
#if (NVT_DCACHE_ON == 1)
    {
        uintptr_t line_size = (uintptr_t)__SCB_DCACHE_LINE_SIZE;
        uintptr_t line_mask;
        uintptr_t end;
        uintptr_t aligned_start;
        uintptr_t aligned_end;
        uintptr_t aligned_length;

        if ((line_size == 0U) ||
            ((line_size & (line_size - 1U)) != 0U))
        {
            return DWC2_ERR_HW_CONFIG;
        }
        line_mask = line_size - 1U;
        if ((require_in_alignment != 0U) &&
            (((start & line_mask) != 0U) ||
             (((uintptr_t)length & line_mask) != 0U)))
        {
            return DWC2_ERR_INVALID_PARAM;
        }
        end = start + (uintptr_t)length;
        if (end > (UINTPTR_MAX - line_mask))
        {
            return DWC2_ERR_INVALID_PARAM;
        }
        aligned_start = start & ~line_mask;
        aligned_end = (end + line_mask) & ~line_mask;
        aligned_length = aligned_end - aligned_start;
        if (aligned_length > (uintptr_t)INT32_MAX)
        {
            return DWC2_ERR_INVALID_PARAM;
        }
        if (cache_start != USBNULL)
        {
            *cache_start = aligned_start;
        }
        if (cache_length != USBNULL)
        {
            *cache_length = (uint32_t)aligned_length;
        }
    }
#else
    (void)require_in_alignment;
    (void)cache_start;
    (void)cache_length;
#endif
    return DWC2_OK;
}

static int dwc2_dma_cache_clean(const uint8_t *buffer, uint32_t length)
{
#if (NVT_DCACHE_ON == 1)
    uintptr_t cache_start;
    uint32_t cache_length;
    int ret;

    ret = dwc2_dma_buffer_range(buffer, length, (uintptr_t)buffer, 0U,
                                &cache_start, &cache_length);
    if (ret != DWC2_OK)
    {
        return ret;
    }
    if (length != 0U)
    {
        SCB_CleanDCache_by_Addr((void *)cache_start, (int32_t)cache_length);
    }
#else
    (void)buffer;
    (void)length;
#endif
    return DWC2_OK;
}

static int dwc2_dma_cache_invalidate(const uint8_t *buffer, uint32_t length)
{
#if (NVT_DCACHE_ON == 1)
    uintptr_t cache_start;
    uint32_t cache_length;
    int ret;

    ret = dwc2_dma_buffer_range(buffer, length, (uintptr_t)buffer, 0U,
                                &cache_start, &cache_length);
    if (ret != DWC2_OK)
    {
        return ret;
    }
    if (length != 0U)
    {
        SCB_InvalidateDCache_by_Addr((void *)cache_start,
                                     (int32_t)cache_length);
    }
#else
    (void)buffer;
    (void)length;
#endif
    return DWC2_OK;
}

static void dwc2_channel_quarantine(DWC2_CHANNEL_T *ch,
                                    uint32_t owner_generation)
{
    uint32_t primask;

    primask = dwc2_enter_critical();
    g_dwc2_hcd.transfer_faulted = 1U;
    if ((ch != USBNULL) && (owner_generation != 0U) &&
        (ch->owner_generation == owner_generation))
    {
        g_dwc2_hcd.faulted_utr = ch->utr;
        ch->state = DWC2_CH_HALTING;
        ch->halt_reason = (uint8_t)DWC2_HALT_ERROR;
        ch->halt_generation = owner_generation;
        ch->halt_drained = 1U;
    }
    dwc2_exit_critical(primask);
}

static int dwc2_channel_invalidate_terminal_in(DWC2_CHANNEL_T *ch,
                                                uint32_t owner_generation)
{
    uint8_t *buffer;
    uint32_t actual;
    uint32_t primask;
    int ret;

    if ((ch == USBNULL) || (owner_generation == 0U))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    primask = dwc2_enter_critical();
    if ((ch->owner_generation != owner_generation) ||
        (ch->terminal_claimed == 0U) ||
        (ch->terminal_generation != owner_generation) ||
        (ch->completion_valid == 0U) ||
        (ch->direction != REQ_TYPE_IN) ||
        (ch->completion_actual > ch->requested) ||
        (ch->terminal_cache_generation == owner_generation) ||
        (ch->terminal_cache_invalidated != 0U) ||
        ((ch->completion_actual != 0U) && (ch->buffer == USBNULL)))
    {
        dwc2_exit_critical(primask);
        dwc2_channel_quarantine(ch, owner_generation);
        return DWC2_ERR_HW_CONFIG;
    }
    buffer = ch->buffer;
    actual = ch->completion_actual;
    ch->terminal_cache_generation = owner_generation;
    ch->terminal_cache_invalidated = 1U;
    dwc2_exit_critical(primask);

    ret = dwc2_dma_cache_invalidate(buffer, actual);
    if (ret != DWC2_OK)
    {
        dwc2_channel_quarantine(ch, owner_generation);
    }
    return ret;
}

uint32_t dwc2_channel_actual_length(DWC2_CHANNEL_T *ch)
{
    uint32_t remaining;

    if ((ch == USBNULL) || (ch->channel_num >= DWC2_ACTIVE_CHANNELS))
    {
        return 0U;
    }
    if (ch->completion_valid != 0U)
    {
        return ch->completion_actual;
    }
    remaining = _dwc0->CH[ch->channel_num].HCTSIZ &
                HSUSBH_HCTSIZ_XferSize_Msk;
    return (ch->requested >= remaining) ? (ch->requested - remaining) : 0U;
}

static void dwc2_channel_capture_completion(DWC2_CHANNEL_T *ch,
                                             uint32_t hcint)
{
    uint32_t completed_packets;
    uint32_t hctsiz;
    uint32_t max_packet;

    if ((ch == USBNULL) || (ch->completion_valid != 0U) ||
        (ch->channel_num >= DWC2_ACTIVE_CHANNELS))
    {
        return;
    }
    hctsiz = _dwc0->CH[ch->channel_num].HCTSIZ;
    ch->completion_hcint = hcint;
    ch->completion_remaining_xfer = hctsiz & HSUSBH_HCTSIZ_XferSize_Msk;
    ch->completion_remaining_packets = (uint16_t)((hctsiz &
                                      HSUSBH_HCTSIZ_PktCnt_Msk) >>
                                      HSUSBH_HCTSIZ_PktCnt_Pos);
    if (ch->direction == REQ_TYPE_OUT)
    {
        completed_packets = (ch->submitted_packets >=
                             ch->completion_remaining_packets) ?
                            ((uint32_t)ch->submitted_packets -
                             ch->completion_remaining_packets) : 0U;
        max_packet = ((ch->pipe != USBNULL) &&
                      (ch->pipe->max_packet != 0U)) ?
                     ch->pipe->max_packet : 0U;
        ch->completion_actual = (completed_packets == 0U) ? 0U :
                                (((completed_packets - 1U) * max_packet) +
                                 ch->completion_remaining_xfer);
        if (ch->completion_actual > ch->requested)
        {
            ch->completion_actual = ch->requested;
        }
    }
    else
    {
        ch->completion_actual = (ch->requested >=
                                 ch->completion_remaining_xfer) ?
                                (ch->requested -
                                 ch->completion_remaining_xfer) : 0U;
    }
    ch->completion_valid = 1U;
}

int dwc2_channel_status_to_usbh(uint32_t hcint)
{
    if ((hcint & HSUSBH_HCINT_STALL_Msk) != 0U)
    {
        return USBH_ERR_STALL;
    }
    if ((hcint & HSUSBH_HCINT_BblErr_Msk) != 0U)
    {
        return USBH_ERR_BABBLE_DETECTED;
    }
    if ((hcint & (HSUSBH_HCINT_AHBErr_Msk |
                  HSUSBH_HCINT_XactErr_Msk |
                  HSUSBH_HCINT_FrmOvrun_Msk |
                  HSUSBH_HCINT_DataTglErr_Msk)) != 0U)
    {
        return USBH_ERR_TRANSACTION;
    }
    return USBH_OK;
}

static void dwc2_handle_rx_status(DWC2_HCD_T *hcd)
{
    (void)hcd;
    /* TODO(P2): Handle RX status when slave FIFO mode is selected. */
}

static void dwc2_handle_channel_irq(DWC2_HCD_T *hcd)
{
    uint32_t pending;
    uint32_t i;
    uint32_t hcint;
    uint32_t terminal_hcint;
    uint32_t owner_generation;
    uint32_t primask;
    uint8_t stale;
    uint8_t terminal_cache_failed;
    DWC2_CHANNEL_T *ch;

    if (hcd == USBNULL)
    {
        return;
    }

    pending = _dwc0->HAINT & _dwc0->HAINTMSK;
    for (i = 0U; i < DWC2_ACTIVE_CHANNELS; i++)
    {
        if ((pending & (1UL << i)) == 0U)
        {
            continue;
        }

        ch = &hcd->channel[i];
        hcint = _dwc0->CH[i].HCINT & _dwc0->CH[i].HCINTMSK;
        if (hcint == 0U)
        {
            continue;
        }
        primask = dwc2_enter_critical();
        owner_generation = ch->owner_generation;
        stale = ((owner_generation == 0U) || (ch->pipe == USBNULL) ||
                 (ch->utr == USBNULL) || (ch->pipe->channel != ch)) ?
                1U : 0U;
        if ((stale == 0U) && ((hcint & HSUSBH_HCINT_ChHltd_Msk) != 0U))
        {
            terminal_hcint = hcint |
                             (ch->irq_status & DWC2_HCINT_TERMINAL_LATCH_MASK);
            if ((ch->terminal_claimed != 0U) ||
                ((ch->terminal_generation != 0U) &&
                 (ch->terminal_generation != owner_generation)))
            {
                stale = 1U;
            }
            else
            {
                ch->terminal_claimed = 1U;
                ch->terminal_generation = owner_generation;
            }
        }
        if (stale != 0U)
        {
            ch->stale_irq_count++;
            _dwc0->CH[i].HCINT = hcint;
            dwc2_exit_critical(primask);
            continue;
        }
        ch->irq_status |= hcint;
        if ((hcint & HSUSBH_HCINT_ChHltd_Msk) != 0U)
        {
            terminal_hcint = hcint |
                             (ch->irq_status & DWC2_HCINT_TERMINAL_LATCH_MASK);
        }
        else
        {
            terminal_hcint = 0U;
        }
        dwc2_exit_critical(primask);
        if (hcint != 0U)
        {
            DWC2_XFER_LOG("DWC2 HC IRQ: ch=%u raw=0x%08x HFNUM=0x%08x "
                        "HCCHAR=0x%08x HCTSIZ=0x%08x HPRT=0x%08x\n",
                        i, hcint, _dwc0->HFNUM, _dwc0->CH[i].HCCHAR,
                        _dwc0->CH[i].HCTSIZ, _dwc0->HPRT);
        }
        if ((hcint & HSUSBH_HCINT_ChHltd_Msk) != 0U)
        {
            dwc2_channel_capture_completion(ch, terminal_hcint);
            if ((ch->completion_valid != 0U) && (ch->pipe != USBNULL))
            {
                DWC2_XFER_LOG("DWC2 HC completion: ch=%u ep=%u dir=%u "
                    "raw=0x%08x terminal=0x%08x rem_xfer=%u actual=%u "
                    "submitted_pkt=%u rem_pkt=%u pid=%u xfer_len=%u "
                    "toggle=%u retry=%u ping=%u\n",
                    i, ch->pipe->ep_num, ch->direction, hcint,
                    ch->completion_hcint,
                    ch->completion_remaining_xfer,
                    ch->completion_actual,
                    ch->submitted_packets,
                    ch->completion_remaining_packets,
                    ch->pid,
                    (ch->utr != USBNULL) ? ch->utr->xfer_len : 0U,
                    ch->pipe->data_toggle,
                    ch->pipe->retry_pending,
                    ch->pipe->ping_pending);
            }
        }
        ch->transferred = dwc2_channel_actual_length(ch);
        terminal_cache_failed = 0U;
        if (((hcint & HSUSBH_HCINT_ChHltd_Msk) != 0U) &&
            (ch->direction == REQ_TYPE_IN) &&
            (dwc2_channel_invalidate_terminal_in(ch,
                                                  owner_generation) != DWC2_OK))
        {
            terminal_cache_failed = 1U;
        }
        if (((hcint & DWC2_HCINT_ERROR_MASK) != 0U) ||
            (((hcint & HSUSBH_HCINT_ChHltd_Msk) != 0U) &&
             ((ch->irq_status & DWC2_HCINT_ERROR_MASK) != 0U)))
        {
            DWC2_XFER_LOG("DWC2 HC error: ch=%u raw=0x%08x accumulated=0x%08x "
                "HCCHAR=0x%08x HCTSIZ=0x%08x HCDMA=0x%08x "
                "HPRT=0x%08x\n",
                i, hcint, ch->irq_status, _dwc0->CH[i].HCCHAR,
                _dwc0->CH[i].HCTSIZ, _dwc0->CH[i].HCDMA,
                _dwc0->HPRT);
        }
        if (hcint != 0U)
        {
            _dwc0->CH[i].HCINT = hcint;
            if ((hcint & HSUSBH_HCINT_ChHltd_Msk) != 0U)
            {
                __DMB();
                primask = dwc2_enter_critical();
                if ((ch->owner_generation == owner_generation) &&
                    (ch->terminal_generation == owner_generation) &&
                    ((_dwc0->CH[i].HCINT & HSUSBH_HCINT_ChHltd_Msk) == 0U))
                {
                    ch->halt_drained = 1U;
                }
                dwc2_exit_critical(primask);
                terminal_hcint = hcint |
                                 (ch->irq_status & DWC2_HCINT_TERMINAL_LATCH_MASK);
                ch->irq_status = 0U;
                if (terminal_cache_failed == 0U)
                {
                    dwc2_dispatch_channel_result(ch, terminal_hcint,
                                                 owner_generation);
                }
            }
        }
    }
}

static void dwc2_dispatch_channel_result(DWC2_CHANNEL_T *ch,
                                         uint32_t hcint,
                                         uint32_t owner_generation)
{
    DWC2_SPLIT_RESULT_E split_result;
    uint8_t split_xacterr_retry;

    if ((ch == USBNULL) || (ch->pipe == USBNULL) ||
        (owner_generation == 0U) ||
        (ch->owner_generation != owner_generation) ||
        (ch->terminal_claimed == 0U) ||
        (ch->terminal_generation != owner_generation))
    {
        return;
    }
    if (ch->state == DWC2_CH_HALTING)
    {
        dwc2_xfer_on_channel_halt(ch);
        return;
    }
    split_result = dwc2_split_on_channel_irq(ch, hcint);
    split_xacterr_retry = ((ch->pipe->ep_type == EP_ATTR_TT_INT) &&
                           (split_result == DWC2_SPLIT_TRANSACTION_ERROR) &&
                           (hcint == (HSUSBH_HCINT_ChHltd_Msk |
                                      HSUSBH_HCINT_XactErr_Msk))) ? 1U : 0U;
    /* Keep UART diagnostics out of the split IRQ timing path. */
    if (split_result == DWC2_SPLIT_WAIT_NEXT)
    {
        return;
    }
    if (split_result == DWC2_SPLIT_TRANSACTION_ERROR)
    {
        hcint &= ~(HSUSBH_HCINT_XferCompl_Msk | HSUSBH_HCINT_ACK_Msk |
                   HSUSBH_HCINT_NAK_Msk | HSUSBH_HCINT_NYET_Msk);
        hcint |= HSUSBH_HCINT_XactErr_Msk;
    }
    else if ((split_result == DWC2_SPLIT_TRANSACTION_DONE) &&
             ((hcint & (HSUSBH_HCINT_NAK_Msk |
                        HSUSBH_HCINT_NYET_Msk)) != 0U))
    {
        hcint &= ~HSUSBH_HCINT_XactErr_Msk;
    }
    if (ch->pipe->ep_type == EP_ATTR_TT_CTRL)
    {
        dwc2_ctrl_on_channel_irq(ch, hcint);
    }
    else if (ch->pipe->ep_type == EP_ATTR_TT_BULK)
    {
        dwc2_bulk_on_channel_irq(ch, hcint);
    }
    else if (ch->pipe->ep_type == EP_ATTR_TT_INT)
    {
        dwc2_intr_on_channel_irq(ch, hcint, split_xacterr_retry);
    }
    else if (ch->pipe->ep_type == EP_ATTR_TT_ISO)
    {
        dwc2_iso_on_channel_irq(ch, hcint);
    }
}

static void dwc2_handle_sof_irq(DWC2_HCD_T *hcd)
{
    uint16_t now_uf;
    uint16_t elapsed;

    if (hcd == USBNULL)
    {
        return;
    }
    now_uf = dwc2_periodic_now_uf();
    if (hcd->sof_epoch_valid == 0U)
    {
        hcd->sof_last_uf = now_uf;
        hcd->sof_epoch_valid = 1U;
    }
    else
    {
        elapsed = (now_uf >= hcd->sof_last_uf) ?
                  (uint16_t)(now_uf - hcd->sof_last_uf) :
                  (uint16_t)((DWC2_HFNUM_MODULO - hcd->sof_last_uf) +
                             now_uf);
        hcd->sof_epoch += elapsed;
        hcd->sof_last_uf = now_uf;
    }
    dwc2_periodic_sof_service(now_uf);
    /* Periodic traffic and committed CSPLITs retain priority. */
    dwc2_bulk_retry_sof_service();
}

static void dwc2_sof_mask_update_locked(void)
{
    if ((g_dwc2_hcd.sof_lease_count != 0U) &&
        (g_dwc2_hcd.suspended <= DWC2_PM_DRAINING))
    {
        _dwc0->GINTSTS = HSUSBH_GINTSTS_Sof_Msk;
        _dwc0->GINTMSK |= HSUSBH_GINTMSK_SofMsk_Msk;
    }
    else
    {
        _dwc0->GINTMSK &= ~HSUSBH_GINTMSK_SofMsk_Msk;
    }
}

static void dwc2_sof_lease_set_locked(DWC2_PIPE_T *pipe,
                                      uint8_t reason, uint8_t acquire)
{
    if ((pipe == USBNULL) || ((reason & DWC2_SOF_LEASE_REASON_MASK) == 0U))
    {
        return;
    }
    if (pipe->sof_lease_generation != g_dwc2_hcd.sof_lease_generation)
    {
        if (pipe->sof_lease_reasons != 0U)
        {
            g_dwc2_hcd.sof_lease_anomalies++;
        }
        pipe->sof_lease_reasons = 0U;
        pipe->sof_lease_generation = g_dwc2_hcd.sof_lease_generation;
    }
    if (acquire != 0U)
    {
        if ((pipe->sof_lease_reasons & reason) == 0U)
        {
            if (g_dwc2_hcd.sof_lease_count == 0xFFU)
            {
                g_dwc2_hcd.sof_lease_anomalies++;
                return;
            }
            pipe->sof_lease_reasons |= reason;
            g_dwc2_hcd.sof_lease_count++;
        }
    }
    else
    {
        if ((pipe->sof_lease_reasons & reason) == 0U)
        {
            g_dwc2_hcd.sof_lease_anomalies++;
            return;
        }
        pipe->sof_lease_reasons &= (uint8_t)~reason;
        if (g_dwc2_hcd.sof_lease_count == 0U)
        {
            g_dwc2_hcd.sof_lease_anomalies++;
        }
        else
        {
            g_dwc2_hcd.sof_lease_count--;
        }
    }
}

static void dwc2_sof_lease_reconcile_locked(void)
{
    uint32_t i;
    uint8_t desired;
    DWC2_PIPE_T *pipe;

    for (i = 0U; i < DWC2_MAX_PIPES; i++)
    {
        pipe = &g_dwc2_hcd.pipe_pool[i];
        desired = 0U;
        if ((pipe->in_use != 0U) && (pipe->periodic_registered != 0U))
        {
            desired |= DWC2_SOF_LEASE_PERIODIC;
        }
        if ((pipe->in_use != 0U) && (pipe->active_utr != USBNULL) &&
            (pipe->ep_type == EP_ATTR_TT_BULK) &&
            (pipe->retry_pending != 0U) && (pipe->retry_wait_sof != 0U))
        {
            desired |= DWC2_SOF_LEASE_BULK_RETRY;
        }
        if ((pipe->in_use != 0U) && (pipe->active_utr != USBNULL) &&
            (pipe->split_state != DWC2_SPLIT_NONE))
        {
            desired |= DWC2_SOF_LEASE_SPLIT;
        }
        if ((desired & DWC2_SOF_LEASE_PERIODIC) != 0U)
        {
            dwc2_sof_lease_set_locked(pipe, DWC2_SOF_LEASE_PERIODIC, 1U);
        }
        else if ((pipe->sof_lease_reasons & DWC2_SOF_LEASE_PERIODIC) != 0U)
        {
            dwc2_sof_lease_set_locked(pipe, DWC2_SOF_LEASE_PERIODIC, 0U);
        }
        if ((desired & DWC2_SOF_LEASE_BULK_RETRY) != 0U)
        {
            dwc2_sof_lease_set_locked(pipe, DWC2_SOF_LEASE_BULK_RETRY, 1U);
        }
        else if ((pipe->sof_lease_reasons & DWC2_SOF_LEASE_BULK_RETRY) != 0U)
        {
            dwc2_sof_lease_set_locked(pipe, DWC2_SOF_LEASE_BULK_RETRY, 0U);
        }
        if ((desired & DWC2_SOF_LEASE_SPLIT) != 0U)
        {
            dwc2_sof_lease_set_locked(pipe, DWC2_SOF_LEASE_SPLIT, 1U);
        }
        else if ((pipe->sof_lease_reasons & DWC2_SOF_LEASE_SPLIT) != 0U)
        {
            dwc2_sof_lease_set_locked(pipe, DWC2_SOF_LEASE_SPLIT, 0U);
        }
    }
    dwc2_sof_mask_update_locked();
}

void dwc2_sof_lease_reset(void)
{
    uint32_t i;
    uint32_t primask;

    if (_dwc0 == USBNULL)
    {
        return;
    }
    primask = dwc2_enter_critical();
    g_dwc2_hcd.sof_lease_generation++;
    if (g_dwc2_hcd.sof_lease_generation == 0U)
    {
        g_dwc2_hcd.sof_lease_generation = 1U;
    }
    g_dwc2_hcd.sof_lease_count = 0U;
    g_dwc2_hcd.sof_epoch_valid = 0U;
    for (i = 0U; i < DWC2_MAX_PIPES; i++)
    {
        g_dwc2_hcd.pipe_pool[i].sof_lease_reasons = 0U;
        g_dwc2_hcd.pipe_pool[i].sof_lease_generation = 0U;
    }
    dwc2_sof_mask_update_locked();
    dwc2_exit_critical(primask);
}

void dwc2_periodic_sof_update(void)
{
    uint32_t primask;

    if (_dwc0 == USBNULL)
    {
        return;
    }
    primask = dwc2_enter_critical();
    dwc2_sof_lease_reconcile_locked();
    dwc2_exit_critical(primask);
}

void dwc2_bulk_retry_sof_update(void)
{
    uint32_t primask;

    if (_dwc0 == USBNULL)
    {
        return;
    }
    primask = dwc2_enter_critical();
    dwc2_sof_lease_reconcile_locked();
    dwc2_exit_critical(primask);
}

void dwc2_bulk_retry_defer(DWC2_PIPE_T *pipe)
{
    uint32_t primask;

    if (pipe == USBNULL)
    {
        return;
    }
    primask = dwc2_enter_critical();
    pipe->retry_pending = 1U;
    pipe->retry_wait_sof = 1U;
    pipe->retry_due_sof = g_dwc2_hcd.sof_epoch + 1U;
    dwc2_exit_critical(primask);
    dwc2_bulk_retry_sof_update();
}

static void dwc2_bulk_retry_sof_service(void)
{
    uint32_t scan;
    uint32_t index;
    DWC2_PIPE_T *pipe;

    if ((_dwc0 == USBNULL) || (g_dwc2_hcd.suspended != 0U) ||
        (g_dwc2_hcd.reset_in_progress != 0U) ||
        (g_dwc2_hcd.port_faulted != 0U) ||
        (g_dwc2_hcd.transfer_faulted != 0U) ||
        (g_dwc2_hcd.port_disconnect_pending != 0U) ||
        ((_dwc0->HPRT & (HSUSBH_HPRT_PrtConnSts_Msk |
                         HSUSBH_HPRT_PrtEna_Msk |
                         HSUSBH_HPRT_PrtSusp_Msk |
                         HSUSBH_HPRT_PrtRst_Msk)) !=
         (HSUSBH_HPRT_PrtConnSts_Msk | HSUSBH_HPRT_PrtEna_Msk)))
    {
        return;
    }
    for (scan = 0U; scan < DWC2_MAX_PIPES; scan++)
    {
        index = ((uint32_t)g_dwc2_hcd.nonperiodic_next_pipe + scan) %
                DWC2_MAX_PIPES;
        pipe = &g_dwc2_hcd.pipe_pool[index];
        if ((pipe->in_use != 0U) && (pipe->active_utr != USBNULL) &&
            (pipe->ep_type == EP_ATTR_TT_BULK) &&
            (pipe->direction == REQ_TYPE_IN) &&
            (pipe->timeout_pending == 0U) &&
            (pipe->retry_pending != 0U) &&
            (pipe->retry_wait_sof != 0U) &&
            ((uint32_t)(g_dwc2_hcd.sof_epoch - pipe->retry_due_sof) <
             DWC2_SOF_EPOCH_HALF_RANGE))
        {
            /* At most one attempt per SOF; resource failures retain the lease. */
            g_dwc2_hcd.nonperiodic_next_pipe =
                (uint8_t)((index + 1U) % DWC2_MAX_PIPES);
            (void)dwc2_bulk_retry_start(pipe);
            break;
        }
    }
}

static void dwc2_handle_port_irq(DWC2_HCD_T *hcd)
{
    uint32_t hprt = _dwc0->HPRT;

    dwc2_rh_mailbox_publish(hcd, hprt, hprt & DWC2_PORT_EVENT_MASK, 0U);
    dwc2_hprt_ack_w1c(hprt & DWC2_PORT_EVENT_MASK);
}

static void dwc2_handle_disconnect_irq(DWC2_HCD_T *hcd)
{
    uint32_t hprt = _dwc0->HPRT;

    dwc2_rh_mailbox_publish(hcd, hprt, hprt & DWC2_PORT_EVENT_MASK, 1U);
    dwc2_hprt_ack_w1c(hprt & DWC2_PORT_EVENT_MASK);
}

static int dwc2_rh_debounce(DWC2_HCD_T *hcd)
{
    uint8_t connected;
    uint32_t now;

    connected = (uint8_t)((_dwc0->HPRT & HSUSBH_HPRT_PrtConnSts_Msk) != 0U);
    now = get_ticks();
    if (hcd->port_debounce_active == 0U)
    {
        hcd->port_debounce_active = 1U;
        hcd->port_debounce_state = connected;
        hcd->port_debounce_start = now;
        return DWC2_ERR_NO_RESOURCE;
    }
    if (connected != hcd->port_debounce_state)
    {
        hcd->port_debounce_state = connected;
        hcd->port_debounce_start = now;
        return DWC2_ERR_NO_RESOURCE;
    }
    if ((now - hcd->port_debounce_start) < DWC2_DEBOUNCE_TICKS)
    {
        return DWC2_ERR_NO_RESOURCE;
    }
    hcd->port_debounce_active = 0U;
    DWC2_RH_LOG("DWC2 root port debounce stable: connected=%u elapsed=%u\n",
                connected, now - hcd->port_debounce_start);
    return (connected != 0U) ? DWC2_OK : DWC2_ERR_DISCONNECTED;
}

static int dwc2_rh_get_speed(DWC2_HCD_T *hcd)
{
    uint32_t speed;

    if (hcd == USBNULL)
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    speed = (_dwc0->HPRT & HSUSBH_HPRT_PrtSpd_Msk) >> HSUSBH_HPRT_PrtSpd_Pos;
    if (speed == 0U)
    {
        hcd->port_speed = (uint8_t)SPEED_HIGH;
        return DWC2_OK;
    }
    if (speed == 1U)
    {
        hcd->port_speed = (uint8_t)SPEED_FULL;
        return DWC2_OK;
    }
    if (speed == 2U)
    {
        hcd->port_speed = (uint8_t)SPEED_LOW;
        return DWC2_OK;
    }
    return DWC2_ERR_HW_CONFIG;
}

static int dwc2_rh_connect_device(DWC2_HCD_T *hcd)
{
    UDEV_T *udev;
    int cleanup_status;
    int ret;

    hcd->port_retry_without_reset = 0U;
    if (dwc2_rh_device_list_valid() == 0)
    {
        hcd->port_faulted = 1U;
        return USBH_ERR_BUSY;
    }
    udev = dwc2_rh_find_device();
    if (udev != USBNULL)
    {
        cleanup_status = disconnect_device_checked(udev);
        if (cleanup_status != USBH_OK)
        {
            hcd->port_faulted = 1U;
            return USBH_ERR_BUSY;
        }
    }

    udev = alloc_device();
    if (udev == USBNULL)
    {
        hcd->port_connected = 0U;
        hcd->port_debounce_active = 0U;
        hcd->port_retry_without_reset = 1U;
        return DWC2_ERR_NO_RESOURCE;
    }
    /* Publish the controller identity before any early error can tear down. */
    udev->parent = USBNULL;
    udev->port_num = 1U;
    udev->hc_driver = &dwc2_driver;
    ret = dwc2_rh_get_speed(hcd);
    if (ret != DWC2_OK)
    {
        USB_error("DWC2 invalid root port speed: HPRT=0x%x\n", _dwc0->HPRT);
        cleanup_status = disconnect_device_checked(udev);
        hcd->port_connected = 0U;
        hcd->port_debounce_active = 0U;
        if (cleanup_status != USBH_OK)
        {
            hcd->port_faulted = 1U;
            return USBH_ERR_BUSY;
        }
        return ret;
    }
    if ((_dwc0->HPRT & (HSUSBH_HPRT_PrtConnSts_Msk |
                         HSUSBH_HPRT_PrtEna_Msk)) !=
        (HSUSBH_HPRT_PrtConnSts_Msk | HSUSBH_HPRT_PrtEna_Msk))
    {
        cleanup_status = disconnect_device_checked(udev);
        hcd->port_connected = 0U;
        hcd->port_debounce_active = 0U;
        if (cleanup_status != USBH_OK)
        {
            hcd->port_faulted = 1U;
            return USBH_ERR_BUSY;
        }
        return DWC2_ERR_NO_RESOURCE;
    }
    udev->speed = (SPEED_E)hcd->port_speed;
    DWC2_RH_LOG("DWC2 root device allocated: speed=%u HPRT=0x%x\n",
                (uint32_t)udev->speed, _dwc0->HPRT);
    ret = connect_device(udev);
    if (ret < 0)
    {
        USB_error("DWC2 connect_device error! [%d]\n", ret);
        if (((ret == DWC2_ERR_NO_RESOURCE) ||
             (ret == USBH_ERR_MEMORY_OUT)) &&
            (udev->address_assigned == 0U))
        {
            hcd->port_retry_without_reset = 1U;
        }
        cleanup_status = disconnect_device_checked(udev);
        hcd->port_connected = 0U;
        hcd->port_debounce_active = 0U;
        if (cleanup_status != USBH_OK)
        {
            hcd->port_faulted = 1U;
            hcd->port_retry_without_reset = 0U;
            DWC2_RH_LOG("DWC2 root port faulted; retaining UDEV/UTR\n");
            return USBH_ERR_BUSY;
        }
        return ret;
    }
    return DWC2_OK;
}

static void dwc2_rh_disconnect_device(DWC2_HCD_T *hcd)
{
    UDEV_T *udev;
    uint32_t u32Scan;

    if (dwc2_rh_device_list_valid() == 0)
    {
        hcd->port_faulted = 1U;
        dwc2_rh_set_state(hcd, DWC2_RH_FAULTED);
        return;
    }
    for (u32Scan = 0U; u32Scan < DMA_MEM_UNIT_NUM; u32Scan++)
    {
        udev = dwc2_rh_find_device();
        if (udev == USBNULL)
        {
            break;
        }
        if (disconnect_device_checked(udev) != USBH_OK)
        {
            hcd->port_faulted = 1U;
            dwc2_rh_set_state(hcd, DWC2_RH_FAULTED);
            return;
        }
    }
    if ((dwc2_rh_find_device() != USBNULL) ||
        (g_dwc2_hcd.transfer_faulted != 0U) ||
        (g_dwc2_hcd.faulted_utr != USBNULL))
    {
        hcd->port_faulted = 1U;
        dwc2_rh_set_state(hcd, DWC2_RH_FAULTED);
        return;
    }
    hcd->port_connected = 0U;
    hcd->port_physical_connected = 0U;
    hcd->port_enumeration_active = 0U;
    hcd->port_enumeration_retry_pending = 0U;
    hcd->port_retry_without_reset = 0U;
    hcd->port_faulted = 0U;
    hcd->hfir_configured = 0U;
    hcd->port_debounce_active = 0U;
    dwc2_pm_disconnected();
    DWC2_RH_LOG("DWC2 root device disconnected: HPRT=0x%x\n", _dwc0->HPRT);
}

/**
 * @brief Reject an overlong/cyclic global list before searching root owners.
 * @return Nonzero only if the complete list fits the allocator's unit bound.
 * @details A bounded root search must not mistake a hidden owner for absence.
 */
static int dwc2_rh_device_list_valid(void)
{
    const UDEV_T *psDevice;
    uint32_t u32Scan;

    psDevice = g_udev_list;
    for (u32Scan = 0U; (u32Scan < DMA_MEM_UNIT_NUM) &&
         (psDevice != USBNULL); u32Scan++)
    {
        psDevice = psDevice->next;
    }
    return (psDevice == USBNULL) ? 1 : 0;
}

static UDEV_T *dwc2_rh_find_device(void)
{
    UDEV_T *udev = g_udev_list;
    uint32_t u32Scan;

    for (u32Scan = 0U; (u32Scan < DMA_MEM_UNIT_NUM) &&
         (udev != USBNULL); u32Scan++)
    {
        if ((udev->parent == USBNULL) && (udev->port_num == 1U) &&
            (udev->hc_driver == &dwc2_driver))
        {
            return udev;
        }
        udev = udev->next;
    }
    return USBNULL;
}

static void dwc2_hprt_ack_w1c(uint32_t clear_w1c)
{
    uint32_t hprt;
    uint32_t control;

    hprt = _dwc0->HPRT;
    control = hprt & (HSUSBH_HPRT_PrtPwr_Msk |
                      HSUSBH_HPRT_PrtSusp_Msk |
                      HSUSBH_HPRT_PrtRes_Msk |
                      HSUSBH_HPRT_PrtRst_Msk |
                      HSUSBH_HPRT_PrtTstCtl_Msk);
    _dwc0->HPRT = control | (clear_w1c & DWC2_HPRT_W1C_MASK);
}

static void dwc2_hprt_command(uint32_t set_control,
                              uint32_t clear_control,
                              uint32_t clear_w1c)
{
    const uint32_t control_mask = HSUSBH_HPRT_PrtPwr_Msk |
                                  HSUSBH_HPRT_PrtSusp_Msk |
                                  HSUSBH_HPRT_PrtRes_Msk |
                                  HSUSBH_HPRT_PrtRst_Msk |
                                  HSUSBH_HPRT_PrtTstCtl_Msk;
    uint32_t control;

    control = _dwc0->HPRT & control_mask;
    control &= ~(clear_control & control_mask);
    control |= set_control & control_mask;
    _dwc0->HPRT = control | (clear_w1c & DWC2_HPRT_W1C_MASK);
}
