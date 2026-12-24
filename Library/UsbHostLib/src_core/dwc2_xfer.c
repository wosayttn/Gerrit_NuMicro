/**************************************************************************//**
 * @file     dwc2_xfer.c
 * @brief    DWC2 pipe, queue, Control and Bulk transfer scaffold.
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

#include "dwc2_internal.h"
#include "hub.h"
#include <string.h>


#define DWC2_CTRL_PID_DATA0          (0U)
#define DWC2_CTRL_PID_DATA1          (2U)
#define DWC2_CTRL_PID_SETUP          (3U)
#define DWC2_CTRL_INITIAL_MAX_PACKET (8U)
#define DWC2_POLICY_RETRY            (1U)
#define DWC2_POLICY_COMPLETE         (2U)
#define DWC2_POLICY_TERMINAL         (3U)
#define DWC2_POLICY_PING_ACK         (4U)
#define DWC2_POLICY_NEXT_CHUNK       (5U)
#define DWC2_BULK_MAX_PACKET_COUNT   (1023U)
#define DWC2_BULK_MAX_XFER_SIZE      (0x7FFFFUL)
#define DWC2_CTRL_MAX_PACKET_COUNT   (1023U)
#define DWC2_CTRL_MAX_XFER_SIZE      (0x7FFFFUL)

static DWC2_PIPE_T *dwc2_pipe_alloc(void);
static void dwc2_pipe_decode_endpoint(DWC2_PIPE_T *pipe);
static uint32_t dwc2_bulk_hcchar(const DWC2_PIPE_T *pipe);

static int dwc2_ctrl_start_setup(DWC2_PIPE_T *pipe);
static int dwc2_ctrl_start_data(DWC2_PIPE_T *pipe);
static int dwc2_ctrl_start_status(DWC2_PIPE_T *pipe);
static void dwc2_ctrl_advance(DWC2_CHANNEL_T *ch, uint32_t hcint);
static int dwc2_ctrl_retry(DWC2_CHANNEL_T *ch, uint32_t hcint);
static uint32_t dwc2_xfer_enter_critical(void);
static void dwc2_xfer_exit_critical(uint32_t primask);
static void dwc2_log_completion_post_policy(DWC2_PIPE_T *pipe,
                                             DWC2_CHANNEL_T *ch,
                                             int status,
                                             uint8_t decision);
static uint32_t dwc2_ctrl_hcchar(const DWC2_PIPE_T *pipe,
                                  uint8_t direction);
static int dwc2_ctrl_start_stage(DWC2_PIPE_T *pipe,
                                  uint8_t stage,
                                  uint8_t *buffer,
                                  uint32_t length,
                                  uint8_t direction,
                                  uint8_t pid);
static void dwc2_ctrl_finish(DWC2_PIPE_T *pipe, int status);
static void dwc2_ctrl_finish_ex(DWC2_PIPE_T *pipe, int status,
                                uint8_t queue_callback);

static int dwc2_bulk_start(DWC2_PIPE_T *pipe);
static int dwc2_bulk_start_ping(DWC2_PIPE_T *pipe);
static void dwc2_bulk_update_toggle(DWC2_PIPE_T *pipe,
                                    DWC2_CHANNEL_T *ch);
static uint32_t dwc2_record_completion_actual(DWC2_PIPE_T *pipe,
                                               DWC2_CHANNEL_T *ch);
static int dwc2_bulk_retry(DWC2_CHANNEL_T *ch, uint32_t hcint);
static void dwc2_bulk_finish(DWC2_PIPE_T *pipe, int status);
static void dwc2_bulk_finish_ex(DWC2_PIPE_T *pipe, int status,
                                uint8_t queue_callback);
static void dwc2_bulk_finish_core(DWC2_PIPE_T *pipe, int status,
                                  uint8_t queue_callback, uint8_t kick_next);
static void dwc2_bulk_retry_stop(DWC2_PIPE_T *pipe);

static void dwc2_cancel_pipe(DWC2_PIPE_T *pipe, int status,
                             uint8_t queue_callback);

static int dwc2_halt_status(DWC2_HALT_REASON_E reason)
{
    return (reason == DWC2_HALT_TIMEOUT) ? USBH_ERR_TIMEOUT :
           ((reason == DWC2_HALT_CANCEL) ? USBH_ERR_ABORT :
            USBH_ERR_TRANSFER);
}

static uint32_t dwc2_xfer_enter_critical(void)
{
    return dwc2_enter_critical();
}

static void dwc2_xfer_exit_critical(uint32_t primask)
{
    dwc2_exit_critical(primask);
}

static void dwc2_log_completion_post_policy(DWC2_PIPE_T *pipe,
                                             DWC2_CHANNEL_T *ch,
                                             int status,
                                             uint8_t decision)
{
    UTR_T *utr;
    uint32_t channel_num;
    uint32_t xfer_len;
    uint32_t toggle;
    uint32_t retry_pending;
    uint32_t ping_pending;

    if (pipe == USBNULL)
    {
        return;
    }
    utr = pipe->active_utr;
    channel_num = (ch == USBNULL) ? 0xFFU : ch->channel_num;
    xfer_len = (utr == USBNULL) ? 0U : utr->xfer_len;
    toggle = pipe->data_toggle;
    retry_pending = pipe->retry_pending;
    ping_pending = pipe->ping_pending;
    DWC2_XFER_LOG("DWC2 completion post: ch=%u ep=%u dir=%u status=%d "
                  "xfer_len=%u toggle=%u retry=%u ping=%u decision=%u\n",
                  channel_num, pipe->ep_num, pipe->direction, status,
                  xfer_len, toggle, retry_pending, ping_pending, decision);
}

/**
 * @brief Get an exact owned mapping or publish a validated quiet candidate.
 * @param[in] udev Device owning the endpoint.
 * @param[in] ep Endpoint whose mapping is borrowed or installed.
 * @return An owned pipe, or NULL on invalid ownership, fault or exhaustion.
 * @details Current live routes are never refreshed. New route/TT mappings are
 *          published under the IRQ lock. Endpoint policy remains in admission
 *          so invalid/unsupported endpoints keep their original error codes.
 */
DWC2_PIPE_T *dwc2_pipe_get(UDEV_T *udev, EP_INFO_T *ep)
{
    DWC2_PIPE_T *pipe;
    uint32_t primask;
    uint32_t u32Scan;

    if ((udev == USBNULL) || (ep == USBNULL))
    {
        return USBNULL;
    }
    primask = dwc2_enter_critical();
    /* A failed halt may still own DMA. Ordinary deferred callbacks do not. */
    if ((usbh_device_can_submit(udev) == 0) ||
        (g_dwc2_hcd.transfer_faulted != 0U) ||
        (g_dwc2_hcd.faulted_utr != USBNULL))
    {
        dwc2_exit_critical(primask);
        return USBNULL;
    }
    if (ep->hw_pipe != USBNULL)
    {
        pipe = (DWC2_PIPE_T *)ep->hw_pipe;
        /* Prove pool membership before dereferencing a borrowed mapping. */
        for (u32Scan = 0U; u32Scan < DWC2_MAX_PIPES; u32Scan++)
        {
            if (pipe == &g_dwc2_hcd.pipe_pool[u32Scan])
            {
                break;
            }
        }
        if ((u32Scan == DWC2_MAX_PIPES) || (pipe->in_use == 0U) ||
            (pipe->udev != udev) || (pipe->ep != ep))
        {
            dwc2_exit_critical(primask);
            return USBNULL;
        }
        /* A callback may append a second UTR while the first waits for CSPLIT.
         * Refresh clears TT/action state, so reuse the current route unchanged. */
           if ((g_dwc2_hcd.topology_generation == 0U) ||
              ((pipe->route_generation != g_dwc2_hcd.topology_generation) &&
               (dwc2_pipe_refresh_route(pipe) != DWC2_OK)))
        {
            dwc2_exit_critical(primask);
            return USBNULL;
        }
        dwc2_exit_critical(primask);
        return pipe;
    }
    dwc2_exit_critical(primask);
    pipe = dwc2_pipe_alloc();
    if (pipe == USBNULL)
    {
        return USBNULL;
    }
    primask = dwc2_enter_critical();
    /* Publish only our candidate, never overwrite a mapping installed by IRQ. */
    if ((ep->hw_pipe != USBNULL) || (pipe->in_use == 0U) ||
        (usbh_device_can_submit(udev) == 0))
    {
        dwc2_exit_critical(primask);
        dwc2_pipe_put(pipe);
        return USBNULL;
    }
    pipe->udev = udev;
    pipe->ep = ep;
    dwc2_pipe_decode_endpoint(pipe);
    /* Refresh resolves live TT metadata while locked. Do not run endpoint
     * policy here: submit still owns its existing INVALID/NOT_SUPPORTED code. */
    if ((dwc2_pipe_refresh_route(pipe) != DWC2_OK) ||
        ((dwc2_split_required(pipe) != 0) &&
         ((pipe->tt.metadata_valid == 0U) ||
          (pipe->tt.topology_generation != g_dwc2_hcd.topology_generation) ||
          (pipe->tt.hub_metadata_generation == 0U) ||
          (pipe->tt.hub_address != pipe->route.tt_hub_address) ||
          (pipe->tt.port_address != pipe->route.tt_port_address))))
    {
        dwc2_exit_critical(primask);
        dwc2_pipe_put(pipe);
        return USBNULL;
    }
    ep->hw_pipe = pipe;
    dwc2_exit_critical(primask);
    return pipe;
}

/**
 * @brief Rebuild a route only when its exact storage is ownerless.
 * @param[in] pipe Pipe with a live device identity.
 * @return DWC2_OK, a topology error, or USBH_ERR_BUSY for retained ownership.
 * @details Publication is IRQ-atomic; real remove/reset preflight is separate.
 */
int dwc2_pipe_refresh_route(DWC2_PIPE_T *pipe)
{
    DWC2_ROUTE_SNAPSHOT_T route;
    UDEV_T *device;
    UDEV_T *hub_device;
    HUB_DEV_T *hub;
    HUB_DEV_T *visited[MAX_HUB_DEVICE];
    uint32_t depth;
    uint32_t index;
    uint32_t primask;

    if ((pipe == USBNULL) || (pipe->udev == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    (void)memset(&route, 0, sizeof(route));
    device = pipe->udev;
    if (device->speed > SPEED_HIGH)
    {
        return DWC2_ERR_TOPOLOGY;
    }
    if (device->parent == USBNULL)
    {
        if (device->port_num != 1U)
        {
            return DWC2_ERR_TOPOLOGY;
        }
        route.route = DWC2_ROUTE_ROOT_DIRECT;
        route.device_speed = (uint8_t)device->speed;
    }
    else
    {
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
            route.port_path[depth] = device->port_num;
            route.depth = (uint8_t)(depth + 1U);
              if (((pipe->udev->speed == SPEED_FULL) ||
                  (pipe->udev->speed == SPEED_LOW)) &&
                 (route.route == DWC2_ROUTE_INVALID) &&
                (hub_device->speed == SPEED_HIGH))
            {
                route.route = DWC2_ROUTE_FSLS_SPLIT;
                route.tt_hub_address = hub_device->dev_num;
                route.tt_port_address = device->port_num;
            }
            device = hub_device;
            if (device->parent == USBNULL)
            {
                break;
            }
        }
        if (device->parent != USBNULL)
        {
            return DWC2_ERR_TOPOLOGY;
        }
        route.device_speed = (uint8_t)pipe->udev->speed;
        if (route.route == DWC2_ROUTE_INVALID)
        {
            route.route = (pipe->udev->speed == SPEED_HIGH) ?
                          DWC2_ROUTE_HS_CHILD_DIRECT : DWC2_ROUTE_FSLS_DIRECT;
        }
    }
    primask = dwc2_enter_critical();
    if ((g_dwc2_hcd.topology_generation == 0U) ||
        (g_dwc2_hcd.transfer_faulted != 0U) ||
        (g_dwc2_hcd.faulted_utr != USBNULL) ||
        (dwc2_pipe_route_idle_locked(pipe) == 0))
    {
        dwc2_exit_critical(primask);
        return USBH_ERR_BUSY;
    }
    pipe->route = route;
    pipe->route_generation = g_dwc2_hcd.topology_generation;
    (void)memset(&pipe->tt, 0, sizeof(pipe->tt));
    pipe->split_admission_disabled = 0U;
    dwc2_split_pipe_init(pipe);
    dwc2_exit_critical(primask);
    return DWC2_OK;
}

int dwc2_pipe_admit_direct(DWC2_PIPE_T *pipe)
{
    if (pipe == USBNULL)
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    /* Arm/dispatch is read-only: never repair a snapshot with retained owners. */
    if ((g_dwc2_hcd.topology_generation == 0U) ||
        (pipe->route_generation != g_dwc2_hcd.topology_generation))
    {
        return DWC2_ERR_TOPOLOGY;
    }
    if (pipe->route.route == DWC2_ROUTE_FSLS_SPLIT)
    {
        return dwc2_split_validate_pipe(pipe);
    }
    return (pipe->route.route == DWC2_ROUTE_INVALID) ?
           DWC2_ERR_TOPOLOGY : DWC2_OK;
}

/**
 * @brief Classify a live device against a topology event without changing it.
 * @param[in] psEvent Scope, or NULL for a private whole-controller reset.
 * @param[in] psDevice Identity whose complete ancestry must be valid.
 * @return One if affected, zero if unrelated, minus one for malformed ancestry.
 * @details At most eight parent edges. PORT compares the ancestor edge, not the
 *          leaf port. Even a match must reach a valid root; cycles fail closed.
 */
int dwc2_topology_device_scope(const USBH_TOPOLOGY_EVENT_T *psEvent,
                              const UDEV_T *psDevice)
{
    const HUB_DEV_T *psParent;
    const UDEV_T *psParentDevice;
    uint32_t u32Depth;
    int i32Affected = (psEvent == USBNULL) ? 1 : 0;

    if ((psDevice == USBNULL) || (psDevice->hc_driver != &dwc2_driver))
    {
        return -1;
    }
    for (u32Depth = 0U; u32Depth <= MAX_HUB_DEVICE; u32Depth++)
    {
        if ((psEvent != USBNULL) &&
            (psEvent->kind == USBH_TOPOLOGY_DEVICE_REMOVE_BEGIN) &&
            (psDevice == psEvent->device))
        {
            i32Affected = 1;
        }
        psParent = psDevice->parent;
        if (psParent == USBNULL)
        {
            return (psDevice->port_num == 1U) ? i32Affected : -1;
        }
        if ((u32Depth == MAX_HUB_DEVICE) || (psParent->iface == USBNULL) ||
            (psParent->iface->context != psParent) ||
            (psParent->iface->udev == USBNULL) || (psDevice->port_num == 0U) ||
            (psDevice->port_num > psParent->bNbrPorts))
        {
            return -1;
        }
        psParentDevice = psParent->iface->udev;
        if (psParentDevice->hc_driver != &dwc2_driver)
        {
            return -1;
        }
        if ((psEvent != USBNULL) && (psParentDevice == psEvent->hub) &&
            ((psEvent->kind == USBH_TOPOLOGY_HUB_METADATA_READY) ||
             ((psEvent->kind == USBH_TOPOLOGY_PORT_RESET_BEGIN) &&
              (psDevice->port_num == psEvent->port))))
        {
            i32Affected = 1;
        }
        psDevice = psParentDevice;
    }
    return -1;
}

/**
 * @brief Classify a retained pipe only after proving fixed-pool membership.
 * @param[in] psEvent Scope, or NULL for whole-controller reset.
 * @param[in] psPipe Borrowed owner pointer, not dereferenced before validation.
 * @return Device scope, or minus one for a stale/out-of-pool/unused owner.
 * @details A fixed sixteen-slot identity scan rejects detached action, channel
 *          and periodic owners instead of interpreting them as unrelated.
 */
int dwc2_topology_pipe_scope(const USBH_TOPOLOGY_EVENT_T *psEvent,
                            const DWC2_PIPE_T *psPipe)
{
    uint32_t u32Scan;

    for (u32Scan = 0U; u32Scan < DWC2_MAX_PIPES; u32Scan++)
    {
        if (psPipe == &g_dwc2_hcd.pipe_pool[u32Scan])
        {
            return (psPipe->in_use != 0U) ?
                   dwc2_topology_device_scope(psEvent, psPipe->udev) : -1;
        }
    }
    return -1;
}

/**
 * @brief Check scalar pipe ownership without releasing anything.
 * @param[in] psPipe Live pool slot.
 * @return One only if all forward owners and periodic reservations are quiet.
 * @details Reverse channels, actions and deferred lists are checked separately.
 */
static int dwc2_pipe_route_quiet(const DWC2_PIPE_T *psPipe)
{
    return ((psPipe->channel == USBNULL) && (psPipe->active_utr == USBNULL) &&
            (psPipe->queue_head == USBNULL) && (psPipe->queue_tail == USBNULL) &&
            (psPipe->split_state == DWC2_SPLIT_NONE) &&
            (psPipe->split_abort_pending == 0U) &&
            (psPipe->periodic_dispatch_refs == 0U) &&
            (psPipe->periodic_registered == 0U) && (psPipe->periodic_reserved == 0U) &&
            (psPipe->periodic_next == USBNULL) && (psPipe->periodic_ops == USBNULL) &&
            (psPipe->periodic_unregister_pending == 0U) &&
            (psPipe->periodic_pipe_put_pending == 0U) &&
            (psPipe->retry_pending == 0U) && (psPipe->retry_wait_sof == 0U) &&
            (psPipe->ping_pending == 0U) && (psPipe->deadline_active == 0U) &&
            (psPipe->timeout_pending == 0U) && (psPipe->sof_lease_reasons == 0U)) ? 1 : 0;
}

/**
 * @brief Reject affected or unclassifiable retained UTR identities.
 * @param[in] psEvent Scope, or NULL for all controller owners.
 * @param[in] psUtr Optional retained request.
 * @return USBH_OK only for NULL or a provably unrelated owner.
 * @details Missing device/endpoint identities fail closed; no callback runs.
 */
static int dwc2_topology_utr_idle(const USBH_TOPOLOGY_EVENT_T *psEvent,
                                 const UTR_T *psUtr)
{
    if (psUtr == USBNULL)
    {
        return USBH_OK;
    }
    return ((psUtr->ep != USBNULL) &&
            (dwc2_topology_device_scope(psEvent, psUtr->udev) == 0)) ?
           USBH_OK : USBH_ERR_BUSY;
}

/**
 * @brief Validate deferred lists without mutating their links or flags.
 * @param[in] psEvent Event scope, or NULL for whole-controller reset.
 * @return USBH_OK only when all retained identities are unrelated and bounded.
 * @details Allocator-bounded completion/reap walks also verify completion tail
 *          and count, so detached or cyclic owners cannot masquerade as idle.
 */
static int dwc2_topology_pending_idle(const USBH_TOPOLOGY_EVENT_T *psEvent)
{
    const UTR_T *psUtr;
    const UTR_T *psLast;
    uint32_t u32List;
    uint32_t u32Scan;

    if (((g_dwc2_hcd.transfer_faulted != 0U) &&
         (g_dwc2_hcd.faulted_utr == USBNULL)) ||
        (dwc2_topology_utr_idle(psEvent,
                              (const UTR_T *)g_dwc2_hcd.faulted_utr) != USBH_OK) ||
        (dwc2_topology_utr_idle(psEvent, g_dwc2_hcd.callback_scope_utr) != USBH_OK))
    {
        return USBH_ERR_BUSY;
    }
    for (u32List = 0U; u32List < 2U; u32List++)
    {
        psLast = USBNULL;
        psUtr = (u32List == 0U) ?
                (const UTR_T *)g_dwc2_hcd.completion_head_utr : g_dwc2_hcd.iso_reap_head;
        for (u32Scan = 0U; (u32Scan < DMA_MEM_UNIT_NUM) &&
             (psUtr != USBNULL); u32Scan++)
        {
            if (dwc2_topology_utr_idle(psEvent, psUtr) != USBH_OK)
            {
                return USBH_ERR_BUSY;
            }
            psLast = psUtr;
            psUtr = psUtr->next;
        }
        if ((psUtr != USBNULL) ||
            ((u32List == 0U) && ((psLast != g_dwc2_hcd.completion_tail_utr) ||
                                (u32Scan != g_dwc2_hcd.completion_count))))
        {
            return USBH_ERR_BUSY;
        }
    }
    return USBH_OK;
}

/**
 * @brief Prove a route may be rebuilt without rewriting a retained owner.
 * @param[in] psPipe Pipe being refreshed or initialized.
 * @return One if this exact storage has no forward or reverse owners.
 * @details Caller holds the IRQ lock. No old device/endpoint is dereferenced.
 *          Deferred callbacks retain UTRs, not route storage. Real topology
 *          removal/reset keeps its separate subtree pending-owner preflight.
 */
int dwc2_pipe_route_idle_locked(const DWC2_PIPE_T *psPipe)
{
    const DWC2_PIPE_T *psPeriodic;
    uint32_t u32Scan;
    uint32_t u32Pool;

    if ((psPipe == USBNULL) || (dwc2_pipe_route_quiet(psPipe) == 0) ||
        (dwc2_split_pipe_is_idle(psPipe) == 0))
    {
        return 0;
    }
    for (u32Scan = 0U; u32Scan < DWC2_MAX_CHANNELS; u32Scan++)
    {
        if (g_dwc2_hcd.channel[u32Scan].pipe == psPipe)
        {
            return 0;
        }
    }
    psPeriodic = g_dwc2_hcd.periodic.pipe_list;
    for (u32Scan = 0U; (u32Scan < DWC2_MAX_PIPES) &&
         (psPeriodic != USBNULL); u32Scan++)
    {
        if (psPeriodic == psPipe)
        {
            return 0;
        }
        /* Prove identity before reading a possibly detached list node. */
        for (u32Pool = 0U; u32Pool < DWC2_MAX_PIPES; u32Pool++)
        {
            if (psPeriodic == &g_dwc2_hcd.pipe_pool[u32Pool])
            {
                break;
            }
        }
        if ((u32Pool == DWC2_MAX_PIPES) || (psPeriodic->in_use != 1U) ||
            (psPeriodic->periodic_registered != 1U))
        {
            return 0;
        }
        psPeriodic = psPeriodic->periodic_next;
    }
    /* A nonterminating/corrupt list cannot prove storage quiescence. */
    if (psPeriodic != USBNULL)
    {
        return 0;
    }
    return 1;
}

/**
 * @brief Preflight and invalidate only ownerless routes in one atomic window.
 * @param[in] psEvent Scope, or NULL for a checked controller-wide reset.
 * @return USBH_OK on commit; BUSY leaves every snapshot and epoch unchanged.
 * @details Pool/ancestor/action/channel scans are fixed-bounded; retained UTR
 *          lists use the allocator bound. No drain, UART, wait or MMIO occurs.
 */
static int dwc2_topology_commit(const USBH_TOPOLOGY_EVENT_T *psEvent)
{
    DWC2_PIPE_T *pipe;
    const DWC2_CHANNEL_T *psChannel;
    const DWC2_PIPE_T *psPeriodic;
    const UTR_T *psUtr;
    uint32_t u32Mask = 0U;
    uint32_t u32Scan;
    uint32_t u32Queued;
    uint32_t u32Primask;
    int i32Scope;
    int i32Ret = USBH_ERR_BUSY;

    if (dwc2_topology_context_ready() == 0)
    {
        return USBH_ERR_BUSY;
    }
    u32Primask = dwc2_enter_critical();
    if ((g_dwc2_hcd.callback_scope_active != 0U) ||
        (dwc2_topology_pending_idle(psEvent) != USBH_OK) ||
        (dwc2_split_topology_idle(psEvent) == 0))
    {
        goto topology_exit;
    }
    for (u32Scan = 0U; u32Scan < DWC2_MAX_PIPES; u32Scan++)
    {
        pipe = &g_dwc2_hcd.pipe_pool[u32Scan];
        if (pipe->in_use == 0U)
        {
            /* Like allocation, unused slots may retain retired identities.
             * Never dereference them; reverse/shared owners are checked below. */
            if (dwc2_pipe_route_quiet(pipe) == 0)
            {
                goto topology_exit;
            }
            continue;
        }
        i32Scope = dwc2_topology_device_scope(psEvent, pipe->udev);
        if ((i32Scope < 0) || (pipe->ep == USBNULL) ||
            ((i32Scope != 0) && (dwc2_pipe_route_quiet(pipe) == 0)))
        {
            goto topology_exit;
        }
        if (i32Scope != 0)
        {
            u32Mask |= 1UL << u32Scan;
        }
        /* Queues may not hide a different or malformed device owner. */
        psUtr = pipe->queue_head;
        for (u32Queued = 0U; (u32Queued < DMA_MEM_UNIT_NUM) &&
             (psUtr != USBNULL); u32Queued++)
        {
            if ((psUtr->udev != pipe->udev) || (psUtr->ep != pipe->ep))
            {
                goto topology_exit;
            }
            psUtr = psUtr->next;
        }
        if ((psUtr != USBNULL) ||
            ((pipe->active_utr != USBNULL) &&
             ((pipe->active_utr->udev != pipe->udev) ||
              (pipe->active_utr->ep != pipe->ep))) ||
            ((pipe->queue_tail != USBNULL) &&
             ((pipe->queue_tail->udev != pipe->udev) ||
              (pipe->queue_tail->ep != pipe->ep))))
        {
            goto topology_exit;
        }
    }
    for (u32Scan = 0U; u32Scan < DWC2_MAX_CHANNELS; u32Scan++)
    {
        psChannel = &g_dwc2_hcd.channel[u32Scan];
        if (((psChannel->pipe != USBNULL) &&
               (dwc2_topology_pipe_scope(psEvent, psChannel->pipe) != 0)) ||
            (dwc2_topology_utr_idle(psEvent, psChannel->utr) != USBH_OK) ||
            ((psChannel->pipe != USBNULL) && (psChannel->utr == USBNULL)) ||
            ((psChannel->state != DWC2_CH_IDLE) &&
             ((psChannel->pipe == USBNULL) || (psChannel->utr == USBNULL))))
        {
            goto topology_exit;
        }
    }
    psPeriodic = g_dwc2_hcd.periodic.pipe_list;
    for (u32Scan = 0U; (u32Scan < DWC2_MAX_PIPES) &&
         (psPeriodic != USBNULL); u32Scan++)
    {
        if ((dwc2_topology_pipe_scope(psEvent, psPeriodic) != 0) ||
            (psPeriodic->periodic_registered == 0U))
        {
            goto topology_exit;
        }
        psPeriodic = psPeriodic->periodic_next;
    }
    if (psPeriodic != USBNULL)
    {
        goto topology_exit;
    }

    /* Commit only after every owner check passes. Scoped events never rebase
     * controller/action epochs or rewrite unrelated routes, TT, PID or due. */
    if (psEvent == USBNULL)
    {
        g_dwc2_hcd.topology_generation++;
        if (g_dwc2_hcd.topology_generation == 0U)
        {
            g_dwc2_hcd.topology_generation = 1U;
        }
    }
    for (u32Scan = 0U; u32Scan < DWC2_MAX_PIPES; u32Scan++)
    {
        if ((u32Mask & (1UL << u32Scan)) != 0U)
        {
            pipe = &g_dwc2_hcd.pipe_pool[u32Scan];
            pipe->route.route = DWC2_ROUTE_INVALID;
            pipe->route_generation = 0U;
            (void)memset(&pipe->tt, 0, sizeof(pipe->tt));
        }
    }
    i32Ret = USBH_OK;
topology_exit:
    dwc2_exit_critical(u32Primask);
    return i32Ret;
}

/**
 * @brief Accept a validated controller-neutral topology notification.
 * @param[in] psEvent Borrowed event whose identities remain alive until return.
 * @return Invalid for a malformed scope, BUSY for retained owners, else success.
 * @details Metadata scope excludes the Hub's own upstream pipe. Installed hook
 *          failures never change metadata; the Hub owns subsequent publication.
 */
int dwc2_topology_changed(const USBH_TOPOLOGY_EVENT_T *psEvent)
{
    const IFACE_T *psIface;
    const HUB_DEV_T *psHub = USBNULL;
    uint32_t u32Scan;

    if ((psEvent == USBNULL) ||
        ((psEvent->device != USBNULL) &&
         (psEvent->device->hc_driver != &dwc2_driver)))
    {
        return USBH_ERR_INVALID_PARAM;
    }
    if (psEvent->kind == USBH_TOPOLOGY_DEVICE_REMOVE_BEGIN)
    {
        if ((psEvent->iface != USBNULL) ||
            (dwc2_topology_device_scope(psEvent, psEvent->device) != 1))
        {
            return USBH_ERR_INVALID_PARAM;
        }
    }
    else if ((psEvent->kind == USBH_TOPOLOGY_HUB_METADATA_READY) ||
             (psEvent->kind == USBH_TOPOLOGY_PORT_RESET_BEGIN))
    {
        if ((dwc2_topology_device_scope(psEvent, psEvent->hub) < 0) ||
            ((psEvent->kind == USBH_TOPOLOGY_HUB_METADATA_READY) &&
             (psEvent->metadata_generation == 0U)))
        {
            return USBH_ERR_INVALID_PARAM;
        }
        if (psEvent->kind == USBH_TOPOLOGY_HUB_METADATA_READY)
        {
            /* Core links the interface only after this probe has succeeded. */
            psIface = psEvent->iface;
            if ((psIface == USBNULL) || (psIface->udev != psEvent->hub) ||
                (psIface->aif == USBNULL) || (psIface->aif->ifd == USBNULL) ||
                (psIface->aif->ifd->bInterfaceClass != USB_CLASS_HUB))
            {
                return USBH_ERR_INVALID_PARAM;
            }
            psHub = (const HUB_DEV_T *)psIface->context;
            if ((psHub == USBNULL) || (psHub->iface != psIface))
            {
                return USBH_ERR_INVALID_PARAM;
            }
        }
        else
        {
            if (psEvent->iface != USBNULL)
            {
                return USBH_ERR_INVALID_PARAM;
            }
            /* PORT requires an already linked, published Hub and valid port. */
            psIface = psEvent->hub->iface_list;
            for (u32Scan = 0U; (u32Scan < DMA_MEM_UNIT_NUM) &&
                 (psIface != USBNULL); u32Scan++)
            {
                /* Never cast a composite non-Hub interface's context. */
                if ((psIface->udev == psEvent->hub) && (psIface->aif != USBNULL) &&
                    (psIface->aif->ifd != USBNULL) &&
                    (psIface->aif->ifd->bInterfaceClass == USB_CLASS_HUB))
                {
                    psHub = (const HUB_DEV_T *)psIface->context;
                    if ((psHub != USBNULL) && (psHub->iface == psIface))
                    {
                        break;
                    }
                }
                psIface = psIface->next;
            }
            if ((psIface == USBNULL) || (u32Scan == DMA_MEM_UNIT_NUM) ||
                (psHub->tt_metadata_generation == 0U) ||
                (psEvent->port == 0U) || (psEvent->port > psHub->bNbrPorts))
            {
                return USBH_ERR_INVALID_PARAM;
            }
        }
    }
    else
    {
        return USBH_ERR_INVALID_PARAM;
    }
    return dwc2_topology_commit(psEvent);
}

/**
 * @brief Invalidate the whole controller only after a checked idle preflight.
 * @return USBH_OK on commit, otherwise BUSY with epoch and routes unchanged.
 * @details Root reset only; checked device removal already notified its subtree.
 */
int dwc2_topology_invalidate(void)
{
    return dwc2_topology_commit(USBNULL);
}

void dwc2_pipe_put(DWC2_PIPE_T *pipe)
{
    uint32_t primask;
    uint32_t u32Channel;

    if (pipe == USBNULL)
    {
        return;
    }
    if ((pipe->ep_type == EP_ATTR_TT_ISO) &&
        (dwc2_iso_pipe_release(pipe) != DWC2_OK))
    {
        pipe->periodic_pipe_put_pending = 1U;
        return;
    }
    primask = dwc2_enter_critical();
    /* Reverse ownership must be quiet even for a retired/stale pipe slot. */
    for (u32Channel = 0U; u32Channel < DWC2_MAX_CHANNELS; u32Channel++)
    {
        if (g_dwc2_hcd.channel[u32Channel].pipe == pipe)
        {
            dwc2_exit_critical(primask);
            return;
        }
    }
    if (pipe->channel != USBNULL)
    {
        dwc2_exit_critical(primask);
        return;
    }
    if (pipe->active_utr != USBNULL)
    {
        pipe->periodic_pipe_put_pending = 0U;
        dwc2_exit_critical(primask);
        return;
    }
    if ((pipe->queue_head != USBNULL) || (pipe->queue_tail != USBNULL))
    {
        pipe->periodic_pipe_put_pending = 0U;
        dwc2_exit_critical(primask);
        return;
    }
    if (pipe->periodic_dispatch_refs != 0U)
    {
        pipe->periodic_pipe_put_pending = 1U;
        dwc2_exit_critical(primask);
        return;
    }
    dwc2_exit_critical(primask);

    dwc2_split_abort(pipe);
    dwc2_periodic_unregister(pipe);
    dwc2_periodic_release(pipe);

    primask = dwc2_enter_critical();
    for (u32Channel = 0U; u32Channel < DWC2_MAX_CHANNELS; u32Channel++)
    {
        if (g_dwc2_hcd.channel[u32Channel].pipe == pipe)
        {
            dwc2_exit_critical(primask);
            return;
        }
    }
    if (pipe->channel != USBNULL)
    {
        dwc2_exit_critical(primask);
        return;
    }
    if ((pipe->active_utr != USBNULL) || (pipe->queue_head != USBNULL) ||
        (pipe->queue_tail != USBNULL) || (pipe->split_state != DWC2_SPLIT_NONE) ||
        (pipe->split_abort_pending != 0U))
    {
        pipe->periodic_pipe_put_pending = 0U;
        dwc2_exit_critical(primask);
        return;
    }
    if (pipe->periodic_dispatch_refs != 0U)
    {
        pipe->periodic_pipe_put_pending = 1U;
        dwc2_exit_critical(primask);
        return;
    }
    if ((pipe->ep != USBNULL) && (pipe->ep->hw_pipe == pipe))
    {
        pipe->ep->hw_pipe = USBNULL;
    }
    (void)memset(pipe, 0, sizeof(*pipe));
    dwc2_exit_critical(primask);
}

/**
 * @brief Match endpoint identity across every allocated alternate setting.
 * @param[in] psDevice Device whose endpoint storage is still alive.
 * @param[in] psEndpoint Endpoint identity, possibly from an ownerless UTR.
 * @return Nonzero for a match or an overlong interface chain.
 * @details Pool-bounded traversal fails closed without dereferencing the endpoint.
 */
int dwc2_device_owns_ep(const UDEV_T *psDevice, const EP_INFO_T *psEndpoint)
{
    const IFACE_T *psInterface;
    uint32_t u32Interface;
    uint32_t u32Alt;
    uint32_t u32Endpoint;

    if ((psDevice == USBNULL) || (psEndpoint == USBNULL))
    {
        return 0;
    }
    if (psEndpoint == &psDevice->ep0)
    {
        return 1;
    }
    psInterface = psDevice->iface_list;
    for (u32Interface = 0U; (u32Interface < DMA_MEM_UNIT_NUM) &&
         (psInterface != USBNULL); u32Interface++)
    {
        for (u32Alt = 0U; u32Alt < MAX_ALT_PER_IFACE; u32Alt++)
        {
            for (u32Endpoint = 0U; u32Endpoint < MAX_EP_PER_IFACE; u32Endpoint++)
            {
                if (psEndpoint == &psInterface->alt[u32Alt].ep[u32Endpoint])
                {
                    return 1;
                }
            }
        }
        psInterface = psInterface->next;
    }
    return (psInterface != USBNULL) ? 1 : 0;
}

/**
 * @brief Match device or endpoint ownership without requiring UTR udev.
 * @param[in] psDevice Device whose storage is protected by Core's closed gate.
 * @param[in] psUtr Request to inspect, or NULL.
 * @return Nonzero when either identity belongs to the device.
 * @details Endpoint identity includes inactive alternate settings and EP0.
 */
int dwc2_device_owns_utr(const UDEV_T *psDevice, const UTR_T *psUtr)
{
    return ((psUtr != USBNULL) && ((psUtr->udev == psDevice) ||
            (dwc2_device_owns_ep(psDevice, psUtr->ep) != 0))) ? 1 : 0;
}

/**
 * @brief Match all retained pipe identities, including retired pipe slots.
 * @param[in] psDevice Device being prepared.
 * @param[in] psPipe Pipe to inspect.
 * @return Nonzero for a matching owner or an unbounded queue.
 * @details The memory-pool bound prevents cycles from hiding queued owners.
 */
int dwc2_device_owns_pipe(const UDEV_T *psDevice, const DWC2_PIPE_T *psPipe)
{
    const UTR_T *psUtr;
    uint32_t u32Scan;

    if (psPipe == USBNULL)
    {
        return 0;
    }
    if ((psPipe->udev == psDevice) ||
        (dwc2_device_owns_ep(psDevice, psPipe->ep) != 0) ||
        (dwc2_device_owns_utr(psDevice, psPipe->active_utr) != 0) ||
        (dwc2_device_owns_utr(psDevice, psPipe->queue_tail) != 0))
    {
        return 1;
    }
    psUtr = psPipe->queue_head;
    for (u32Scan = 0U; (u32Scan < DMA_MEM_UNIT_NUM) &&
         (psUtr != USBNULL); u32Scan++)
    {
        if (dwc2_device_owns_utr(psDevice, psUtr) != 0)
        {
            return 1;
        }
        psUtr = psUtr->next;
    }
    return (psUtr != USBNULL) ? 1 : 0;
}

/**
 * @brief Drain one gated device without kicking queued work or callbacks.
 * @param[in] psDevice Device whose complete subtree has been gated by Core.
 * @return DWC2_OK only after all matching pipe/channel owners are retired.
 * @details ISO is drained by its actual policy before this function. Live
 *          synchronous and fault-held requests have no abandonment proof and
 *          remain owned on BUSY. A failed halt/release never clears its queue.
 */
int dwc2_xfer_prepare_device(UDEV_T *psDevice)
{
    DWC2_PIPE_T *psPipe;
    DWC2_CHANNEL_T *psChannel;
    UTR_T *psUtr;
    uint32_t u32Pipe;
    uint32_t u32Scan;
    uint32_t u32Primask;
    int i32Ret;

    if ((psDevice == USBNULL) || (usbh_device_can_submit(psDevice) != 0))
    {
        return USBH_ERR_BUSY;
    }
    /* Inspect all owners before removing any non-ISO queue links. */
    u32Primask = dwc2_enter_critical();
    if (dwc2_device_owns_utr(psDevice,
                           (const UTR_T *)g_dwc2_hcd.faulted_utr) != 0)
    {
        dwc2_exit_critical(u32Primask);
        return USBH_ERR_BUSY;
    }
    for (u32Pipe = 0U; u32Pipe < DWC2_MAX_PIPES; u32Pipe++)
    {
        psPipe = &g_dwc2_hcd.pipe_pool[u32Pipe];
        if (dwc2_device_owns_pipe(psDevice, psPipe) == 0)
        {
            continue;
        }
        if ((psPipe->periodic_dispatch_refs != 0U) ||
            ((psPipe->active_utr != USBNULL) &&
             ((psPipe->active_utr->func == USBNULL) ||
              (psPipe->active_utr == g_dwc2_hcd.faulted_utr))))
        {
            dwc2_exit_critical(u32Primask);
            return USBH_ERR_BUSY;
        }
        psUtr = psPipe->queue_head;
        for (u32Scan = 0U; (u32Scan < DMA_MEM_UNIT_NUM) &&
             (psUtr != USBNULL); u32Scan++)
        {
            if ((psUtr->func == USBNULL) || (psUtr == g_dwc2_hcd.faulted_utr))
            {
                dwc2_exit_critical(u32Primask);
                return USBH_ERR_BUSY;
            }
            psUtr = psUtr->next;
        }
        if ((psUtr != USBNULL) ||
            ((psPipe->ep_type == EP_ATTR_TT_ISO) &&
             ((psPipe->active_utr != USBNULL) || (psPipe->queue_head != USBNULL))))
        {
            dwc2_exit_critical(u32Primask);
            return USBH_ERR_BUSY;
        }
        /* Do not erase a retired slot still referenced in the reverse map. */
        for (u32Scan = 0U; u32Scan < DWC2_MAX_CHANNELS; u32Scan++)
        {
            psChannel = &g_dwc2_hcd.channel[u32Scan];
            if ((psChannel->pipe == psPipe) &&
                ((psPipe->channel != psChannel) ||
                 (psPipe->active_utr == USBNULL) ||
                 (psChannel->utr != psPipe->active_utr)))
            {
                dwc2_exit_critical(u32Primask);
                return USBH_ERR_BUSY;
            }
        }
    }
    dwc2_exit_critical(u32Primask);

    for (u32Pipe = 0U; u32Pipe < DWC2_MAX_PIPES; u32Pipe++)
    {
        psPipe = &g_dwc2_hcd.pipe_pool[u32Pipe];
        if (dwc2_device_owns_pipe(psDevice, psPipe) == 0)
        {
            continue;
        }
        if (psPipe->ep_type == EP_ATTR_TT_INT)
        {
            if (psPipe->active_utr != USBNULL)
            {
                i32Ret = dwc2_intr_cancel(psPipe->active_utr, psPipe->ep);
                if (i32Ret != DWC2_OK)
                {
                    return i32Ret;
                }
            }
        }
        else if (psPipe->active_utr != USBNULL)
        {
            dwc2_bulk_retry_stop(psPipe);
            psChannel = psPipe->channel;
            if (psChannel != USBNULL)
            {
                i32Ret = dwc2_channel_halt(psChannel, DWC2_HALT_DISCONNECT);
                if (i32Ret != DWC2_OK)
                {
                    g_dwc2_hcd.transfer_faulted = 1U;
                    g_dwc2_hcd.faulted_utr = psPipe->active_utr;
                    return i32Ret;
                }
                (void)dwc2_record_completion_actual(psPipe, psChannel);
            }
            if (psPipe->ep_type == EP_ATTR_TT_BULK)
            {
                dwc2_bulk_finish_core(psPipe, USBH_ERR_ABORT, 0U, 0U);
            }
            else
            {
                dwc2_ctrl_finish_ex(psPipe, USBH_ERR_ABORT, 0U);
            }
        }
        if ((psPipe->active_utr != USBNULL) || (psPipe->channel != USBNULL))
        {
            return USBH_ERR_BUSY;
        }
        for (u32Scan = 0U; u32Scan < DMA_MEM_UNIT_NUM; u32Scan++)
        {
            psUtr = dwc2_queue_pop(psPipe);
            if (psUtr == USBNULL)
            {
                break;
            }
            dwc2_complete_utr_ex(psUtr, USBH_ERR_ABORT, psUtr->xfer_len, 0U);
        }
        if (psPipe->queue_head != USBNULL)
        {
            return USBH_ERR_BUSY;
        }
        dwc2_pipe_put(psPipe);
        if (dwc2_device_owns_pipe(psDevice, psPipe) != 0)
        {
            return USBH_ERR_BUSY;
        }
    }
    return DWC2_OK;
}

/**
 * @brief Submit a control request with explicit HCD access ownership.
 * @param[in,out] utr Control request and its persistent transfer buffer.
 * @return DWC2_OK on submission, otherwise a negative error code.
 * @details Validation failures do not acquire ownership. Once published as
 *          active, the request remains owned until proven channel retirement;
 *          a failed start with failed release retains both UTR and fault identity.
 */
int dwc2_ctrl_submit(UTR_T *utr)
{
    DWC2_PIPE_T *pipe;
    uint32_t u32Primask;
    int ret;

    if ((utr == USBNULL) || (utr->udev == USBNULL) ||
        (utr->hcd_callback_pending != 0U) ||
        (utr->hcd_control_owned != 0U) ||
        (utr->hcd_free_pending != 0U))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if (((utr->setup.wLength != 0U) && (utr->buff == USBNULL)) ||
        ((uintptr_t)utr->buff > (UINTPTR_MAX - (uintptr_t)utr->setup.wLength)))
    {
        return DWC2_ERR_INVALID_PARAM;
    }

    utr->ep = &utr->udev->ep0;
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
    if ((dwc2_split_required(pipe) != 0) &&
        (utr->data_len != (uint32_t)utr->setup.wLength))
    {
        dwc2_pipe_put(pipe);
        return DWC2_ERR_INVALID_PARAM;
    }
    /* Split IN copies from the aligned bounce buffer, not DMA into the UTR. */
    if (((dwc2_split_required(pipe) == 0) ||
         ((utr->setup.bmRequestType & REQ_TYPE_IN) == 0U)) &&
        (dwc2_dma_buffer_validate(utr->buff, (uint32_t)utr->setup.wLength,
                                  (uintptr_t)utr->buff,
                                  utr->setup.bmRequestType & REQ_TYPE_IN) != DWC2_OK))
    {
        dwc2_pipe_put(pipe);
        return DWC2_ERR_INVALID_PARAM;
    }
    u32Primask = dwc2_xfer_enter_critical();
    if (pipe->active_utr != USBNULL)
    {
        dwc2_xfer_exit_critical(u32Primask);
        return DWC2_ERR_NO_RESOURCE;
    }

    /* Publish the access owner before any active/channel reference or DMA. */
    utr->data_len = (uint32_t)utr->setup.wLength;
    utr->xfer_len = 0U;
    utr->status = USBH_ERR_TRANSFER;
    utr->bIsTransferDone = 0U;
    utr->hcd_control_owned = 1U;
    pipe->active_utr = utr;
    pipe->deadline_active = 1U;
    pipe->timeout_pending = 0U;
    pipe->deadline_start = get_ticks();
    pipe->ctrl_offset = 0U;
    pipe->ctrl_data_pid = DWC2_CTRL_PID_DATA1;
    pipe->ctrl_state = DWC2_CTRL_SETUP;
    dwc2_xfer_exit_critical(u32Primask);
    ret = dwc2_ctrl_start_setup(pipe);
    if (ret != DWC2_OK)
    {
        u32Primask = dwc2_xfer_enter_critical();
        /* An immediate terminal IRQ may already have completed this request. */
        if (pipe->active_utr != utr)
        {
            dwc2_xfer_exit_critical(u32Primask);
            return ret;
        }
        if (pipe->channel != USBNULL)
        {
            if (dwc2_channel_release_owned(pipe->channel,
                    pipe->channel->owner_generation) != DWC2_OK)
            {
                g_dwc2_hcd.transfer_faulted = 1U;
                g_dwc2_hcd.faulted_utr = utr;
                dwc2_xfer_exit_critical(u32Primask);
                return USBH_ERR_BUSY;
            }
        }
        pipe->active_utr = USBNULL;
        dwc2_pipe_put(pipe);
        /* Existing fault identity needs a future recovery/abandonment contract. */
        if (g_dwc2_hcd.faulted_utr != utr)
        {
            utr->hcd_control_owned = 0U;
        }
        dwc2_xfer_exit_critical(u32Primask);
    }
    return ret;
}

void dwc2_ctrl_on_channel_irq(DWC2_CHANNEL_T *ch, uint32_t hcint)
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
    status = dwc2_channel_status_to_usbh(hcint);
    if (status != USBH_OK)
    {
        (void)dwc2_record_completion_actual(pipe, ch);
        dwc2_log_completion_post_policy(pipe, ch, status,
                                        DWC2_POLICY_TERMINAL);
        dwc2_ctrl_finish(pipe, status);
        return;
    }
    /* Direct DMA completion overrides an earlier latched NAK/NYET.
        * Only current, known direct routes may override handshake retry. */
    if ((((hcint & HSUSBH_HCINT_NAK_Msk) != 0U) ||
         ((hcint & HSUSBH_HCINT_NYET_Msk) != 0U)) &&
        (((hcint & HSUSBH_HCINT_XferCompl_Msk) == 0U) ||
            (pipe->route_generation != g_dwc2_hcd.topology_generation) ||
            ((pipe->route.route != DWC2_ROUTE_ROOT_DIRECT) &&
            (pipe->route.route != DWC2_ROUTE_HS_CHILD_DIRECT) &&
            (pipe->route.route != DWC2_ROUTE_FSLS_DIRECT))))
    {
        status = dwc2_ctrl_retry(ch, hcint);
        if (status != DWC2_OK)
        {
            dwc2_log_completion_post_policy(pipe, ch, status,
                                            DWC2_POLICY_TERMINAL);
            dwc2_ctrl_finish(pipe, status);
        }
        return;
    }
    if ((hcint & HSUSBH_HCINT_XferCompl_Msk) != 0U)
    {
        dwc2_ctrl_advance(ch, hcint);
        return;
    }
    if ((hcint & HSUSBH_HCINT_ChHltd_Msk) != 0U)
    {
        dwc2_log_completion_post_policy(pipe, USBNULL,
                                        USBH_ERR_TRANSFER,
                                        DWC2_POLICY_TERMINAL);
        dwc2_ctrl_finish(pipe, USBH_ERR_TRANSFER);
    }
}

int dwc2_bulk_submit(UTR_T *utr)
{
    DWC2_PIPE_T *pipe;
    EP_INFO_T *ep;
    int ret;

    if ((utr == USBNULL) || (utr->udev == USBNULL) ||
        (utr->ep == USBNULL) ||
        (utr->hcd_callback_pending != 0U) ||
        (utr->hcd_free_pending != 0U))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    ep = utr->ep;
    if ((ep->bmAttributes & EP_ATTR_TT_MASK) != EP_ATTR_TT_BULK)
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if ((ep->wMaxPacketSize & 0x07FFU) == 0U)
    {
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

    pipe = dwc2_pipe_get(utr->udev, ep);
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
    if (utr->udev->speed == SPEED_LOW)
    {
        dwc2_pipe_put(pipe);
        return DWC2_ERR_TOPOLOGY;
    }
    if (((dwc2_split_required(pipe) == 0) || (pipe->direction != REQ_TYPE_IN)) &&
        (dwc2_dma_buffer_validate(utr->buff, utr->data_len,
                                  (uintptr_t)utr->buff,
                                  ep->bEndpointAddress & EP_ADDR_DIR_MASK) != DWC2_OK))
    {
        dwc2_pipe_put(pipe);
        return DWC2_ERR_INVALID_PARAM;
    }
    if ((pipe->active_utr == utr) || dwc2_queue_contains(pipe, utr))
    {
        return DWC2_ERR_INVALID_PARAM;
    }

    utr->ep = ep;
    utr->xfer_len = 0U;
    utr->status = USBH_ERR_TRANSFER;
    utr->bIsTransferDone = 0U;
    ret = dwc2_queue_push(pipe, utr);
    if (ret != DWC2_OK)
    {
        return ret;
    }
    dwc2_nonperiodic_kick();
    return DWC2_OK;
}

void dwc2_bulk_on_channel_irq(DWC2_CHANNEL_T *ch, uint32_t hcint)
{
    DWC2_PIPE_T *pipe;
    UTR_T *utr;
    uint32_t actual;
    int status;

    if ((ch == USBNULL) || (ch->pipe == USBNULL) ||
        (ch->utr == USBNULL) ||
        ((hcint & HSUSBH_HCINT_ChHltd_Msk) == 0U))
    {
        return;
    }
    pipe = ch->pipe;
    utr = pipe->active_utr;
    if (utr == USBNULL)
    {
        return;
    }

    status = dwc2_channel_status_to_usbh(hcint);
    if (status != USBH_OK)
    {
        actual = dwc2_record_completion_actual(pipe, ch);
        DWC2_XFER_LOG("DWC2 Bulk terminal: ch=%u ep=%u status=%d actual=%u "
                      "callback=1 HPRT=0x%08x\n",
                      ch->channel_num, pipe->ep_num, status, actual,
                      _dwc0->HPRT);
        dwc2_bulk_finish(pipe, status);
        return;
    }

    if (pipe->ping_pending != 0U)
    {
        if (((hcint & HSUSBH_HCINT_NAK_Msk) != 0U) ||
            ((hcint & HSUSBH_HCINT_NYET_Msk) != 0U))
        {
            status = dwc2_bulk_retry(ch, hcint);
            if (status != DWC2_OK)
            {
                dwc2_log_completion_post_policy(pipe, ch, status,
                                                DWC2_POLICY_TERMINAL);
                dwc2_bulk_finish(pipe, status);
            }
            return;
        }
        if (((hcint & HSUSBH_HCINT_ACK_Msk) != 0U) ||
            ((hcint & HSUSBH_HCINT_XferCompl_Msk) != 0U))
        {
            pipe->ping_pending = 0U;
            pipe->retry_pending = 1U;
            dwc2_log_completion_post_policy(pipe, ch, USBH_OK,
                                            DWC2_POLICY_PING_ACK);
            (void)dwc2_channel_release_owned(ch, ch->owner_generation);
            dwc2_nonperiodic_kick();
            return;
        }
        dwc2_bulk_finish(pipe, USBH_ERR_TRANSFER);
        return;
    }

    /* A completed direct data transfer must not retry a historical handshake.
     * PING was handled above; split and stale routes retain retry precedence. */
    if ((((hcint & HSUSBH_HCINT_NAK_Msk) != 0U) ||
         ((hcint & HSUSBH_HCINT_NYET_Msk) != 0U)) &&
        (((hcint & HSUSBH_HCINT_XferCompl_Msk) == 0U) ||
         (pipe->route_generation != g_dwc2_hcd.topology_generation) ||
         ((pipe->route.route != DWC2_ROUTE_ROOT_DIRECT) &&
          (pipe->route.route != DWC2_ROUTE_HS_CHILD_DIRECT) &&
          (pipe->route.route != DWC2_ROUTE_FSLS_DIRECT))))
    {
        status = dwc2_bulk_retry(ch, hcint);
        if (status != DWC2_OK)
        {
            dwc2_bulk_finish(pipe, status);
            return;
        }
        if (pipe->retry_wait_sof == 0U)
        {
            dwc2_nonperiodic_kick();
        }
        return;
    }
    if ((hcint & HSUSBH_HCINT_XferCompl_Msk) != 0U)
    {
        if (pipe->split_bulk_segment_accounted != 0U)
        {
            actual = ch->completion_actual;
            pipe->split_bulk_segment_accounted = 0U;
        }
        else
        {
            actual = dwc2_record_completion_actual(pipe, ch);
            dwc2_bulk_update_toggle(pipe, ch);
        }
        pipe->retry_pending = 0U;
        pipe->retry_wait_sof = 0U;
        if ((actual < pipe->submitted_length) &&
            (pipe->direction != REQ_TYPE_IN))
        {
            dwc2_log_completion_post_policy(pipe, ch,
                                            USBH_ERR_TRANSFER,
                                            DWC2_POLICY_TERMINAL);
            (void)dwc2_channel_release_owned(ch, ch->owner_generation);
            dwc2_bulk_finish(pipe, USBH_ERR_TRANSFER);
        }
        else if ((actual < pipe->submitted_length) ||
                 (utr->xfer_len >= utr->data_len))
        {
            dwc2_log_completion_post_policy(pipe, ch, USBH_OK,
                                            DWC2_POLICY_COMPLETE);
            (void)dwc2_channel_release_owned(ch, ch->owner_generation);
            dwc2_bulk_finish(pipe, USBH_OK);
        }
        else
        {
            pipe->retry_pending = 1U;
            dwc2_log_completion_post_policy(pipe, ch, USBH_OK,
                                            DWC2_POLICY_NEXT_CHUNK);
            (void)dwc2_channel_release_owned(ch, ch->owner_generation);
            dwc2_nonperiodic_kick();
        }
        return;
    }
    dwc2_log_completion_post_policy(pipe, ch, USBH_ERR_TRANSFER,
                                    DWC2_POLICY_TERMINAL);
    dwc2_bulk_finish(pipe, USBH_ERR_TRANSFER);
}

int dwc2_xfer_cancel(UTR_T *utr, EP_INFO_T *ep)
{
    DWC2_PIPE_T *pipe;
    int ret;

    if ((utr == USBNULL) && (ep == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if (ep == USBNULL)
    {
        ep = utr->ep;
        if (ep == USBNULL)
        {
            ep = &utr->udev->ep0;
        }
    }
    if (ep->hw_pipe == USBNULL)
    {
        if ((ep->bmAttributes & EP_ATTR_TT_MASK) == EP_ATTR_TT_ISO)
        {
            return dwc2_iso_cancel(utr, ep);
        }
        if ((ep->bmAttributes & EP_ATTR_TT_MASK) == EP_ATTR_TT_INT)
        {
            return dwc2_completion_cancel_interrupt(utr, ep);
        }
        return DWC2_ERR_INVALID_PARAM;
    }
    pipe = (DWC2_PIPE_T *)ep->hw_pipe;
    if (pipe->ep_type == EP_ATTR_TT_INT)
    {
        return dwc2_intr_cancel(utr, ep);
    }
    if (pipe->ep_type == EP_ATTR_TT_ISO)
    {
        return dwc2_iso_cancel(utr, ep);
    }
    if ((pipe->active_utr != USBNULL) &&
        ((utr == USBNULL) || (pipe->active_utr == utr)))
    {
        dwc2_bulk_retry_stop(pipe);
        if (pipe->channel != USBNULL)
        {
            ret = dwc2_channel_halt(pipe->channel, DWC2_HALT_CANCEL);
            if (ret != DWC2_OK)
            {
                g_dwc2_hcd.transfer_faulted = 1U;
                g_dwc2_hcd.faulted_utr = pipe->active_utr;
                return ret;
            }
            if (pipe->ep_type == EP_ATTR_TT_BULK)
            {
                (void)dwc2_record_completion_actual(pipe, pipe->channel);
            }
            else if (pipe->ep_type == EP_ATTR_TT_CTRL)
            {
                (void)dwc2_record_completion_actual(pipe, pipe->channel);
            }
        }
        if (pipe->ep_type == EP_ATTR_TT_BULK)
        {
            dwc2_bulk_finish_ex(pipe, USBH_ERR_ABORT, 0U);
        }
        else
        {
            dwc2_ctrl_finish_ex(pipe, USBH_ERR_ABORT, 0U);
        }
        if (pipe->active_utr != USBNULL)
        {
            return USBH_ERR_BUSY;
        }
        return DWC2_OK;
    }
    ret = dwc2_queue_remove(pipe, utr, 0U);
    if ((ret == DWC2_OK) && (pipe->active_utr == USBNULL) &&
        (pipe->queue_head == USBNULL))
    {
        dwc2_pipe_put(pipe);
    }
    return ret;
}

void dwc2_cancel_all(int status)
{
    uint32_t i;

    for (i = 0U; i < DWC2_MAX_PIPES; i++)
    {
        if (g_dwc2_hcd.pipe_pool[i].in_use != 0U)
        {
            if (g_dwc2_hcd.pipe_pool[i].ep_type == EP_ATTR_TT_INT)
            {
                (void)dwc2_intr_cancel(USBNULL,
                                       g_dwc2_hcd.pipe_pool[i].ep);
            }
            else if (g_dwc2_hcd.pipe_pool[i].ep_type == EP_ATTR_TT_ISO)
            {
                (void)dwc2_iso_cancel_ex(USBNULL,
                         g_dwc2_hcd.pipe_pool[i].ep, status, 0U);
            }
            else
            {
                dwc2_cancel_pipe(&g_dwc2_hcd.pipe_pool[i], status, 0U);
            }
        }
    }
}

int dwc2_transfer_faulted(void)
{
    return (g_dwc2_hcd.transfer_faulted != 0U) ? DWC2_OK : DWC2_ERR_HW_CONFIG;
}

int dwc2_recover_transfer_fault(void)
{
    uint32_t i;
    DWC2_PIPE_T *pipe;
    DWC2_CHANNEL_T *channel;
    UTR_T *utr;
    int ret;

    if (g_dwc2_hcd.transfer_faulted == 0U)
    {
        return DWC2_OK;
    }
    utr = (UTR_T *)g_dwc2_hcd.faulted_utr;
    if ((utr != USBNULL) && (utr->func == USBNULL))
    {
        return USBH_ERR_BUSY;
    }

    for (i = 0U; i < DWC2_MAX_PIPES; i++)
    {
        pipe = &g_dwc2_hcd.pipe_pool[i];
        if ((pipe->in_use == 0U) || (pipe->active_utr == USBNULL))
        {
            continue;
        }
        if (pipe->ep_type == EP_ATTR_TT_ISO)
        {
            utr = pipe->active_utr;
            ret = dwc2_iso_cancel_ex(USBNULL, pipe->ep, USBH_ERR_ABORT, 0U);
            if (ret != DWC2_OK)
            {
                return ret;
            }
            if (g_dwc2_hcd.faulted_utr == utr)
            {
                g_dwc2_hcd.faulted_utr = USBNULL;
            }
            continue;
        }
        if (pipe->ep_type == EP_ATTR_TT_INT)
        {
            utr = pipe->active_utr;
            if (utr->func == USBNULL)
            {
                return USBH_ERR_BUSY;
            }
            ret = dwc2_intr_cancel(utr, pipe->ep);
            if (ret != DWC2_OK)
            {
                return ret;
            }
            if (g_dwc2_hcd.faulted_utr == utr)
            {
                g_dwc2_hcd.faulted_utr = USBNULL;
            }
            continue;
        }
        channel = pipe->channel;
        /* No caller-abandonment proof exists for a live synchronous request. */
        if (pipe->active_utr->func == USBNULL)
        {
            return USBH_ERR_BUSY;
        }
        if (channel != USBNULL)
        {
            ret = dwc2_channel_halt(channel, DWC2_HALT_ERROR);
            if (ret != DWC2_OK)
            {
                return ret;
            }
            if (pipe->ep_type == EP_ATTR_TT_BULK)
            {
                (void)dwc2_record_completion_actual(pipe, pipe->channel);
            }
            else if (pipe->ep_type == EP_ATTR_TT_CTRL)
            {
                (void)dwc2_record_completion_actual(pipe, pipe->channel);
            }
        }
        utr = pipe->active_utr;
        if (pipe->ep_type == EP_ATTR_TT_BULK)
        {
            dwc2_bulk_finish_ex(pipe, USBH_ERR_ABORT, 0U);
        }
        else
        {
            dwc2_ctrl_finish_ex(pipe, USBH_ERR_ABORT, 0U);
        }
        if (pipe->active_utr == utr)
        {
            return USBH_ERR_BUSY;
        }
        if (g_dwc2_hcd.faulted_utr == utr)
        {
            g_dwc2_hcd.faulted_utr = USBNULL;
        }
    }

    if (g_dwc2_hcd.faulted_utr != USBNULL)
    {
        return USBH_ERR_BUSY;
    }
    g_dwc2_hcd.transfer_faulted = 0U;
    g_dwc2_hcd.faulted_utr = USBNULL;
    return DWC2_OK;
}

/**
 * @brief Claim an ownerless pipe slot without erasing a retained identity.
 * @return A claimed slot, or NULL when faulted or no quiet storage exists.
 * @details All local/action/channel/list checks and memset share one IRQ lock.
 *          Fault quarantine is controller-wide until existing recovery clears
 *          it; this function never clears a fault or inspects old device data.
 */
static DWC2_PIPE_T *dwc2_pipe_alloc(void)
{
    uint32_t i;
    uint32_t primask;
    DWC2_PIPE_T *pipe = USBNULL;

    primask = dwc2_xfer_enter_critical();
    if ((g_dwc2_hcd.transfer_faulted != 0U) ||
        (g_dwc2_hcd.faulted_utr != USBNULL))
    {
        dwc2_xfer_exit_critical(primask);
        return USBNULL;
    }
    for (i = 0U; i < DWC2_MAX_PIPES; i++)
    {
        if (g_dwc2_hcd.pipe_pool[i].in_use == 0U)
        {
            pipe = &g_dwc2_hcd.pipe_pool[i];
            if (dwc2_pipe_route_idle_locked(pipe) == 0)
            {
                pipe = USBNULL;
                continue;
            }
            (void)memset(pipe, 0, sizeof(*pipe));
            pipe->in_use = 1U;
            break;
        }
    }
    dwc2_xfer_exit_critical(primask);
    return pipe;
}

/**
 * @brief Decode an endpoint and establish the initial FS/LS control packet size.
 * @param[in,out] pipe Newly allocated pipe with its device and endpoint assigned.
 * @return Nothing.
 * @details A fresh EP0 has no descriptor packet size yet. Publish its initial
 *          eight-byte MPS before admission, without normalizing malformed values,
 *          other endpoints or an already identified/addressed device. Existing
 *          pipes are reused by pipe_get without decoding or changing live state.
 */
static void dwc2_pipe_decode_endpoint(DWC2_PIPE_T *pipe)
{
    if ((pipe == USBNULL) || (pipe->ep == USBNULL))
    {
        return;
    }
    /* Core allocates a zeroed device before the first descriptor transaction. */
    if ((pipe->udev != USBNULL) && (pipe->ep == &pipe->udev->ep0) &&
        (pipe->ep->bEndpointAddress == 0U) &&
        ((pipe->ep->bmAttributes & EP_ATTR_TT_MASK) == EP_ATTR_TT_CTRL) &&
        (pipe->ep->wMaxPacketSize == 0U) && (pipe->udev->dev_num == 0U) &&
        (pipe->udev->descriptor.bMaxPacketSize0 == 0U) &&
        ((pipe->udev->speed == SPEED_FULL) || (pipe->udev->speed == SPEED_LOW)))
    {
        pipe->ep->wMaxPacketSize = DWC2_CTRL_INITIAL_MAX_PACKET;
    }
    pipe->ep_type = pipe->ep->bmAttributes & EP_ATTR_TT_MASK;
    pipe->ep_num = pipe->ep->bEndpointAddress & 0x0FU;
    pipe->direction = pipe->ep->bEndpointAddress & EP_ADDR_DIR_MASK;
    pipe->max_packet = pipe->ep->wMaxPacketSize & 0x07FFU;
    if (pipe->max_packet == 0U)
    {
        pipe->max_packet = DWC2_CTRL_INITIAL_MAX_PACKET;
    }
    pipe->data_toggle = ((pipe->ep->bToggle != 0U) ? 1U : 0U);
}

int dwc2_queue_push(DWC2_PIPE_T *pipe, UTR_T *utr)
{
    uint32_t primask;

    //printf("dwc2_queue_push: pipe=%p utr=%p\n", pipe, utr);

    if ((pipe == USBNULL) || (utr == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    utr->next = USBNULL;
    primask = dwc2_xfer_enter_critical();
    if (pipe->queue_tail == USBNULL)
    {
        pipe->queue_head = utr;
    }
    else
    {
        pipe->queue_tail->next = utr;
    }
    pipe->queue_tail = utr;
    dwc2_xfer_exit_critical(primask);
    return DWC2_OK;
}

int dwc2_queue_push_front(DWC2_PIPE_T *pipe, UTR_T *utr)
{
    uint32_t primask;

    if ((pipe == USBNULL) || (utr == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    primask = dwc2_xfer_enter_critical();
    utr->next = pipe->queue_head;
    pipe->queue_head = utr;
    if (pipe->queue_tail == USBNULL)
    {
        pipe->queue_tail = utr;
    }
    dwc2_xfer_exit_critical(primask);
    return DWC2_OK;
}

UTR_T *dwc2_queue_pop(DWC2_PIPE_T *pipe)
{
    UTR_T *utr;
    uint32_t primask;

    if (pipe == USBNULL)
    {
        return USBNULL;
    }
    primask = dwc2_xfer_enter_critical();
    utr = pipe->queue_head;
    if (utr != USBNULL)
    {
        pipe->queue_head = utr->next;
        if (pipe->queue_head == USBNULL)
        {
            pipe->queue_tail = USBNULL;
        }
        utr->next = USBNULL;
    }
    dwc2_xfer_exit_critical(primask);
    return utr;
}

int dwc2_queue_remove(DWC2_PIPE_T *pipe, UTR_T *utr,
                      uint8_t queue_callback)
{
    UTR_T *prev = USBNULL;
    UTR_T *cur;
    uint32_t primask;

    if ((pipe == USBNULL) || (utr == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    primask = dwc2_xfer_enter_critical();
    cur = pipe->queue_head;
    while (cur != USBNULL)
    {
        if (cur == utr)
        {
            if (prev == USBNULL)
            {
                pipe->queue_head = cur->next;
            }
            else
            {
                prev->next = cur->next;
            }
            if (pipe->queue_tail == cur)
            {
                pipe->queue_tail = prev;
            }
            cur->next = USBNULL;
            dwc2_xfer_exit_critical(primask);
            dwc2_complete_utr_ex(utr, USBH_ERR_ABORT, 0U,
                                 queue_callback);
            return DWC2_OK;
        }
        prev = cur;
        cur = cur->next;
    }
    dwc2_xfer_exit_critical(primask);
    return DWC2_ERR_INVALID_PARAM;
}

/**
 * @brief Check duplicate ownership without an unbounded masked list walk.
 * @param[in] pipe Pipe with the pending UTR chain.
 * @param[in] utr Request whose queue identity is queried.
 * @return One if found or the list cannot terminate within the allocator bound.
 * @details A corrupt/cyclic chain fails closed. Valid queues retain their
 *          existing lookup semantics; no queue links or owner flags are changed.
 */
int dwc2_queue_contains(const DWC2_PIPE_T *pipe, const UTR_T *utr)
{
    const UTR_T *current;
    uint32_t u32Scan;

    if ((pipe == USBNULL) || (utr == USBNULL))
    {
        return 0;
    }
    current = pipe->queue_head;
        for (u32Scan = 0U; (u32Scan < DMA_MEM_UNIT_NUM) &&
            (current != USBNULL); u32Scan++)
    {
        if (current == utr)
        {
            return 1;
        }
        current = current->next;
    }
    return (current != USBNULL) ? 1 : 0;
}

static int dwc2_ctrl_start_setup(DWC2_PIPE_T *pipe)
{
    DWC2_CHANNEL_T *ch;
    UTR_T *utr;
    int ret;

    if ((pipe == USBNULL) || (pipe->active_utr == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    ret = dwc2_pipe_admit_direct(pipe);
    if (ret != DWC2_OK)
    {
        return ret;
    }
    utr = pipe->active_utr;
    pipe->ctrl_state = DWC2_CTRL_SETUP;
    pipe->ctrl_offset = 0U;
    pipe->ctrl_data_pid = DWC2_CTRL_PID_DATA1;
    ch = pipe->channel;
    if (ch == USBNULL)
    {
        ch = dwc2_channel_alloc(pipe, utr);
    }
    if (ch == USBNULL)
    {
        return DWC2_ERR_NO_RESOURCE;
    }
    return dwc2_ctrl_start_stage(pipe, DWC2_CTRL_SETUP,
                                 (uint8_t *)&utr->setup, 8U,
                                 REQ_TYPE_OUT, DWC2_CTRL_PID_SETUP);
}

static int dwc2_ctrl_start_data(DWC2_PIPE_T *pipe)
{
    UTR_T *utr;
    uint32_t remaining;
    uint32_t length;
    uint32_t max_length;
    uint8_t direction;

    if ((pipe == USBNULL) || (pipe->active_utr == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    utr = pipe->active_utr;
    if ((pipe->ctrl_offset > utr->data_len) || (utr->buff == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    remaining = utr->data_len - pipe->ctrl_offset;
    max_length = (uint32_t)pipe->max_packet * DWC2_CTRL_MAX_PACKET_COUNT;
    if (max_length > DWC2_CTRL_MAX_XFER_SIZE)
    {
        max_length = DWC2_CTRL_MAX_XFER_SIZE;
    }
    if (dwc2_split_required(pipe) != 0)
    {
        max_length = pipe->max_packet;
    }
    length = (remaining < max_length) ? remaining : max_length;
    direction = ((utr->setup.bmRequestType & REQ_TYPE_IN) != 0U) ?
                REQ_TYPE_IN : REQ_TYPE_OUT;
    pipe->ctrl_state = DWC2_CTRL_DATA;
    return dwc2_ctrl_start_stage(pipe, DWC2_CTRL_DATA,
                                 &utr->buff[pipe->ctrl_offset], length,
                                 direction, pipe->ctrl_data_pid);
}

static int dwc2_ctrl_start_status(DWC2_PIPE_T *pipe)
{
    UTR_T *utr;
    uint8_t direction;

    if ((pipe == USBNULL) || (pipe->active_utr == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    utr = pipe->active_utr;
    direction = REQ_TYPE_IN;
    if (utr->data_len != 0U)
    {
        direction = ((utr->setup.bmRequestType & REQ_TYPE_IN) != 0U) ?
                    REQ_TYPE_OUT : REQ_TYPE_IN;
    }
    pipe->ctrl_state = DWC2_CTRL_STATUS;
    return dwc2_ctrl_start_stage(pipe, DWC2_CTRL_STATUS, USBNULL, 0U,
                                 direction, DWC2_CTRL_PID_DATA1);
}

static void dwc2_ctrl_advance(DWC2_CHANNEL_T *ch, uint32_t hcint)
{
    (void)hcint;
    DWC2_PIPE_T *pipe;
    UTR_T *utr;
    uint32_t actual;
    uint32_t requested;
    int ret;

    if ((ch == USBNULL) || (ch->pipe == USBNULL) ||
        (ch->utr == USBNULL))
    {
        return;
    }
    pipe = ch->pipe;
    utr = ch->utr;
    if (pipe->ctrl_state == DWC2_CTRL_SETUP)
    {
        dwc2_log_completion_post_policy(pipe, ch, USBH_OK,
                                        DWC2_POLICY_NEXT_CHUNK);
        ret = (utr->data_len != 0U) ? dwc2_ctrl_start_data(pipe) :
              dwc2_ctrl_start_status(pipe);
        if (ret != DWC2_OK)
        {
            dwc2_ctrl_finish(pipe, ret);
        }
        return;
    }
    if (pipe->ctrl_state == DWC2_CTRL_DATA)
    {
        actual = ch->transferred;
        requested = ch->requested;
        if (dwc2_split_required(pipe) != 0)
        {
            /* CSPLIT OUT programs zero bytes; only the logical packet counts. */
            requested = pipe->split_segment_length;
            actual = ch->completion_actual;
            if ((ch->completion_valid == 0U) || (ch->completion_accounted != 0U) ||
                (actual > requested) ||
                ((pipe->split_stage_desc.direction == REQ_TYPE_OUT) && (actual != requested)) ||
                (pipe->ctrl_offset > utr->data_len) || (utr->xfer_len != pipe->ctrl_offset) ||
                (actual > (utr->data_len - pipe->ctrl_offset)))
            {
                dwc2_ctrl_finish(pipe, USBH_ERR_TRANSFER);
                return;
            }
            ch->completion_accounted = 1U;
            pipe->ctrl_offset += actual;
        }
        else
        {
            /* Preserve direct-route chunk accounting and its existing clamp. */
            if (actual > requested)
            {
                actual = requested;
            }
            pipe->ctrl_offset += actual;
            if (pipe->ctrl_offset > utr->data_len)
            {
                pipe->ctrl_offset = utr->data_len;
            }
        }
        utr->xfer_len += actual;
        dwc2_log_completion_post_policy(pipe, ch, USBH_OK,
                                        DWC2_POLICY_NEXT_CHUNK);
        if ((actual < requested) || (pipe->ctrl_offset >= utr->data_len))
        {
            ret = dwc2_ctrl_start_status(pipe);
        }
        else
        {
            pipe->ctrl_data_pid = (pipe->ctrl_data_pid ==
                                   DWC2_CTRL_PID_DATA1) ?
                                  DWC2_CTRL_PID_DATA0 :
                                  DWC2_CTRL_PID_DATA1;
            ret = dwc2_ctrl_start_data(pipe);
        }
        if (ret != DWC2_OK)
        {
            dwc2_ctrl_finish(pipe, ret);
        }
        return;
    }
    if (pipe->ctrl_state == DWC2_CTRL_STATUS)
    {
        dwc2_log_completion_post_policy(pipe, ch, USBH_OK,
                                        DWC2_POLICY_COMPLETE);
        dwc2_ctrl_finish(pipe, USBH_OK);
    }
}

static int dwc2_ctrl_retry(DWC2_CHANNEL_T *ch, uint32_t hcint)
{
    if ((ch == USBNULL) || (ch->pipe == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if ((hcint & HSUSBH_HCINT_NAK_Msk) != 0U)
    {
        ch->pipe->nak_count++;
    }
    if ((hcint & HSUSBH_HCINT_NYET_Msk) != 0U)
    {
        ch->pipe->nyet_count++;
    }
    if ((ch->pipe->nak_count + ch->pipe->nyet_count) >=
        DWC2_MAX_RETRIES)
    {
        return USBH_ERR_TIMEOUT;
    }
    if (ch->pipe->ctrl_state == DWC2_CTRL_SETUP)
    {
        dwc2_log_completion_post_policy(ch->pipe, ch, USBH_OK,
                                        DWC2_POLICY_RETRY);
        return dwc2_ctrl_start_setup(ch->pipe);
    }
    if (ch->pipe->ctrl_state == DWC2_CTRL_DATA)
    {
        dwc2_log_completion_post_policy(ch->pipe, ch, USBH_OK,
                                        DWC2_POLICY_RETRY);
        return dwc2_ctrl_start_data(ch->pipe);
    }
    if (ch->pipe->ctrl_state == DWC2_CTRL_STATUS)
    {
        dwc2_log_completion_post_policy(ch->pipe, ch, USBH_OK,
                                        DWC2_POLICY_RETRY);
        return dwc2_ctrl_start_status(ch->pipe);
    }
    return DWC2_ERR_INVALID_PARAM;
}

static uint32_t dwc2_bulk_hcchar(const DWC2_PIPE_T *pipe)
{
    uint32_t hcchar;

    hcchar = ((uint32_t)pipe->max_packet << HSUSBH_HCCHAR_MPS_Pos) &
             HSUSBH_HCCHAR_MPS_Msk;
    hcchar |= ((uint32_t)pipe->ep_num << HSUSBH_HCCHAR_EPNum_Pos) &
              HSUSBH_HCCHAR_EPNum_Msk;
    hcchar |= ((uint32_t)EP_ATTR_TT_BULK << HSUSBH_HCCHAR_EPType_Pos) &
              HSUSBH_HCCHAR_EPType_Msk;
    hcchar |= (1UL << HSUSBH_HCCHAR_EC_Pos) & HSUSBH_HCCHAR_EC_Msk;
    if (pipe->direction == REQ_TYPE_IN)
    {
        hcchar |= HSUSBH_HCCHAR_EPDir_Msk;
    }
    hcchar |= ((uint32_t)pipe->udev->dev_num <<
               HSUSBH_HCCHAR_DevAddr_Pos) &
              HSUSBH_HCCHAR_DevAddr_Msk;
    return hcchar;
}

static int dwc2_bulk_start(DWC2_PIPE_T *pipe)
{
    DWC2_CHANNEL_T *ch;
    UTR_T *utr;
    DWC2_XFER_DESC_T desc;
    uint32_t remaining;
    uint32_t length;
    uint32_t max_length;
    uint32_t packet_count;
    uint8_t pid;
    int ret;

    if ((pipe == USBNULL) || (pipe->active_utr == USBNULL) ||
        (pipe->udev == USBNULL) || (pipe->udev->speed == SPEED_LOW))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if (usbh_device_can_submit(pipe->udev) == 0)
    {
        return USBH_ERR_BUSY;
    }
    ret = dwc2_pipe_admit_direct(pipe);
    if (ret != DWC2_OK)
    {
        return ret;
    }
    utr = pipe->active_utr;
    if (utr->xfer_len > utr->data_len)
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    ch = pipe->channel;
    if (ch == USBNULL)
    {
        ch = dwc2_channel_alloc(pipe, utr);
    }
    if (ch == USBNULL)
    {
        return DWC2_ERR_NO_RESOURCE;
    }

    remaining = utr->data_len - utr->xfer_len;
    max_length = (uint32_t)pipe->max_packet * DWC2_BULK_MAX_PACKET_COUNT;
    if (max_length > DWC2_BULK_MAX_XFER_SIZE)
    {
        max_length = DWC2_BULK_MAX_XFER_SIZE;
    }
    length = (remaining < max_length) ? remaining : max_length;
    packet_count = (length == 0U) ? 1U :
                   ((length + pipe->max_packet - 1U) / pipe->max_packet);
    if (packet_count > DWC2_BULK_MAX_PACKET_COUNT)
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    pid = (pipe->data_toggle == 0U) ? DWC2_CTRL_PID_DATA0 :
                                      DWC2_CTRL_PID_DATA1;
    (void)memset(&desc, 0, sizeof(desc));
    desc.buffer = (length == 0U) ? USBNULL : &utr->buff[utr->xfer_len];
    desc.length = length;
    desc.dma_address = (length == 0U) ? (uintptr_t)0 :
                       (uintptr_t)desc.buffer;
    desc.pid = pid;
    desc.direction = pipe->direction;
    desc.hcchar = dwc2_bulk_hcchar(pipe);
    desc.hctsiz = (length & HSUSBH_HCTSIZ_XferSize_Msk) |
                  ((packet_count << HSUSBH_HCTSIZ_PktCnt_Pos) &
                   HSUSBH_HCTSIZ_PktCnt_Msk) |
                  (((uint32_t)pid << HSUSBH_HCTSIZ_Pid_Pos) &
                   HSUSBH_HCTSIZ_Pid_Msk);
    ret = dwc2_split_prepare(pipe, &desc);
    if (ret != DWC2_OK)
    {
        return ret;
    }
    pipe->submitted_length = length;
    pipe->submitted_packets = (uint16_t)packet_count;
    pipe->retry_pending = 0U;
    pipe->retry_wait_sof = 0U;
    pipe->retry_due_sof = 0U;
    dwc2_bulk_retry_sof_update();
    if (dwc2_split_required(pipe) != 0)
    {
        DWC2_XFER_LOG("DWC2_SPLIT_BULK_START dev=%u ep=%u dir=%u len=%u "
                      "hub=%u port=%u depth=%u gen=%lu\n",
                      (unsigned int)pipe->udev->dev_num,
                      (unsigned int)pipe->ep_num,
                      (unsigned int)pipe->direction,
                      (unsigned int)length,
                      (unsigned int)pipe->tt.hub_address,
                      (unsigned int)pipe->tt.port_address,
                      (unsigned int)pipe->route.depth,
                      (unsigned long)pipe->route_generation);
        return DWC2_OK;
    }
    DWC2_XFER_LOG("DWC2 Bulk stage ch=%u ep=%u len=%u pkt=%u "
                  "HCCHAR=0x%08x HCTSIZ=0x%08x HCDMA=0x%08x\n",
                  ch->channel_num, pipe->ep_num, length, packet_count,
                  desc.hcchar, desc.hctsiz, (uint32_t)desc.dma_address);
    return dwc2_channel_start(ch, &desc);
}

void dwc2_nonperiodic_kick(void)
{
    uint32_t scan;
    uint32_t index;
    uint32_t primask;
    DWC2_PIPE_T *pipe;
    UTR_T *utr;
    int ret;

    if ((_dwc0 == USBNULL) ||
        ((_dwc0->HPRT & (HSUSBH_HPRT_PrtConnSts_Msk |
                         HSUSBH_HPRT_PrtEna_Msk)) !=
         (HSUSBH_HPRT_PrtConnSts_Msk | HSUSBH_HPRT_PrtEna_Msk)))
    {
        return;
    }

    for (scan = 0U; scan < DWC2_MAX_PIPES; scan++)
    {
        index = ((uint32_t)g_dwc2_hcd.nonperiodic_next_pipe + scan) %
                DWC2_MAX_PIPES;
        pipe = &g_dwc2_hcd.pipe_pool[index];
        /* Claim foreground work atomically against the SOF retry dispatcher. */
        primask = dwc2_enter_critical();
        if ((pipe->in_use == 0U) ||
            (pipe->ep_type != EP_ATTR_TT_BULK) ||
            (usbh_device_can_submit(pipe->udev) == 0) ||
            (pipe->timeout_pending != 0U))
        {
            dwc2_exit_critical(primask);
            continue;
        }
        if (pipe->active_utr == USBNULL)
        {
            if (pipe->queue_head == USBNULL)
            {
                dwc2_exit_critical(primask);
                continue;
            }
            utr = dwc2_queue_pop(pipe);
            if (utr == USBNULL)
            {
                dwc2_exit_critical(primask);
                continue;
            }
            pipe->active_utr = utr;
            pipe->nak_count = 0U;
            pipe->nyet_count = 0U;
            pipe->retry_wait_sof = 0U;
            pipe->retry_due_sof = 0U;
            pipe->deadline_active = 1U;
            pipe->timeout_pending = 0U;
            pipe->deadline_start = get_ticks();
        }
        else if ((pipe->retry_pending == 0U) ||
                 (pipe->retry_wait_sof != 0U))
        {
            dwc2_exit_critical(primask);
            continue;
        }
        utr = pipe->active_utr;
        pipe->retry_pending = 0U;
        dwc2_exit_critical(primask);
        ret = (pipe->ping_pending != 0U) ?
              dwc2_bulk_start_ping(pipe) : dwc2_bulk_start(pipe);
        if (ret == DWC2_OK)
        {
            g_dwc2_hcd.nonperiodic_next_pipe =
                (uint8_t)((index + 1U) % DWC2_MAX_PIPES);
            continue;
        }
        if (ret == DWC2_ERR_NO_RESOURCE)
        {
            pipe->retry_pending = 1U;
            break;
        }
        if (pipe->channel != USBNULL)
        {
            if (dwc2_channel_release_owned(pipe->channel,
                    pipe->channel->owner_generation) != DWC2_OK)
            {
                g_dwc2_hcd.transfer_faulted = 1U;
                g_dwc2_hcd.faulted_utr = utr;
                continue;
            }
        }
        pipe->active_utr = USBNULL;
        dwc2_complete_utr(utr, ret, utr->xfer_len);
        dwc2_pipe_put(pipe);
    }
}

/**
 * @brief Restart one SOF-deferred Bulk IN request without polling the stack.
 * @param[in] pipe Pipe selected by the bounded SOF retry service.
 * @return DWC2_OK on restart, otherwise a resource or terminal error.
 * @details Called only from the USB SOF IRQ after periodic dispatch. The same
 *          UTR, PID, byte offset and deadline are retained. Completion callbacks
 *          and dispatch of unrelated queued requests remain foreground work.
 */
int dwc2_bulk_retry_start(DWC2_PIPE_T *pipe)
{
    int ret;

    if ((pipe == USBNULL) || (pipe->in_use == 0U) ||
        (pipe->ep_type != EP_ATTR_TT_BULK) ||
        (pipe->direction != REQ_TYPE_IN) ||
        (pipe->active_utr == USBNULL) || (pipe->retry_pending == 0U) ||
        (usbh_device_can_submit(pipe->udev) == 0) ||
        (pipe->retry_wait_sof == 0U) || (pipe->deadline_active == 0U) ||
        (pipe->timeout_pending != 0U) || (pipe->channel != USBNULL))
    {
        return DWC2_ERR_NO_RESOURCE;
    }
        /* Synchronous callers may not run the foreground timeout service. */
        ret = ((get_ticks() - pipe->deadline_start) >= DWC2_XFER_TIMEOUT_TICKS) ?
            USBH_ERR_TIMEOUT : dwc2_bulk_start(pipe);
    if (ret == DWC2_ERR_NO_RESOURCE)
    {
        /* A failed preparation may have allocated, but not enabled, a channel. */
        if ((pipe->channel != USBNULL) &&
            (pipe->channel->state == DWC2_CH_STARTING))
        {
            (void)dwc2_channel_release_owned(pipe->channel,
                                            pipe->channel->owner_generation);
        }
        dwc2_bulk_retry_defer(pipe);
    }
    else if (ret != DWC2_OK)
    {
        /* Finish only this UTR; do not run the full kick from the SOF IRQ. */
        g_dwc2_hcd.sof_kick_pending = 1U;
        dwc2_bulk_finish_core(pipe, ret, 1U, 0U);
    }
    return ret;
}

static int dwc2_bulk_start_ping(DWC2_PIPE_T *pipe)
{
    DWC2_CHANNEL_T *ch;
    DWC2_XFER_DESC_T desc;

    if ((pipe == USBNULL) || (pipe->active_utr == USBNULL) ||
        (pipe->udev == USBNULL) ||
        (pipe->udev->speed != SPEED_HIGH) ||
        (pipe->direction == REQ_TYPE_IN))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    ch = pipe->channel;
    if (ch == USBNULL)
    {
        ch = dwc2_channel_alloc(pipe, pipe->active_utr);
    }
    if (ch == USBNULL)
    {
        return DWC2_ERR_NO_RESOURCE;
    }
    (void)memset(&desc, 0, sizeof(desc));
    desc.direction = REQ_TYPE_OUT;
    desc.hcchar = dwc2_bulk_hcchar(pipe);
    desc.hctsiz = HSUSBH_HCTSIZ_DoPng_Msk |
                  (1UL << HSUSBH_HCTSIZ_PktCnt_Pos);
    pipe->submitted_length = 0U;
    pipe->submitted_packets = 1U;
    pipe->retry_pending = 0U;
    DWC2_XFER_LOG("DWC2 Bulk PING ch=%u ep=%u HCCHAR=0x%08x "
                  "HCTSIZ=0x%08x\n", ch->channel_num, pipe->ep_num,
                  desc.hcchar, desc.hctsiz);
    return dwc2_channel_start(ch, &desc);
}

static void dwc2_bulk_update_toggle(DWC2_PIPE_T *pipe,
                                    DWC2_CHANNEL_T *ch)
{
    uint32_t remaining_packets;
    uint32_t completed_packets;

    if ((pipe == USBNULL) || (ch == USBNULL) ||
        (ch->completion_valid == 0U))
    {
        return;
    }
    remaining_packets = ch->completion_remaining_packets;
    completed_packets = (pipe->submitted_packets >= remaining_packets) ?
                        ((uint32_t)pipe->submitted_packets -
                         remaining_packets) : 0U;
    if ((completed_packets & 1U) != 0U)
    {
        pipe->data_toggle ^= 1U;
        if (pipe->ep != USBNULL)
        {
            pipe->ep->bToggle = pipe->data_toggle;
        }
    }
}

static uint32_t dwc2_record_completion_actual(DWC2_PIPE_T *pipe,
                                               DWC2_CHANNEL_T *ch)
{
    UTR_T *utr;
    uint32_t actual;

    if ((pipe == USBNULL) || (ch == USBNULL) ||
        (pipe->active_utr == USBNULL) ||
        (ch->completion_valid == 0U) ||
        (ch->completion_accounted != 0U))
    {
        return 0U;
    }
    utr = pipe->active_utr;
    ch->completion_accounted = 1U;
    actual = ch->completion_actual;
    if (actual > pipe->submitted_length)
    {
        actual = pipe->submitted_length;
    }
    if ((utr->xfer_len + actual) > utr->data_len)
    {
        actual = utr->data_len - utr->xfer_len;
    }
    if ((pipe->ep_type == EP_ATTR_TT_CTRL) &&
        (pipe->ctrl_state != DWC2_CTRL_DATA))
    {
        return 0U;
    }
    if ((utr->xfer_len + actual) > utr->data_len)
    {
        actual = utr->data_len - utr->xfer_len;
    }
    utr->xfer_len += actual;
    return actual;
}

static int dwc2_bulk_retry(DWC2_CHANNEL_T *ch, uint32_t hcint)
{
    DWC2_PIPE_T *pipe;
    UTR_T *utr;
    uint8_t pid;
    uint8_t toggle;

    if ((ch == USBNULL) || (ch->pipe == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    pipe = ch->pipe;
    if ((hcint & HSUSBH_HCINT_NAK_Msk) != 0U)
    {
        pipe->nak_count++;
    }
    if ((hcint & HSUSBH_HCINT_NYET_Msk) != 0U)
    {
        pipe->nyet_count++;
        if ((pipe->udev != USBNULL) &&
            (pipe->udev->speed == SPEED_HIGH) &&
            (pipe->direction != REQ_TYPE_IN))
        {
            pipe->ping_pending = 1U;
        }
    }
    if ((pipe->direction == REQ_TYPE_IN) &&
        ((hcint & HSUSBH_HCINT_NAK_Msk) != 0U) &&
        ((hcint & HSUSBH_HCINT_NYET_Msk) == 0U))
    {
        utr = ch->utr;
        pid = ch->pid;
        toggle = pipe->data_toggle;
        (void)dwc2_channel_release_owned(ch, ch->owner_generation);
        dwc2_bulk_retry_defer(pipe);
        dwc2_log_completion_post_policy(pipe, ch, USBH_OK,
                                        DWC2_POLICY_RETRY);
        return DWC2_OK;
    }
    if ((pipe->nak_count + pipe->nyet_count) >= DWC2_MAX_RETRIES)
    {
        return USBH_ERR_TIMEOUT;
    }
    pipe->retry_pending = 1U;
    dwc2_log_completion_post_policy(pipe, ch, USBH_OK,
                                    DWC2_POLICY_RETRY);
    (void)dwc2_channel_release_owned(ch, ch->owner_generation);
    return DWC2_OK;
}

static void dwc2_bulk_finish(DWC2_PIPE_T *pipe, int status)
{
    dwc2_bulk_finish_ex(pipe, status, 1U);
}

void dwc2_bulk_split_failed(DWC2_PIPE_T *pipe, int status)
{
    if ((pipe == USBNULL) || (pipe->ep_type != EP_ATTR_TT_BULK))
    {
        return;
    }
    dwc2_bulk_finish(pipe, status);
}

static void dwc2_bulk_finish_ex(DWC2_PIPE_T *pipe, int status,
                                uint8_t queue_callback)
{
    dwc2_bulk_finish_core(pipe, status, queue_callback, 1U);
}

/**
 * @brief Stop deferred retries before a Bulk termination releases its channel.
 * @param[in] pipe Bulk pipe being cancelled or completed.
 * @return None.
 * @details Publishes termination under the IRQ lock so a SOF cannot restart a
 *          channel-less UTR while foreground cancellation is in progress.
 */
static void dwc2_bulk_retry_stop(DWC2_PIPE_T *pipe)
{
    uint32_t primask;

    if ((pipe == USBNULL) || (pipe->ep_type != EP_ATTR_TT_BULK))
    {
        return;
    }
    primask = dwc2_enter_critical();
    pipe->timeout_pending = 1U;
    pipe->retry_pending = 0U;
    pipe->retry_wait_sof = 0U;
    pipe->retry_due_sof = 0U;
    dwc2_exit_critical(primask);
    dwc2_bulk_retry_sof_update();
}

/**
 * @brief Complete one Bulk UTR with optional dispatch of unrelated work.
 * @param[in] pipe Pipe owning the active UTR.
 * @param[in] status USB completion status.
 * @param[in] queue_callback Whether to enqueue the completion callback.
 * @param[in] kick_next Whether ordinary non-periodic dispatch is allowed.
 * @return None.
 * @details SOF retry failures pass zero for kick_next to keep IRQ work bounded.
 */
static void dwc2_bulk_finish_core(DWC2_PIPE_T *pipe, int status,
                                  uint8_t queue_callback, uint8_t kick_next)
{
    UTR_T *utr;
    uint32_t xfer_len;

    if ((pipe == USBNULL) || (pipe->active_utr == USBNULL))
    {
        return;
    }
    dwc2_bulk_retry_stop(pipe);
    if (pipe->channel != USBNULL)
    {
        if (dwc2_channel_release_owned(pipe->channel,
                pipe->channel->owner_generation) != DWC2_OK)
        {
            g_dwc2_hcd.transfer_faulted = 1U;
            g_dwc2_hcd.faulted_utr = pipe->active_utr;
            return;
        }
    }
    utr = pipe->active_utr;
    xfer_len = utr->xfer_len;
    pipe->active_utr = USBNULL;
    pipe->retry_pending = 0U;
    pipe->retry_wait_sof = 0U;
    pipe->retry_due_sof = 0U;
    pipe->ping_pending = 0U;
    pipe->deadline_active = 0U;
    pipe->timeout_pending = 0U;
    dwc2_bulk_retry_sof_update();
    if (kick_next != 0U)
    {
        dwc2_nonperiodic_kick();
    }
    dwc2_complete_utr_ex(utr, status, xfer_len, queue_callback);
    if (pipe->queue_head == USBNULL)
    {
        dwc2_pipe_put(pipe);
    }
}

static void dwc2_cancel_pipe(DWC2_PIPE_T *pipe, int status,
                             uint8_t queue_callback)
{
    UTR_T *utr;
    uint32_t u32Scan;
    int ret;

    if (pipe == USBNULL)
    {
        return;
    }
    if (pipe->active_utr != USBNULL)
    {
        dwc2_bulk_retry_stop(pipe);
        ret = (pipe->channel == USBNULL) ? DWC2_OK :
              dwc2_channel_halt(pipe->channel, DWC2_HALT_DISCONNECT);
        if (ret == DWC2_OK)
        {
            if (pipe->ep_type == EP_ATTR_TT_BULK)
            {
                (void)dwc2_record_completion_actual(pipe, pipe->channel);
            }
            else if (pipe->ep_type == EP_ATTR_TT_CTRL)
            {
                (void)dwc2_record_completion_actual(pipe, pipe->channel);
            }
            if (pipe->ep_type == EP_ATTR_TT_BULK)
            {
                dwc2_bulk_finish_ex(pipe, status, queue_callback);
            }
            else
            {
                dwc2_ctrl_finish_ex(pipe, status, queue_callback);
            }
        }
        else
        {
            g_dwc2_hcd.transfer_faulted = 1U;
            g_dwc2_hcd.faulted_utr = pipe->active_utr;
        }
        if (pipe->active_utr != USBNULL)
        {
            return;
        }
    }
    for (u32Scan = 0U; u32Scan < DMA_MEM_UNIT_NUM; u32Scan++)
    {
        utr = dwc2_queue_pop(pipe);
        if (utr == USBNULL)
        {
            break;
        }
        dwc2_complete_utr_ex(utr, status, 0U, queue_callback);
    }
    dwc2_pipe_put(pipe);
}

void dwc2_xfer_on_channel_halt(DWC2_CHANNEL_T *ch)
{
    DWC2_PIPE_T *pipe;
    int status;

    if ((ch == USBNULL) || (ch->pipe == USBNULL))
    {
        return;
    }
    pipe = ch->pipe;
    if (dwc2_split_required(pipe) != 0)
    {
        dwc2_split_abort(pipe);
    }
    status = dwc2_halt_status((DWC2_HALT_REASON_E)ch->halt_reason);
    if (pipe->ep_type == EP_ATTR_TT_BULK)
    {
        (void)dwc2_record_completion_actual(pipe, ch);
        dwc2_log_completion_post_policy(pipe, ch, status,
                                        DWC2_POLICY_TERMINAL);
        dwc2_bulk_finish_ex(pipe, status, 1U);
    }
    else if (pipe->ep_type == EP_ATTR_TT_CTRL)
    {
        (void)dwc2_record_completion_actual(pipe, ch);
        dwc2_log_completion_post_policy(pipe, ch, status,
                                        DWC2_POLICY_TERMINAL);
        dwc2_ctrl_finish_ex(pipe, status, 1U);
    }
    else if (pipe->ep_type == EP_ATTR_TT_INT)
    {
        dwc2_intr_halt_complete(ch, status);
    }
    else if (pipe->ep_type == EP_ATTR_TT_ISO)
    {
        dwc2_iso_halt_complete(ch, status);
    }
}

void dwc2_timeout_service(void)
{
    uint32_t i;
    uint32_t now;
    DWC2_PIPE_T *pipe;
    int ret;

    now = get_ticks();
    for (i = 0U; i < DWC2_MAX_PIPES; i++)
    {
        pipe = &g_dwc2_hcd.pipe_pool[i];
        if ((pipe->in_use == 0U) || (pipe->active_utr == USBNULL) ||
            (pipe->deadline_active == 0U) ||
            (pipe->timeout_pending != 0U))
        {
            continue;
        }
        if ((now - pipe->deadline_start) < DWC2_XFER_TIMEOUT_TICKS)
        {
            continue;
        }
        if (pipe->ep_type == EP_ATTR_TT_ISO)
        {
            dwc2_iso_timeout(pipe);
            continue;
        }
        pipe->timeout_pending = 1U;
        if (pipe->channel != USBNULL)
        {
            ret = dwc2_channel_halt_async(pipe->channel,
                                          DWC2_HALT_TIMEOUT);
            if (ret != DWC2_OK)
            {
                pipe->timeout_pending = 0U;
                g_dwc2_hcd.transfer_faulted = 1U;
                g_dwc2_hcd.faulted_utr = pipe->active_utr;
            }
            else
            {
                dwc2_xfer_on_channel_halt(pipe->channel);
            }
        }
        else if (pipe->ep_type == EP_ATTR_TT_BULK)
        {
            dwc2_bulk_finish_ex(pipe, USBH_ERR_TIMEOUT, 1U);
        }
        else if (pipe->ep_type == EP_ATTR_TT_CTRL)
        {
            dwc2_ctrl_finish_ex(pipe, USBH_ERR_TIMEOUT, 1U);
        }
        else if (pipe->ep_type == EP_ATTR_TT_INT)
        {
            dwc2_intr_timeout(pipe);
        }
    }
}

static uint32_t dwc2_ctrl_hcchar(const DWC2_PIPE_T *pipe,
                                  uint8_t direction)
{
    uint32_t hcchar;

    hcchar = ((uint32_t)pipe->max_packet << HSUSBH_HCCHAR_MPS_Pos) &
             HSUSBH_HCCHAR_MPS_Msk;
    hcchar |= ((uint32_t)pipe->ep_num << HSUSBH_HCCHAR_EPNum_Pos) &
              HSUSBH_HCCHAR_EPNum_Msk;
    if (direction == REQ_TYPE_IN)
    {
        hcchar |= HSUSBH_HCCHAR_EPDir_Msk;
    }
    if (pipe->udev->speed == SPEED_LOW)
    {
        hcchar |= HSUSBH_HCCHAR_LSpdDev_Msk;
    }
    hcchar |= (1UL << HSUSBH_HCCHAR_EC_Pos) & HSUSBH_HCCHAR_EC_Msk;
    hcchar |= ((uint32_t)pipe->udev->dev_num << HSUSBH_HCCHAR_DevAddr_Pos) &
              HSUSBH_HCCHAR_DevAddr_Msk;
    return hcchar;
}

static int dwc2_ctrl_start_stage(DWC2_PIPE_T *pipe,
                                  uint8_t stage,
                                  uint8_t *buffer,
                                  uint32_t length,
                                  uint8_t direction,
                                  uint8_t pid)
{
    DWC2_XFER_DESC_T desc;
    uint32_t packet_count;
    uint32_t max_packet;
    int ret;

    if ((pipe == USBNULL) || (pipe->channel == USBNULL) ||
        ((length != 0U) && (buffer == USBNULL)))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if (usbh_device_can_submit(pipe->udev) == 0)
    {
        return USBH_ERR_BUSY;
    }
    max_packet = pipe->max_packet;
    if (max_packet == 0U)
    {
        return DWC2_ERR_HW_CONFIG;
    }
    packet_count = (length == 0U) ? 1U :
                   ((length + max_packet - 1U) / max_packet);
    if (packet_count > DWC2_CTRL_MAX_PACKET_COUNT)
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    (void)memset(&desc, 0, sizeof(desc));
    desc.buffer = buffer;
    desc.length = length;
    desc.dma_address = (length == 0U) ? (uintptr_t)0 :
                       (uintptr_t)buffer;
    desc.pid = pid;
    desc.direction = direction;
    desc.hcchar = dwc2_ctrl_hcchar(pipe, direction);
    desc.hctsiz = (length & HSUSBH_HCTSIZ_XferSize_Msk) |
                  ((packet_count << HSUSBH_HCTSIZ_PktCnt_Pos) &
                   HSUSBH_HCTSIZ_PktCnt_Msk) |
                  (((uint32_t)pid << HSUSBH_HCTSIZ_Pid_Pos) &
                   HSUSBH_HCTSIZ_Pid_Msk);
    ret = dwc2_split_prepare(pipe, &desc);
    if (ret != DWC2_OK)
    {
        return ret;
    }
    pipe->submitted_length = desc.length;
    pipe->submitted_packets = (uint16_t)((desc.hctsiz &
                                          HSUSBH_HCTSIZ_PktCnt_Msk) >>
                                         HSUSBH_HCTSIZ_PktCnt_Pos);
    if (dwc2_split_required(pipe) != 0)
    {
        return DWC2_OK;
    }
    DWC2_XFER_LOG("DWC2 EP0 stage=%u ch=%u HCCHAR=0x%08x "
                  "HCTSIZ=0x%08x HCDMA=0x%08x\n",
                  stage, pipe->channel->channel_num, desc.hcchar,
                  desc.hctsiz, (uint32_t)desc.dma_address);
    return dwc2_channel_start(pipe->channel, &desc);
}

/**
 * @brief Finish a control transfer with normal callback policy.
 * @param[in,out] pipe Active control pipe.
 * @param[in] status Terminal transfer status.
 * @return Nothing.
 * @details Uses the same proven-retirement ownership rule as explicit cancel.
 */
static void dwc2_ctrl_finish(DWC2_PIPE_T *pipe, int status)
{
    dwc2_ctrl_finish_ex(pipe, status, 1U);
}

/**
 * @brief Retire control access only after successful channel release.
 * @param[in,out] pipe Active control pipe.
 * @param[in] status Terminal transfer status.
 * @param[in] queue_callback Nonzero to queue an installed completion callback.
 * @return Nothing.
 * @details Fault-held requests remain pinned for a future recovery contract.
 *          Normal retirement detaches the active UTR before clearing its access
 *          owner and publishing completion. A deferred free without a callback
 *          is honored only after retirement, without touching caller storage.
 */
static void dwc2_ctrl_finish_ex(DWC2_PIPE_T *pipe, int status,
                                uint8_t queue_callback)
{
    DWC2_CHANNEL_T *ch;
    UTR_T *utr;
    UDEV_T *udev;
    uint32_t xfer_len;
    uint32_t u32Primask;
    uint8_t max_packet;

    if ((pipe == USBNULL) || (pipe->active_utr == USBNULL))
    {
        return;
    }
    ch = pipe->channel;
    utr = pipe->active_utr;
    if (g_dwc2_hcd.faulted_utr == utr)
    {
        /* Do not drop a fault reference or report a retained request as done. */
        return;
    }
    if ((ch != USBNULL) &&
        (dwc2_channel_release_owned(ch, ch->owner_generation) != DWC2_OK))
    {
        g_dwc2_hcd.transfer_faulted = 1U;
        g_dwc2_hcd.faulted_utr = utr;
        return;
    }
    xfer_len = utr->xfer_len;
    udev = utr->udev;
    if ((status == USBH_OK) && (udev != USBNULL) &&
        (udev->dev_num == 0U) &&
        (utr->setup.bRequest == USB_REQ_GET_DESCRIPTOR) &&
        ((((uint32_t)utr->setup.wValue >> 8U) & 0xFFU) == USB_DT_DEVICE) &&
        (xfer_len >= 8U) && (utr->buff != USBNULL))
    {
        max_packet = utr->buff[7];
        if ((max_packet == 8U) || (max_packet == 16U) ||
            (max_packet == 32U) || (max_packet == 64U))
        {
            udev->ep0.wMaxPacketSize = max_packet;
        }
    }
    pipe->channel = USBNULL;
    dwc2_split_abort(pipe);
    pipe->active_utr = USBNULL;
    pipe->ctrl_state = DWC2_CTRL_DONE;
    pipe->deadline_active = 0U;
    pipe->timeout_pending = 0U;
    if ((pipe->ep != USBNULL) && (pipe->ep->hw_pipe == pipe))
    {
        pipe->ep->hw_pipe = USBNULL;
    }
    pipe->in_use = 0U;
    if (usbh_device_can_submit(pipe->udev) != 0)
    {
        dwc2_nonperiodic_kick();
    }
    /* Do not expose an owner-free gap before callback publication/reaping. */
    u32Primask = dwc2_xfer_enter_critical();
    utr->hcd_control_owned = 0U;
    dwc2_complete_utr_ex(utr, status, xfer_len, queue_callback);
    if ((utr->hcd_free_pending != 0U) &&
        (utr->hcd_callback_pending == 0U))
    {
        free_utr(utr);
    }
    dwc2_xfer_exit_critical(u32Primask);
}
