/**************************************************************************//**
 * @file     dwc2_iso_policy.c
 * @brief    Root-direct full-speed ISO IN singleton, eight packets per UTR.
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 * @details Metadata/queue transitions use the HCD global critical section.
 *          Cache maintenance, DMA start, copying and synchronous halt run
 *          outside it. This policy never invokes an application callback.
 *****************************************************************************/

#include "dwc2_internal.h"
#include <string.h>

#define DWC2_ISO_CACHE_ALIGNMENT       (32U)
#define DWC2_ISO_PID_DATA0             (0U)
#define DWC2_ISO_PACKET_COUNT          (1U)
#define DWC2_ISO_FRAME_MASK            (0x3FFFU)
#define DWC2_ISO_EPOCH_HALF_RANGE      (0x80000000UL)
#define DWC2_ISO_INITIAL_LEAD          (2U * DWC2_ISO_UF_PER_FRAME)
#define DWC2_ISO_UTR_SPAN              (IF_PER_UTR * DWC2_ISO_UF_PER_FRAME)
#define DWC2_ISO_HORIZON               (DWC2_ISO_UTR_SLOTS * DWC2_ISO_UTR_SPAN)
#define DWC2_ISO_HALT_WATCHDOG_TICKS    (2U)
#define DWC2_ISO_RETIRE_NONE           (0U)
#define DWC2_ISO_RETIRE_PACKET         (1U)
#define DWC2_ISO_RETIRE_UTR            (2U)
#define DWC2_ISO_RETIRE_STREAM         (3U)

#if (IF_PER_UTR != 8U) || (DWC2_ISO_UTR_SLOTS != 8U) || \
    (DWC2_ISO_UF_PER_FRAME != 8U) || (DWC2_ISO_FS_MAX_PACKET != 256U)
#error "The FS ISO IN MVP requires eight packets, eight slots and 256-byte staging."
#endif

/** @brief Immutable request snapshot, retained until completion is queued. */
typedef struct
{
    UTR_T *utr;
    uint8_t *buffer[IF_PER_UTR];
    uint16_t capacity[IF_PER_UTR];
    uint32_t first_service_epoch;
    uint8_t result_mask;
} DWC2_ISO_SLOT_T;

/** @brief Singleton lifetime and its one outstanding retirement decision. */
typedef struct
{
    DWC2_PIPE_T *pipe;
    DWC2_ISO_SLOT_T slot[DWC2_ISO_UTR_SLOTS];
    uint32_t tail_service_epoch;
    int retire_status;
    uint8_t retire_scope;
    uint8_t queue_callback;
    volatile uint8_t stopping;
    volatile uint8_t starting;
    volatile uint8_t retiring;
    volatile uint8_t cancel_busy;
    volatile uint8_t quarantined;
    volatile uint8_t invalidated;
    uint8_t kicking;
} DWC2_ISO_CONTEXT_T;

/* Staging exclusively owns whole cache lines; user buffers are never DMA targets. */
__ALIGNED(DWC2_ISO_CACHE_ALIGNMENT)
static uint8_t s_iso_dma[DWC2_ISO_FS_MAX_PACKET];
static DWC2_ISO_CONTEXT_T s_iso;

#if (DWC2_ISO_DIAG_ENABLE != 0U)
static DWC2_ISO_DIAG_ENTRY_T s_asIsoDiag[DWC2_ISO_DIAG_CAPACITY];
static DWC2_ISO_DIAG_SUMMARY_T s_sIsoDiagSummary;
static uint8_t s_u8IsoDiagActive;
#endif

static int dwc2_iso_service(DWC2_PIPE_T *pipe, uint16_t now_uf);
static void dwc2_iso_missed(DWC2_PIPE_T *pipe, uint16_t now_uf);
static void dwc2_iso_cancel_pipe(DWC2_PIPE_T *pipe);
static void dwc2_iso_stop_async(int status);
static void dwc2_iso_drain_stopped(void);

static const DWC2_PERIODIC_OPS_T s_iso_periodic_ops =
{
    .service = dwc2_iso_service,
    .missed = dwc2_iso_missed,
    .cancel = dwc2_iso_cancel_pipe
};

/**
 * @brief Record a bounded ISO channel event without UART or allocation.
 * @param[in] psChannel Live ISO channel owned by the caller.
 * @param[in] u32Event START or RETIRE.
 * @param[in] u32HccharWritten START value committed to HCCHAR, zero on RETIRE.
 * @param[in] u32HctsizWritten START HCTSIZ request, zero on RETIRE.
 * @param[in] i32Status Sanitized packet retirement status, zero on START.
 * @param[in] u32Actual Sanitized actual length, zero on START.
 * @return Nothing.
 * @details Caller holds the HCD critical section. After 32 events only scalar
 *          counters change, with no extra MMIO reads. HFNUM brackets expose a
 *          frame rollover during capture; MMIO fields are not an atomic image.
 */
static void dwc2_iso_diag_record_locked(const DWC2_CHANNEL_T *psChannel,
                                       uint32_t u32Event,
                                       uint32_t u32HccharWritten,
                                       uint32_t u32HctsizWritten,
                                       int32_t i32Status, uint32_t u32Actual)
{
#if (DWC2_ISO_DIAG_ENABLE != 0U)
    DWC2_ISO_DIAG_ENTRY_T *psEntry;
    uint32_t u32Channel;

    if ((s_u8IsoDiagActive == 0U) || (psChannel == USBNULL) ||
        (psChannel->pipe == USBNULL) || (_dwc0 == USBNULL) ||
        (psChannel->pipe->ep_type != EP_ATTR_TT_ISO) ||
        (psChannel->channel_num >= DWC2_ACTIVE_CHANNELS))
    {
        return;
    }
    if (u32Event == DWC2_ISO_DIAG_START)
    {
        s_sIsoDiagSummary.u32Starts++;
    }
    else
    {
        s_sIsoDiagSummary.u32Retired++;
        if (i32Status != USBH_OK)
        {
            s_sIsoDiagSummary.u32Errors++;
        }
        else if (u32Actual == 0U)
        {
            s_sIsoDiagSummary.u32Zlp++;
        }
        else
        {
            s_sIsoDiagSummary.u32Data++;
        }
    }
    if (s_sIsoDiagSummary.u32Kept >= DWC2_ISO_DIAG_CAPACITY)
    {
        s_sIsoDiagSummary.u32Dropped++;
        return;
    }
    u32Channel = psChannel->channel_num;
    psEntry = &s_asIsoDiag[s_sIsoDiagSummary.u32Kept];
    psEntry->u32Hfnum = _dwc0->HFNUM;
    psEntry->u32Event = u32Event;
    psEntry->u32Channel = u32Channel;
    psEntry->u32Generation = psChannel->owner_generation;
    psEntry->u32Tick = get_ticks();
    psEntry->u32Sof = g_dwc2_hcd.sof_epoch;
    psEntry->u32Epoch = g_dwc2_hcd.periodic.now_epoch;
    psEntry->u32Due = psChannel->pipe->next_due_epoch;
    psEntry->u32Hcchar = _dwc0->CH[u32Channel].HCCHAR;
    psEntry->u32HccharWritten = u32HccharWritten;
    psEntry->u32Hctsiz = _dwc0->CH[u32Channel].HCTSIZ;
    psEntry->u32HctsizWritten = u32HctsizWritten;
    psEntry->u32Hcsplt = _dwc0->CH[u32Channel].HCSPLT;
    /* HCINT is already latched/cleared by HCD; do not reread it as the cause. */
    psEntry->u32Hcint = psChannel->completion_hcint;
    psEntry->u32Actual = u32Actual;
    psEntry->i32Status = i32Status;
    psEntry->u32HfnumAfter = _dwc0->HFNUM;
    s_sIsoDiagSummary.u32Kept++;
#else
    (void)psChannel;
    (void)u32Event;
    (void)u32HccharWritten;
    (void)u32HctsizWritten;
    (void)i32Status;
    (void)u32Actual;
#endif
}

/**
 * @brief Begin a fresh diagnostic session before submitting microphone UTRs.
 * @return Nothing.
 * @details Resets debug counters only; never resets the controller or scheduler.
 *          The old array need not be cleared because only published entries read.
 */
void dwc2_iso_diag_begin(void)
{
#if (DWC2_ISO_DIAG_ENABLE != 0U)
    uint32_t u32Primask;

    u32Primask = dwc2_enter_critical();
    (void)memset(&s_sIsoDiagSummary, 0, sizeof(s_sIsoDiagSummary));
    s_sIsoDiagSummary.u32Enabled = 1U;
    if (_dwc0 != USBNULL)
    {
        s_sIsoDiagSummary.u32Hcfg = _dwc0->HCFG;
        s_sIsoDiagSummary.u32Hfir = _dwc0->HFIR;
        s_sIsoDiagSummary.u32Hprt = _dwc0->HPRT;
    }
    s_u8IsoDiagActive = 1U;
    dwc2_exit_critical(u32Primask);
#endif
}

/**
 * @brief Freeze the diagnostic log and copy a pointer-free summary.
 * @param[out] psSummary Destination summary, or NULL to freeze only.
 * @return Nothing.
 * @details Foreground calls after a successful stop or disconnect preflight.
 *          Does not stop DMA; the class/core must prove drain before UART output.
 */
void dwc2_iso_diag_end(DWC2_ISO_DIAG_SUMMARY_T *psSummary)
{
#if (DWC2_ISO_DIAG_ENABLE != 0U)
    uint32_t u32Primask;

    u32Primask = dwc2_enter_critical();
    s_u8IsoDiagActive = 0U;
    if (psSummary != USBNULL)
    {
        *psSummary = s_sIsoDiagSummary;
    }
    dwc2_exit_critical(u32Primask);
#else
    if (psSummary != USBNULL)
    {
        (void)memset(psSummary, 0, sizeof(*psSummary));
    }
#endif
}

/**
 * @brief Read a frozen event without exposing internal storage.
 * @param[in] u32Index Zero-based event index.
 * @param[out] psEntry Destination event.
 * @return One on success; zero if disabled, active, out of range or NULL.
 * @details Only a bounded scalar copy occurs under the HCD critical section.
 */
int dwc2_iso_diag_read(uint32_t u32Index, DWC2_ISO_DIAG_ENTRY_T *psEntry)
{
#if (DWC2_ISO_DIAG_ENABLE != 0U)
    uint32_t u32Primask;

    u32Primask = dwc2_enter_critical();
    if ((s_u8IsoDiagActive != 0U) || (psEntry == USBNULL) ||
        (u32Index >= s_sIsoDiagSummary.u32Kept))
    {
        dwc2_exit_critical(u32Primask);
        return 0;
    }
    *psEntry = s_asIsoDiag[u32Index];
    dwc2_exit_critical(u32Primask);
    return 1;
#else
    (void)u32Index;
    (void)psEntry;
    return 0;
#endif
}

/**
 * @brief Snapshot actual channel readback immediately after ChEna commit.
 * @param[in] psChannel Live channel with the owner already published.
 * @param[in] u32HccharWritten HCCHAR value including ChEna and OddFrm.
 * @param[in] u32HctsizWritten Requested HCTSIZ before hardware progression.
 * @return Nothing.
 * @details Caller holds the critical section; no controller registers are written.
 */
void dwc2_iso_diag_start_locked(const DWC2_CHANNEL_T *psChannel,
                               uint32_t u32HccharWritten,
                               uint32_t u32HctsizWritten)
{
    dwc2_iso_diag_record_locked(psChannel, DWC2_ISO_DIAG_START,
                                u32HccharWritten, u32HctsizWritten, USBH_OK, 0U);
}

/**
 * @brief Compare epochs without signed conversion at uint32_t rollover.
 * @param[in] now Current epoch.
 * @param[in] target Target epoch within half the uint32_t range.
 * @return Nonzero if now has reached target.
 * @details Accepted future work is limited to eight UTR time spans.
 */
static int dwc2_iso_epoch_reached(uint32_t now, uint32_t target)
{
    return ((now - target) < DWC2_ISO_EPOCH_HALF_RANGE) ? 1 : 0;
}

/**
 * @brief Find a live request in a bounded metadata scan.
 * @param[in] utr Request identity; NULL finds a free slot.
 * @return Matching slot or NULL.
 * @details Caller holds the global critical section.
 */
static DWC2_ISO_SLOT_T *dwc2_iso_find_locked(const UTR_T *utr)
{
    uint32_t index;

    for (index = 0U; index < DWC2_ISO_UTR_SLOTS; index++)
    {
        if (s_iso.slot[index].utr == utr)
        {
            return &s_iso.slot[index];
        }
    }
    return USBNULL;
}

/**
 * @brief Check controller, clock and root-port state without changing routes.
 * @return Nonzero only while a full-speed root stream may be admitted.
 * @details Caller holds the global critical section. The reservation function
 *          establishes profile_valid for a new owner, so it is not required yet.
 */
static int dwc2_iso_root_ready_locked(void)
{
    uint32_t hprt;

    if ((_dwc0 == USBNULL) || (g_dwc2_hcd.dma_enabled == 0U) ||
        (g_dwc2_hcd.port_connected == 0U) ||
        (g_dwc2_hcd.port_physical_connected == 0U) ||
        (g_dwc2_hcd.port_disconnect_pending != 0U) ||
        (g_dwc2_hcd.port_faulted != 0U) ||
        (g_dwc2_hcd.transfer_faulted != 0U) ||
        (g_dwc2_hcd.reset_in_progress != 0U) ||
        (g_dwc2_hcd.rh_state != DWC2_RH_ACTIVE) ||
        (g_dwc2_hcd.suspended != 0U) ||
        (g_dwc2_hcd.port_speed != (uint8_t)SPEED_FULL) ||
        (g_dwc2_hcd.hfir_configured == 0U) ||
        (g_dwc2_hcd.periodic.suspended != 0U) ||
        (g_dwc2_hcd.periodic.timebase_valid == 0U))
    {
        return 0;
    }
    hprt = _dwc0->HPRT;
    return (((hprt & (HSUSBH_HPRT_PrtConnSts_Msk |
                       HSUSBH_HPRT_PrtEna_Msk)) ==
             (HSUSBH_HPRT_PrtConnSts_Msk | HSUSBH_HPRT_PrtEna_Msk)) &&
            ((hprt & (HSUSBH_HPRT_PrtSusp_Msk |
                       HSUSBH_HPRT_PrtRst_Msk)) == 0U)) ? 1 : 0;
}

/**
 * @brief Check the singleton route and reservation generations.
 * @param[in] pipe Registered singleton pipe.
 * @return Nonzero if admission remains current.
 * @details Caller holds the global critical section. Existing streams never use
 *          pipe_get/admit_direct here: route refresh can erase an active action.
 */
static int dwc2_iso_pipe_ready_locked(const DWC2_PIPE_T *pipe)
{
    return ((pipe != USBNULL) && (pipe == s_iso.pipe) &&
            (pipe->in_use != 0U) && (pipe->ep_type == EP_ATTR_TT_ISO) &&
            (pipe->direction == REQ_TYPE_IN) &&
            (pipe->route.route == DWC2_ROUTE_ROOT_DIRECT) &&
            (pipe->route.device_speed == (uint8_t)SPEED_FULL) &&
            (pipe->route_generation == g_dwc2_hcd.topology_generation) &&
            (pipe->periodic_registered != 0U) &&
            (pipe->periodic_reserved != 0U) &&
            (g_dwc2_hcd.periodic.profile_valid != 0U) &&
            (pipe->periodic_profile_generation ==
             g_dwc2_hcd.periodic.profile_generation) &&
            (dwc2_iso_root_ready_locked() != 0)) ? 1 : 0;
}

/**
 * @brief Quarantine an ownership failure without releasing any live resource.
 * @param[in] pipe Pipe whose channel or staging ownership is uncertain.
 * @return Nothing.
 * @details Caller holds the global critical section. Only a proven foreground
 *          drain may subsequently release this state.
 */
static void dwc2_iso_fault_locked(DWC2_PIPE_T *pipe)
{
    s_iso.stopping = 1U;
    s_iso.quarantined = 1U;
    g_dwc2_hcd.transfer_faulted = 1U;
    if (pipe != USBNULL)
    {
        pipe->deadline_active = 0U;
        g_dwc2_hcd.faulted_utr = pipe->active_utr;
    }
}

/**
 * @brief Publish a stream stop without touching hardware.
 * @param[in] status Failure assigned to all unretired packets.
 * @return Nothing.
 * @details Caller holds the global critical section. The same retirement record
 *          serves packet expiry, timebase invalidation and foreground cancel.
 */
static void dwc2_iso_stop_locked(int status)
{
    s_iso.invalidated = 1U;
    s_iso.stopping = 1U;
    s_iso.retire_scope = DWC2_ISO_RETIRE_STREAM;
    s_iso.retire_status = status;
    s_iso.queue_callback = 1U;
    if (s_iso.pipe != USBNULL)
    {
        s_iso.pipe->deadline_active = 0U;
    }
}

/**
 * @brief Record one unique packet and saturating pipe statistics.
 * @param[in,out] slot Live immutable request snapshot.
 * @param[in] index Packet number, zero through seven.
 * @param[in] status Final USBH packet status.
 * @param[in] length Successful received length, otherwise zero.
 * @return Nothing.
 * @details Caller holds the global critical section. The private result mask
 *          supplements HCD's NOT_ACCESS0 guard against duplicate accounting.
 */
static void dwc2_iso_record_locked(DWC2_ISO_SLOT_T *slot, uint8_t index,
                                    int status, uint16_t length)
{
    uint8_t bit;
    DWC2_PIPE_T *pipe;

    if ((slot == USBNULL) || (slot->utr == USBNULL) ||
        (s_iso.pipe == USBNULL) || (index >= IF_PER_UTR))
    {
        return;
    }
    bit = (uint8_t)(1UL << index);
    if ((slot->result_mask & bit) != 0U)
    {
        return;
    }
    slot->result_mask |= bit;
    pipe = s_iso.pipe;
    if ((status == USBH_ERR_SCH_OVERRUN) && (pipe->missed_count != UINT32_MAX))
    {
        pipe->missed_count++;
    }
    if ((status != USBH_OK) && (pipe->error_count != UINT32_MAX))
    {
        pipe->error_count++;
    }
    dwc2_complete_iso_packet(slot->utr, index, status,
                              (status == USBH_OK) ? length : 0U);
}

/**
 * @brief Queue a detached UTR completion and relinquish its metadata.
 * @param[in,out] slot Detached request slot.
 * @param[in] queue_callback Whether foreground callback delivery is requested.
 * @return Nothing.
 * @details Caller holds the global critical section. HCD only queues callbacks
 *          and handles callback_scope_completed if a resubmission finishes early.
 */
static void dwc2_iso_complete_locked(DWC2_ISO_SLOT_T *slot,
                                      uint8_t queue_callback)
{
    UTR_T *utr;

    utr = slot->utr;
    if (g_dwc2_hcd.faulted_utr == utr)
    {
        g_dwc2_hcd.faulted_utr = USBNULL;
    }
    dwc2_complete_utr_ex(utr, utr->status, utr->xfer_len, queue_callback);
    (void)memset(slot, 0, sizeof(*slot));
    if ((queue_callback == 0U) || (utr->func == USBNULL))
    {
        /* Recovery may be the last owner of a callback's deferred free. */
        dwc2_completion_retire_iso(utr);
    }
}

/**
 * @brief Install the current packet's fixed arm deadline.
 * @param[in,out] pipe Singleton pipe with an active request.
 * @return DWC2_OK or the scheduler admission error.
 * @details Caller holds the global critical section. Failure stops the stream
 *          instead of silently leaving requests with no active deadline.
 */
static int dwc2_iso_schedule_locked(DWC2_PIPE_T *pipe)
{
    DWC2_ISO_SLOT_T *slot;
    uint32_t service_epoch;
    int ret;

    slot = dwc2_iso_find_locked(pipe->active_utr);
    if ((slot == USBNULL) || (pipe->iso_packet_idx >= IF_PER_UTR))
    {
        dwc2_iso_fault_locked(pipe);
        return DWC2_ERR_HW_CONFIG;
    }
    service_epoch = slot->first_service_epoch +
                    ((uint32_t)pipe->iso_packet_idx * DWC2_ISO_UF_PER_FRAME);
    ret = dwc2_periodic_iso_schedule(pipe, service_epoch);
    if (ret != DWC2_OK)
    {
        dwc2_iso_stop_locked(USBH_ERR_ABORT);
    }
    return ret;
}

/**
 * @brief Promote at most one queued UTR without moving its accepted epoch.
 * @param[in,out] pipe Singleton pipe.
 * @return Nothing.
 * @details Caller holds the global critical section. An idle endpoint retains
 *          its registration, reservation, tail epoch and continuous SOF lease.
 */
static void dwc2_iso_promote_locked(DWC2_PIPE_T *pipe)
{
    if ((pipe->active_utr == USBNULL) && (s_iso.stopping == 0U))
    {
        pipe->active_utr = dwc2_queue_pop(pipe);
        pipe->iso_packet_idx = 0U;
        if (pipe->active_utr != USBNULL)
        {
            (void)dwc2_iso_schedule_locked(pipe);
        }
        else
        {
            pipe->deadline_active = 0U;
        }
    }
}

/**
 * @brief Advance once, promoting the successor before queueing completion.
 * @param[in,out] pipe Singleton pipe with a recorded current packet.
 * @return Nothing.
 * @details Caller holds the global critical section. No data toggle changes,
 *          no packet retry, and no now-relative shift of accepted deadlines.
 */
static void dwc2_iso_advance_locked(DWC2_PIPE_T *pipe)
{
    DWC2_ISO_SLOT_T *slot;

    slot = dwc2_iso_find_locked(pipe->active_utr);
    if (slot == USBNULL)
    {
        dwc2_iso_fault_locked(pipe);
        return;
    }
    pipe->iso_packet_idx++;
    pipe->timeout_pending = 0U;
    if (pipe->iso_packet_idx < IF_PER_UTR)
    {
        (void)dwc2_iso_schedule_locked(pipe);
        return;
    }
    pipe->active_utr = USBNULL;
    pipe->deadline_active = 0U;
    dwc2_iso_promote_locked(pipe);
    dwc2_iso_complete_locked(slot, 1U);
}

/**
 * @brief Perform one non-recursive bounded scheduler kick.
 * @param[in,out] pipe Singleton pipe.
 * @return Nothing.
 * @details Hardware/cache work uses the caller's restored interrupt mask. A
 *          failed descriptor start cannot recursively consume the whole queue.
 */
static void dwc2_iso_kick(DWC2_PIPE_T *pipe)
{
    uint32_t primask;
    uint32_t now_epoch;
    uint8_t arm_next;

    primask = dwc2_enter_critical();
    if ((pipe != s_iso.pipe) || (pipe == USBNULL) ||
        (s_iso.stopping != 0U) || (s_iso.starting != 0U) ||
        (s_iso.retiring != 0U) || (s_iso.kicking != 0U))
    {
        dwc2_exit_critical(primask);
        return;
    }
    s_iso.kicking = 1U;
    dwc2_exit_critical(primask);
    (void)dwc2_periodic_iso_kick_once(pipe);
    primask = dwc2_enter_critical();
    now_epoch = dwc2_periodic_now_epoch();
    arm_next = ((pipe == s_iso.pipe) && (s_iso.stopping == 0U) &&
                (pipe->channel == USBNULL) && (pipe->active_utr != USBNULL) &&
                (pipe->deadline_active != 0U) &&
                (pipe->next_due_epoch == now_epoch) &&
                (dwc2_periodic_iso_arm_ready_locked(pipe, now_epoch) != 0)) ?
               1U : 0U;
    dwc2_exit_critical(primask);
    /* A missed dispatch may expose a still-serviceable packet in this frame. */
    if (arm_next != 0U)
    {
        (void)dwc2_periodic_iso_kick_once(pipe);
    }
    primask = dwc2_enter_critical();
    s_iso.kicking = 0U;
    dwc2_exit_critical(primask);
}

/**
 * @brief Snapshot capacities before modifying any request result field.
 * @param[in,out] utr Request to accept.
 * @param[out] snapshot Eight immutable buffer/capacity pairs.
 * @param[out] callback_lease Nonzero for the authorized ISO resubmission scope.
 * @return DWC2_OK or a validation error.
 * @details Caller holds the global critical section. Buffers are CPU-copy
 *          destinations: arbitrary alignment and adjacent canaries are allowed.
 */
static int dwc2_iso_validate_locked(UTR_T *utr, DWC2_ISO_SLOT_T *snapshot,
                                     uint8_t *callback_lease)
{
    const EP_INFO_T *ep;
    uintptr_t address;
    uint32_t index;
    uint16_t capacity;

    if ((utr == USBNULL) || (utr->udev == USBNULL) || (utr->ep == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    *callback_lease = ((g_dwc2_hcd.callback_scope_active != 0U) &&
                       (g_dwc2_hcd.callback_scope_iso != 0U) &&
                       (g_dwc2_hcd.callback_scope_completed == 0U) &&
                       (g_dwc2_hcd.callback_scope_cancelled == 0U) &&
                       (g_dwc2_hcd.callback_scope_resubmitted == 0U) &&
                       (g_dwc2_hcd.callback_scope_utr == utr)) ? 1U : 0U;
    if ((utr->hcd_free_pending != 0U) ||
        ((utr->hcd_callback_pending != 0U) && (*callback_lease == 0U)) ||
        (dwc2_iso_find_locked(utr) != USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    ep = utr->ep;
    if ((utr->udev->speed != SPEED_FULL) || (utr->udev->parent != USBNULL) ||
        (utr->udev->port_num != 1U) ||
        ((ep->bmAttributes & EP_ATTR_TT_MASK) != EP_ATTR_TT_ISO) ||
        ((ep->bEndpointAddress & EP_ADDR_DIR_MASK) != REQ_TYPE_IN) ||
        ((ep->bEndpointAddress & 0x0FU) == 0U) ||
        ((ep->bEndpointAddress & 0x70U) != 0U) || (ep->bInterval != 1U) ||
        (ep->wMaxPacketSize == 0U) ||
        (ep->wMaxPacketSize > DWC2_ISO_FS_MAX_PACKET) ||
        (utr->bIsoNewSched > 1U))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    (void)memset(snapshot, 0, sizeof(*snapshot));
    snapshot->utr = utr;
    for (index = 0U; index < IF_PER_UTR; index++)
    {
        capacity = utr->iso_xlen[index];
        address = (uintptr_t)utr->iso_buff[index];
        if ((address == (uintptr_t)0U) || (capacity == 0U) ||
            (capacity > ep->wMaxPacketSize) ||
            (address > (UINTPTR_MAX - (uintptr_t)capacity)))
        {
            return DWC2_ERR_INVALID_PARAM;
        }
        snapshot->buffer[index] = utr->iso_buff[index];
        snapshot->capacity[index] = capacity;
    }
    return DWC2_OK;
}

/**
 * @brief Atomically accept one eight-frame FS ISO IN request.
 * @param[in,out] utr Request; iso_xlen capacities become output results.
 * @return DWC2_OK when accepted; otherwise no request ownership is taken.
 * @details First submission requires NewSched=1, busy NewSched=1 is rejected.
 *          Idle continuation uses max-wrap-safe(tail, aligned-now+16), allowing
 *          a documented gap. iso_sf is output only. Callback-pending ownership
 *          belongs to HCD and is never cleared by a resubmission here.
 */
int dwc2_iso_submit(UTR_T *utr)
{
    DWC2_ISO_SLOT_T snapshot;
    DWC2_ISO_SLOT_T *slot;
    DWC2_PIPE_T *pipe;
    uint32_t primask;
    uint32_t now_epoch;
    uint32_t earliest;
    uint32_t first_service;
    uint32_t index;
    uint8_t callback_lease;
    uint8_t new_owner;
    uint8_t idle;
    int ret;

    primask = dwc2_enter_critical();
    ret = dwc2_iso_validate_locked(utr, &snapshot, &callback_lease);
    if (ret != DWC2_OK)
    {
        dwc2_exit_critical(primask);
        return ret;
    }
    now_epoch = dwc2_periodic_now_epoch();
    if ((dwc2_iso_root_ready_locked() == 0) || (s_iso.stopping != 0U) ||
        (s_iso.retiring != 0U) || (s_iso.cancel_busy != 0U))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    new_owner = (s_iso.pipe == USBNULL) ? 1U : 0U;
    pipe = (DWC2_PIPE_T *)utr->ep->hw_pipe;
    if (((new_owner != 0U) && (utr->bIsoNewSched == 0U)) ||
        ((new_owner == 0U) && ((pipe != s_iso.pipe) ||
          (s_iso.pipe->ep != utr->ep) || (s_iso.pipe->udev != utr->udev))))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_INVALID_PARAM;
    }
    slot = dwc2_iso_find_locked(USBNULL);
    if (slot == USBNULL)
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    idle = ((pipe == USBNULL) || ((pipe->active_utr == USBNULL) &&
             (pipe->queue_head == USBNULL) && (pipe->channel == USBNULL))) ?
           1U : 0U;
    if ((idle == 0U) && (utr->bIsoNewSched != 0U))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    earliest = (now_epoch - (now_epoch % DWC2_ISO_UF_PER_FRAME)) +
               DWC2_ISO_INITIAL_LEAD;
    first_service = s_iso.tail_service_epoch;
    if ((new_owner != 0U) || ((idle != 0U) &&
        ((utr->bIsoNewSched != 0U) ||
         (dwc2_iso_epoch_reached(earliest, first_service) != 0))))
    {
        first_service = earliest;
    }
    /* Bound future holes from targeted cancellation as well as live slot count. */
    if ((dwc2_iso_epoch_reached(first_service, earliest) != 0) &&
        ((first_service - earliest) >
         (DWC2_ISO_HORIZON - DWC2_ISO_UTR_SPAN)))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    if (new_owner != 0U)
    {
        if ((pipe != USBNULL) && ((pipe->in_use == 0U) ||
            (pipe->ep != utr->ep) || (pipe->udev != utr->udev) ||
            (pipe->ep_type != EP_ATTR_TT_ISO) || (idle == 0U) ||
            (pipe->periodic_registered != 0U)))
        {
            dwc2_exit_critical(primask);
            return DWC2_ERR_INVALID_PARAM;
        }
        if (pipe == USBNULL)
        {
            pipe = dwc2_pipe_get(utr->udev, utr->ep);
        }
        if (pipe == USBNULL)
        {
            dwc2_exit_critical(primask);
            return DWC2_ERR_NO_RESOURCE;
        }
        s_iso.pipe = pipe;
        pipe->interval_uf = DWC2_ISO_UF_PER_FRAME;
        pipe->data_toggle = DWC2_ISO_PID_DATA0;
        ret = ((pipe->route.route == DWC2_ROUTE_ROOT_DIRECT) &&
               (pipe->route_generation == g_dwc2_hcd.topology_generation)) ?
              dwc2_periodic_reserve(pipe, pipe->max_packet) : DWC2_ERR_TOPOLOGY;
        if (ret == DWC2_OK)
        {
            ret = dwc2_periodic_register(pipe, &s_iso_periodic_ops);
        }
        if (ret != DWC2_OK)
        {
            dwc2_periodic_release(pipe);
            s_iso.pipe = USBNULL;
            dwc2_exit_critical(primask);
            dwc2_pipe_put(pipe);
            return ret;
        }
    }
    if ((dwc2_iso_pipe_ready_locked(pipe) == 0) ||
        (pipe->max_packet != utr->ep->wMaxPacketSize) ||
        (pipe->ep_num != (utr->ep->bEndpointAddress & 0x0FU)))
    {
        ret = DWC2_ERR_TOPOLOGY;
    }
    else
    {
        ret = (idle != 0U) ?
              dwc2_periodic_iso_schedule(pipe, first_service) : DWC2_OK;
    }
    if (ret != DWC2_OK)
    {
        if (new_owner != 0U)
        {
            dwc2_periodic_unregister(pipe);
            dwc2_periodic_release(pipe);
            s_iso.pipe = USBNULL;
        }
        dwc2_exit_critical(primask);
        if (new_owner != 0U)
        {
            dwc2_pipe_put(pipe);
        }
        return ret;
    }

    /* Publish snapshots before replacing caller capacities with packet results. */
    snapshot.first_service_epoch = first_service;
    *slot = snapshot;
    utr->xfer_len = 0U;
    utr->status = USBH_OK;
    utr->bIsTransferDone = 0U;
    utr->td_cnt = (int)IF_PER_UTR;
    utr->iso_sf = (uint16_t)((first_service / DWC2_ISO_UF_PER_FRAME) &
                            DWC2_ISO_FRAME_MASK);
    for (index = 0U; index < IF_PER_UTR; index++)
    {
        utr->iso_status[index] = USBH_ERR_NOT_ACCESS0;
        utr->iso_xlen[index] = 0U;
    }
    utr->next = USBNULL;
    if (pipe->queue_tail == USBNULL)
    {
        pipe->queue_head = utr;
    }
    else
    {
        pipe->queue_tail->next = utr;
    }
    pipe->queue_tail = utr;
    s_iso.tail_service_epoch = first_service + DWC2_ISO_UTR_SPAN;
    if (callback_lease != 0U)
    {
        g_dwc2_hcd.callback_scope_resubmitted = 1U;
    }
    dwc2_exit_critical(primask);
    if (idle != 0U)
    {
        dwc2_iso_kick(pipe);
    }
    return DWC2_OK;
}

/**
 * @brief Build a DATA0 descriptor into cache-line-owned private staging.
 * @param[in] pipe Active singleton pipe.
 * @param[out] desc Descriptor containing the arm epoch, not service epoch.
 * @return Nothing.
 * @details Caller holds the global critical section. Receive a full MPS even
 *          for a smaller capacity so oversize packets cannot damage canaries.
 *          DMA/cache validation is deliberately performed outside this function.
 */
static void dwc2_iso_prepare_in_locked(const DWC2_PIPE_T *pipe,
                                         DWC2_XFER_DESC_T *desc)
{
    (void)memset(desc, 0, sizeof(*desc));
    desc->buffer = s_iso_dma;
    desc->length = pipe->max_packet;
    desc->dma_length = sizeof(s_iso_dma);
    desc->dma_address = (uintptr_t)s_iso_dma;
    desc->direction = REQ_TYPE_IN;
    desc->pid = DWC2_ISO_PID_DATA0;
    desc->iso_arm_epoch = pipe->next_due_epoch;
    desc->hcchar = (((uint32_t)pipe->max_packet << HSUSBH_HCCHAR_MPS_Pos) &
                    HSUSBH_HCCHAR_MPS_Msk) |
                   (((uint32_t)pipe->ep_num << HSUSBH_HCCHAR_EPNum_Pos) &
                    HSUSBH_HCCHAR_EPNum_Msk) |
                   (((uint32_t)EP_ATTR_TT_ISO << HSUSBH_HCCHAR_EPType_Pos) &
                    HSUSBH_HCCHAR_EPType_Msk) |
                   ((DWC2_ISO_PACKET_COUNT << HSUSBH_HCCHAR_EC_Pos) &
                    HSUSBH_HCCHAR_EC_Msk) | HSUSBH_HCCHAR_EPDir_Msk |
                   (((uint32_t)pipe->udev->dev_num << HSUSBH_HCCHAR_DevAddr_Pos) &
                    HSUSBH_HCCHAR_DevAddr_Msk);
    desc->hctsiz = ((uint32_t)pipe->max_packet & HSUSBH_HCTSIZ_XferSize_Msk) |
                   (DWC2_ISO_PACKET_COUNT << HSUSBH_HCTSIZ_PktCnt_Pos);
}

/**
 * @brief Check the current channel, request and pipe ownership tuple.
 * @param[in] ch Channel identity.
 * @return Nonzero only for the current owner.
 * @details Caller holds the global critical section; no result is consumed.
 */
static int dwc2_iso_channel_matches_locked(const DWC2_CHANNEL_T *ch)
{
    return ((ch != USBNULL) && (s_iso.pipe != USBNULL) &&
            (ch->pipe == s_iso.pipe) && (s_iso.pipe->channel == ch) &&
            (ch->owner_generation != 0U) && (ch->utr != USBNULL) &&
            (ch->utr == s_iso.pipe->active_utr) &&
            (dwc2_iso_find_locked(ch->utr) != USBNULL)) ? 1 : 0;
}

/**
 * @brief Release DMA ownership before copying or publishing a packet result.
 * @param[in,out] ch Current packet's channel.
 * @param[in] status Final status, with errors already given priority.
 * @param[in] actual Captured actual length, ignored on error.
 * @return Nothing.
 * @details A failed release quarantines all ownership. retiring protects staging
 *          over the unmasked release/copy interval, including SOF preemption.
 */
static void dwc2_iso_finish_packet(DWC2_CHANNEL_T *ch, int status,
                                    uint32_t actual)
{
    DWC2_PIPE_T *pipe;
    DWC2_ISO_SLOT_T *slot;
    uint32_t primask;
    uint32_t generation;
    uint8_t index;
    int ret;

    primask = dwc2_enter_critical();
    if ((dwc2_iso_channel_matches_locked(ch) == 0) ||
        (s_iso.retiring != 0U) || (s_iso.cancel_busy != 0U) ||
        (s_iso.quarantined != 0U))
    {
        dwc2_exit_critical(primask);
        return;
    }
    pipe = ch->pipe;
    slot = dwc2_iso_find_locked(ch->utr);
    index = pipe->iso_packet_idx;
    if (index >= IF_PER_UTR)
    {
        dwc2_iso_fault_locked(pipe);
        dwc2_exit_critical(primask);
        return;
    }
    s_iso.retiring = 1U;
    generation = ch->owner_generation;
    if ((status == USBH_OK) &&
        ((actual > slot->capacity[index]) || (actual > pipe->max_packet)))
    {
        status = USBH_ERR_DATA_OVERRUN;
    }
    if (status != USBH_OK)
    {
        actual = 0U;
    }
        dwc2_iso_diag_record_locked(ch, DWC2_ISO_DIAG_RETIRE, 0U, 0U,
                                    status, actual);
    dwc2_exit_critical(primask);
    ret = dwc2_channel_release_owned(ch, generation);
    if ((ret == DWC2_OK) && (status == USBH_OK) && (actual != 0U))
    {
        /* HCD invalidates terminal IN data before dispatching this policy. */
        (void)memcpy(slot->buffer[index], s_iso_dma, actual);
    }
    primask = dwc2_enter_critical();
    if (ret != DWC2_OK)
    {
        s_iso.retiring = 0U;
        dwc2_iso_fault_locked(pipe);
        dwc2_exit_critical(primask);
        return;
    }
    pipe->channel = USBNULL;
    if (s_iso.retire_scope == DWC2_ISO_RETIRE_PACKET)
    {
        s_iso.retire_scope = DWC2_ISO_RETIRE_NONE;
    }
    if (s_iso.stopping == 0U)
    {
        dwc2_iso_record_locked(slot, index, status, (uint16_t)actual);
        dwc2_iso_advance_locked(pipe);
    }
    s_iso.retiring = 0U;
    dwc2_exit_critical(primask);
    dwc2_iso_drain_stopped();
    dwc2_iso_kick(pipe);
}

/**
 * @brief Dispatch one packet at its accepted arm frame.
 * @param[in,out] pipe Singleton periodic pipe.
 * @param[in] now_uf Scheduler ABI value; extended epoch is refreshed here.
 * @return DWC2_OK after starting/consuming a packet, or an admission error.
 * @details Scarcity, invalid DMA and failed starts fail the packet, not the
 *          stream. HCD must check iso_arm_epoch immediately before ChEna commit.
 */
static int dwc2_iso_service(DWC2_PIPE_T *pipe, uint16_t now_uf)
{
    DWC2_XFER_DESC_T desc;
    DWC2_CHANNEL_T *ch;
    DWC2_ISO_SLOT_T *slot;
    uint32_t primask;
    uint32_t now_epoch;
    uint32_t target;
    uint32_t generation;
    uint8_t failed;
    uint8_t completed;
    uint8_t stopping;
    int ret;

    (void)now_uf;
    primask = dwc2_enter_critical();
    if ((pipe == USBNULL) || (pipe != s_iso.pipe) ||
        (s_iso.stopping != 0U) || (s_iso.starting != 0U) ||
        (s_iso.retiring != 0U) || (pipe->channel != USBNULL))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    now_epoch = dwc2_periodic_now_epoch();
    if (dwc2_iso_pipe_ready_locked(pipe) == 0)
    {
        dwc2_exit_critical(primask);
        dwc2_iso_stop_async(USBH_ERR_ABORT);
        return DWC2_ERR_TOPOLOGY;
    }
    dwc2_iso_promote_locked(pipe);
    if ((pipe->active_utr == USBNULL) || (s_iso.stopping != 0U))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    slot = dwc2_iso_find_locked(pipe->active_utr);
    target = slot->first_service_epoch +
             ((uint32_t)pipe->iso_packet_idx * DWC2_ISO_UF_PER_FRAME);
    if (now_epoch != (target - DWC2_ISO_UF_PER_FRAME))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    ch = dwc2_channel_alloc(pipe, pipe->active_utr);
    if (ch == USBNULL)
    {
        dwc2_iso_record_locked(slot, pipe->iso_packet_idx,
                                 USBH_ERR_SCH_OVERRUN, 0U);
        dwc2_iso_advance_locked(pipe);
        dwc2_exit_critical(primask);
        dwc2_iso_drain_stopped();
        return DWC2_OK;
    }
    generation = ch->owner_generation;
    pipe->deadline_start = get_ticks();
    pipe->submitted_length = pipe->max_packet;
    pipe->submitted_packets = DWC2_ISO_PACKET_COUNT;
    dwc2_iso_prepare_in_locked(pipe, &desc);
    s_iso.starting = 1U;
    dwc2_exit_critical(primask);
    ret = dwc2_dma_buffer_validate(s_iso_dma, sizeof(s_iso_dma),
                                      (uintptr_t)s_iso_dma, REQ_TYPE_IN);
    if (ret == DWC2_OK)
    {
        ret = dwc2_channel_start(ch, &desc);
    }
    primask = dwc2_enter_critical();
    s_iso.starting = 0U;
    failed = ((ret != DWC2_OK) && (ch->owner_generation == generation) &&
              (dwc2_iso_channel_matches_locked(ch) != 0)) ? 1U : 0U;
    completed = ((ch->owner_generation != generation) ||
                  (dwc2_iso_channel_matches_locked(ch) == 0)) ? 1U : 0U;
    stopping = s_iso.stopping;
    dwc2_exit_critical(primask);
    if (failed != 0U)
    {
        dwc2_iso_finish_packet(ch, USBH_ERR_TRANSFER, 0U);
    }
    if (stopping != 0U)
    {
        dwc2_iso_stop_async(USBH_ERR_ABORT);
    }
    else if (completed != 0U)
    {
        /* A terminal IRQ may preempt channel_start after its final commit. */
        dwc2_iso_kick(pipe);
    }
    return DWC2_OK;
}

/**
 * @brief Consume missed packets of the current UTR only, at most eight.
 * @param[in,out] pipe Singleton periodic pipe.
 * @param[in] now_uf Scheduler ABI frame value.
 * @return Nothing.
 * @details Scheduler must select missed OR service for ISO, not both. This
 *          function never catches up across the queued successor's boundary.
 */
static void dwc2_iso_missed(DWC2_PIPE_T *pipe, uint16_t now_uf)
{
    DWC2_ISO_SLOT_T *slot;
    UTR_T *utr;
    uint32_t primask;
    uint32_t now_epoch;
    uint32_t target;
    uint32_t count;

    (void)now_uf;
    primask = dwc2_enter_critical();
    if ((pipe == USBNULL) || (pipe != s_iso.pipe) ||
        (pipe->channel != USBNULL) || (s_iso.stopping != 0U) ||
        (s_iso.starting != 0U) || (s_iso.retiring != 0U))
    {
        dwc2_exit_critical(primask);
        return;
    }
    now_epoch = dwc2_periodic_now_epoch();
    if (dwc2_iso_pipe_ready_locked(pipe) == 0)
    {
        dwc2_exit_critical(primask);
        dwc2_iso_stop_async(USBH_ERR_ABORT);
        return;
    }
    dwc2_iso_promote_locked(pipe);
    utr = pipe->active_utr;
    slot = (utr != USBNULL) ? dwc2_iso_find_locked(utr) : USBNULL;
    for (count = 0U; (count < IF_PER_UTR) && (slot != USBNULL) &&
         (pipe->active_utr == utr) && (s_iso.stopping == 0U); count++)
    {
        target = slot->first_service_epoch +
                 ((uint32_t)pipe->iso_packet_idx * DWC2_ISO_UF_PER_FRAME);
        if ((dwc2_iso_epoch_reached(now_epoch,
                       target - DWC2_ISO_UF_PER_FRAME) == 0) ||
            ((now_epoch == (target - DWC2_ISO_UF_PER_FRAME)) &&
             (dwc2_periodic_iso_arm_ready_locked(pipe,
                   target - DWC2_ISO_UF_PER_FRAME) != 0)))
        {
            break;
        }
        dwc2_iso_record_locked(slot, pipe->iso_packet_idx,
                                 USBH_ERR_SCH_OVERRUN, 0U);
        dwc2_iso_advance_locked(pipe);
    }
    dwc2_exit_critical(primask);
    dwc2_iso_drain_stopped();
}

/**
 * @brief Consume a captured, generation-validated terminal interrupt.
 * @param[in,out] ch Terminal channel.
 * @param[in] hcint Accumulated channel interrupt bits.
 * @return Nothing.
 * @details Errors win over XferCompl; NAK/NYET or missing XferCompl fail once.
 *          HCD drains ChHltd and invalidates terminal IN data before entry.
 */
void dwc2_iso_on_channel_irq(DWC2_CHANNEL_T *ch, uint32_t hcint)
{
    uint32_t primask;
    uint32_t actual;
    int status;

    primask = dwc2_enter_critical();
    if ((dwc2_iso_channel_matches_locked(ch) == 0) ||
        ((hcint & HSUSBH_HCINT_ChHltd_Msk) == 0U) ||
        (ch->completion_valid == 0U) || (ch->completion_accounted != 0U) ||
        (ch->terminal_claimed == 0U) ||
        (ch->terminal_generation != ch->owner_generation) ||
        (s_iso.cancel_busy != 0U) || (s_iso.quarantined != 0U))
    {
        dwc2_exit_critical(primask);
        return;
    }
    hcint |= ch->completion_hcint;
    status = dwc2_channel_status_to_usbh(hcint);
    if ((status == USBH_OK) &&
        (((hcint & (HSUSBH_HCINT_NAK_Msk | HSUSBH_HCINT_NYET_Msk)) != 0U) ||
         ((hcint & HSUSBH_HCINT_XferCompl_Msk) == 0U)))
    {
        status = USBH_ERR_TRANSFER;
    }
    if (s_iso.retire_scope != DWC2_ISO_RETIRE_NONE)
    {
        status = s_iso.retire_status;
    }
    actual = (status == USBH_OK) ? ch->completion_actual : 0U;
    dwc2_exit_critical(primask);
    dwc2_iso_finish_packet(ch, status, actual);
}

/**
 * @brief Retire a terminal channel after a request-only halt.
 * @param[in,out] ch Halted channel with captured completion information.
 * @param[in] status HCD status when no policy retirement reason exists.
 * @return Nothing.
 * @details Foreground cancel owns its synchronous halt and is not re-entered
 *          here. A quarantined channel awaits a proven foreground drain.
 */
void dwc2_iso_halt_complete(DWC2_CHANNEL_T *ch, int status)
{
    uint32_t primask;

    primask = dwc2_enter_critical();
    if ((dwc2_iso_channel_matches_locked(ch) == 0) ||
        (ch->completion_valid == 0U) || (ch->terminal_claimed == 0U) ||
        (ch->terminal_generation != ch->owner_generation) ||
        (s_iso.cancel_busy != 0U) || (s_iso.quarantined != 0U))
    {
        dwc2_exit_critical(primask);
        return;
    }
    status = (s_iso.retire_scope != DWC2_ISO_RETIRE_NONE) ?
             s_iso.retire_status : ((status == USBH_OK) ?
                                    USBH_ERR_TRANSFER : status);
    dwc2_exit_critical(primask);
    dwc2_iso_finish_packet(ch, status, 0U);
}

/**
 * @brief Drain a stopped stream only after DMA ownership has safely ended.
 * @return Nothing.
 * @details At most eight slots of eight packets are visited, one short masked
 *          transaction per slot. A stopped owner remains until endpoint cancel
 *          or pipe_release; callbacks cannot restart an invalidated stream.
 */
static void dwc2_iso_drain_stopped(void)
{
    DWC2_PIPE_T *pipe;
    DWC2_ISO_SLOT_T *slot;
    uint32_t primask;
    uint32_t index;
    uint32_t packet;
    int status;
    uint8_t queue_callback;

    primask = dwc2_enter_critical();
    pipe = s_iso.pipe;
    if ((pipe == USBNULL) || (s_iso.retire_scope != DWC2_ISO_RETIRE_STREAM) ||
        (s_iso.stopping == 0U) || (pipe->channel != USBNULL) ||
        (s_iso.starting != 0U) || (s_iso.retiring != 0U) ||
        (s_iso.cancel_busy != 0U) || (s_iso.quarantined != 0U))
    {
        dwc2_exit_critical(primask);
        return;
    }
    s_iso.retiring = 1U;
    status = s_iso.retire_status;
    queue_callback = s_iso.queue_callback;
    pipe->active_utr = USBNULL;
    pipe->queue_head = USBNULL;
    pipe->queue_tail = USBNULL;
    pipe->deadline_active = 0U;
    pipe->timeout_pending = 0U;
    dwc2_exit_critical(primask);
    for (index = 0U; index < DWC2_ISO_UTR_SLOTS; index++)
    {
        primask = dwc2_enter_critical();
        slot = &s_iso.slot[index];
        if (slot->utr != USBNULL)
        {
            slot->utr->next = USBNULL;
            for (packet = 0U; packet < IF_PER_UTR; packet++)
            {
                dwc2_iso_record_locked(slot, (uint8_t)packet, status, 0U);
            }
            slot->utr->status = status;
            dwc2_iso_complete_locked(slot, queue_callback);
        }
        dwc2_exit_critical(primask);
    }
    dwc2_periodic_unregister(pipe);
    dwc2_periodic_release(pipe);
    primask = dwc2_enter_critical();
    s_iso.retiring = 0U;
    dwc2_exit_critical(primask);
}

/**
 * @brief Publish stop and request, but never wait for, hardware halt.
 * @param[in] status Status for all unretired packets.
 * @return Nothing.
 * @details Even a preempted copy/start sees stopping. A pending ChHltd is left
 *          to terminal dispatch. No polling, delay or synchronous halt occurs.
 */
static void dwc2_iso_stop_async(int status)
{
    DWC2_CHANNEL_T *ch;
    uint32_t primask;
    uint32_t generation;
    int ret;

    primask = dwc2_enter_critical();
    if (s_iso.pipe == USBNULL)
    {
        dwc2_exit_critical(primask);
        return;
    }
    s_iso.invalidated = 1U;
    if (s_iso.cancel_busy != 0U)
    {
        dwc2_exit_critical(primask);
        return;
    }
    if (s_iso.retire_scope != DWC2_ISO_RETIRE_STREAM)
    {
        dwc2_iso_stop_locked(status);
    }
    if ((s_iso.quarantined != 0U) || (s_iso.retiring != 0U) ||
        (s_iso.starting != 0U))
    {
        dwc2_exit_critical(primask);
        return;
    }
    ch = s_iso.pipe->channel;
    if (ch == USBNULL)
    {
        dwc2_exit_critical(primask);
        dwc2_iso_drain_stopped();
        return;
    }
    if ((ch->state == DWC2_CH_HALTING) ||
        ((_dwc0->CH[ch->channel_num].HCINT & HSUSBH_HCINT_ChHltd_Msk) != 0U))
    {
        dwc2_exit_critical(primask);
        return;
    }
    generation = ch->owner_generation;
    /* Request-only commit is short; keep terminal IRQ from changing ownership
     * between the identity check and the request. No cache work or polling. */
    ret = dwc2_channel_request_halt(ch, DWC2_HALT_ERROR);
    if ((ret != DWC2_OK) && (ch->owner_generation == generation) &&
        (dwc2_iso_channel_matches_locked(ch) != 0))
    {
        dwc2_iso_fault_locked(s_iso.pipe);
    }
    dwc2_exit_critical(primask);
}

/**
 * @brief Check packet expiry and the two-tick nonblocking halt watchdog.
 * @param[in] now_epoch Refreshed scheduler epoch in microframe units.
 * @return Nothing.
 * @details A packet expires one frame after its service target. Pending ChHltd
 *          wins over expiry. Staging stays owned until terminal retirement;
 *          missing halt completion quarantines, without freeing any resource.
 */
void dwc2_iso_on_sof(uint32_t now_epoch)
{
    DWC2_PIPE_T *pipe;
    DWC2_CHANNEL_T *ch;
    DWC2_ISO_SLOT_T *slot;
    uint32_t primask;
    uint32_t target;
    uint32_t generation;
    int ret;

    primask = dwc2_enter_critical();
    pipe = s_iso.pipe;
    if ((pipe == USBNULL) || (s_iso.cancel_busy != 0U) ||
        (s_iso.quarantined != 0U))
    {
        dwc2_exit_critical(primask);
        return;
    }
    if ((dwc2_iso_pipe_ready_locked(pipe) == 0) &&
        (s_iso.retire_scope != DWC2_ISO_RETIRE_STREAM))
    {
        dwc2_iso_stop_locked(USBH_ERR_ABORT);
    }
    if ((s_iso.starting != 0U) || (s_iso.retiring != 0U))
    {
        dwc2_exit_critical(primask);
        return;
    }
    ch = pipe->channel;
    /* A pending halt is checked even after clock/profile invalidation. */
    if ((ch != USBNULL) && (ch->state == DWC2_CH_HALTING))
    {
        if (((_dwc0->CH[ch->channel_num].HCINT & HSUSBH_HCINT_ChHltd_Msk) == 0U) &&
            ((get_ticks() - ch->halt_start_tick) >= DWC2_ISO_HALT_WATCHDOG_TICKS))
        {
            dwc2_iso_fault_locked(pipe);
        }
        dwc2_exit_critical(primask);
        return;
    }
    if (s_iso.stopping != 0U)
    {
        dwc2_exit_critical(primask);
        dwc2_iso_stop_async(USBH_ERR_ABORT);
        return;
    }
    if (ch == USBNULL)
    {
        dwc2_exit_critical(primask);
        return;
    }
    slot = dwc2_iso_find_locked(pipe->active_utr);
    if ((slot == USBNULL) || (pipe->iso_packet_idx >= IF_PER_UTR))
    {
        dwc2_iso_fault_locked(pipe);
        dwc2_exit_critical(primask);
        return;
    }
    target = slot->first_service_epoch +
             ((uint32_t)pipe->iso_packet_idx * DWC2_ISO_UF_PER_FRAME);
    if ((dwc2_iso_epoch_reached(now_epoch, target + DWC2_ISO_UF_PER_FRAME) == 0) ||
        ((_dwc0->CH[ch->channel_num].HCINT & HSUSBH_HCINT_ChHltd_Msk) != 0U))
    {
        dwc2_exit_critical(primask);
        return;
    }
    s_iso.retire_scope = DWC2_ISO_RETIRE_PACKET;
    s_iso.retire_status = USBH_ERR_SCH_OVERRUN;
    generation = ch->owner_generation;
    /* A generation cannot change before this request-only hardware commit. */
    ret = dwc2_channel_request_halt(ch, DWC2_HALT_ERROR);
    if ((ret != DWC2_OK) && (ch->owner_generation == generation) &&
        (dwc2_iso_channel_matches_locked(ch) != 0))
    {
        dwc2_iso_fault_locked(pipe);
    }
    dwc2_exit_critical(primask);
}

/**
 * @brief Invalidate accepted epochs and request an asynchronous stream stop.
 * @return Nothing.
 * @details Integration calls before rebasing/resetting the scheduler clock.
 *          Accepted packet epochs must never be moved into a new timebase.
 */
void dwc2_iso_timebase_invalidated(void)
{
    dwc2_iso_stop_async(USBH_ERR_ABORT);
}

/**
 * @brief Unlink one queued request without generic non-ISO completion.
 * @param[in,out] pipe Singleton pipe.
 * @param[in] utr Request to detach.
 * @return Nonzero if found and detached.
 * @details Caller holds the global critical section; at most eight links are read.
 */
static int dwc2_iso_unlink_locked(DWC2_PIPE_T *pipe, UTR_T *utr)
{
    UTR_T *current;
    UTR_T *previous;
    uint32_t count;

    current = pipe->queue_head;
    previous = USBNULL;
    for (count = 0U; (count < DWC2_ISO_UTR_SLOTS) &&
         (current != USBNULL); count++)
    {
        if (current == utr)
        {
            if (previous == USBNULL)
            {
                pipe->queue_head = current->next;
            }
            else
            {
                previous->next = current->next;
            }
            if (pipe->queue_tail == current)
            {
                pipe->queue_tail = previous;
            }
            current->next = USBNULL;
            return 1;
        }
        previous = current;
        current = current->next;
    }
    return 0;
}

/**
 * @brief Cancel a target request or disable and drain the entire endpoint.
 * @param[in,out] utr Request, or NULL for endpoint cancellation.
 * @param[in,out] ep Endpoint, optionally inferred from utr.
 * @param[in] status Failure assigned to all unretired packets.
 * @param[in] queue_callback Zero for explicit cancel, one for fault notification.
 * @return DWC2_OK only after safe drain, otherwise the exact failure.
 * @details Foreground only, with interrupts enabled. Stop is published before
 *          synchronous halt. Halt failure preserves all resources. No stop path
 *          dereferences utr->udev. Completion cancellation runs even if hw_pipe
 *          is NULL. HCD's helper must be idempotent when no callback matches.
 */
int dwc2_iso_cancel_ex(UTR_T *utr, EP_INFO_T *ep, int status,
                        uint8_t queue_callback)
{
    DWC2_PIPE_T *pipe;
    DWC2_CHANNEL_T *ch;
    DWC2_ISO_SLOT_T *slot;
    uint32_t primask;
    uint32_t generation;
    uint32_t index;
    uint32_t packet;
    uint8_t endpoint_cancel;
    uint8_t was_stopping;
    uint8_t old_scope;
    int old_status;
    int ret;

    if ((utr == USBNULL) && (ep == USBNULL))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    if (ep == USBNULL)
    {
        ep = utr->ep;
    }
    if ((ep == USBNULL) || ((utr != USBNULL) && (utr->ep != ep)) ||
        ((ep->bmAttributes & EP_ATTR_TT_MASK) != EP_ATTR_TT_ISO) ||
        (queue_callback > 1U))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    endpoint_cancel = (utr == USBNULL) ? 1U : 0U;
    primask = dwc2_enter_critical();
    pipe = s_iso.pipe;
    if ((pipe == USBNULL) || (pipe->ep != ep))
    {
        dwc2_exit_critical(primask);
        return dwc2_completion_cancel_iso(utr, ep, status);
    }
    if ((s_iso.cancel_busy != 0U) || (s_iso.retiring != 0U) ||
        (s_iso.starting != 0U))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    /* A queued-only cancel is one atomic transaction: active DMA is untouched,
     * and its terminal IRQ cannot be lost while another request is unlinked. */
    if ((endpoint_cancel == 0U) && (pipe->active_utr != utr))
    {
        was_stopping = s_iso.stopping;
        s_iso.stopping = 1U;
        ret = dwc2_completion_cancel_iso(utr, ep, status);
        slot = dwc2_iso_find_locked(utr);
        if ((ret == DWC2_OK) && (slot != USBNULL))
        {
            if (dwc2_iso_unlink_locked(pipe, utr) == 0)
            {
                dwc2_iso_fault_locked(pipe);
                ret = DWC2_ERR_HW_CONFIG;
            }
            else
            {
                for (packet = 0U; packet < IF_PER_UTR; packet++)
                {
                    dwc2_iso_record_locked(slot, (uint8_t)packet, status, 0U);
                }
                slot->utr->status = status;
                dwc2_iso_complete_locked(slot, queue_callback);
            }
        }
        if (s_iso.quarantined == 0U)
        {
            s_iso.stopping = was_stopping;
        }
        dwc2_exit_critical(primask);
        return ret;
    }

    was_stopping = s_iso.stopping;
    old_scope = s_iso.retire_scope;
    old_status = s_iso.retire_status;
    s_iso.stopping = 1U;
    s_iso.cancel_busy = 1U;
    s_iso.retire_scope = (endpoint_cancel != 0U) ?
                         DWC2_ISO_RETIRE_STREAM : DWC2_ISO_RETIRE_UTR;
    s_iso.retire_status = status;
    s_iso.queue_callback = queue_callback;
    pipe->deadline_active = 0U;
    ch = pipe->channel;
    generation = (ch != USBNULL) ? ch->owner_generation : 0U;
    dwc2_exit_critical(primask);

    /* Never hold the policy lock over the bounded synchronous hardware drain. */
    ret = (ch != USBNULL) ?
          dwc2_channel_halt(ch, DWC2_HALT_CANCEL) : DWC2_OK;
    if ((ret == DWC2_OK) && (ch != USBNULL))
    {
        ret = dwc2_channel_release_owned(ch, generation);
    }
    if (ret != DWC2_OK)
    {
        primask = dwc2_enter_critical();
        s_iso.cancel_busy = 0U;
        dwc2_iso_fault_locked(pipe);
        dwc2_exit_critical(primask);
        return ret;
    }
    /* Suppress older callbacks before queueing optional new fault callbacks. */
    ret = dwc2_completion_cancel_iso(utr, ep, status);
    if (ret != DWC2_OK)
    {
        primask = dwc2_enter_critical();
        s_iso.cancel_busy = 0U;
        dwc2_iso_fault_locked(pipe);
        dwc2_exit_critical(primask);
        return ret;
    }
    primask = dwc2_enter_critical();
    pipe->channel = USBNULL;
    pipe->active_utr = USBNULL;
    pipe->timeout_pending = 0U;
    if (endpoint_cancel != 0U)
    {
        pipe->queue_head = USBNULL;
        pipe->queue_tail = USBNULL;
    }
    dwc2_exit_critical(primask);

    for (index = 0U; index < DWC2_ISO_UTR_SLOTS; index++)
    {
        primask = dwc2_enter_critical();
        slot = &s_iso.slot[index];
        if ((slot->utr != USBNULL) &&
            ((endpoint_cancel != 0U) || (slot->utr == utr)))
        {
            slot->utr->next = USBNULL;
            for (packet = 0U; packet < IF_PER_UTR; packet++)
            {
                dwc2_iso_record_locked(slot, (uint8_t)packet, status, 0U);
            }
            slot->utr->status = status;
            dwc2_iso_complete_locked(slot, queue_callback);
        }
        dwc2_exit_critical(primask);
    }
    if (endpoint_cancel != 0U)
    {
        dwc2_periodic_unregister(pipe);
        dwc2_periodic_release(pipe);
        primask = dwc2_enter_critical();
        s_iso.cancel_busy = 0U;
        s_iso.quarantined = 0U;
        dwc2_exit_critical(primask);
        ret = dwc2_iso_pipe_release(pipe);
        if (ret == DWC2_OK)
        {
            dwc2_pipe_put(pipe);
        }
        return ret;
    }
    primask = dwc2_enter_critical();
    s_iso.cancel_busy = 0U;
    /* Targeted cancellation must not revive a previously invalidated stream. */
    s_iso.stopping = was_stopping;
    s_iso.retire_scope = (was_stopping != 0U) ? old_scope : DWC2_ISO_RETIRE_NONE;
    s_iso.retire_status = old_status;
    if (s_iso.invalidated != 0U)
    {
        dwc2_iso_stop_locked((old_scope == DWC2_ISO_RETIRE_STREAM) ?
                              old_status : USBH_ERR_ABORT);
    }
    if (s_iso.stopping == 0U)
    {
        dwc2_iso_promote_locked(pipe);
    }
    dwc2_exit_critical(primask);
    dwc2_iso_drain_stopped();
    dwc2_iso_kick(pipe);
    return DWC2_OK;
}

/**
 * @brief Cancel explicitly without a new application callback.
 * @param[in,out] utr Request or NULL for the whole endpoint.
 * @param[in,out] ep Endpoint, optionally inferred from utr.
 * @return Synchronous cancellation result.
 * @details Retains the existing public cancellation signature.
 */
int dwc2_iso_cancel(UTR_T *utr, EP_INFO_T *ep)
{
    return dwc2_iso_cancel_ex(utr, ep, USBH_ERR_ABORT, 0U);
}

/**
 * @brief Stop an endpoint from foreground timeout processing.
 * @param[in,out] pipe Timed-out singleton pipe.
 * @return Nothing.
 * @details Unretired packets receive timeout and deferred callbacks. A failed
 *          synchronous drain is quarantined, not reported as cancellation success.
 */
void dwc2_iso_timeout(DWC2_PIPE_T *pipe)
{
    if ((pipe != USBNULL) && (pipe->ep != USBNULL))
    {
        (void)dwc2_iso_cancel_ex(USBNULL, pipe->ep, USBH_ERR_TIMEOUT, 1U);
    }
}

/**
 * @brief Prevent pipe memset while ISO owns DMA or any metadata.
 * @param[in,out] pipe Pipe about to be released by HCD/xfer integration.
 * @return DWC2_OK only after all live ownership is absent.
 * @details Idle registered streams remain owned until explicit endpoint cancel.
 *          Deferred callback references belong to HCD, not this static context.
 */
int dwc2_iso_pipe_release(DWC2_PIPE_T *pipe)
{
    uint32_t primask;
    uint32_t index;

    if (pipe == USBNULL)
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    primask = dwc2_enter_critical();
    if ((pipe->channel != USBNULL) || (pipe->active_utr != USBNULL) ||
        (pipe->queue_head != USBNULL) || (pipe->queue_tail != USBNULL))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    for (index = 0U; index < DWC2_MAX_CHANNELS; index++)
    {
        if (g_dwc2_hcd.channel[index].pipe == pipe)
        {
            dwc2_exit_critical(primask);
            return DWC2_ERR_NO_RESOURCE;
        }
    }
    if (pipe == s_iso.pipe)
    {
        if ((s_iso.starting != 0U) || (s_iso.retiring != 0U) ||
            (s_iso.cancel_busy != 0U) || (s_iso.kicking != 0U) ||
            (pipe->periodic_registered != 0U))
        {
            dwc2_exit_critical(primask);
            return DWC2_ERR_NO_RESOURCE;
        }
        for (index = 0U; index < DWC2_ISO_UTR_SLOTS; index++)
        {
            if (s_iso.slot[index].utr != USBNULL)
            {
                dwc2_exit_critical(primask);
                return DWC2_ERR_NO_RESOURCE;
            }
        }
        (void)memset(&s_iso, 0, sizeof(s_iso));
    }
    dwc2_exit_critical(primask);
    return DWC2_OK;
}

/**
 * @brief Drain the singleton before HCD or allocator reinitialization.
 * @return DWC2_OK only after policy ownership and callback scope are absent.
 * @details Foreground only. A failed halt preserves all pointers and prevents
 *          memory-pool reset. Detached free-pending UTRs are reaped before return.
 */
int dwc2_iso_reset(void)
{
    EP_INFO_T *ep;
    UTR_T *utr;
    uint32_t primask;
    int ret;

    primask = dwc2_enter_critical();
    if ((g_dwc2_hcd.callback_scope_active != 0U) &&
        (g_dwc2_hcd.callback_scope_iso != 0U))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    ep = (s_iso.pipe != USBNULL) ? s_iso.pipe->ep : USBNULL;
    dwc2_exit_critical(primask);
    if (ep != USBNULL)
    {
        ret = dwc2_iso_cancel_ex(USBNULL, ep, USBH_ERR_ABORT, 0U);
        if (ret != DWC2_OK)
        {
            return ret;
        }
    }
    /* At most the fixed DMA memory pool's UTR capacity can be detached. */
    for (ret = 0; ret < (int)DMA_MEM_UNIT_NUM; ret++)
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
            return (s_iso.pipe == USBNULL) ? DWC2_OK : DWC2_ERR_NO_RESOURCE;
        }
        free_utr(utr);
    }
    return DWC2_ERR_NO_RESOURCE;
}

/**
 * @brief Drain ISO ownership before its device or interfaces can be freed.
 * @param[in] udev Device being disconnected by the core.
 * @return DWC2_OK when safe, otherwise cancellation failure with ownership kept.
 * @details Root-direct singleton only. A reentrant disconnect from an ISO
 *          callback is deferred until that callback has released its lease.
 */
int dwc2_iso_disconnect(UDEV_T *udev)
{
    EP_INFO_T *ep;
    uint32_t primask;

    if (udev == USBNULL)
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    primask = dwc2_enter_critical();
    if ((g_dwc2_hcd.callback_scope_active != 0U) &&
        (g_dwc2_hcd.callback_scope_iso != 0U))
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    ep = ((s_iso.pipe != USBNULL) && (s_iso.pipe->udev == udev)) ?
          s_iso.pipe->ep : USBNULL;
    dwc2_exit_critical(primask);
    return (ep != USBNULL) ?
           dwc2_iso_cancel_ex(USBNULL, ep, USBH_ERR_ABORT, 0U) : DWC2_OK;
}

/**
 * @brief Stop the singleton through the periodic operation table.
 * @param[in,out] pipe Pipe requested to stop by the scheduler.
 * @return Nothing.
 * @details SOF-safe, deliberately never blocks for halt. Foreground endpoint
 *          cancellation performs final registered-owner release.
 */
static void dwc2_iso_cancel_pipe(DWC2_PIPE_T *pipe)
{
    uint32_t primask;
    uint8_t owned;

    primask = dwc2_enter_critical();
    owned = ((pipe != USBNULL) && (pipe == s_iso.pipe)) ? 1U : 0U;
    dwc2_exit_critical(primask);
    if (owned != 0U)
    {
        dwc2_iso_stop_async(USBH_ERR_ABORT);
    }
}

/**
 * @brief Read the saturating missed-packet count.
 * @param[in] pipe Pipe to query, or NULL.
 * @return Missed packet count, or zero for NULL.
 * @details Uses the same global critical section as IRQ-side updates.
 */
uint32_t dwc2_iso_get_missed_count(const DWC2_PIPE_T *pipe)
{
    uint32_t primask;
    uint32_t count;

    primask = dwc2_enter_critical();
    count = (pipe != USBNULL) ? pipe->missed_count : 0U;
    dwc2_exit_critical(primask);
    return count;
}

/**
 * @brief Read the saturating failed-packet count.
 * @param[in] pipe Pipe to query, or NULL.
 * @return Failed packet count, including missed/aborted packets; zero for NULL.
 * @details A unique failed packet adds one, regardless of the number of IRQ bits.
 */
uint32_t dwc2_iso_get_error_count(const DWC2_PIPE_T *pipe)
{
    uint32_t primask;
    uint32_t count;

    primask = dwc2_enter_critical();
    count = (pipe != USBNULL) ? pipe->error_count : 0U;
    dwc2_exit_critical(primask);
    return count;
}
