/**************************************************************************//**
 * @file     dwc2_periodic_sched.c
 * @brief    Shared Interrupt/ISO/Split microframe scheduler scaffold.
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

#include "dwc2_internal.h"
#include <string.h>

#define DWC2_PERIODIC_UF_PER_FRAME       (8U)
#define DWC2_PERIODIC_HS_MAX_INTERVAL    (16U)
#define DWC2_PERIODIC_HFNUM_MODULO        (0x4000U)
#define DWC2_PERIODIC_EPOCH_HORIZON      (0x80000000UL)
#define DWC2_PERIODIC_HS_HFIR             (DWC2_TIMING_CLOCK_HZ / 8000U)
#define DWC2_PERIODIC_FSLS_HFIR           (DWC2_TIMING_CLOCK_HZ / 1000U)
#define DWC2_PERIODIC_HPRT_FULL_SPEED     (1U)
#define DWC2_PERIODIC_STUFFED_BITS(bytes) \
    ((((uint32_t)(bytes) * 56U) + 5U) / 6U)
#define DWC2_PERIODIC_WIRE_BITS(bytes) \
    (DWC2_PERIODIC_STUFFED_BITS(bytes) + DWC2_PERIODIC_FIXED_PROTOCOL_BITS)
#define DWC2_PERIODIC_HS_WIRE_CLOCKS(bytes) \
    ((DWC2_PERIODIC_WIRE_BITS(bytes) + 7U) / 8U)
#define DWC2_PERIODIC_FS_WIRE_CLOCKS(bytes) \
    (DWC2_PERIODIC_WIRE_BITS(bytes) * 5U)
#define DWC2_PERIODIC_LS_WIRE_CLOCKS(bytes) \
    (DWC2_PERIODIC_WIRE_BITS(bytes) * 40U)
#define DWC2_PERIODIC_SLOT_BUDGET(hfir) \
    (((hfir) * DWC2_PERIODIC_BUDGET_PERCENT) / 100U)
#define DWC2_PERIODIC_SLOT_GUARD(hfir) ((hfir) / DWC2_PERIODIC_GUARD_DIVISOR)
#define DWC2_PERIODIC_SPLIT_FS_FRAME_BUDGET \
    (DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_FSLS_HFIR))
#define DWC2_PERIODIC_TT_THINK_RAW_MAX     (3U)
#define DWC2_PERIODIC_TT_THINK_STEP_CLOCKS (8U * 5U)
#define DWC2_PERIODIC_TT_ADDRESS_MAX       (0x7FU)
#define DWC2_PERIODIC_TT_KEY_HUB_SHIFT     (8U)
/* Bound SS and CS separately by a full HS packet and its protocol allowance. */
#define DWC2_PERIODIC_SPLIT_HS_WIRE_CLOCKS(bytes) \
    (2U * DWC2_PERIODIC_HS_WIRE_CLOCKS(bytes))

typedef struct
{
    DWC2_ROUTE_E route;
    uint8_t root_speed;
    uint8_t device_speed;
    uint8_t ep_type;
    uint8_t direction;
    uint16_t max_packet;
    uint16_t packet_bytes;
    uint32_t hfir;
    uint32_t root_slot_budget;
    uint32_t reserved_phy_clocks;
    uint32_t program_phy_clocks;
    uint32_t guard_phy_clocks;
} DWC2_PERIODIC_ADMISSION_PROFILE_T;

/*
 * USB 2.0 direct periodic envelope: maximum packet payload with 7/6 bit
 * stuffing, plus an intentionally larger token/handshake/EOP/IPD allowance.
 * HFNUM.FRREM is measured in the configured 60 MHz PHY clocks, so the profile
 * reserves the USB periodic budget and the final quarter root tick separately.
 */
static const DWC2_PERIODIC_ADMISSION_PROFILE_T g_dwc2_periodic_profiles[] =
{
        { DWC2_ROUTE_ROOT_DIRECT, SPEED_HIGH, SPEED_HIGH, EP_ATTR_TT_INT, REQ_TYPE_IN,
            DWC2_PERIODIC_HS_MAX_PACKET, DWC2_PERIODIC_HS_MAX_PACKET,
            DWC2_PERIODIC_HS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_HS_HFIR),
            DWC2_PERIODIC_HS_WIRE_CLOCKS(DWC2_PERIODIC_HS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_HS_HFIR) },
        { DWC2_ROUTE_ROOT_DIRECT, SPEED_HIGH, SPEED_HIGH, EP_ATTR_TT_INT, REQ_TYPE_OUT,
            DWC2_PERIODIC_HS_MAX_PACKET, DWC2_PERIODIC_HS_MAX_PACKET,
            DWC2_PERIODIC_HS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_HS_HFIR),
            DWC2_PERIODIC_HS_WIRE_CLOCKS(DWC2_PERIODIC_HS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_HS_HFIR) },
        { DWC2_ROUTE_HS_CHILD_DIRECT, SPEED_HIGH, SPEED_HIGH, EP_ATTR_TT_INT, REQ_TYPE_IN,
            DWC2_PERIODIC_HS_MAX_PACKET, DWC2_PERIODIC_HS_MAX_PACKET,
            DWC2_PERIODIC_HS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_HS_HFIR),
            DWC2_PERIODIC_HS_WIRE_CLOCKS(DWC2_PERIODIC_HS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_HS_HFIR) },
        { DWC2_ROUTE_HS_CHILD_DIRECT, SPEED_HIGH, SPEED_HIGH, EP_ATTR_TT_INT, REQ_TYPE_OUT,
            DWC2_PERIODIC_HS_MAX_PACKET, DWC2_PERIODIC_HS_MAX_PACKET,
            DWC2_PERIODIC_HS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_HS_HFIR),
            DWC2_PERIODIC_HS_WIRE_CLOCKS(DWC2_PERIODIC_HS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_HS_HFIR) },
        { DWC2_ROUTE_ROOT_DIRECT, SPEED_FULL, SPEED_FULL, EP_ATTR_TT_INT, REQ_TYPE_IN,
            DWC2_PERIODIC_FS_MAX_PACKET, DWC2_PERIODIC_FS_MAX_PACKET,
            DWC2_PERIODIC_FSLS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_FSLS_HFIR),
            DWC2_PERIODIC_FS_WIRE_CLOCKS(DWC2_PERIODIC_FS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_FSLS_HFIR) },
        { DWC2_ROUTE_ROOT_DIRECT, SPEED_FULL, SPEED_FULL, EP_ATTR_TT_INT, REQ_TYPE_OUT,
            DWC2_PERIODIC_FS_MAX_PACKET, DWC2_PERIODIC_FS_MAX_PACKET,
            DWC2_PERIODIC_FSLS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_FSLS_HFIR),
            DWC2_PERIODIC_FS_WIRE_CLOCKS(DWC2_PERIODIC_FS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_FSLS_HFIR) },
        { DWC2_ROUTE_ROOT_DIRECT, SPEED_FULL, SPEED_FULL, EP_ATTR_TT_ISO, REQ_TYPE_IN,
            DWC2_ISO_FS_MAX_PACKET, DWC2_ISO_FS_MAX_PACKET,
            DWC2_PERIODIC_FSLS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_FSLS_HFIR),
            DWC2_PERIODIC_FS_WIRE_CLOCKS(DWC2_ISO_FS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_FSLS_HFIR) },
        { DWC2_ROUTE_ROOT_DIRECT, SPEED_LOW, SPEED_LOW, EP_ATTR_TT_INT, REQ_TYPE_IN,
            DWC2_PERIODIC_LS_MAX_PACKET, DWC2_PERIODIC_LS_MAX_PACKET,
            DWC2_PERIODIC_FSLS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_FSLS_HFIR),
            DWC2_PERIODIC_LS_WIRE_CLOCKS(DWC2_PERIODIC_LS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_FSLS_HFIR) },
        { DWC2_ROUTE_ROOT_DIRECT, SPEED_LOW, SPEED_LOW, EP_ATTR_TT_INT, REQ_TYPE_OUT,
            DWC2_PERIODIC_LS_MAX_PACKET, DWC2_PERIODIC_LS_MAX_PACKET,
            DWC2_PERIODIC_FSLS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_FSLS_HFIR),
            DWC2_PERIODIC_LS_WIRE_CLOCKS(DWC2_PERIODIC_LS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_FSLS_HFIR) },
        { DWC2_ROUTE_FSLS_DIRECT, SPEED_FULL, SPEED_FULL, EP_ATTR_TT_INT, REQ_TYPE_IN,
            DWC2_PERIODIC_FS_MAX_PACKET, DWC2_PERIODIC_FS_MAX_PACKET,
            DWC2_PERIODIC_FSLS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_FSLS_HFIR),
            DWC2_PERIODIC_FS_WIRE_CLOCKS(DWC2_PERIODIC_FS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_FSLS_HFIR) },
        { DWC2_ROUTE_FSLS_DIRECT, SPEED_FULL, SPEED_FULL, EP_ATTR_TT_INT, REQ_TYPE_OUT,
            DWC2_PERIODIC_FS_MAX_PACKET, DWC2_PERIODIC_FS_MAX_PACKET,
            DWC2_PERIODIC_FSLS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_FSLS_HFIR),
            DWC2_PERIODIC_FS_WIRE_CLOCKS(DWC2_PERIODIC_FS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_FSLS_HFIR) },
        { DWC2_ROUTE_FSLS_DIRECT, SPEED_FULL, SPEED_LOW, EP_ATTR_TT_INT, REQ_TYPE_IN,
            DWC2_PERIODIC_LS_MAX_PACKET, DWC2_PERIODIC_LS_MAX_PACKET,
            DWC2_PERIODIC_FSLS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_FSLS_HFIR),
            DWC2_PERIODIC_LS_WIRE_CLOCKS(DWC2_PERIODIC_LS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_FSLS_HFIR) },
        { DWC2_ROUTE_FSLS_DIRECT, SPEED_FULL, SPEED_LOW, EP_ATTR_TT_INT, REQ_TYPE_OUT,
            DWC2_PERIODIC_LS_MAX_PACKET, DWC2_PERIODIC_LS_MAX_PACKET,
            DWC2_PERIODIC_FSLS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_FSLS_HFIR),
            DWC2_PERIODIC_LS_WIRE_CLOCKS(DWC2_PERIODIC_LS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_FSLS_HFIR) },
        { DWC2_ROUTE_FSLS_SPLIT, SPEED_HIGH, SPEED_FULL, EP_ATTR_TT_INT, REQ_TYPE_IN,
            DWC2_PERIODIC_FS_MAX_PACKET, DWC2_PERIODIC_FS_MAX_PACKET,
            DWC2_PERIODIC_HS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_HS_HFIR),
            DWC2_PERIODIC_SPLIT_HS_WIRE_CLOCKS(DWC2_PERIODIC_FS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_HS_HFIR) },
        { DWC2_ROUTE_FSLS_SPLIT, SPEED_HIGH, SPEED_LOW, EP_ATTR_TT_INT, REQ_TYPE_IN,
            DWC2_PERIODIC_LS_MAX_PACKET, DWC2_PERIODIC_LS_MAX_PACKET,
            DWC2_PERIODIC_HS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_HS_HFIR),
            DWC2_PERIODIC_SPLIT_HS_WIRE_CLOCKS(DWC2_PERIODIC_LS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_HS_HFIR) },
        { DWC2_ROUTE_FSLS_SPLIT, SPEED_HIGH, SPEED_LOW, EP_ATTR_TT_INT, REQ_TYPE_OUT,
            DWC2_PERIODIC_LS_MAX_PACKET, DWC2_PERIODIC_LS_MAX_PACKET,
            DWC2_PERIODIC_HS_HFIR, DWC2_PERIODIC_SLOT_BUDGET(DWC2_PERIODIC_HS_HFIR),
            DWC2_PERIODIC_SPLIT_HS_WIRE_CLOCKS(DWC2_PERIODIC_LS_MAX_PACKET),
            DWC2_PERIODIC_PROGRAM_PHY_CLOCKS, DWC2_PERIODIC_SLOT_GUARD(DWC2_PERIODIC_HS_HFIR) }
};

typedef struct
{
    DWC2_PIPE_T *pipe;
    const DWC2_PERIODIC_OPS_T *ops;
    uint32_t generation;
    uint32_t topology_generation;
    uint16_t now_uf;
    uint8_t missed;
} DWC2_PERIODIC_DISPATCH_T;

static void dwc2_periodic_update_epoch(DWC2_PERIODIC_T *sched,
                                       uint16_t now_uf);
static void dwc2_periodic_set_deadline(DWC2_PIPE_T *pipe,
                                       uint32_t deadline);
static int dwc2_periodic_pick_due(DWC2_PERIODIC_DISPATCH_T *dispatch);
static int dwc2_periodic_due(const DWC2_PIPE_T *pipe, uint32_t now_epoch);
static int dwc2_periodic_deadline_missed(const DWC2_PIPE_T *pipe,
                                         uint32_t now_epoch);
static int dwc2_periodic_candidate_before(const DWC2_PIPE_T *candidate,
                                          uint32_t candidate_index,
                                          const DWC2_PIPE_T *selected,
                                          uint32_t selected_index);
static void dwc2_periodic_clear_state_locked(DWC2_PIPE_T *pipe);
static int dwc2_periodic_split_fs_cost(const DWC2_PIPE_T *psPipe,
                                      uint32_t *pu32Cost);
static int dwc2_periodic_split_fs_budget_available_locked(
    const DWC2_PIPE_T *psPipe);
static int dwc2_periodic_reservation_valid_locked(
    const DWC2_PIPE_T *pipe);
static void dwc2_periodic_reservation_release_locked(DWC2_PIPE_T *pipe);
static void dwc2_periodic_set_initial_deadline_locked(
    DWC2_PERIODIC_T *sched, DWC2_PIPE_T *pipe);
static int dwc2_periodic_dispatch_valid(
    const DWC2_PERIODIC_DISPATCH_T *dispatch);
static void dwc2_periodic_dispatch_release(
    const DWC2_PERIODIC_DISPATCH_T *dispatch);
static const DWC2_PERIODIC_ADMISSION_PROFILE_T *
dwc2_periodic_profile_find(const DWC2_PIPE_T *pipe, uint16_t bytes,
                           uint32_t hfir);
static int dwc2_periodic_profile_apply_locked(
    DWC2_PERIODIC_T *sched, const DWC2_PIPE_T *pipe, uint16_t bytes,
    const DWC2_PERIODIC_ADMISSION_PROFILE_T **profile);
static int dwc2_periodic_current_slot_ready_locked(
    const DWC2_PIPE_T *pipe);
static int dwc2_periodic_iso_ready_locked(const DWC2_PIPE_T *pipe);
static void dwc2_periodic_rebase_locked(DWC2_PERIODIC_T *sched);

void dwc2_sched_init(DWC2_PERIODIC_T *sched)
{
    uint32_t primask;

    if (sched == USBNULL)
    {
        return;
    }

    primask = dwc2_enter_critical();
    (void)memset(sched, 0, sizeof(*sched));
    sched->now_uf = dwc2_periodic_now_uf();
    sched->last_now_uf = sched->now_uf;
    sched->now_epoch = (g_dwc2_hcd.port_speed == (uint8_t)SPEED_HIGH) ?
                       sched->now_uf :
                       ((uint32_t)sched->now_uf * DWC2_PERIODIC_UF_PER_FRAME);
    sched->hfir = _dwc0->HFIR;
    sched->timebase_valid = (g_dwc2_hcd.hfir_configured != 0U) ? 1U : 0U;
    sched->profile_generation = 1U;
    dwc2_exit_critical(primask);
}

void dwc2_sched_deinit(DWC2_PERIODIC_T *sched)
{
    DWC2_PIPE_T *pipe;
    const DWC2_PERIODIC_OPS_T *ops;
    uint32_t primask;

    if (sched == USBNULL)
    {
        return;
    }

    for (;;)
    {
        primask = dwc2_enter_critical();
        pipe = sched->pipe_list;
        ops = (pipe == USBNULL) ? USBNULL : pipe->periodic_ops;
        dwc2_exit_critical(primask);
        if (pipe == USBNULL)
        {
            break;
        }
        dwc2_periodic_unregister(pipe);
        if ((ops != USBNULL) && (ops->cancel != USBNULL))
        {
            ops->cancel(pipe);
        }
    }
    primask = dwc2_enter_critical();
    (void)memset(sched, 0, sizeof(*sched));
    dwc2_exit_critical(primask);
    dwc2_periodic_sof_update();
}

void dwc2_sched_suspend(DWC2_PERIODIC_T *sched)
{
    uint32_t primask;

    if (sched != USBNULL)
    {
        primask = dwc2_enter_critical();
        /* Rebase invalidates ISO before any scheduler state changes. */
        dwc2_periodic_rebase_locked(sched);
        sched->suspended = 1U;
        dwc2_exit_critical(primask);
    }
}

void dwc2_sched_resume(DWC2_PERIODIC_T *sched)
{
    uint32_t primask;

    if (sched == USBNULL)
    {
        return;
    }

    primask = dwc2_enter_critical();
    dwc2_periodic_rebase_locked(sched);
    sched->suspended = 0U;
    dwc2_exit_critical(primask);
}

/**
 * @brief Restart drained Interrupt schedules after bus resume.
 * @return None.
 * @details The caller holds the PM admission gate and masks IRQs. No ISO or
 *          active channel is allowed. Preserve bandwidth reservations and phase;
 *          the generic rebase would invalidate them and stop queued HID traffic.
 */
void dwc2_periodic_resume_interrupts(void)
{
    DWC2_PERIODIC_T *sched = &g_dwc2_hcd.periodic;
    DWC2_PIPE_T *pipe;
    uint32_t index;
    uint32_t deadline;
    uint32_t phase;

    sched->now_uf = dwc2_periodic_now_uf();
    sched->last_now_uf = sched->now_uf;
    sched->now_epoch = (g_dwc2_hcd.port_speed == (uint8_t)SPEED_HIGH) ?
                       sched->now_uf :
                       ((uint32_t)sched->now_uf * DWC2_PERIODIC_UF_PER_FRAME);
    for (index = 0U; index < DWC2_MAX_PIPES; index++)
    {
        pipe = &g_dwc2_hcd.pipe_pool[index];
        if ((pipe->in_use != 0U) && (pipe->periodic_registered != 0U) &&
            (pipe->ep_type == EP_ATTR_TT_INT) && (pipe->interval_uf != 0U))
        {
            /* Do not catch up missed polls or run sooner than one interval. */
            deadline = sched->now_epoch + pipe->interval_uf;
            phase = (g_dwc2_hcd.port_speed == (uint8_t)SPEED_HIGH) ?
                    pipe->periodic_phase : 0U;
            deadline += (phase + DWC2_PERIODIC_UF_PER_FRAME -
                         (deadline % DWC2_PERIODIC_UF_PER_FRAME)) %
                        DWC2_PERIODIC_UF_PER_FRAME;
            dwc2_periodic_set_deadline(pipe, deadline);
            /* A NAK-requeued request has no callback to enqueue it again.
             * Rearm its due gate now; leave an empty completion-only pipe idle. */
            pipe->deadline_active = (pipe->queue_head != USBNULL) ? 1U : 0U;
        }
    }
    g_dwc2_hcd.current_uframe = sched->now_uf;
    g_dwc2_hcd.sof_last_uf = sched->now_uf;
    g_dwc2_hcd.sof_epoch_valid = 1U;
    sched->suspended = 0U;
}

uint16_t dwc2_periodic_now_uf(void)
{
    uint16_t frame_number;

    if (_dwc0 == USBNULL)
    {
        return 0U;
    }

    frame_number = (uint16_t)((_dwc0->HFNUM & HSUSBH_HFNUM_FrNum_Msk) >>
                              HSUSBH_HFNUM_FrNum_Pos);
    return frame_number;
}

/**
 * @brief Refresh and return the extended scheduler epoch without dispatching.
 * @return Current epoch in microframe units, including eight units per FS frame.
 * @details The global critical section protects the HFNUM wrap history. A clock
 *          rebase may invalidate ISO ownership, but never dispatches new work.
 */
uint32_t dwc2_periodic_now_epoch(void)
{
    uint32_t primask;
    uint32_t now_epoch;

    primask = dwc2_enter_critical();
    dwc2_periodic_update_epoch(&g_dwc2_hcd.periodic, dwc2_periodic_now_uf());
    now_epoch = g_dwc2_hcd.periodic.now_epoch;
    dwc2_exit_critical(primask);
    return now_epoch;
}

/**
 * @brief Install one fixed FS ISO packet's arm deadline.
 * @param[in,out] pipe Registered root-direct FS ISO IN pipe.
 * @param[in] service_epoch Frame-aligned epoch of the packet on the wire.
 * @return DWC2_OK on success, or an invalid-parameter/resource error.
 * @details OddFrm selects the next frame, so the arm deadline is service minus
 *          eight. Past deadlines remain fixed for missed-packet retirement.
 *          This function neither refreshes/rebases the clock nor dispatches.
 */
int dwc2_periodic_iso_schedule(DWC2_PIPE_T *pipe, uint32_t service_epoch)
{
    uint32_t primask;

    if ((pipe == USBNULL) ||
        ((service_epoch % DWC2_PERIODIC_UF_PER_FRAME) != 0U))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    primask = dwc2_enter_critical();
    if (dwc2_periodic_iso_ready_locked(pipe) == 0)
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    dwc2_periodic_set_deadline(pipe, service_epoch - DWC2_PERIODIC_UF_PER_FRAME);
    pipe->deadline_active = 1U;
    dwc2_exit_critical(primask);
    return DWC2_OK;
}

/**
 * @brief Recheck the exact ISO arm frame immediately before enabling hardware.
 * @param[in] pipe Registered root-direct FS ISO IN pipe being armed.
 * @param[in] arm_epoch Fixed arm epoch captured before cache preparation.
 * @return Nonzero only if the current frame and its remaining budget are valid.
 * @details Caller holds the global critical section at the final ChEna commit.
 *          Refreshing can invalidate the stream; readiness is checked afterward.
 *          A second HFNUM refresh rejects rollover during the FRREM check.
 */
int dwc2_periodic_iso_arm_ready_locked(DWC2_PIPE_T *pipe, uint32_t arm_epoch)
{
    DWC2_PERIODIC_T *sched = &g_dwc2_hcd.periodic;

    dwc2_periodic_update_epoch(sched, dwc2_periodic_now_uf());
    if ((dwc2_periodic_iso_ready_locked(pipe) == 0) ||
        (pipe->deadline_active == 0U) ||
        (pipe->next_due_epoch != arm_epoch) ||
        (sched->now_epoch != arm_epoch) ||
        ((arm_epoch % DWC2_PERIODIC_UF_PER_FRAME) != 0U) ||
        (dwc2_periodic_current_slot_ready_locked(pipe) == 0))
    {
        return 0;
    }
    dwc2_periodic_update_epoch(sched, dwc2_periodic_now_uf());
    return ((sched->now_epoch == arm_epoch) &&
            (pipe->deadline_active != 0U) &&
            (pipe->next_due_epoch == arm_epoch) &&
            (dwc2_periodic_iso_ready_locked(pipe) != 0)) ? 1 : 0;
}

/**
 * @brief Dispatch at most one action for only the specified ISO pipe.
 * @param[in,out] pipe Registered root-direct FS ISO IN pipe to consider.
 * @return One if a missed/service callback was invoked, otherwise zero.
 * @details Refreshes time and pins dispatch ownership before releasing the
 *          critical section. A late arm or insufficient FRREM invokes only
 *          missed; otherwise only service runs. Policy guards any nested kick.
 */
int dwc2_periodic_iso_kick_once(DWC2_PIPE_T *pipe)
{
    DWC2_PERIODIC_T *sched = &g_dwc2_hcd.periodic;
    DWC2_PERIODIC_DISPATCH_T dispatch;
    uint32_t primask;
    int dispatched = 0;

    (void)memset(&dispatch, 0, sizeof(dispatch));
    primask = dwc2_enter_critical();
    dwc2_periodic_update_epoch(sched, dwc2_periodic_now_uf());
    if ((dwc2_periodic_iso_ready_locked(pipe) != 0) &&
        ((pipe->active_utr != USBNULL) || (pipe->queue_head != USBNULL)) &&
        (pipe->channel == USBNULL) &&
        (dwc2_periodic_due(pipe, sched->now_epoch) != 0) &&
        (pipe->periodic_dispatch_refs != 0xFFU))
    {
        pipe->periodic_dispatch_refs++;
        dispatch.pipe = pipe;
        dispatch.ops = pipe->periodic_ops;
        dispatch.generation = pipe->periodic_generation;
        dispatch.topology_generation = pipe->route_generation;
        dispatch.now_uf = sched->now_uf;
        dispatch.missed = ((sched->now_epoch != pipe->next_due_epoch) ||
                           (dwc2_periodic_current_slot_ready_locked(pipe) == 0)) ?
                          1U : 0U;
    }
    dwc2_exit_critical(primask);
    if (dwc2_periodic_dispatch_valid(&dispatch) != 0)
    {
        if (dispatch.missed != 0U)
        {
            if (dispatch.ops->missed != USBNULL)
            {
                dispatch.ops->missed(dispatch.pipe, dispatch.now_uf);
                dispatched = 1;
            }
        }
        else if (dispatch.ops->service != USBNULL)
        {
            (void)dispatch.ops->service(dispatch.pipe, dispatch.now_uf);
            dispatched = 1;
        }
    }
    /* Release even when invalidation prevented the captured callback. */
    dwc2_periodic_dispatch_release(&dispatch);
    return dispatched;
}

uint32_t dwc2_interval_to_uf(SPEED_E speed, uint8_t ep_type,
                             uint8_t bInterval)
{
    if (bInterval == 0U)
    {
        return 0U;
    }
    if (speed == SPEED_HIGH)
    {
        if (bInterval > DWC2_PERIODIC_HS_MAX_INTERVAL)
        {
            return 0U;
        }
        return 1UL << (bInterval - 1U);
    }
    if (ep_type == EP_ATTR_TT_ISO)
    {
        if ((speed != SPEED_FULL) ||
            (bInterval > DWC2_PERIODIC_HS_MAX_INTERVAL))
        {
            return 0U;
        }
        return (1UL << (bInterval - 1U)) * DWC2_PERIODIC_UF_PER_FRAME;
    }
    return (uint32_t)bInterval * DWC2_PERIODIC_UF_PER_FRAME;
}

int dwc2_periodic_reserve(DWC2_PIPE_T *pipe, uint16_t bytes)
{
    DWC2_PERIODIC_T *sched = &g_dwc2_hcd.periodic;
    uint32_t phase;
    uint32_t phase_limit;
    uint32_t slot;
    uint32_t count;
    uint32_t primask;
    uint8_t available;
    const DWC2_PERIODIC_ADMISSION_PROFILE_T *profile;

    if ((pipe == USBNULL) || (pipe->interval_uf == 0U))
    {
        return DWC2_ERR_INVALID_PARAM;
    }
    primask = dwc2_enter_critical();
    if (dwc2_periodic_profile_apply_locked(sched, pipe, bytes, &profile) == 0)
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    if (pipe->periodic_reserved != 0U)
    {
        available = ((pipe->bytes_per_interval == bytes) &&
                     (dwc2_periodic_reservation_valid_locked(pipe) != 0)) ?
                    1U : 0U;
        dwc2_exit_critical(primask);
        return (available != 0U) ? DWC2_OK : DWC2_ERR_NO_RESOURCE;
    }
    if (pipe->route.route == DWC2_ROUTE_FSLS_SPLIT)
    {
        if (dwc2_periodic_split_fs_budget_available_locked(pipe) == 0)
        {
            dwc2_exit_critical(primask);
            return DWC2_ERR_NO_RESOURCE;
        }
        /* Keep the conservative eight-slot root envelope, not TT deadlines. */
        available = 1U;
        for (slot = 0U; slot < DWC2_PERIODIC_UF_PER_FRAME; slot++)
        {
            if ((sched->root_slot_used[slot] > sched->root_slot_budget) ||
                (profile->reserved_phy_clocks >
                 (sched->root_slot_budget - sched->root_slot_used[slot])))
            {
                available = 0U;
                break;
            }
        }
        phase = (available != 0U) ? 0U : DWC2_PERIODIC_UF_PER_FRAME;
    }
    else
    {
        /* Non-HS roots have one real frame slot, shared by FS INT and ISO. */
        phase_limit = (g_dwc2_hcd.port_speed == (uint8_t)SPEED_HIGH) ?
                      DWC2_PERIODIC_UF_PER_FRAME : 1U;
        for (phase = 0U; phase < phase_limit; phase++)
        {
            slot = phase;
            available = 1U;
            for (count = 0U; count < DWC2_PERIODIC_UF_PER_FRAME; count++)
            {
                if ((sched->root_slot_used[slot] > sched->root_slot_budget) ||
                    (profile->reserved_phy_clocks >
                     (sched->root_slot_budget - sched->root_slot_used[slot])))
                {
                    available = 0U;
                    break;
                }
                slot = (slot +
                        (pipe->interval_uf % DWC2_PERIODIC_UF_PER_FRAME)) %
                       DWC2_PERIODIC_UF_PER_FRAME;
                if (slot == phase)
                {
                    break;
                }
            }
            if (available != 0U)
            {
                break;
            }
        }
    }
    if (available == 0U)
    {
        dwc2_exit_critical(primask);
        return DWC2_ERR_NO_RESOURCE;
    }
    if (pipe->route.route == DWC2_ROUTE_FSLS_SPLIT)
    {
        for (slot = 0U; slot < DWC2_PERIODIC_UF_PER_FRAME; slot++)
        {
            sched->root_slot_used[slot] += profile->reserved_phy_clocks;
        }
    }
    else
    {
        slot = phase;
        for (count = 0U; count < DWC2_PERIODIC_UF_PER_FRAME; count++)
        {
            sched->root_slot_used[slot] += profile->reserved_phy_clocks;
            slot = (slot +
                    (pipe->interval_uf % DWC2_PERIODIC_UF_PER_FRAME)) %
                   DWC2_PERIODIC_UF_PER_FRAME;
            if (slot == phase)
            {
                break;
            }
        }
    }
    pipe->bytes_per_interval = bytes;
    pipe->periodic_phase = (uint8_t)phase;
    pipe->periodic_service_cost = 0U;
    pipe->periodic_root_cost = profile->reserved_phy_clocks;
    pipe->periodic_profile_generation = sched->profile_generation;
    pipe->periodic_reserved = 1U;
    dwc2_exit_critical(primask);
    return DWC2_OK;
}

void dwc2_periodic_release(DWC2_PIPE_T *pipe)
{
    uint32_t primask;

    if (pipe != USBNULL)
    {
        primask = dwc2_enter_critical();
        dwc2_periodic_reservation_release_locked(pipe);
        dwc2_exit_critical(primask);
    }
}

int dwc2_periodic_register(DWC2_PIPE_T *pipe,
                           const DWC2_PERIODIC_OPS_T *ops)
{
    DWC2_PERIODIC_T *sched = &g_dwc2_hcd.periodic;
    DWC2_PIPE_T *current;
    uint32_t count;
    uint32_t primask;
    int ret = DWC2_OK;

    //printf("%s\n",__func__);

    if ((pipe == USBNULL) || (ops == USBNULL) ||
        (pipe->interval_uf == 0U))
    {
        return DWC2_ERR_INVALID_PARAM;
    }

    primask = dwc2_enter_critical();
    current = sched->pipe_list;
    for (count = 0U; count < DWC2_MAX_PIPES; count++)
    {
        if (current == USBNULL)
        {
            break;
        }
        if (current == pipe)
        {
            ret = (dwc2_periodic_reservation_valid_locked(pipe) != 0) ?
                  DWC2_OK : DWC2_ERR_NO_RESOURCE;
            if (ret == DWC2_OK)
            {
                pipe->periodic_ops = ops;
            }
            dwc2_exit_critical(primask);
            return ret;
        }
        current = current->periodic_next;
    }
    if (count == DWC2_MAX_PIPES)
    {
        ret = DWC2_ERR_NO_RESOURCE;
    }
    else if ((pipe->periodic_unregister_pending != 0U) ||
             (pipe->periodic_dispatch_refs != 0U) ||
             (dwc2_periodic_reservation_valid_locked(pipe) == 0))
    {
        ret = DWC2_ERR_NO_RESOURCE;
    }
    else
    {
        pipe->periodic_ops = ops;
        pipe->periodic_next = sched->pipe_list;
        pipe->periodic_registered = 1U;
        pipe->periodic_pipe_put_pending = 0U;
        pipe->periodic_generation++;
        sched->next_registration_sequence++;
        if (sched->next_registration_sequence == 0U)
        {
            sched->next_registration_sequence = 1U;
        }
        pipe->registration_sequence = sched->next_registration_sequence;
        sched->pipe_list = pipe;
    }
    dwc2_exit_critical(primask);
    if (ret != DWC2_OK)
    {
        return ret;
    }
    dwc2_periodic_sof_update();
    return DWC2_OK;
}

void dwc2_periodic_unregister(DWC2_PIPE_T *pipe)
{
    DWC2_PERIODIC_T *sched = &g_dwc2_hcd.periodic;
    DWC2_PIPE_T *current;
    DWC2_PIPE_T *previous = USBNULL;
    uint32_t count;
    uint32_t primask;
    uint8_t list_changed = 0U;

    if (pipe == USBNULL)
    {
        return;
    }

    primask = dwc2_enter_critical();
    current = sched->pipe_list;
    for (count = 0U; (count < DWC2_MAX_PIPES) && (current != USBNULL);
         count++)
    {
        if (current == pipe)
        {
            if (previous == USBNULL)
            {
                sched->pipe_list = current->periodic_next;
            }
            else
            {
                previous->periodic_next = current->periodic_next;
            }
            pipe->periodic_next = USBNULL;
            pipe->periodic_registered = 0U;
            pipe->periodic_generation++;
            dwc2_periodic_reservation_release_locked(pipe);
            if (pipe->periodic_dispatch_refs != 0U)
            {
                pipe->periodic_unregister_pending = 1U;
            }
            else
            {
                dwc2_periodic_clear_state_locked(pipe);
            }
            list_changed = 1U;
            break;
        }
        previous = current;
        current = current->periodic_next;
    }
    dwc2_exit_critical(primask);
    if (list_changed != 0U)
    {
        dwc2_periodic_sof_update();
    }
}

void dwc2_periodic_enqueue(DWC2_PIPE_T *pipe, UTR_T *utr)
{
    DWC2_PERIODIC_T *sched = &g_dwc2_hcd.periodic;
    uint32_t primask;
    uint32_t debug_now_epoch = 0U;
    uint32_t debug_due_epoch = 0U;
    uint32_t debug_interval_uf = 0U;
    uint8_t debug_phase = 0U;
    uint8_t debug_speed = 0U;
    uint8_t debug_binterval = 0U;
    uint8_t debug_initial_deadline = 0U;

    //printf("%s: pipe=%p utr=%p\n", __func__, pipe, utr);

    if ((pipe == USBNULL) || (utr == USBNULL))
    {
        return;
    }
    primask = dwc2_enter_critical();
    if ((pipe->periodic_registered == 0U) ||
        (pipe->periodic_ops == USBNULL) || (pipe->interval_uf == 0U) ||
        (dwc2_periodic_reservation_valid_locked(pipe) == 0))
    {
        dwc2_exit_critical(primask);
        return;
    }
    if (pipe->deadline_active == 0U)
    {
        dwc2_periodic_set_initial_deadline_locked(sched, pipe);
        pipe->deadline_active = 1U;
        debug_now_epoch = sched->now_epoch;
        debug_due_epoch = pipe->next_due_epoch;
        debug_interval_uf = pipe->interval_uf;
        debug_phase = pipe->periodic_phase;
        debug_speed = (uint8_t)pipe->udev->speed;
        debug_binterval = pipe->ep->bInterval;
        debug_initial_deadline = 1U;
    }
    dwc2_exit_critical(primask);
#if 0    
    if (debug_initial_deadline != 0U)
    {
        printf("INT_INIT now=%lu due=%lu int=%lu phase=%u speed=%u bInt=%u\n",
               (unsigned long)debug_now_epoch,
               (unsigned long)debug_due_epoch,
               (unsigned long)debug_interval_uf,
               (unsigned int)debug_phase,
               (unsigned int)debug_speed,
               (unsigned int)debug_binterval);
    }
#endif    
}

void dwc2_periodic_reschedule(DWC2_PIPE_T *pipe)
{
    uint32_t primask;

    if (pipe != USBNULL)
    {
        primask = dwc2_enter_critical();
        if ((pipe->periodic_registered != 0U) &&
            (pipe->interval_uf != 0U))
        {
            dwc2_periodic_set_deadline(pipe, pipe->next_due_epoch +
                                       pipe->interval_uf);
        }
        dwc2_exit_critical(primask);
    }
}

void dwc2_periodic_on_sof(uint16_t now_uf)
{
    uint32_t primask;

    primask = dwc2_enter_critical();
    dwc2_periodic_update_epoch(&g_dwc2_hcd.periodic, now_uf);
    g_dwc2_hcd.current_uframe = now_uf;
    dwc2_exit_critical(primask);
}

void dwc2_periodic_sof_service(uint16_t now_uf)
{
    DWC2_PERIODIC_DISPATCH_T dispatch;
    uint32_t action_count = 0U;
    uint32_t action_limit = DWC2_SOF_FALLBACK_ACTIONS;
#if ((DWC2_PERIODIC_PROFILE_ENABLED != 0U) && \
     (DWC2_SOF_CYCLE_COUNTER_PROVEN != 0U))
    uint32_t cycle_start;
#endif
    int service_result;

    dwc2_periodic_on_sof(now_uf);
    dwc2_iso_on_sof(g_dwc2_hcd.periodic.now_epoch);
    /* A committed CSPLIT has precedence over ordinary periodic dispatch. */
    dwc2_split_service();

#if ((DWC2_PERIODIC_PROFILE_ENABLED != 0U) && \
     (DWC2_SOF_CYCLE_COUNTER_PROVEN != 0U))
    if ((g_dwc2_hcd.periodic.profile_valid != 0U) &&
        ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U))
    {
        action_limit = DWC2_SOF_MAX_ACTIONS;
        cycle_start = DWT->CYCCNT;
    }
#endif

    while (action_count < action_limit)
    {
#if ((DWC2_PERIODIC_PROFILE_ENABLED != 0U) && \
     (DWC2_SOF_CYCLE_COUNTER_PROVEN != 0U))
        if ((action_limit > DWC2_SOF_FALLBACK_ACTIONS) &&
            ((DWT->CYCCNT - cycle_start) >= DWC2_SOF_MAX_CYCLES))
        {
            break;
        }
#endif
        if (dwc2_periodic_pick_due(&dispatch) == 0)
        {
            break;
        }
        service_result = DWC2_ERR_NO_RESOURCE;
        if ((dispatch.missed != 0U) &&
            (dwc2_periodic_dispatch_valid(&dispatch) != 0) &&
            (dispatch.ops->missed != USBNULL))
        {
            //printf("%s: dispatch.missed=%d\n", __func__, dispatch.missed);
            dispatch.ops->missed(dispatch.pipe, dispatch.now_uf);
            if (dispatch.pipe->ep_type == EP_ATTR_TT_ISO)
            {
                /* ISO missed owns packet retirement; never also arm it. */
                service_result = DWC2_OK;
            }
        }
        if (((dispatch.missed == 0U) ||
             (dispatch.pipe->ep_type != EP_ATTR_TT_ISO)) &&
            (dwc2_periodic_dispatch_valid(&dispatch) != 0) &&
            (dispatch.ops->service != USBNULL))
        {
//                 printf("INT_DISPATCH pipe=%p raw=%u epoch=%lu due=%lu int=%lu\n",
//                     dispatch.pipe,
//                     (unsigned int)dispatch.now_uf,
//                     (unsigned long)g_dwc2_hcd.periodic.now_epoch,
//                     (unsigned long)dispatch.pipe->next_due_epoch,
//                     (unsigned long)dispatch.pipe->interval_uf);
            service_result = dispatch.ops->service(dispatch.pipe,
                                                    dispatch.now_uf);
        }
        if ((service_result == DWC2_OK) &&
            (dispatch.pipe->active_utr != USBNULL) &&
            (dispatch.pipe->split_state != DWC2_SPLIT_NONE))
        {
            dwc2_split_service();
        }
        dwc2_periodic_dispatch_release(&dispatch);
        if (service_result != DWC2_OK)
        {
            break;
        }
        action_count++;
    }
}

void dwc2_periodic_sof_dispatch_intr_in_once(uint16_t now_uf)
{
    dwc2_periodic_sof_service(now_uf);
}

int dwc2_periodic_kick_once(void)
{
    return 0;
}

int dwc2_periodic_foreground_kick_once(void)
{
    return 0;
}

void dwc2_periodic_kick(void)
{
}

void dwc2_periodic_reset_timebase(void)
{
    DWC2_PERIODIC_T *sched = &g_dwc2_hcd.periodic;
    uint32_t primask;

    primask = dwc2_enter_critical();
    dwc2_periodic_rebase_locked(sched);
    dwc2_exit_critical(primask);
}

static void dwc2_periodic_update_epoch(DWC2_PERIODIC_T *sched,
                                       uint16_t now_uf)
{
    uint16_t elapsed;

    if (sched == USBNULL)
    {
        return;
    }
    if ((_dwc0 == USBNULL) || (sched->hfir != _dwc0->HFIR) ||
        (sched->timebase_valid == 0U))
    {
        dwc2_periodic_rebase_locked(sched);
        return;
    }
    elapsed = (now_uf >= sched->last_now_uf) ?
              (uint16_t)(now_uf - sched->last_now_uf) :
              (uint16_t)((DWC2_PERIODIC_HFNUM_MODULO -
                          sched->last_now_uf) + now_uf);
    if (g_dwc2_hcd.port_speed == (uint8_t)SPEED_HIGH)
    {
        sched->now_epoch += elapsed;
    }
    else
    {
        sched->now_epoch += (uint32_t)elapsed * DWC2_PERIODIC_UF_PER_FRAME;
    }
    if (elapsed > 1U)
    {
        sched->missed_sof_count += (uint32_t)elapsed - 1U;
    }
    sched->last_now_uf = now_uf;
    sched->now_uf = now_uf;
}

static void dwc2_periodic_set_deadline(DWC2_PIPE_T *pipe,
                                       uint32_t deadline)
{
    if (pipe != USBNULL)
    {
        pipe->next_due_epoch = deadline;
        pipe->next_due_uf = (uint16_t)deadline;
    }
}

static void dwc2_periodic_set_initial_deadline_locked(
    DWC2_PERIODIC_T *sched, DWC2_PIPE_T *pipe)
{
    uint32_t deadline;
    uint32_t phase;

    if ((sched == USBNULL) || (pipe == USBNULL))
    {
        return;
    }
    deadline = sched->now_epoch + 1U;
    phase = deadline % DWC2_PERIODIC_UF_PER_FRAME;
    deadline += (((g_dwc2_hcd.port_speed == (uint8_t)SPEED_HIGH) ?
                  (uint32_t)pipe->periodic_phase : 0U) +
                 DWC2_PERIODIC_UF_PER_FRAME - phase) %
                DWC2_PERIODIC_UF_PER_FRAME;
    dwc2_periodic_set_deadline(pipe, deadline);
}

static int dwc2_periodic_pick_due(DWC2_PERIODIC_DISPATCH_T *dispatch)
{
    DWC2_PERIODIC_T *sched = &g_dwc2_hcd.periodic;
    DWC2_PIPE_T *pipe = USBNULL;
    DWC2_PIPE_T *due_pipe = USBNULL;
    uint32_t pipe_index;
    uint32_t due_pipe_index = 0U;
    uint32_t count;
    uint32_t primask;
    uint8_t missed = 0U;

    if (dispatch == USBNULL)
    {
        return 0;
    }
    (void)memset(dispatch, 0, sizeof(*dispatch));

    primask = dwc2_enter_critical();
    if (sched->suspended != 0U)
    {
        dwc2_exit_critical(primask);
        return 0;
    }
    pipe = sched->pipe_list;
    for (count = 0U; (count < DWC2_MAX_PIPES) && (pipe != USBNULL);
         count++)
    {
        if ((pipe->periodic_registered != 0U) &&
            (pipe->periodic_ops != USBNULL) &&
                        (((pipe->ep_type == EP_ATTR_TT_ISO) &&
                            ((pipe->active_utr != USBNULL) || (pipe->queue_head != USBNULL)) &&
                            (pipe->channel == USBNULL)) ||
                         ((pipe->ep_type != EP_ATTR_TT_ISO) &&
                            (pipe->queue_head != USBNULL) && (pipe->active_utr == USBNULL))) &&
            (dwc2_periodic_reservation_valid_locked(pipe) != 0) &&
                        (pipe->route_generation == g_dwc2_hcd.topology_generation) &&
                        (pipe->route.route != DWC2_ROUTE_INVALID) &&
                        (((pipe->ep_type == EP_ATTR_TT_ISO) &&
                            (dwc2_periodic_iso_ready_locked(pipe) != 0)) ||
                         ((pipe->ep_type != EP_ATTR_TT_ISO) &&
                            (dwc2_periodic_current_slot_ready_locked(pipe) != 0))) &&
            (dwc2_periodic_due(pipe, sched->now_epoch) != 0))
        {
                        pipe_index = (uint32_t)(pipe - &g_dwc2_hcd.pipe_pool[0]);
                        if (dwc2_periodic_candidate_before(pipe, pipe_index, due_pipe,
                                                                                             due_pipe_index) != 0)
            {
                due_pipe = pipe;
                                due_pipe_index = pipe_index;
                if (pipe->ep_type == EP_ATTR_TT_ISO)
                {
                    /* Low FRREM is a missed fixed arm, not a deferred slot. */
                    missed = ((sched->now_epoch != pipe->next_due_epoch) ||
                               (dwc2_periodic_current_slot_ready_locked(pipe) == 0)) ?
                              1U : 0U;
                }
                else
                {
                    missed = dwc2_periodic_deadline_missed(pipe,
                                                           sched->now_epoch) ?
                             1U : 0U;
                }
            }
        }
        pipe = pipe->periodic_next;
    }
    if ((due_pipe != USBNULL) &&
        (due_pipe->periodic_dispatch_refs != 0xFFU))
    {
        if ((missed != 0U) && (due_pipe->ep_type != EP_ATTR_TT_ISO))
        {
            due_pipe->missed_count++;
        }
        due_pipe->periodic_dispatch_refs++;
        dispatch->pipe = due_pipe;
        dispatch->ops = due_pipe->periodic_ops;
        dispatch->generation = due_pipe->periodic_generation;
        dispatch->topology_generation = due_pipe->route_generation;
        dispatch->now_uf = sched->now_uf;
        dispatch->missed = missed;
    }
    dwc2_exit_critical(primask);
    return (dispatch->pipe != USBNULL) ? 1 : 0;
}

static int dwc2_periodic_candidate_before(const DWC2_PIPE_T *candidate,
                                          uint32_t candidate_index,
                                          const DWC2_PIPE_T *selected,
                                          uint32_t selected_index)
{
    uint32_t candidate_latest_start;
    uint32_t selected_latest_start;

    if (candidate == USBNULL)
    {
        return 0;
    }
    if (selected == USBNULL)
    {
        return 1;
    }
    candidate_latest_start = candidate->next_due_epoch +
                             ((candidate->ep_type == EP_ATTR_TT_ISO) ?
                              0U : candidate->interval_uf);
    selected_latest_start = selected->next_due_epoch +
                            ((selected->ep_type == EP_ATTR_TT_ISO) ?
                             0U : selected->interval_uf);
    if (candidate_latest_start != selected_latest_start)
    {
        return ((int32_t)(candidate_latest_start - selected_latest_start) < 0) ?
               1 : 0;
    }
    if (candidate->next_due_epoch != selected->next_due_epoch)
    {
        return ((int32_t)(candidate->next_due_epoch -
                          selected->next_due_epoch) < 0) ? 1 : 0;
    }
    if (candidate->registration_sequence != selected->registration_sequence)
    {
        return (candidate->registration_sequence < selected->registration_sequence) ?
               1 : 0;
    }
    return (candidate_index < selected_index) ? 1 : 0;
}

static void dwc2_periodic_clear_state_locked(DWC2_PIPE_T *pipe)
{
    if (pipe != USBNULL)
    {
        pipe->periodic_next = USBNULL;
        pipe->periodic_ops = USBNULL;
        dwc2_periodic_reservation_release_locked(pipe);
        pipe->deadline_active = 0U;
        pipe->next_due_epoch = 0U;
        pipe->next_due_uf = 0U;
        pipe->periodic_unregister_pending = 0U;
    }
}

/**
 * @brief Compute a Split pipe's worst downstream FS/LS packet cost.
 * @param[in] psPipe Pipe whose route, raw MPS and TT metadata must be valid.
 * @param[out] pu32Cost Packet and TT think time in 60 MHz PHY clocks on success.
 * @return 1 if the cost is valid, otherwise 0.
 * @details Supports FS Interrupt IN and LS Interrupt IN/OUT behind an HS root.
 *          Validate the TT key before grouping reservations; raw think time 0..3 means 8..32 FS
 *          bit times. Bound MPS before wire-cost arithmetic and never use a
 *          smaller request length, class identity or request contents.
 */
static int dwc2_periodic_split_fs_cost(const DWC2_PIPE_T *psPipe,
                                      uint32_t *pu32Cost)
{
    uint32_t u32Key;
    uint32_t u32WireCost;
    uint32_t u32ThinkCost;

    if ((psPipe == USBNULL) || (pu32Cost == USBNULL) ||
        (psPipe->ep == USBNULL) ||
        (psPipe->route.route != DWC2_ROUTE_FSLS_SPLIT) ||
        (g_dwc2_hcd.port_speed != (uint8_t)SPEED_HIGH) ||
            ((psPipe->route.device_speed != (uint8_t)SPEED_FULL) &&
             (psPipe->route.device_speed != (uint8_t)SPEED_LOW)) ||
        (psPipe->ep_type != EP_ATTR_TT_INT) ||
              ((psPipe->direction != REQ_TYPE_IN) &&
               ((psPipe->route.device_speed != (uint8_t)SPEED_LOW) ||
                (psPipe->direction != REQ_TYPE_OUT))) ||
        (psPipe->max_packet == 0U) ||
        (psPipe->max_packet > DWC2_PERIODIC_FS_MAX_PACKET) ||
              ((psPipe->route.device_speed == (uint8_t)SPEED_LOW) &&
               ((psPipe->max_packet > DWC2_PERIODIC_LS_MAX_PACKET) ||
                (psPipe->ep->bInterval < 10U))) ||
        (psPipe->ep->wMaxPacketSize != psPipe->max_packet) ||
        (psPipe->route_generation != g_dwc2_hcd.topology_generation) ||
        (psPipe->tt.topology_generation != g_dwc2_hcd.topology_generation) ||
        (psPipe->tt.metadata_valid == 0U) ||
        (psPipe->tt.think_time_raw > DWC2_PERIODIC_TT_THINK_RAW_MAX) ||
        (psPipe->tt.multi_tt > 1U) ||
        (psPipe->tt.hub_address == 0U) ||
        (psPipe->tt.hub_address > DWC2_PERIODIC_TT_ADDRESS_MAX) ||
        (psPipe->tt.port_address == 0U) ||
        (psPipe->tt.port_address > DWC2_PERIODIC_TT_ADDRESS_MAX) ||
        (psPipe->route.tt_hub_address != psPipe->tt.hub_address) ||
        (psPipe->route.tt_port_address != psPipe->tt.port_address))
    {
        return 0;
    }
    u32Key = (uint32_t)psPipe->tt.hub_address << DWC2_PERIODIC_TT_KEY_HUB_SHIFT;
    if (psPipe->tt.multi_tt != 0U)
    {
        u32Key |= psPipe->tt.port_address;
    }
    if (psPipe->tt.reservation_key != u32Key)
    {
        return 0;
    }
    u32WireCost = (psPipe->route.device_speed == (uint8_t)SPEED_LOW) ?
                 DWC2_PERIODIC_LS_WIRE_CLOCKS(psPipe->max_packet) :
                 DWC2_PERIODIC_FS_WIRE_CLOCKS(psPipe->max_packet);
    u32ThinkCost = ((uint32_t)psPipe->tt.think_time_raw + 1U) *
                   DWC2_PERIODIC_TT_THINK_STEP_CLOCKS;
    if (u32ThinkCost > (UINT32_MAX - u32WireCost))
    {
        return 0;
    }
    *pu32Cost = u32WireCost + u32ThinkCost;
    return 1;
}

/**
 * @brief Check the independent one-frame downstream budget for a Split TT.
 * @param[in] psPipe Candidate or already-reserved pipe to count exactly once.
 * @return 1 if all same-TT reservations fit the FS frame budget, otherwise 0.
 * @details Caller holds the critical section. Scan the bounded pipe pool, not
 *          just registered pipes, and recompute costs without persistent RAM.
 *          Charge every same-TT reservation in each frame without interval
 *          discounts; distinct valid TT keys have independent FS budgets.
 *          This conservative envelope is not a fine-grained TT deadline proof.
 */
static int dwc2_periodic_split_fs_budget_available_locked(
    const DWC2_PIPE_T *psPipe)
{
    const DWC2_PIPE_T *psReserved;
    uint32_t u32Index;
    uint32_t u32TotalCost;
    uint32_t u32Cost;

    if ((dwc2_periodic_split_fs_cost(psPipe, &u32TotalCost) == 0) ||
        (u32TotalCost > DWC2_PERIODIC_SPLIT_FS_FRAME_BUDGET))
    {
        return 0;
    }
    for (u32Index = 0U; u32Index < DWC2_MAX_PIPES; u32Index++)
    {
        psReserved = &g_dwc2_hcd.pipe_pool[u32Index];
        if ((psReserved == psPipe) || (psReserved->periodic_reserved == 0U) ||
            (psReserved->route.route != DWC2_ROUTE_FSLS_SPLIT))
        {
            continue;
        }
        /* An invalid TT key cannot safely identify an independent budget. */
        if (dwc2_periodic_split_fs_cost(psReserved, &u32Cost) == 0)
        {
            return 0;
        }
        if (psReserved->tt.reservation_key != psPipe->tt.reservation_key)
        {
            continue;
        }
        /* Subtract before adding to prevent budget and integer overflow. */
        if (u32Cost > (DWC2_PERIODIC_SPLIT_FS_FRAME_BUDGET - u32TotalCost))
        {
            return 0;
        }
        u32TotalCost += u32Cost;
    }
    return 1;
}

static int dwc2_periodic_reservation_valid_locked(
    const DWC2_PIPE_T *pipe)
{
    DWC2_PERIODIC_T *sched = &g_dwc2_hcd.periodic;
    uint32_t slot;
    uint32_t count;

    if ((pipe == USBNULL) || (pipe->periodic_reserved == 0U) ||
        (pipe->periodic_root_cost == 0U) ||
        (pipe->periodic_profile_generation != sched->profile_generation) ||
        (sched->profile_valid == 0U) || (sched->timebase_valid == 0U) ||
        (pipe->periodic_phase >= DWC2_PERIODIC_UF_PER_FRAME) ||
        (pipe->interval_uf == 0U))
    {
        return 0;
    }
    if (pipe->route.route == DWC2_ROUTE_FSLS_SPLIT)
    {
        /* Recheck downstream load even when reusing an existing reservation. */
        if (dwc2_periodic_split_fs_budget_available_locked(pipe) == 0)
        {
            return 0;
        }
        for (slot = 0U; slot < DWC2_PERIODIC_UF_PER_FRAME; slot++)
        {
            if ((sched->root_slot_used[slot] < pipe->periodic_root_cost) ||
                (sched->root_slot_used[slot] > sched->root_slot_budget))
            {
                return 0;
            }
        }
    }
    else
    {
        slot = pipe->periodic_phase;
        for (count = 0U; count < DWC2_PERIODIC_UF_PER_FRAME; count++)
        {
            if ((sched->root_slot_used[slot] < pipe->periodic_root_cost) ||
                (sched->root_slot_used[slot] > sched->root_slot_budget))
            {
                return 0;
            }
            slot = (slot +
                    (pipe->interval_uf % DWC2_PERIODIC_UF_PER_FRAME)) %
                   DWC2_PERIODIC_UF_PER_FRAME;
            if (slot == pipe->periodic_phase)
            {
                break;
            }
        }
    }
    return 1;
}

static void dwc2_periodic_reservation_release_locked(DWC2_PIPE_T *pipe)
{
    DWC2_PERIODIC_T *sched = &g_dwc2_hcd.periodic;
    uint32_t slot;
    uint32_t count;

    if ((pipe == USBNULL) || (pipe->periodic_reserved == 0U))
    {
        return;
    }
    if ((pipe->periodic_phase < DWC2_PERIODIC_UF_PER_FRAME) &&
        (pipe->interval_uf != 0U))
    {
        if (pipe->route.route == DWC2_ROUTE_FSLS_SPLIT)
        {
            for (slot = 0U; slot < DWC2_PERIODIC_UF_PER_FRAME; slot++)
            {
                if (sched->root_slot_used[slot] >= pipe->periodic_root_cost)
                {
                    sched->root_slot_used[slot] -= pipe->periodic_root_cost;
                }
            }
        }
        else
        {
            slot = pipe->periodic_phase;
            for (count = 0U; count < DWC2_PERIODIC_UF_PER_FRAME; count++)
            {
                if (sched->root_slot_used[slot] >= pipe->periodic_root_cost)
                {
                    sched->root_slot_used[slot] -= pipe->periodic_root_cost;
                }
                slot = (slot +
                        (pipe->interval_uf % DWC2_PERIODIC_UF_PER_FRAME)) %
                       DWC2_PERIODIC_UF_PER_FRAME;
                if (slot == pipe->periodic_phase)
                {
                    break;
                }
            }
        }
    }
    pipe->bytes_per_interval = 0U;
    pipe->periodic_reserved = 0U;
    pipe->periodic_phase = 0U;
    pipe->periodic_service_cost = 0U;
    pipe->periodic_root_cost = 0U;
    pipe->periodic_profile_generation = 0U;
}

static const DWC2_PERIODIC_ADMISSION_PROFILE_T *
dwc2_periodic_profile_find(const DWC2_PIPE_T *pipe, uint16_t bytes,
                           uint32_t hfir)
{
    uint32_t index;
    const DWC2_PERIODIC_ADMISSION_PROFILE_T *profile;

    if ((DWC2_PERIODIC_PROFILE_ENABLED == 0U) || (pipe == USBNULL))
    {
        return USBNULL;
    }
    /* A Split profile must not hide reserved MPS bits or admit a zero MPS. */
    if ((pipe->route.route == DWC2_ROUTE_FSLS_SPLIT) &&
        ((pipe->ep == USBNULL) || (pipe->max_packet == 0U) ||
         (pipe->ep->wMaxPacketSize != pipe->max_packet)))
    {
        return USBNULL;
    }
    /* Reject raw high-bandwidth/reserved MPS bits and unsupported FS periods. */
    if ((pipe->ep_type == EP_ATTR_TT_ISO) &&
        ((pipe->ep == USBNULL) || (pipe->ep->bInterval != 1U) ||
         (pipe->interval_uf != DWC2_PERIODIC_UF_PER_FRAME) ||
         (pipe->max_packet == 0U) ||
         (pipe->ep->wMaxPacketSize != pipe->max_packet) ||
         (pipe->ep->wMaxPacketSize > DWC2_ISO_FS_MAX_PACKET)))
    {
        return USBNULL;
    }
    for (index = 0U;
         index < (sizeof(g_dwc2_periodic_profiles) /
                  sizeof(g_dwc2_periodic_profiles[0]));
         index++)
    {
        profile = &g_dwc2_periodic_profiles[index];
        if ((profile->route == pipe->route.route) &&
            (profile->root_speed == g_dwc2_hcd.port_speed) &&
            (profile->device_speed == pipe->route.device_speed) &&
            (profile->ep_type == pipe->ep_type) &&
            (profile->direction == pipe->direction) &&
            (profile->max_packet >= pipe->max_packet) &&
            (profile->packet_bytes >= bytes) &&
            (profile->hfir == hfir) &&
            (profile->root_slot_budget != 0U) &&
            (profile->reserved_phy_clocks != 0U) &&
            (profile->program_phy_clocks != 0U) &&
            (profile->guard_phy_clocks != 0U))
        {
            return profile;
        }
    }
    return USBNULL;
}

static int dwc2_periodic_profile_apply_locked(
    DWC2_PERIODIC_T *sched, const DWC2_PIPE_T *pipe, uint16_t bytes,
    const DWC2_PERIODIC_ADMISSION_PROFILE_T **profile)
{
    const DWC2_PERIODIC_ADMISSION_PROFILE_T *selected;
    uint32_t hfir;

    if ((sched == USBNULL) || (pipe == USBNULL) || (profile == USBNULL) ||
        (_dwc0 == USBNULL) || (g_dwc2_hcd.hfir_configured == 0U) ||
        (pipe->route_generation != g_dwc2_hcd.topology_generation) ||
        (pipe->route.route == DWC2_ROUTE_INVALID))
    {
        return 0;
    }
    hfir = _dwc0->HFIR;
    selected = dwc2_periodic_profile_find(pipe, bytes, hfir);
    if (selected == USBNULL)
    {
        return 0;
    }
    sched->hfir = hfir;
    sched->root_slot_budget = selected->root_slot_budget;
    sched->timebase_valid = 1U;
    sched->profile_valid = 1U;
    *profile = selected;
    return 1;
}

static int dwc2_periodic_current_slot_ready_locked(
    const DWC2_PIPE_T *pipe)
{
    const DWC2_PERIODIC_ADMISSION_PROFILE_T *profile;
    uint32_t required;
    uint32_t frrem;

    if ((_dwc0 == USBNULL) || (pipe == USBNULL) ||
        (g_dwc2_hcd.periodic.profile_valid == 0U) ||
        (g_dwc2_hcd.periodic.timebase_valid == 0U))
    {
        return 0;
    }
    profile = dwc2_periodic_profile_find(pipe, pipe->bytes_per_interval,
                                         _dwc0->HFIR);
    if ((profile == USBNULL) ||
        (profile->root_slot_budget != g_dwc2_hcd.periodic.root_slot_budget))
    {
        return 0;
    }
    if (profile->program_phy_clocks >
        (UINT32_MAX - profile->reserved_phy_clocks))
    {
        return 0;
    }
    required = profile->program_phy_clocks + profile->reserved_phy_clocks;
    if (profile->guard_phy_clocks > (UINT32_MAX - required))
    {
        return 0;
    }
    required += profile->guard_phy_clocks;
    frrem = (_dwc0->HFNUM & HSUSBH_HFNUM_FrRem_Msk) >>
            HSUSBH_HFNUM_FrRem_Pos;
    return (frrem >= required) ? 1 : 0;
}

/**
 * @brief Validate the current root-direct FS ISO IN route and reservation.
 * @param[in] pipe Pipe whose configuration and ownership are checked.
 * @return Nonzero only while the supported ISO profile and root are current.
 * @details Caller holds the global critical section. This check does not alter
 *          time, deadlines or ownership and deliberately does not test FRREM,
 *          so late packets remain eligible for the policy's missed callback.
 */
static int dwc2_periodic_iso_ready_locked(const DWC2_PIPE_T *pipe)
{
    DWC2_PERIODIC_T *sched = &g_dwc2_hcd.periodic;
    const DWC2_PERIODIC_ADMISSION_PROFILE_T *profile;
    uint32_t hprt;

    if ((_dwc0 == USBNULL) || (pipe == USBNULL) || (pipe->in_use == 0U) ||
        (pipe->ep_type != EP_ATTR_TT_ISO) || (pipe->direction != REQ_TYPE_IN) ||
        (pipe->route.route != DWC2_ROUTE_ROOT_DIRECT) ||
        (pipe->route.device_speed != (uint8_t)SPEED_FULL) ||
        (pipe->route_generation != g_dwc2_hcd.topology_generation) ||
        (pipe->periodic_registered == 0U) || (pipe->periodic_ops == USBNULL) ||
        (pipe->periodic_unregister_pending != 0U) ||
        (pipe->periodic_phase != 0U) ||
        (dwc2_periodic_reservation_valid_locked(pipe) == 0) ||
        (g_dwc2_hcd.dma_enabled == 0U) ||
        (g_dwc2_hcd.port_connected == 0U) ||
        (g_dwc2_hcd.port_physical_connected == 0U) ||
        (g_dwc2_hcd.port_disconnect_pending != 0U) ||
        (g_dwc2_hcd.port_faulted != 0U) ||
        (g_dwc2_hcd.transfer_faulted != 0U) ||
        (g_dwc2_hcd.reset_in_progress != 0U) ||
        (g_dwc2_hcd.rh_state != DWC2_RH_ACTIVE) ||
        (g_dwc2_hcd.suspended != 0U) || (sched->suspended != 0U) ||
        (g_dwc2_hcd.port_speed != (uint8_t)SPEED_FULL) ||
        (g_dwc2_hcd.hfir_configured == 0U) || (sched->hfir != _dwc0->HFIR))
    {
        return 0;
    }
    profile = dwc2_periodic_profile_find(pipe, pipe->bytes_per_interval,
                                         _dwc0->HFIR);
    if ((profile == USBNULL) ||
        (profile->root_slot_budget != sched->root_slot_budget) ||
        (profile->reserved_phy_clocks != pipe->periodic_root_cost))
    {
        return 0;
    }
    hprt = _dwc0->HPRT;
    return (((hprt & (HSUSBH_HPRT_PrtConnSts_Msk | HSUSBH_HPRT_PrtEna_Msk)) ==
             (HSUSBH_HPRT_PrtConnSts_Msk | HSUSBH_HPRT_PrtEna_Msk)) &&
            ((hprt & (HSUSBH_HPRT_PrtSusp_Msk | HSUSBH_HPRT_PrtRst_Msk)) == 0U) &&
            (((hprt & HSUSBH_HPRT_PrtSpd_Msk) >> HSUSBH_HPRT_PrtSpd_Pos) ==
             DWC2_PERIODIC_HPRT_FULL_SPEED)) ? 1 : 0;
}

static void dwc2_periodic_rebase_locked(DWC2_PERIODIC_T *sched)
{
    DWC2_PIPE_T *pipe;
    uint32_t count;

    if (sched == USBNULL)
    {
        return;
    }
    /* The hook may unregister ISO: call before changing time or walking pipes.
     * It never reads now_epoch, so an epoch refresh cannot recursively rebase. */
    dwc2_iso_timebase_invalidated();
    sched->now_uf = dwc2_periodic_now_uf();
    sched->last_now_uf = sched->now_uf;
    sched->now_epoch = (g_dwc2_hcd.port_speed == (uint8_t)SPEED_HIGH) ?
                       sched->now_uf :
                       ((uint32_t)sched->now_uf * DWC2_PERIODIC_UF_PER_FRAME);
    sched->hfir = (_dwc0 == USBNULL) ? 0U : _dwc0->HFIR;
    sched->timebase_valid = (g_dwc2_hcd.hfir_configured != 0U) ? 1U : 0U;
    sched->profile_valid = 0U;
    sched->root_slot_budget = 0U;
    (void)memset(sched->root_slot_used, 0, sizeof(sched->root_slot_used));
    sched->profile_generation++;
    if (sched->profile_generation == 0U)
    {
        sched->profile_generation = 1U;
    }
    pipe = sched->pipe_list;
    for (count = 0U; (count < DWC2_MAX_PIPES) && (pipe != USBNULL);
         count++)
    {
        if ((pipe->periodic_registered != 0U) && (pipe->interval_uf != 0U) &&
            (pipe->ep_type != EP_ATTR_TT_ISO))
        {
            dwc2_periodic_set_deadline(pipe,
                                       sched->now_epoch + pipe->interval_uf);
        }
        pipe = pipe->periodic_next;
    }
}

static int dwc2_periodic_dispatch_valid(
    const DWC2_PERIODIC_DISPATCH_T *dispatch)
{
    uint32_t primask;
    int valid;

    if ((dispatch == USBNULL) || (dispatch->pipe == USBNULL) ||
        (dispatch->ops == USBNULL))
    {
        return 0;
    }
    primask = dwc2_enter_critical();
    valid = ((dispatch->pipe->periodic_registered != 0U) &&
             (dispatch->pipe->periodic_generation == dispatch->generation) &&
             (dispatch->pipe->route_generation ==
              dispatch->topology_generation) &&
             (dispatch->topology_generation ==
              g_dwc2_hcd.topology_generation) &&
             (dwc2_periodic_reservation_valid_locked(dispatch->pipe) != 0) &&
             (dispatch->pipe->route.route != DWC2_ROUTE_INVALID) &&
             (dispatch->pipe->periodic_ops == dispatch->ops)) ? 1 : 0;
    dwc2_exit_critical(primask);
    return valid;
}

static void dwc2_periodic_dispatch_release(
    const DWC2_PERIODIC_DISPATCH_T *dispatch)
{
    DWC2_PIPE_T *pipe;
    uint32_t primask;
    uint8_t pipe_put = 0U;

    if ((dispatch == USBNULL) || (dispatch->pipe == USBNULL))
    {
        return;
    }
    pipe = dispatch->pipe;
    primask = dwc2_enter_critical();
    if (pipe->periodic_dispatch_refs != 0U)
    {
        pipe->periodic_dispatch_refs--;
    }
    if (pipe->periodic_dispatch_refs == 0U)
    {
        if (pipe->periodic_unregister_pending != 0U)
        {
            dwc2_periodic_clear_state_locked(pipe);
        }
        if (pipe->periodic_pipe_put_pending != 0U)
        {
            pipe->periodic_pipe_put_pending = 0U;
            pipe_put = 1U;
        }
    }
    dwc2_exit_critical(primask);
    if (pipe_put != 0U)
    {
        dwc2_pipe_put(pipe);
    }
}

static int dwc2_periodic_due(const DWC2_PIPE_T *pipe, uint32_t now_epoch)
{
    if ((pipe == USBNULL) || (pipe->deadline_active == 0U))
    {
        return 0;
    }
    return ((now_epoch - pipe->next_due_epoch) <
            DWC2_PERIODIC_EPOCH_HORIZON) ? 1 : 0;
}

static int dwc2_periodic_deadline_missed(const DWC2_PIPE_T *pipe,
                                         uint32_t now_epoch)
{
    if ((pipe == USBNULL) || (pipe->interval_uf == 0U) ||
        (dwc2_periodic_due(pipe, now_epoch) == 0))
    {
        return 0;
    }
    return ((now_epoch - pipe->next_due_epoch) >= pipe->interval_uf) ?
           1 : 0;
}
