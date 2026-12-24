/**************************************************************************//**
 * @file     dwc2_internal.h
 * @brief    Private DWC2 HCD data types and cross-module declarations.
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

#ifndef DWC2_INTERNAL_H
#define DWC2_INTERNAL_H

#include <stdint.h>
#include <stddef.h>
#include "NuMicro.h"
#include "dwc2_hcd.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct dwc2_hcd DWC2_HCD_T;
typedef struct dwc2_pipe DWC2_PIPE_T;
typedef struct dwc2_channel DWC2_CHANNEL_T;
#define DWC2_ISO_FS_MAX_PACKET (256U)
#define DWC2_ISO_UF_PER_FRAME   (8U)
#define DWC2_ISO_UTR_SLOTS      (8U)
#ifndef DWC2_ISO_DIAG_ENABLE
#define DWC2_ISO_DIAG_ENABLE    (1U)
#endif
#define DWC2_ISO_DIAG_CAPACITY  (32U)
#define DWC2_ISO_DIAG_START     (1U)
#define DWC2_ISO_DIAG_RETIRE    (2U)
typedef struct dwc2_periodic DWC2_PERIODIC_T;

/** @brief Scalar-only snapshots; no retained device, endpoint or DMA pointers. */
typedef struct
{
    uint32_t u32Event;
    uint32_t u32Channel;
    uint32_t u32Generation;
    uint32_t u32Tick;
    uint32_t u32Hfnum;
    uint32_t u32HfnumAfter;
    uint32_t u32Sof;
    uint32_t u32Epoch;
    uint32_t u32Due;
    uint32_t u32Hcchar;
    uint32_t u32HccharWritten;
    uint32_t u32Hctsiz;
    uint32_t u32HctsizWritten;
    uint32_t u32Hcsplt;
    uint32_t u32Hcint;
    uint32_t u32Actual;
    int32_t i32Status;
} DWC2_ISO_DIAG_ENTRY_T;

/** @brief Whole-session observed starts/retirements plus initial timing setup. */
typedef struct
{
    uint32_t u32Enabled;
    uint32_t u32Kept;
    uint32_t u32Dropped;
    uint32_t u32Starts;
    uint32_t u32Retired;
    uint32_t u32Zlp;
    uint32_t u32Data;
    uint32_t u32Errors;
    uint32_t u32Hcfg;
    uint32_t u32Hfir;
    uint32_t u32Hprt;
} DWC2_ISO_DIAG_SUMMARY_T;

typedef enum
{
    DWC2_CH_IDLE = 0,
    DWC2_CH_STARTING,
    DWC2_CH_ACTIVE,
    DWC2_CH_HALTING,
    DWC2_CH_WAIT_SPLIT,
    DWC2_CH_COMPLETE
} DWC2_CH_STATE_E;

typedef enum
{
    DWC2_CTRL_SETUP = 0,
    DWC2_CTRL_DATA,
    DWC2_CTRL_STATUS,
    DWC2_CTRL_DONE
} DWC2_CTRL_STATE_E;

typedef enum
{
    DWC2_SPLIT_NONE = 0,
    DWC2_SPLIT_START,
    DWC2_SPLIT_WAIT_COMPLETE,
    DWC2_SPLIT_COMPLETE
} DWC2_SPLIT_STATE_E;

typedef enum
{
    DWC2_SPLIT_NOT_HANDLED = 0,
    DWC2_SPLIT_WAIT_NEXT,
    DWC2_SPLIT_TRANSACTION_DONE,
    DWC2_SPLIT_TRANSACTION_ERROR
} DWC2_SPLIT_RESULT_E;

typedef enum
{
    DWC2_ROUTE_INVALID = 0,
    DWC2_ROUTE_ROOT_DIRECT,
    DWC2_ROUTE_HS_CHILD_DIRECT,
    DWC2_ROUTE_FSLS_DIRECT,
    DWC2_ROUTE_FSLS_SPLIT
} DWC2_ROUTE_E;

typedef enum
{
    DWC2_RH_DISCONNECTED = 0,
    DWC2_RH_DEBOUNCE,
    DWC2_RH_RESETTING,
    DWC2_RH_ENUMERATING,
    DWC2_RH_ACTIVE,
    DWC2_RH_RECOVERING,
    DWC2_RH_RETRY_WAIT,
    DWC2_RH_FAULTED
} DWC2_RH_STATE_E;

typedef enum
{
    DWC2_HALT_CANCEL = 0,
    DWC2_HALT_ERROR,
        DWC2_HALT_SHUTDOWN,
        DWC2_HALT_DISCONNECT,
        DWC2_HALT_TIMEOUT
} DWC2_HALT_REASON_E;

typedef struct
{
    uint16_t rx_words;
    uint16_t nonperiodic_tx_words;
    uint16_t periodic_tx_words;
} DWC2_FIFO_CFG_T;

typedef struct
{
    uint8_t hub_address;
    uint8_t port_address;
    uint8_t multi_tt;
    uint8_t interface_protocol;
    uint8_t think_time_raw;
    uint8_t metadata_valid;
    uint8_t downstream_cost_valid;
    uint16_t hub_characteristics;
    uint16_t reservation_key;
    uint32_t hub_metadata_generation;
    uint32_t topology_generation;
} DWC2_TT_INFO_T;

typedef struct
{
    DWC2_ROUTE_E route;
    uint8_t device_speed;
    uint8_t depth;
    uint8_t tt_hub_address;
    uint8_t tt_port_address;
    uint8_t port_path[MAX_HUB_DEVICE];
} DWC2_ROUTE_SNAPSHOT_T;

typedef struct
{
    uint8_t *buffer;
    uint32_t length;
    uint32_t dma_length;
    uintptr_t dma_address;
    uint32_t hcchar;
    uint32_t hcsplt;
    uint32_t hctsiz;
    uint8_t pid;
    uint8_t direction;
    uint8_t do_ping;
    uint32_t iso_arm_epoch;
} DWC2_XFER_DESC_T;

typedef struct
{
    int  (*service)(DWC2_PIPE_T *pipe, uint16_t now_uf);
    void (*missed)(DWC2_PIPE_T *pipe, uint16_t now_uf);
    void (*cancel)(DWC2_PIPE_T *pipe);
} DWC2_PERIODIC_OPS_T;

struct dwc2_pipe
{
    UDEV_T *udev;
    EP_INFO_T *ep;
    DWC2_CHANNEL_T *channel;
    UTR_T *queue_head;
    UTR_T *queue_tail;
    UTR_T *active_utr;
    const DWC2_PERIODIC_OPS_T *periodic_ops;
    DWC2_PIPE_T *periodic_next;

    uint16_t max_packet;
    uint16_t bytes_per_interval;
    uint32_t interval_uf;
    uint16_t next_due_uf;
    uint32_t next_due_epoch;
    uint32_t missed_count;
    uint32_t error_count;

    uint8_t ep_type;
    uint8_t ep_num;
    uint8_t direction;
    uint8_t data_toggle;
    uint8_t iso_packet_idx;
    uint8_t split_state;
    uint8_t in_use;
    uint8_t ctrl_state;
    uint8_t ctrl_data_pid;
    uint8_t ctrl_reserved;
    uint32_t ctrl_offset;
    uint32_t submitted_length;
    uint16_t submitted_packets;
    uint8_t retry_pending;
    uint8_t retry_wait_sof;
        uint32_t retry_due_sof;
    uint8_t ping_pending;
    uint8_t deadline_active;
    uint8_t timeout_pending;
    uint8_t periodic_registered;
    uint8_t periodic_reserved;
    uint8_t periodic_phase;
    uint8_t periodic_service_cost;
    uint8_t periodic_dispatch_refs;
    uint8_t periodic_unregister_pending;
    uint8_t periodic_pipe_put_pending;
    uint32_t periodic_root_cost;
    uint32_t periodic_profile_generation;
    uint32_t periodic_generation;
    uint32_t registration_sequence;
    uint32_t route_generation;
    uint32_t sof_lease_generation;
    uint32_t split_admission_reject_count;
    uint8_t sof_lease_reasons;
    uint8_t split_admission_disabled;
    uint32_t deadline_start;
    uint32_t nak_count;
    uint32_t nyet_count;
    uint8_t intr_xacterr_count;
    DWC2_TT_INFO_T tt;
    DWC2_ROUTE_SNAPSHOT_T route;
    DWC2_XFER_DESC_T split_stage_desc;
    DWC2_XFER_DESC_T split_desc;
    uint32_t split_total_length;
    uint32_t split_offset;
    uint32_t split_segment_length;
    uint32_t split_action_generation;
    uint16_t split_due_uf;
    uint8_t split_abort_pending;
    uint8_t split_bulk_segment_accounted;
};

struct dwc2_channel
{
    DWC2_PIPE_T *pipe;
    UTR_T *utr;
    uint8_t *buffer;
    uint32_t requested;
    uint32_t transferred;
    uint16_t submitted_packets;
    uint32_t irq_status;
    uint32_t completion_hcint;
    uint32_t completion_remaining_xfer;
    uint16_t completion_remaining_packets;
    uint32_t completion_actual;
    uint8_t completion_valid;
    uint8_t completion_accounted;
    uint8_t channel_num;
    uint8_t pid;
    uint8_t direction;
    uint8_t state;
    uint8_t halt_reason;
    uint8_t terminal_claimed;
    uint8_t halt_drained;
    uint32_t owner_generation;
    uint32_t halt_generation;
    uint32_t terminal_generation;
    uint32_t terminal_cache_generation;
    uint8_t terminal_cache_invalidated;
    uint32_t halt_hcint;
    uint32_t halt_start_tick;
    uint32_t stale_irq_count;
};

struct dwc2_periodic
{
    DWC2_PIPE_T *pipe_list;
    uint32_t now_epoch;
    uint16_t now_uf;
    uint16_t last_now_uf;
    uint32_t root_slot_used[8];
    uint32_t root_slot_budget;
    uint32_t hfir;
    uint32_t profile_generation;
    uint32_t next_registration_sequence;
    uint32_t missed_sof_count;
    uint8_t suspended;
    uint8_t timebase_valid;
    uint8_t profile_valid;
};


struct dwc2_hcd
{
    DWC2_CHANNEL_T channel[DWC2_MAX_CHANNELS];
    DWC2_PIPE_T pipe_pool[DWC2_MAX_PIPES];
    DWC2_PERIODIC_T periodic;

    uint32_t irq_pending;
    uint32_t sof_epoch;
    uint32_t topology_generation;
    uint16_t current_uframe;
    uint8_t dma_enabled;
    uint8_t port_connected;
    uint8_t port_physical_connected;
    uint8_t port_enumeration_active;
    uint8_t port_enumeration_retry_pending;
    uint8_t port_retry_without_reset;
    uint8_t port_faulted;
    uint8_t port_speed;
    uint8_t hfir_configured;
    volatile uint8_t suspended; /* PM admission gate, shared with IRQ service. */
    DWC2_RH_STATE_E rh_state;
    uint8_t reset_in_progress;
    uint8_t port_debounce_active;
    uint8_t port_debounce_state;
    uint32_t port_debounce_start;
    uint32_t port_retry_start;
    volatile uint32_t port_events;
    volatile uint32_t port_connect_hprt_snapshot;
    volatile uint32_t port_enable_hprt_snapshot;
    volatile uint32_t port_disconnect_hprt_snapshot;
    volatile uint8_t port_disconnect_pending;
    volatile uint8_t transfer_faulted;
    volatile UTR_T *faulted_utr;
    volatile UTR_T *completion_head_utr;
    volatile UTR_T *completion_tail_utr;
    volatile uint32_t completion_count;
    UTR_T *iso_reap_head;
    volatile uint8_t sof_kick_pending; /* Foreground non-periodic kick after IRQ failure. */
    uint8_t sof_lease_count;
    uint8_t sof_epoch_valid;
    uint16_t sof_last_uf;
    uint32_t sof_lease_generation;
    uint32_t sof_lease_anomalies;
    uint32_t channel_owner_generation;
    UTR_T *callback_scope_utr;
    uint32_t callback_scope_generation;
    uint8_t callback_scope_active;
    uint8_t callback_scope_resubmitted;
    uint8_t callback_scope_iso;
    uint8_t callback_scope_completed;
    uint8_t callback_scope_cancelled;
    uint8_t nonperiodic_next_pipe;
};

extern DWC2_HCD_T g_dwc2_hcd;

uint32_t dwc2_enter_critical(void);
void dwc2_exit_critical(uint32_t primask);
int dwc2_dma_buffer_validate(const uint8_t *buffer, uint32_t length,
                             uintptr_t dma_address, uint8_t direction);


DWC2_CHANNEL_T *dwc2_channel_alloc(DWC2_PIPE_T *pipe, UTR_T *utr);
int dwc2_channel_start(DWC2_CHANNEL_T *ch, const DWC2_XFER_DESC_T *desc);
int dwc2_channel_halt(DWC2_CHANNEL_T *ch, DWC2_HALT_REASON_E reason);
int dwc2_channel_halt_async(DWC2_CHANNEL_T *ch, DWC2_HALT_REASON_E reason);
int dwc2_channel_request_halt(DWC2_CHANNEL_T *ch, DWC2_HALT_REASON_E reason);
void dwc2_channel_release(DWC2_CHANNEL_T *ch);
int dwc2_channel_release_owned(DWC2_CHANNEL_T *ch,
                               uint32_t owner_generation);
int dwc2_transfer_faulted(void);
int dwc2_recover_transfer_fault(void);


void dwc2_complete_utr(UTR_T *utr, int status, uint32_t xfer_len);
void dwc2_complete_utr_ex(UTR_T *utr, int status, uint32_t xfer_len,
                          uint8_t queue_callback);
void dwc2_complete_iso_packet(UTR_T *utr, uint8_t index,
                              int status, uint16_t length);
int dwc2_completion_cancel_iso(UTR_T *utr, EP_INFO_T *ep, int status);
void dwc2_completion_retire_iso(UTR_T *utr);
int dwc2_callback_resubmit_allowed(const UTR_T *utr);
int dwc2_completion_cancel_interrupt(UTR_T *utr, EP_INFO_T *ep);
void dwc2_nonperiodic_kick(void);
void dwc2_timeout_service(void);
void dwc2_xfer_on_channel_halt(DWC2_CHANNEL_T *ch);
void dwc2_bulk_retry_defer(DWC2_PIPE_T *pipe);
void dwc2_bulk_retry_sof_update(void);
void dwc2_periodic_sof_update(void);
void dwc2_sof_lease_reset(void);

DWC2_PIPE_T *dwc2_pipe_get(UDEV_T *udev, EP_INFO_T *ep);
void dwc2_pipe_put(DWC2_PIPE_T *pipe);
int dwc2_pipe_refresh_route(DWC2_PIPE_T *pipe);
int dwc2_pipe_admit_direct(DWC2_PIPE_T *pipe);
int dwc2_pipe_route_idle_locked(const DWC2_PIPE_T *psPipe);
int dwc2_topology_context_ready(void);
int dwc2_topology_device_scope(const USBH_TOPOLOGY_EVENT_T *psEvent,
                              const UDEV_T *psDevice);
int dwc2_topology_pipe_scope(const USBH_TOPOLOGY_EVENT_T *psEvent,
                            const DWC2_PIPE_T *psPipe);
int dwc2_topology_changed(const USBH_TOPOLOGY_EVENT_T *psEvent);
int dwc2_topology_invalidate(void);
int dwc2_queue_push(DWC2_PIPE_T *pipe, UTR_T *utr);
int dwc2_queue_push_front(DWC2_PIPE_T *pipe, UTR_T *utr);
UTR_T *dwc2_queue_pop(DWC2_PIPE_T *pipe);
int dwc2_queue_remove(DWC2_PIPE_T *pipe, UTR_T *utr,
                      uint8_t queue_callback);
int dwc2_queue_contains(const DWC2_PIPE_T *pipe, const UTR_T *utr);

int dwc2_ctrl_submit(UTR_T *utr);
void dwc2_ctrl_on_channel_irq(DWC2_CHANNEL_T *ch, uint32_t hcint);
int dwc2_bulk_submit(UTR_T *utr);
void dwc2_bulk_on_channel_irq(DWC2_CHANNEL_T *ch, uint32_t hcint);
int dwc2_bulk_retry_start(DWC2_PIPE_T *pipe);
void dwc2_bulk_split_failed(DWC2_PIPE_T *pipe, int status);
int dwc2_xfer_cancel(UTR_T *utr, EP_INFO_T *ep);
void dwc2_cancel_all(int status);
int dwc2_device_owns_ep(const UDEV_T *psDevice, const EP_INFO_T *psEndpoint);
int dwc2_device_owns_utr(const UDEV_T *psDevice, const UTR_T *psUtr);
int dwc2_device_owns_pipe(const UDEV_T *psDevice, const DWC2_PIPE_T *psPipe);
int dwc2_xfer_prepare_device(UDEV_T *psDevice);

void dwc2_sched_init(DWC2_PERIODIC_T *sched);
void dwc2_sched_deinit(DWC2_PERIODIC_T *sched);
void dwc2_sched_suspend(DWC2_PERIODIC_T *sched);
void dwc2_sched_resume(DWC2_PERIODIC_T *sched);
void dwc2_periodic_resume_interrupts(void);
uint16_t dwc2_periodic_now_uf(void);
uint32_t dwc2_periodic_now_epoch(void);
int dwc2_periodic_iso_schedule(DWC2_PIPE_T *pipe, uint32_t service_epoch);
int dwc2_periodic_iso_kick_once(DWC2_PIPE_T *pipe);
int dwc2_periodic_iso_arm_ready_locked(DWC2_PIPE_T *pipe, uint32_t arm_epoch);
uint32_t dwc2_interval_to_uf(SPEED_E speed, uint8_t ep_type,
                             uint8_t bInterval);
int dwc2_periodic_reserve(DWC2_PIPE_T *pipe, uint16_t bytes);
void dwc2_periodic_release(DWC2_PIPE_T *pipe);
int dwc2_periodic_register(DWC2_PIPE_T *pipe,
                           const DWC2_PERIODIC_OPS_T *ops);
void dwc2_periodic_unregister(DWC2_PIPE_T *pipe);
void dwc2_periodic_enqueue(DWC2_PIPE_T *pipe, UTR_T *utr);
void dwc2_periodic_reschedule(DWC2_PIPE_T *pipe);
void dwc2_periodic_on_sof(uint16_t now_uf);
void dwc2_periodic_sof_service(uint16_t now_uf);
void dwc2_periodic_reset_timebase(void);
void dwc2_periodic_sof_dispatch_intr_in_once(uint16_t now_uf);
int dwc2_periodic_kick_once(void);
int dwc2_periodic_foreground_kick_once(void);
void dwc2_periodic_kick(void);

int dwc2_intr_submit(UTR_T *utr);
int dwc2_intr_service_from_sof(DWC2_PIPE_T *pipe, uint16_t now_uf);
void dwc2_intr_on_channel_irq(DWC2_CHANNEL_T *ch, uint32_t hcint,
                              uint8_t split_xacterr_retry);
int dwc2_intr_cancel(UTR_T *utr, EP_INFO_T *ep);
void dwc2_intr_halt_complete(DWC2_CHANNEL_T *ch, int status);
void dwc2_intr_timeout(DWC2_PIPE_T *pipe);
void dwc2_intr_split_failed(DWC2_PIPE_T *pipe, int status);

int dwc2_iso_submit(UTR_T *utr);
void dwc2_iso_on_channel_irq(DWC2_CHANNEL_T *ch, uint32_t hcint);
int dwc2_iso_cancel(UTR_T *utr, EP_INFO_T *ep);
int dwc2_iso_cancel_ex(UTR_T *utr, EP_INFO_T *ep, int status,
                        uint8_t queue_callback);
void dwc2_iso_on_sof(uint32_t now_epoch);
void dwc2_iso_halt_complete(DWC2_CHANNEL_T *ch, int status);
void dwc2_iso_timeout(DWC2_PIPE_T *pipe);
void dwc2_iso_timebase_invalidated(void);
int dwc2_iso_pipe_release(DWC2_PIPE_T *pipe);
int dwc2_iso_reset(void);
int dwc2_iso_disconnect(UDEV_T *udev);
uint32_t dwc2_iso_get_missed_count(const DWC2_PIPE_T *pipe);
uint32_t dwc2_iso_get_error_count(const DWC2_PIPE_T *pipe);
void dwc2_iso_diag_begin(void);
void dwc2_iso_diag_end(DWC2_ISO_DIAG_SUMMARY_T *psSummary);
int dwc2_iso_diag_read(uint32_t u32Index, DWC2_ISO_DIAG_ENTRY_T *psEntry);
void dwc2_iso_diag_start_locked(const DWC2_CHANNEL_T *psChannel,
                               uint32_t u32HccharWritten,
                               uint32_t u32HctsizWritten);

uint32_t dwc2_channel_actual_length(DWC2_CHANNEL_T *ch);
int dwc2_channel_status_to_usbh(uint32_t hcint);

int dwc2_split_required(const DWC2_PIPE_T *pipe);
int dwc2_split_is_idle(void);
int dwc2_split_pipe_is_idle(const DWC2_PIPE_T *psPipe);
int dwc2_split_topology_idle(const USBH_TOPOLOGY_EVENT_T *psEvent);
int dwc2_split_validate_pipe(const DWC2_PIPE_T *psPipe);
int dwc2_split_validate_stage(const DWC2_PIPE_T *psPipe, const DWC2_XFER_DESC_T *psDesc);
void dwc2_split_pipe_init(DWC2_PIPE_T *pipe);
int dwc2_split_prepare(DWC2_PIPE_T *pipe, DWC2_XFER_DESC_T *desc);
DWC2_SPLIT_RESULT_E dwc2_split_on_channel_irq(DWC2_CHANNEL_T *ch,
                                               uint32_t hcint);
int dwc2_split_schedule_complete(DWC2_PIPE_T *pipe);
void dwc2_split_abort(DWC2_PIPE_T *pipe);
void dwc2_split_on_frame_rollover(uint16_t now_uf);
void dwc2_split_service(void);



#if (DWC2_RH_DEBUG != 0U)
#define DWC2_RH_LOG(...)             USB_debug(__VA_ARGS__)
#else
#define DWC2_RH_LOG(...)
#endif

#if (DWC2_XFER_DEBUG != 0U)
#define DWC2_XFER_LOG(...)            USB_debug(__VA_ARGS__)
#else
#define DWC2_XFER_LOG(...)
#endif


#ifdef __cplusplus
}
#endif

#endif /* DWC2_INTERNAL_H */
