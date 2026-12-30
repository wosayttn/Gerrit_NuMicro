/**************************************************************************//**
 * @file     usbh_rndis.h
 * @version  V1.00
 * @brief    USB Host RNDIS MVP public API.
 *
 * @copyright SPDX-License-Identifier: Apache-2.0
 * @copyright Copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
*****************************************************************************/
#ifndef _USBH_RNDIS_H_
#define _USBH_RNDIS_H_

#include "usbh_lib.h"

#ifdef __cplusplus
extern "C"
{
#endif

typedef struct rndis_session_t RNDIS_SESSION_T;

typedef enum
{
    RNDIS_STATE_ENUMERATED = 0,
    RNDIS_STATE_PAIRED,
    RNDIS_STATE_INITIALIZING,
    RNDIS_STATE_QUERYING,
    RNDIS_STATE_SETTING_FILTER,
    RNDIS_STATE_RUNNING,
    RNDIS_STATE_FAILED,
    RNDIS_STATE_DETACHED
} RNDIS_STATE_E;

typedef enum
{
    RNDIS_FAILURE_NONE = 0,
    RNDIS_FAILURE_ALLOCATION,
    RNDIS_FAILURE_NOTIFICATION_ARM,
    RNDIS_FAILURE_NOTIFICATION_TIMEOUT,
    RNDIS_FAILURE_NOTIFICATION_TRANSPORT,
    RNDIS_FAILURE_NOTIFICATION_PROTOCOL,
    RNDIS_FAILURE_SEND_TRANSPORT,
    RNDIS_FAILURE_SEND_LENGTH,
    RNDIS_FAILURE_GET_TRANSPORT,
    RNDIS_FAILURE_GET_LIMIT,
    RNDIS_FAILURE_CONTROL_DEADLINE,
    RNDIS_FAILURE_RESPONSE_PROTOCOL
} RNDIS_FAILURE_E;

typedef struct
{
    uint32_t rx_packets;
    uint32_t rx_bytes;
    uint32_t rx_drops;
    uint32_t tx_packets;
    uint32_t tx_bytes;
    uint32_t tx_drops;
    uint32_t transfer_errors;
    uint32_t control_errors;
    uint32_t stale_completions;
    uint32_t notification_events;
    uint32_t notification_errors;
    uint32_t notification_invalid;
    uint32_t get_polls;
    uint32_t get_transport_errors;
} RNDIS_STATS_T;

/**
 * @brief Scalar snapshot of the most recent normal RNDIS bulk-OUT completion.
 * @details This does not expose a DMA buffer, UTR, slot, or pointer.  A non-zero
 *          `completion_sequence` identifies one worker-published completion;
 *          `submit_id` identifies the accepted send that completed.  The two
 *          counters are non-zero while their respective 32-bit sequences have
 *          not wrapped.  `abort_pending` reports an accepted P3 abort whose
 *          completion has not yet been published.
 */
typedef struct
{
    uint32_t submit_id;
    uint32_t completion_sequence;
    int32_t completion_status;
    uint32_t actual_length;
    uint32_t expected_wire_length;
    uint8_t abort_pending;
} RNDIS_TX_OUTCOME_T;

typedef enum
{
    RNDIS_RX_DIAG_NONE = 0,
    RNDIS_RX_DIAG_SHORT_ACTUAL,
    RNDIS_RX_DIAG_ACTUAL_EXCEEDS_SLOT,
    RNDIS_RX_DIAG_MESSAGE_TYPE,
    RNDIS_RX_DIAG_MESSAGE_LENGTH_MISMATCH,
    RNDIS_RX_DIAG_OFFSET_ADDITION_OVERFLOW,
    RNDIS_RX_DIAG_DATA_START_LENGTH_OVERFLOW,
    RNDIS_RX_DIAG_DATA_START_IN_FIXED_HEADER,
    RNDIS_RX_DIAG_DATA_END_EXCEEDS_MESSAGE,
    RNDIS_RX_DIAG_ETHERNET_TOO_SHORT,
    RNDIS_RX_DIAG_DATA_EXCEEDS_LIMIT,
    RNDIS_RX_DIAG_USB_ERROR,
    RNDIS_RX_DIAG_ACCEPTED
} RNDIS_RX_DIAG_EVENT_E;

/**
 * @brief Last worker-published RX validation result for one live session.
 * @details Header fields are zero unless the worker first proved that the
 *          completed DMA buffer contains the complete 44-byte fixed header.
 *          `sequence` is non-zero and advances for every published event.
 */
typedef struct
{
    uint32_t sequence;
    RNDIS_RX_DIAG_EVENT_E event;
    int32_t usb_status;
    uint32_t actual_length;
    uint32_t message_type;
    uint32_t message_length;
    uint32_t data_offset;
    uint32_t data_length;
} RNDIS_RX_DIAG_T;

typedef void (RNDIS_RX_CB_FUNC)(RNDIS_SESSION_T *session, uint8_t const *frame, uint16_t frame_len);

#define RNDIS_OK                       0
#define RNDIS_ERR_NOT_READY            (-4001)
#define RNDIS_ERR_NO_RESOURCE          (-4002)
#define RNDIS_ERR_FRAME_SIZE           (-4003)
#define RNDIS_ERR_BUSY                  (-4004)
#define RNDIS_ERR_PROTOCOL              (-4005)

/**
 * Register the RNDIS class driver before `usbh_core_init()`.
 * Call `usbh_rndis_core_ready()` immediately after `usbh_core_init()` and before the first
 * `usbh_pooling_hubs()` call, because this USB core resets its driver table during initialization.
 */
void usbh_rndis_init(void);

/** Re-register the RNDIS driver after `usbh_core_init()` has reset the core driver table. */
int32_t usbh_rndis_core_ready(void);

/** Run RNDIS control and bulk deferred processing from the bare-metal main loop. */
void usbh_rndis_poll(void);

/**
 * @brief Return the current RNDIS session list.
 * @return Current live session, or NULL when no RNDIS function is bound.
 * @details The returned pointer is only valid for the current list snapshot and session lifecycle.
 *          Applications must not retain or dereference it after detach. Pair it with
 *          usbh_rndis_get_session_generation() when detecting a replacement session.
 */
RNDIS_SESSION_T *usbh_rndis_get_device_list(void);

/** Configure the worker-context Ethernet receive observer for a session. */
int32_t usbh_rndis_set_rx_callback(RNDIS_SESSION_T *session, RNDIS_RX_CB_FUNC *callback);

/** Copy and queue one Ethernet frame for nonblocking bulk OUT transmission. */
int32_t usbh_rndis_send_frame(RNDIS_SESSION_T *session, uint8_t const *frame, uint16_t frame_len);

/**
 * @brief Copy and queue one Ethernet frame through the normal RNDIS bulk-OUT path.
 * @param[out] submit_id Non-zero identity of the accepted transmission.
 * @return RNDIS_OK only when the normal bounded TX slot accepted the copied frame.
 * @details This has the same slot ownership, bounded copy, and asynchronous
 *          completion behavior as usbh_rndis_send_frame().  It must be called
 *          from worker context, never from an ISR.
 */
int32_t usbh_rndis_send_frame_tracked(RNDIS_SESSION_T *session, uint8_t const *frame,
                                      uint16_t frame_len, uint32_t *submit_id);

/**
 * @brief Atomically copy the latest normal bulk-OUT completion outcome.
 * @details Worker-context API.  `completion_sequence` must be compared against
 *          a snapshot armed before the tracked send; a matching `submit_id`,
 *          successful status, and exact lengths prove only the local Host TX
 *          completion, not peer receipt or forwarding.
 */
int32_t usbh_rndis_get_tx_outcome(RNDIS_SESSION_T const *session,
                                  RNDIS_TX_OUTCOME_T *outcome);

/** Return the current public RNDIS state. */
RNDIS_STATE_E usbh_rndis_get_state(RNDIS_SESSION_T const *session);

/**
 * @brief Copy the immutable identity assigned to a live session.
 * @param[in] session Current session pointer obtained from usbh_rndis_get_device_list().
 * @param[out] generation Storage for the non-zero session identity.
 * @return RNDIS_OK on success, otherwise RNDIS_ERR_NOT_READY.
 * @details Each newly created session receives the next non-zero driver-lifetime identity.
 *          Its value is immutable for that session and is never changed by I/O cleanup,
 *          recovery, or detach. The identity is monotonic across detach/reattach sessions
 *          and unique until the 32-bit allocator completes a full wrap; zero is skipped on
 *          wrap. The private I/O epoch used for UTR/callback stale detection is not exposed.
 *          A session pointer remains valid only for its current list snapshot/lifecycle, so
 *          applications must compare both pointer and identity and must not dereference a
 *          stale pointer.
 */
int32_t usbh_rndis_get_session_generation(RNDIS_SESSION_T const *session, uint32_t *generation);

/** Copy session counters to caller storage. */
int32_t usbh_rndis_get_stats(RNDIS_SESSION_T const *session, RNDIS_STATS_T *stats);

/** Copy the last worker-context RX diagnostic snapshot for a live session. */
int32_t usbh_rndis_get_rx_diagnostic(RNDIS_SESSION_T const *session, RNDIS_RX_DIAG_T *diagnostic);

/** Return the last control-plane failure retained across bounded recovery attempts. */
RNDIS_FAILURE_E usbh_rndis_get_failure(RNDIS_SESSION_T const *session);

/** Return a constant string for a RNDIS failure reason. */
char const *usbh_rndis_failure_string(RNDIS_FAILURE_E failure);

/** Copy the negotiated Ethernet address after successful RNDIS initialization. */
int32_t usbh_rndis_get_mac_address(RNDIS_SESSION_T const *session, uint8_t mac[6]);

#ifdef __cplusplus
}
#endif

#endif  /* _USBH_RNDIS_H_ */
