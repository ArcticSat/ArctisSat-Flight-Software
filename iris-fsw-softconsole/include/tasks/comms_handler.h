/*
 * comms_handler.h
 *
 * The CDH end of the COMMS-CDH link (COMMS-CDH Link ICD, Draft D).
 *
 * The CDH is the bus master on a half-duplex RS-485 link to the COMMS board. It sends one request
 * at a time and waits for the reply:
 *   TM_DATA   - telemetry for the ground (COMMS builds the Space Packet header)
 *   POLL      - fetch the oldest TC the ground sent us (COMMS queues up to 64)
 *   COMMS_CMD - command COMMS itself (not used yet)
 * COMMS never transmits on its own. Framing is in drivers/protocol/comms_link.h.
 *
 * Two tasks:
 *   vCommsLink    - the bus master. Sends queued TM, polls for TCs, retries per ICD 6.4.
 *   vCommsHandler - takes TC Space Packets from commsRxQueue and routes them by APID/Command ID.
 *
 * History
 * 2025-01-23 by Brendan - Created.
 * 2026-07-28 by Brendan - CCSDS framing over UART0.
 * 2026-12    by Brendan - Replaced with the COMMS-CDH link (bus master, COBS framing, TM_DATA/POLL).
 */

#ifndef INCLUDE_TASKS_COMMS_HANDLER_H_
#define INCLUDE_TASKS_COMMS_HANDLER_H_

#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"
#include "drivers/protocol/comms_link.h"

//------------------------------------------------------------------------------
// Queue items
//------------------------------------------------------------------------------

// A TC Space Packet fetched from COMMS (header included). The ground sends at most 159 octets in a
// CLTU (197 for a TC frame after an ASM); longer TC_PACKETs are discarded.
#define COMMS_TC_PKT_MAX    200u
typedef struct {
    uint16_t len;
    uint8_t  pkt[COMMS_TC_PKT_MAX];
} commsTc_t;                        // commsRxQueue item (by value)

// Telemetry waiting to go to COMMS as TM_DATA. Heap-allocated, commsTxQueue holds the pointer.
typedef struct {
    uint16_t apid;
    uint16_t len;
    uint8_t  data[];
} commsTm_t;

//------------------------------------------------------------------------------
// Status octet after the Command ID in CDH control replies (ICD Draft D proposal 9.3)
//------------------------------------------------------------------------------
#define CDH_ST_OK               0x00u   // ACK: done
#define CDH_ST_UNKNOWN_ID       0x01u
#define CDH_ST_BAD_ARG          0x02u   // bad length or argument out of range
#define CDH_ST_REFUSED          0x03u   // refused in the current state
#define CDH_ST_TIME_PAST        0x04u
#define CDH_ST_FAILED           0x05u   // accepted, but the action didn't work
#define CDH_ST_NO_ANSWER        0x06u
#define CDH_ST_SCHED_FULL       0x07u
#define CDH_ST_SCHEDULED        0x08u

// Command IDs 0x80-0xFF on the CDH TM APID are reserved for telemetry the CDH sends on its own
// (ICD Draft D proposal 9.5).
#define CDH_TM_DEBUG_ID         0x80u   // [0x80][ASCII text]
#define CDH_TM_FW_EVENT_ID      0x81u   // [0x81][fwResult_t u8][FW state u8], see fw_update_mgr.h

// Set to 0 to stop sending debug text (printf/printToTerminal) to COMMS. Debug text competes with
// real telemetry for COMMS's ~4 KB TM buffer between passes; it is always sent last and dropped
// when COMMS is BUSY.
#ifndef COMMS_LINK_DEBUG_TM
#define COMMS_LINK_DEBUG_TM     1
#endif

//------------------------------------------------------------------------------
// Tasks
//------------------------------------------------------------------------------

/**
 * Bus master. Must run at PRIO_HIGH: it drains the 256-octet UART ISR buffer while a reply
 * arrives, and must release the RS-485 driver within 0.5 ms of the end of each request.
 * Register it with setTaskToNotify() so the UART ISR wakes it.
 */
void vCommsLink(void *pvParameters);

/** Routes TCs from commsRxQueue to the subsystem handlers. */
void vCommsHandler(void *pvParameters);

//------------------------------------------------------------------------------
// Sending telemetry
//------------------------------------------------------------------------------

/**
 * Queues a TM_DATA for the ground. data is the Space Packet data field, Command ID first,
 * 1..1018 octets. apid is a subsystem TM APID (CLINK_APID_*_TM).
 * Never blocks. Returns 0 if queued, -1 if dropped (queue full, no heap, bad length).
 */
int comms_send_tm(uint16_t apid, const uint8_t *data, uint16_t len);

/**
 * Queues a CDH control reply on the CDH TM APID: [cmd_id][status][data...].
 */
int comms_send_reply(uint8_t cmd_id, uint8_t status, const uint8_t *data, uint16_t len);

/**
 * Waits until every queued TM has been accepted by COMMS (or dropped), up to timeout_ms.
 * Returns 0 when empty, -1 on timeout.
 */
int comms_tm_flush(uint32_t timeout_ms);

/**
 * Legacy helper: queues len octets as a TM_DATA. type (SpaceToGroundMessageType_t) picks the APID:
 * MSG_TYPE_POWER_* -> Power TM, MSG_TYPE_DEBUG_STRING -> debug text, anything else -> CDH TM.
 */
void sendRawData(uint8_t *data, uint16_t type, int len);

/**
 * Debug text. Buffered in RAM (also before the scheduler starts) and sent to COMMS as
 * CDH_TM_DEBUG_ID telemetry when the link is idle. Never blocks; drops text when the buffer is full.
 */
void printToTerminal(char *msg);

/** Link counters, for housekeeping and debugging. */
typedef struct {
    uint32_t requests;          // requests sent (retries included)
    uint32_t timeouts;          // requests with no valid reply
    uint32_t tm_accepted;
    uint32_t tm_busy;
    uint32_t tm_refused;        // ACK ERR
    uint32_t tm_dropped;        // queue full or no heap when queuing
    uint32_t tc_received;
    uint32_t tc_rejected;       // malformed TC_PACKET
    uint32_t debug_dropped;     // debug octets dropped
} commsLinkStats_t;
void comms_link_get_stats(commsLinkStats_t *out);

#endif /* INCLUDE_TASKS_COMMS_HANDLER_H_ */
