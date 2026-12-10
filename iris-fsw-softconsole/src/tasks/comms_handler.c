/*
 * comms_handler.c
 *
 * The CDH end of the COMMS-CDH link (COMMS-CDH Link ICD, Draft D). See comms_handler.h.
 *
 * vCommsLink (bus master, PRIO_HIGH)
 *   loop:
 *     1. TM waiting in commsTxQueue  -> TM_DATA. OK: done. BUSY: keep it, offer again later.
 *                                       ERR: drop it. No reply: keep it, retry later.
 *     2. TCs waiting at COMMS (count from the last ACK), or 1 s since the last POLL
 *                                     -> POLL, but only while commsRxQueue has room, so TCs are
 *                                        never lost here: they wait in COMMS's 64-packet queue.
 *     3. Debug text waiting           -> TM_DATA [CDH_TM_DEBUG_ID][text]; dropped on BUSY.
 *   Every request is retried (same seq, same octets) when no valid reply arrives within 300 ms;
 *   COMMS answers a retry with its first reply without acting twice (ICD 6.4).
 *
 * vCommsHandler
 *   TC Space Packet -> Command ID | execution time (6) | arguments, routed by APID:
 *     0x011 CDH: firmware update commands to the FW manager, everything else to cdh.c
 *     0x031 ADCS, 0x041 Power, 0x051 Payload
 *   Only "execute now" (all-zero execution time) is supported; scheduled commands are refused.
 *
 * History
 * 2025-01-23 by Brendan - Created.
 * 2026-07-28 by Brendan - CCSDS framing over UART0.
 * 2026-12    by Brendan - Rewritten for the COMMS-CDH link ICD (CDH is bus master).
 */

#include <FreeRTOS-Kernel/include/FreeRTOS.h>
#include <FreeRTOS-Kernel/include/task.h>
#include <FreeRTOS-Kernel/include/queue.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "tasks/comms_handler.h"
#include "drivers/protocol/comms_link.h"
#include "drivers/protocol/uart.h"
#include "application/adcs.h"
#include "application/application.h"
#include "application/cdh.h"
#include "application/eps.h"
#include "tasks/fw_update_mgr.h"
#include "tasks/telemetry.h"

//------------------------------------------------------------------------------
// LINK CONFIGURATION
//------------------------------------------------------------------------------
#define LINK_UART               (&g_mss_uart0)
#define LINK_REPLY_TIMEOUT_MS   300u    // ICD 7: from the end of the request (TBC)
#define LINK_ATTEMPTS           3u      // first try + 2 retries with the same seq
#define LINK_POLL_IDLE_MS       1000u   // ICD 6.2: once a second when nothing is waiting
#define LINK_BUSY_BACKOFF_MS    5000u   // TM buffer full: offer again after this long
#define LINK_DOWN_BACKOFF_MS    1000u   // no reply at all (COMMS resetting): wait before the next try
#define LINK_STARTUP_DELAY_MS   500u
#define LINK_MIN_SPACING_MS     9u      // 256 seqs > 2 s (ICD 6.4 retry window); ~110 requests/s max
#define LINK_OCTET_US           87u     // 10 bits at 115 200 baud

#define DEBUG_RING_LEN          2048u
#define DEBUG_TM_MAX_TEXT       200u    // ICD 6.1: prefer 100-200 octet packets

// RS-485 driver enable (ICD section 3). The pin is TBD with the flight board: define
// COMMS_LINK_DE_GPIO as the mss_gpio_id_t that drives DE (active high) and configure it as an
// output in hardware setup. Left undefined, the link runs on a plain UART (bench, USB-serial).
#ifdef COMMS_LINK_DE_GPIO
#include "drivers/mss_gpio/mss_gpio.h"
#define LINK_DE_ON()    MSS_GPIO_set_output(COMMS_LINK_DE_GPIO, 1)
#define LINK_DE_OFF()   MSS_GPIO_set_output(COMMS_LINK_DE_GPIO, 0)
#else
#define LINK_DE_ON()    ((void)0)
#define LINK_DE_OFF()   ((void)0)
#endif

//------------------------------------------------------------------------------
// STATE
//------------------------------------------------------------------------------
static uint8_t     s_tx_wire[CLINK_WIRE_MAX];
static clink_rx_t  s_rx;
static uint8_t     s_rx_body[CLINK_RX_BODY_MAX];
static uint8_t     s_snapshot[256];
static uint8_t     s_seq;

static commsLinkStats_t s_stats;

static commsTm_t * volatile s_tm_pending;   // taken from commsTxQueue, not yet accepted by COMMS

static char              s_dbg_ring[DEBUG_RING_LEN];
static volatile uint16_t s_dbg_head;        // next write
static volatile uint16_t s_dbg_tail;        // next read

//------------------------------------------------------------------------------
// LOW LEVEL: one request, one reply
//------------------------------------------------------------------------------

static void link_rx_discard(void)
{
    taskENTER_CRITICAL();
    uxUART0UnreadBytes = 0;
    taskEXIT_CRITICAL();
    clink_rx_reset(&s_rx);
}

// Sends the octets with the RS-485 driver enabled, and releases it within a few us of the last
// stop bit: the UART reports completion only when its shift register is empty (TEMT).
static void link_send(const uint8_t *wire, size_t n)
{
    LINK_DE_ON();
    MSS_UART_irq_tx(LINK_UART, wire, (uint32_t)n);
    uint32_t ms = (uint32_t)((n * LINK_OCTET_US) / 1000u);
    if (ms > 2u) vTaskDelay(pdMS_TO_TICKS(ms - 1u));
    while (MSS_UART_tx_complete(LINK_UART) == 0) { }
    LINK_DE_OFF();
}

// Waits for a reply to seq. Returns 0 with *reply filled (data valid until the next request), or -1.
static int link_wait_reply(uint8_t seq, clink_msg_t *reply)
{
    TickType_t start = xTaskGetTickCount();
    TickType_t limit = pdMS_TO_TICKS(LINK_REPLY_TIMEOUT_MS);

    for (;;) {
        size_t n;
        taskENTER_CRITICAL();
        n = uxUART0UnreadBytes;
        if (n > sizeof(s_snapshot)) n = sizeof(s_snapshot);
        memcpy(s_snapshot, (const void *)uart0buffer, n);
        if (n < uxUART0UnreadBytes) {
            memmove((void *)uart0buffer, (const void *)&uart0buffer[n], uxUART0UnreadBytes - n);
        }
        uxUART0UnreadBytes -= n;
        taskEXIT_CRITICAL();

        for (size_t i = 0; i < n; i++) {
            if (!clink_rx_byte(&s_rx, s_snapshot[i])) continue;
            clink_msg_t m;
            int ok = clink_parse(s_rx.buf, s_rx.len, s_rx_body, sizeof(s_rx_body), &m) == 0;
            clink_rx_reset(&s_rx);
            // Only replies count: with the receiver enabled during our own request, an RS-485
            // transceiver echoes the request back, and that must not be mistaken for the answer.
            if (ok && (m.type & 0x80u) && m.seq == seq) {
                *reply = m;
                link_rx_discard();
                return 0;
            }
        }

        TickType_t elapsed = xTaskGetTickCount() - start;
        if (elapsed >= limit) return -1;
        ulTaskNotifyTake(pdTRUE, limit - elapsed);
    }
}

// One exchange: new seq, then up to LINK_ATTEMPTS identical sends. Returns 0 with *reply, or -1.
static int link_transact(uint8_t type, uint16_t apid, const uint8_t *data, uint16_t len, clink_msg_t *reply)
{
    // COMMS treats a request that reuses a seq within 2 s as a retry (ICD 6.4), and seq is 8 bits:
    // starting new requests at least LINK_MIN_SPACING_MS apart means 256 of them take over 2 s.
    static TickType_t last_start;
    TickType_t since = xTaskGetTickCount() - last_start;
    if (since < pdMS_TO_TICKS(LINK_MIN_SPACING_MS)) vTaskDelay(pdMS_TO_TICKS(LINK_MIN_SPACING_MS) - since);
    last_start = xTaskGetTickCount();

    uint8_t seq = ++s_seq;
    size_t n = clink_build(type, seq, apid, data, len, s_tx_wire, sizeof(s_tx_wire));
    if (n == 0) return -1;

    for (uint32_t attempt = 0; attempt < LINK_ATTEMPTS; attempt++) {
        link_rx_discard();
        link_send(s_tx_wire, n);
        s_stats.requests++;
        if (link_wait_reply(seq, reply) == 0) return 0;
        s_stats.timeouts++;
    }
    return -1;
}

//------------------------------------------------------------------------------
// DEBUG TEXT RING
//------------------------------------------------------------------------------

static int scheduler_running(void)
{
    return xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED;
}

static void dbg_put(const char *s, size_t n)
{
    int crit = scheduler_running();
    if (crit) taskENTER_CRITICAL();
    for (size_t i = 0; i < n; i++) {
        uint16_t next = (uint16_t)((s_dbg_head + 1u) % DEBUG_RING_LEN);
        if (next == s_dbg_tail) {
            s_stats.debug_dropped += (uint32_t)(n - i);
            break;
        }
        s_dbg_ring[s_dbg_head] = s[i];
        s_dbg_head = next;
    }
    if (crit) taskEXIT_CRITICAL();
}

static int dbg_pending(void)
{
    return s_dbg_head != s_dbg_tail;
}

// Copies up to max octets, ending after a newline when there is one, without consuming them.
static size_t dbg_peek(uint8_t *out, size_t max)
{
    size_t n = 0;
    taskENTER_CRITICAL();
    uint16_t t = s_dbg_tail;
    while (t != s_dbg_head && n < max) {
        char c = s_dbg_ring[t];
        out[n++] = (uint8_t)c;
        t = (uint16_t)((t + 1u) % DEBUG_RING_LEN);
        if (c == '\n') break;
    }
    taskEXIT_CRITICAL();
    return n;
}

static void dbg_consume(size_t n)
{
    taskENTER_CRITICAL();
    s_dbg_tail = (uint16_t)((s_dbg_tail + n) % DEBUG_RING_LEN);
    taskEXIT_CRITICAL();
}

//------------------------------------------------------------------------------
// BUS MASTER TASK
//------------------------------------------------------------------------------

static void link_handle_tc_packet(const clink_msg_t *r)
{
    clink_tc_t tc;
    if (r->len > COMMS_TC_PKT_MAX || clink_parse_tc(r->data, r->len, &tc) != 0 || tc.apid != r->apid) {
        s_stats.tc_rejected++;
        return;
    }
    static commsTc_t item;  // static: keeps 200 octets off this task's stack
    item.len = r->len;
    memcpy(item.pkt, r->data, r->len);
    // Room was checked before the POLL and only this task fills the queue.
    if (xQueueSendToBack(commsRxQueue, &item, 0) == pdTRUE) {
        s_stats.tc_received++;
    } else {
        s_stats.tc_rejected++;
    }
}

void vCommsLink(void *pvParameters)
{
    (void)pvParameters;
    clink_msg_t reply;
    uint8_t     tcs_waiting = 0;
    uint8_t     poll_again = 1;     // poll once straight away
    TickType_t  last_poll = 0;
    TickType_t  tm_hold_until = 0;  // TM not offered before this tick (BUSY / link down)
    TickType_t  dbg_hold_until = 0;
    static uint8_t dbg_buf[1 + DEBUG_TM_MAX_TEXT];

    clink_rx_reset(&s_rx);
    vTaskDelay(pdMS_TO_TICKS(LINK_STARTUP_DELAY_MS));
    link_rx_discard();

    for (;;) {
        TickType_t now = xTaskGetTickCount();
        int did_something = 0;

        // 1. Telemetry, in order. A BUSY TM is kept and offered again later (ICD 6.1).
        if (s_tm_pending == NULL) {
            commsTm_t *tm = NULL;
            if (xQueueReceive(commsTxQueue, &tm, 0) == pdTRUE) s_tm_pending = tm;
        }
        if (s_tm_pending != NULL && (int32_t)(now - tm_hold_until) >= 0) {
            commsTm_t *tm = s_tm_pending;
            did_something = 1;
            if (link_transact(CLINK_TYPE_TM_DATA, tm->apid, tm->data, tm->len, &reply) == 0
                && reply.type == CLINK_TYPE_ACK && reply.len >= 2) {
                tcs_waiting = reply.data[1];
                if (reply.data[0] == CLINK_ACK_OK) {
                    s_stats.tm_accepted++;
                    s_tm_pending = NULL;
                    vPortFree(tm);
                } else if (reply.data[0] == CLINK_ACK_BUSY) {
                    s_stats.tm_busy++;
                    tm_hold_until = xTaskGetTickCount() + pdMS_TO_TICKS(LINK_BUSY_BACKOFF_MS);
                    dbg_hold_until = tm_hold_until;
                } else {
                    s_stats.tm_refused++;
                    s_tm_pending = NULL;
                    vPortFree(tm);
                }
            } else {
                tm_hold_until = xTaskGetTickCount() + pdMS_TO_TICKS(LINK_DOWN_BACKOFF_MS);
            }
        }

        // 2. TCs. Only poll while the handler has room, so COMMS keeps what we can't take yet.
        now = xTaskGetTickCount();
        int poll_due = poll_again || tcs_waiting > 0
                       || (now - last_poll) >= pdMS_TO_TICKS(LINK_POLL_IDLE_MS);
        if (poll_due && uxQueueSpacesAvailable(commsRxQueue) > 0) {
            did_something = 1;
            last_poll = now;
            poll_again = 0;
            if (link_transact(CLINK_TYPE_POLL, 0, NULL, 0, &reply) == 0) {
                if (reply.type == CLINK_TYPE_TC_PACKET) {
                    link_handle_tc_packet(&reply);
                    poll_again = 1;                 // there may be more
                } else if (reply.type == CLINK_TYPE_ACK && reply.len >= 2) {
                    tcs_waiting = reply.data[1];
                }
            } else {
                tcs_waiting = 0;                    // link down: back to the 1 s poll
            }
        }

        // 3. Debug text, lowest priority, never kept on BUSY.
        now = xTaskGetTickCount();
        if (COMMS_LINK_DEBUG_TM && !did_something && s_tm_pending == NULL && dbg_pending()
            && (int32_t)(now - dbg_hold_until) >= 0) {
            dbg_buf[0] = CDH_TM_DEBUG_ID;
            size_t n = dbg_peek(&dbg_buf[1], DEBUG_TM_MAX_TEXT);
            did_something = 1;
            if (link_transact(CLINK_TYPE_TM_DATA, CLINK_APID_CDH_TM, dbg_buf, (uint16_t)(n + 1), &reply) == 0
                && reply.type == CLINK_TYPE_ACK && reply.len >= 2) {
                tcs_waiting = reply.data[1];
                if (reply.data[0] == CLINK_ACK_BUSY) {
                    s_stats.debug_dropped += (uint32_t)n;
                    dbg_hold_until = xTaskGetTickCount() + pdMS_TO_TICKS(LINK_BUSY_BACKOFF_MS);
                }
                dbg_consume(n);
            } else {
                dbg_hold_until = xTaskGetTickCount() + pdMS_TO_TICKS(LINK_DOWN_BACKOFF_MS);
            }
        }
#if !COMMS_LINK_DEBUG_TM
        if (dbg_pending()) dbg_consume(DEBUG_RING_LEN);
#endif

        if (!did_something) {
            // Idle: wake for new TM at once, otherwise at the next poll.
            commsTm_t *tm = NULL;
            TickType_t wait = pdMS_TO_TICKS(dbg_pending() ? 50u : LINK_POLL_IDLE_MS / 4u);
            if (s_tm_pending == NULL && xQueueReceive(commsTxQueue, &tm, wait) == pdTRUE) {
                s_tm_pending = tm;
            } else if (s_tm_pending != NULL) {
                vTaskDelay(wait);
            }
        }
    }
}

//------------------------------------------------------------------------------
// TC ROUTING TASK
//------------------------------------------------------------------------------

static void route_cdh_tc(const clink_tc_t *tc)
{
    if (fw_mgr_is_fw_tc(tc->cmd_id)) {
        fw_mgr_submit_tc(tc->cmd_id, tc->args, tc->args_len);
        return;
    }

    telemetryPacket_t cmd_pkt = {0};
    cmd_pkt.telem_id = tc->cmd_id;
    cmd_pkt.length   = (uint8_t)(tc->args_len > 255u ? 255u : tc->args_len);
    cmd_pkt.data     = (uint8_t *)tc->args;

    switch (tc->cmd_id) {
        case CDH_SCHEDULE_TTT_CMD:
        case CDH_GET_SPACECRAFT_STATUS_CMD:
        case CDH_SET_DEPLOYMENT_STARTUP_STATE_CMD:
        case CDH_SET_DETUMBLING_STARTUP_STATE_CMD:
            HandleCdhCommand(&cmd_pkt);
            break;
        default:
            if (handleCdhImmediateCommand(&cmd_pkt, NULL) < 0) {
                comms_send_reply(tc->cmd_id, CDH_ST_UNKNOWN_ID, NULL, 0);
            }
            break;
    }
}

void vCommsHandler(void *pvParameters)
{
    (void)pvParameters;
    static commsTc_t item;  // static: keeps it off the stack

    for (;;) {
        if (xQueueReceive(commsRxQueue, &item, portMAX_DELAY) != pdTRUE) continue;

        clink_tc_t tc;
        if (clink_parse_tc(item.pkt, item.len, &tc) != 0) continue;   // checked by the link task

        if (!clink_exec_time_is_now(tc.exec_time)) {
            // Scheduling by execution time is not implemented yet: refuse rather than run it now.
            if (tc.apid == CLINK_APID_CDH_TC) comms_send_reply(tc.cmd_id, CDH_ST_BAD_ARG, NULL, 0);
            printf("TC 0x%03x/0x%02x: execution time not supported, dropped\n", tc.apid, tc.cmd_id);
            continue;
        }

        telemetryPacket_t cmd_pkt = {0};
        cmd_pkt.telem_id = tc.cmd_id;
        cmd_pkt.length   = (uint8_t)(tc.args_len > 255u ? 255u : tc.args_len);
        cmd_pkt.data     = (uint8_t *)tc.args;

        switch (tc.apid) {
            case CLINK_APID_CDH_TC:
                route_cdh_tc(&tc);
                break;
            case CLINK_APID_POWER_TC:
                if (tc.cmd_id < POWER_COMMANDS_END) HandlePowerCommand(&cmd_pkt);
                break;
            case CLINK_APID_ADCS_TC:
                if (tc.cmd_id >= ADCS_INIT_CMD && tc.cmd_id < ADCS_COMMANDS_END) HandleAdcsCommand(tc.cmd_id);
                break;
            case CLINK_APID_PAYLOAD_TC:
                printf("Payload TC 0x%02x: no payload handler yet\n", tc.cmd_id);
                break;
            default:
                break;
        }
    }
}

//------------------------------------------------------------------------------
// SENDING
//------------------------------------------------------------------------------

int comms_send_tm(uint16_t apid, const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0 || len > CLINK_DATA_MAX || commsTxQueue == NULL) {
        s_stats.tm_dropped++;
        return -1;
    }
    commsTm_t *tm = pvPortMalloc(sizeof(commsTm_t) + len);
    if (tm == NULL) {
        s_stats.tm_dropped++;
        return -1;
    }
    tm->apid = apid;
    tm->len  = len;
    memcpy(tm->data, data, len);
    // Never block: COMMS may hold us off with BUSY for a whole orbit between passes.
    if (xQueueSendToBack(commsTxQueue, &tm, 0) != pdTRUE) {
        vPortFree(tm);
        s_stats.tm_dropped++;
        return -1;
    }
    return 0;
}

int comms_send_reply(uint8_t cmd_id, uint8_t status, const uint8_t *data, uint16_t len)
{
    if (len > CLINK_DATA_MAX - 2u) return -1;
    uint8_t *buf = pvPortMalloc(2u + len);
    if (buf == NULL) {
        s_stats.tm_dropped++;
        return -1;
    }
    buf[0] = cmd_id;
    buf[1] = status;
    if (len) memcpy(&buf[2], data, len);
    int r = comms_send_tm(CLINK_APID_CDH_TM, buf, (uint16_t)(2u + len));
    vPortFree(buf);
    return r;
}

int comms_tm_flush(uint32_t timeout_ms)
{
    TickType_t start = xTaskGetTickCount();
    while (uxQueueMessagesWaiting(commsTxQueue) > 0 || s_tm_pending != NULL) {
        if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(timeout_ms)) return -1;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return 0;
}

void sendRawData(uint8_t *data, uint16_t type, int len)
{
    if (data == NULL || len <= 0) return;
    if (len > (int)CLINK_DATA_MAX) len = (int)CLINK_DATA_MAX;

    switch (type) {
        case MSG_TYPE_DEBUG_STRING:
            dbg_put((const char *)data, (size_t)len);
            break;
        case MSG_TYPE_POWER_MSB_DATA:
        case MSG_TYPE_POWER_CCLSM_DATA:
            comms_send_tm(CLINK_APID_POWER_TM, data, (uint16_t)len);
            break;
        default:
            comms_send_tm(CLINK_APID_CDH_TM, data, (uint16_t)len);
            break;
    }
}

void printToTerminal(char *msg)
{
    if (msg == NULL) return;
    dbg_put(msg, strlen(msg));
}

void comms_link_get_stats(commsLinkStats_t *out)
{
    taskENTER_CRITICAL();
    *out = s_stats;
    taskEXIT_CRITICAL();
}
