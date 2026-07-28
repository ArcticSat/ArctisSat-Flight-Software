/*
 * comms_handler.c
 *
 * Implements the three UART communication tasks and all CCSDS packet
 * building / parsing for the ArctisSat CDH board.
 *
 * Architecture overview
 * ─────────────────────
 *  commsReceiverTask   – woken by UART0 ISR; copies the ISR ring buffer,
 *                        reassembles CCSDS Space Packets across ISR wakeups,
 *                        and posts parsed radioPacket_t entries to commsRxQueue.
 *
 *  commsHandlerTask    – drains commsRxQueue and dispatches commands to the
 *                        appropriate subsystem handler.
 *
 *  commsTransmitterTask – drains commsTxQueue, wraps each radioPacket_t in a
 *                         proper CCSDS Space Packet, and sends it over UART0.
 *
 * CCSDS compliance notes (CCSDS 133.0-B-2)
 * ─────────────────────────────────────────
 *  • All packets use the 6-byte Primary Header only (no Secondary Header).
 *  • Packet ID field: Version=0, Type=TM(0) or TC(1), SecHdrFlag=0, APID.
 *  • Sequence Control: Flags=0b11 (standalone), 14-bit rolling counter.
 *  • Packet Data Length = (total bytes after primary header) − 1.
 *  • All multi-byte fields are big-endian on the wire.
 *  • The ccsds_build_packet() / ccsds_build_primary_header() functions in
 *    application/CCSDS.c are used for all outbound packet construction.
 *
 * History
 * 2025-01-23 by Brendan – Created.
 * 2026-07-28 by Brendan – Refactored: use CCSDS.h API for all packet builds,
 *                          fixed uninitialized packet_id, removed duplicate
 *                          includes, added APID-based command dispatch,
 *                          improved receiver reassembly comments.
 */

//------------------------------------------------------------------------------
// INCLUDES
//------------------------------------------------------------------------------
#include <FreeRTOS-Kernel/include/FreeRTOS.h>
#include <FreeRTOS-Kernel/include/task.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "application/CCSDS.h"
#include "application/adcs.h"
#include "application/application.h"
#include "drivers/protocol/uart.h"
#include "tasks/csp_server.h"
#include "tasks/telemetry.h"

//------------------------------------------------------------------------------
// APID ASSIGNMENTS  (11-bit, 0x000–0x7FF)
//
//  Ground assigns APIDs to each logical data stream.  The CDH uses a small
//  set of well-known APIDs for uplink commands and downlink telemetry.
//------------------------------------------------------------------------------
#define APID_CDH_DEBUG      0x069   /* Debug / terminal strings (downlink)   */
#define APID_CDH_TELEM      0x010   /* Generic CDH telemetry (downlink)      */
#define APID_ADCS_TELEM     0x020   /* ADCS sensor data (downlink)           */
#define APID_POWER_TELEM    0x030   /* EPS telemetry (downlink)              */
#define APID_PAYLOAD_DATA   0x07FD  /* Payload file data (downlink)          */
#define APID_UPLINK_CMD     0x100   /* Ground-to-CDH command stream (uplink) */

//------------------------------------------------------------------------------
// CCSDS SECONDARY HEADER — CDH Command Secondary Header
//
//  When the ground sends a TC packet (APID_UPLINK_CMD), the first byte of the
//  data field is a 1-byte command function code.  This is a minimal secondary
//  header consistent with CCSDS 133.0-B-2 §4.1.3.
//------------------------------------------------------------------------------
#define CMD_FUNC_CODE_OFFSET  0   /* Byte offset of function code in data field */

/* Function codes for APID_UPLINK_CMD packets */
#define CMD_DUMP_TELEM        0x05
#define CMD_SET_TIME          0x10
#define CMD_RESET             0xFF

//------------------------------------------------------------------------------
// CCSDS RECEIVER REASSEMBLY BUFFERS
//
//  The UART ISR fills uart0buffer[256].  The receiver task snapshots it under
//  a critical section, then reassembles complete Space Packets.  Partial
//  packets at the end of a snapshot are saved in rx_leftover[] and prepended
//  to the next snapshot.
//------------------------------------------------------------------------------
#define RX_SNAPSHOT_BUF_LEN   256u
#define RX_LEFTOVER_BUF_LEN   512u
#define RX_COMBINED_BUF_LEN   (RX_SNAPSHOT_BUF_LEN + RX_LEFTOVER_BUF_LEN)

static uint8_t rx_snapshot[RX_SNAPSHOT_BUF_LEN];
static uint8_t rx_leftover[RX_LEFTOVER_BUF_LEN];
static size_t  rx_leftover_len = 0;
static uint8_t rx_combined[RX_COMBINED_BUF_LEN];

//------------------------------------------------------------------------------
// TRANSMIT BUFFER
//
//  Sized to hold the largest possible CCSDS packet:
//    6-byte primary header + sizeof(radioPacket_t.data) payload.
//------------------------------------------------------------------------------
#define TX_BUF_LEN  (CCSDS_PRIMARY_HEADER_LEN + sizeof(((radioPacket_t*)0)->data))
static uint8_t tx_buf[TX_BUF_LEN];

//------------------------------------------------------------------------------
// SEQUENCE COUNTER
//
//  Per CCSDS 133.0-B-2 §4.1.2.5, each APID maintains its own 14-bit rolling
//  sequence count.  We use a single counter here for simplicity; a production
//  system should maintain one per APID.
//------------------------------------------------------------------------------
static uint16_t s_seq_count = 0;

//------------------------------------------------------------------------------
// CCSDS PACKET PARSER
//
//  Attempts to extract one complete CCSDS Space Packet from the front of buf.
//  Returns the total packet length (header + data) on success, 0 if the buffer
//  does not yet contain a complete packet, or -1 if the header is invalid.
//
//  Parsed fields are written to *out.
//------------------------------------------------------------------------------
typedef struct {
    uint16_t apid;          /* 11-bit APID                                  */
    uint8_t  pkt_type;      /* 0 = TM, 1 = TC                               */
    uint8_t  sec_hdr_flag;  /* 1 if secondary header present                */
    uint16_t seq_flags;     /* 2-bit sequence flags                         */
    uint16_t seq_count;     /* 14-bit sequence count                        */
    uint16_t data_len_field;/* raw Packet Data Length field value           */
    uint16_t data_len;      /* actual data bytes = data_len_field + 1       */
    uint16_t total_len;     /* CCSDS_PRIMARY_HEADER_LEN + data_len          */
    const uint8_t *data;    /* pointer into buf at start of data field      */
} ccsds_parsed_pkt_t;

static int ccsds_parse(const uint8_t *buf, size_t buf_len,
                       ccsds_parsed_pkt_t *out)
{
    if (buf_len < CCSDS_PRIMARY_HEADER_LEN)
        return 0; /* need more data */

    /* Reconstruct the three 16-bit primary header words (big-endian) */
    uint16_t word0 = ((uint16_t)buf[0] << 8) | buf[1]; /* Packet ID        */
    uint16_t word1 = ((uint16_t)buf[2] << 8) | buf[3]; /* Sequence Control */
    uint16_t word2 = ((uint16_t)buf[4] << 8) | buf[5]; /* Packet Data Len  */

    /* CCSDS version must be 0 (bits 15–13 of word0) */
    if ((word0 >> 13) != 0)
        return -1; /* invalid header */

    out->pkt_type      = (word0 >> 12) & 0x1;
    out->sec_hdr_flag  = (word0 >> 11) & 0x1;
    out->apid          =  word0 & 0x07FFu;
    out->seq_flags     = (word1 >> 14) & 0x3;
    out->seq_count     =  word1 & 0x3FFFu;
    out->data_len_field = word2;
    out->data_len      = word2 + 1u;                    /* CCSDS §4.1.3.5.3 */
    out->total_len     = CCSDS_PRIMARY_HEADER_LEN + out->data_len;

    if (buf_len < out->total_len)
        return 0; /* need more data */

    out->data = buf + CCSDS_PRIMARY_HEADER_LEN;
    return (int)out->total_len;
}

//------------------------------------------------------------------------------
// COMMS RECEIVER TASK
//
//  Woken by the UART0 ISR via task notification.  Snapshots the ISR buffer,
//  prepends any leftover bytes from the previous wakeup, then parses as many
//  complete CCSDS Space Packets as possible and posts them to commsRxQueue.
//------------------------------------------------------------------------------
void commsReceiverTask(void *pvParameters) {
    (void)pvParameters;
    vTaskDelay(pdMS_TO_TICKS(500));
    printToTerminal("COMMS Receiver task started.\n");

    for (;;) {
        /* Block until the UART0 ISR sends a task notification */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        while (uxUART0UnreadBytes > 0) {
            /* ── Critical section: atomically snapshot the ISR ring buffer ── */
            size_t bytes_read;
            taskENTER_CRITICAL();
            {
                bytes_read = uxUART0UnreadBytes;
                if (bytes_read > RX_SNAPSHOT_BUF_LEN)
                    bytes_read = RX_SNAPSHOT_BUF_LEN; /* clamp to snapshot buf */
                memcpy(rx_snapshot, (const void *)uart0buffer, bytes_read);
                uxUART0UnreadBytes -= bytes_read;
            }
            taskEXIT_CRITICAL();

            /* ── Reassembly: combine leftover + new bytes ── */
            uint8_t *parse_buf;
            size_t   parse_len;

            if (rx_leftover_len > 0) {
                size_t combined = rx_leftover_len + bytes_read;
                if (combined > RX_COMBINED_BUF_LEN) {
                    /* Overflow: discard leftover to avoid corruption */
                    printToTerminal("RX: leftover overflow, discarding\n");
                    rx_leftover_len = 0;
                    parse_buf = rx_snapshot;
                    parse_len = bytes_read;
                } else {
                    memcpy(rx_combined, rx_leftover, rx_leftover_len);
                    memcpy(rx_combined + rx_leftover_len, rx_snapshot, bytes_read);
                    parse_buf = rx_combined;
                    parse_len = combined;
                }
            } else {
                parse_buf = rx_snapshot;
                parse_len = bytes_read;
            }

            /* ── Packet extraction loop ── */
            size_t offset = 0;
            while (offset < parse_len) {
                ccsds_parsed_pkt_t pkt;
                int result = ccsds_parse(parse_buf + offset,
                                         parse_len - offset, &pkt);

                if (result > 0) {
                    /* Complete packet found — copy into a radioPacket_t and
                     * post to the handler queue.  Clamp payload to the fixed
                     * data[] array size to prevent overflow. */
                    static radioPacket_t rx_pkt;
                    rx_pkt.type  = pkt.apid;
                    rx_pkt.index = pkt.seq_count;

                    size_t copy_len = pkt.data_len;
                    if (copy_len > sizeof(rx_pkt.data))
                        copy_len = sizeof(rx_pkt.data);
                    rx_pkt.len = (uint8_t)copy_len;
                    memcpy(rx_pkt.data, pkt.data, copy_len);

                    xQueueSendToBack(commsRxQueue, &rx_pkt, portMAX_DELAY);
                    offset += pkt.total_len;

                } else if (result == 0) {
                    /* Incomplete packet — save remainder as leftover */
                    size_t remaining = parse_len - offset;
                    if (remaining <= RX_LEFTOVER_BUF_LEN) {
                        memcpy(rx_leftover, parse_buf + offset, remaining);
                        rx_leftover_len = remaining;
                    } else {
                        /* Too large to save; discard */
                        rx_leftover_len = 0;
                    }
                    break;

                } else {
                    /* Invalid header — skip one byte and try to resync */
                    offset++;
                }
            }

            /* If we consumed everything cleanly, clear leftover state */
            if (offset >= parse_len)
                rx_leftover_len = 0;
        }
    }
}

//------------------------------------------------------------------------------
// COMMS HANDLER TASK
//
//  Drains commsRxQueue.  Each entry is a radioPacket_t whose .type field
//  carries the APID from the received CCSDS packet.  The .data[] field holds
//  the raw CCSDS data field (everything after the primary header).
//
//  For TC packets (APID_UPLINK_CMD), the first byte of data is the function
//  code (CMD_FUNC_CODE_OFFSET).
//------------------------------------------------------------------------------
void commsHandlerTask(void *pvParameters) {
    (void)pvParameters;
    radioPacket_t rx_pkt;

    vTaskDelay(pdMS_TO_TICKS(1000));
    printToTerminal("COMMS Handler task started.\n");

    for (;;) {
        if (xQueueReceive(commsRxQueue, &rx_pkt, portMAX_DELAY) != pdTRUE)
            continue;

        switch (rx_pkt.type) {

            case APID_UPLINK_CMD: {
                /* Ground command — first byte is the function code */
                if (rx_pkt.len < 1) break;
                uint8_t func_code = rx_pkt.data[CMD_FUNC_CODE_OFFSET];
                switch (func_code) {
                    case CMD_DUMP_TELEM:
                        telemReadFlag = 1;
                        printToTerminal("CMD: Dump telemetry\n");
                        break;
                    case CMD_SET_TIME:
                        /* TODO: parse time from data[1..] and call ds1393_set_time() */
                        printToTerminal("CMD: Set time (not yet implemented)\n");
                        break;
                    case CMD_RESET:
                        /* TODO: trigger a controlled system reset */
                        printToTerminal("CMD: System reset (not yet implemented)\n");
                        break;
                    default:
                        printToTerminal("CMD: Unknown function code\n");
                        break;
                }
                break;
            }

            case APID_PAYLOAD_DATA: {
                /* Payload file data — log to ADCS telem file for now */
                logADCSTelem((char *)rx_pkt.data, rx_pkt.len);
                break;
            }

            default:
                /* Unknown APID — silently discard */
                break;
        }
    }
}

//------------------------------------------------------------------------------
// COMMS TRANSMITTER TASK
//
//  Drains commsTxQueue.  Each entry is a pointer to a heap-allocated
//  radioPacket_t.  The task wraps the payload in a proper CCSDS Space Packet
//  using ccsds_build_packet() and sends it over UART0 in polled mode.
//
//  CCSDS packet structure on the wire:
//    [0..5]  Primary Header (6 bytes, big-endian)
//    [6..]   Data field = radioPacket_t.data (up to 64 bytes)
//
//  The APID is taken from radioPacket_t.type so that each logical stream
//  (debug, telemetry, ADCS, etc.) has its own APID on the downlink.
//------------------------------------------------------------------------------
void commsTransmitterTask(void *pvParameters) {
    (void)pvParameters;
    radioPacket_t *pkt;

    printToTerminal("COMMS Transmitter task started.\n");

    for (;;) {
        if (xQueueReceive(commsTxQueue, &pkt, portMAX_DELAY) != pdTRUE)
            continue;

        /* Map the internal message type to a CCSDS APID */
        uint16_t apid;
        switch (pkt->type) {
            case MSG_TYPE_DEBUG_STRING:     apid = APID_CDH_DEBUG;    break;
            case MSG_TYPE_TELEMETRY:        apid = APID_CDH_TELEM;    break;
            case MSG_TYPE_POWER_MSB_DATA:   apid = APID_POWER_TELEM;  break;
            case MSG_TYPE_POWER_CCLSM_DATA: apid = APID_POWER_TELEM;  break;
            default:                        apid = APID_CDH_TELEM;    break;
        }

        /* Build a CCSDS TM Space Packet using the shared CCSDS library */
        uint16_t tx_len = ccsds_build_packet(
            tx_buf,
            (uint16_t)sizeof(tx_buf),
            apid,
            s_seq_count & 0x3FFFu,
            pkt->data,
            pkt->len
        );
        s_seq_count++;

        if (tx_len > 0) {
            /* Transmit in polled mode — safe to call from any task context */
            vTaskSuspendAll();
            custom_MSS_UART_polled_tx_string(&g_mss_uart0, tx_buf, tx_len);
            xTaskResumeAll();
        }

        vPortFree(pkt);
    }
}

//------------------------------------------------------------------------------
// sendRawData
//
//  Convenience function used throughout the firmware to queue a raw byte array
//  for downlink.  Allocates a radioPacket_t on the heap, copies the data, and
//  posts the pointer to commsTxQueue.
//
//  Parameters:
//    data  – pointer to the bytes to send
//    type  – SpaceToGroundMessageType_t (mapped to APID in transmitter)
//    len   – number of bytes (clamped to sizeof(radioPacket_t.data))
//------------------------------------------------------------------------------
void sendRawData(uint8_t *data, uint16_t type, int len) {
    if (len <= 0) return;

    /* Clamp to the fixed data array size */
    if (len > (int)sizeof(((radioPacket_t *)0)->data))
        len = (int)sizeof(((radioPacket_t *)0)->data);

    radioPacket_t *pkt = pvPortMalloc(sizeof(radioPacket_t));
    if (!pkt) return;

    pkt->type  = type;
    pkt->len   = (uint8_t)len;
    pkt->index = 0;
    memcpy(pkt->data, data, (size_t)len);

    xQueueSendToBack(commsTxQueue, &pkt, portMAX_DELAY);
}

//------------------------------------------------------------------------------
// printToTerminal
//
//  Sends a null-terminated debug string to the ground.  Before the FreeRTOS
//  scheduler starts (preRtosPrintRaw == 1) it writes directly over polled
//  UART.  After scheduler start it queues a radioPacket_t on commsTxQueue so
//  the transmitter task wraps it in a CCSDS packet.
//------------------------------------------------------------------------------
void printToTerminal(char *msg) {
    if (!msg) return;

    if (preRtosPrintRaw) {
        custom_MSS_UART_polled_tx_string(&g_mss_uart0,
                                         (const uint8_t *)msg,
                                         strlen(msg));
        return;
    }

    size_t msg_len = strlen(msg) + 1; /* include null terminator */
    if (msg_len > sizeof(((radioPacket_t *)0)->data))
        msg_len = sizeof(((radioPacket_t *)0)->data);

    radioPacket_t *pkt = pvPortMalloc(sizeof(radioPacket_t));
    if (!pkt) return;

    /* Store the task name in the header string for ground-side filtering */
    const char *task_name = pcTaskGetName(NULL);
    strncpy((char *)pkt->headerStr, task_name, sizeof(pkt->headerStr) - 1);
    pkt->headerStr[sizeof(pkt->headerStr) - 1] = '\0';

    pkt->type  = MSG_TYPE_DEBUG_STRING;
    pkt->len   = (uint8_t)msg_len;
    pkt->index = 0;
    memcpy(pkt->data, msg, msg_len);

    /* Non-blocking send — drop the message if the queue is full rather than
     * blocking the calling task (which may be time-critical). */
    if (xQueueSendToBack(commsTxQueue, &pkt, 0) != pdTRUE)
        vPortFree(pkt);
}
