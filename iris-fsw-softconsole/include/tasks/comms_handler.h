/*
 * comms_handler.h
 *
 * Public interface for the three UART communication tasks and the
 * sendRawData / printToTerminal utility functions.
 *
 * History
 * 2025-01-23 by Brendan – Created.
 * 2026-07-28 by Brendan – Added proper FreeRTOS task signatures, APID
 *                          constants, and sendRawData / printToTerminal docs.
 */

#ifndef INCLUDE_TASKS_COMMS_HANDLER_H_
#define INCLUDE_TASKS_COMMS_HANDLER_H_

#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

//------------------------------------------------------------------------------
// APID ASSIGNMENTS  (11-bit, 0x000–0x7FF)
//
//  Exposed here so other modules can use the same APIDs when calling
//  sendRawData() with a specific type.
//------------------------------------------------------------------------------
#define APID_CDH_DEBUG      0x069u  /* Debug / terminal strings (downlink)   */
#define APID_CDH_TELEM      0x010u  /* Generic CDH telemetry (downlink)      */
#define APID_ADCS_TELEM     0x020u  /* ADCS sensor data (downlink)           */
#define APID_POWER_TELEM    0x030u  /* EPS telemetry (downlink)              */
#define APID_PAYLOAD_DATA   0x07FDu /* Payload file data (downlink)          */
#define APID_UPLINK_CMD     0x100u  /* Ground-to-CDH command stream (uplink) */

//------------------------------------------------------------------------------
// UPLINK COMMAND FUNCTION CODES
//
//  When the ground sends a TC packet with APID = APID_UPLINK_CMD, the first
//  byte of the data field is one of these function codes.
//------------------------------------------------------------------------------
#define CMD_DUMP_TELEM   0x05u  /* Request telemetry downlink               */
#define CMD_SET_TIME     0x10u  /* Set RTC time (data[1..6] = time fields)  */
#define CMD_RESET        0xFFu  /* Controlled system reset                  */

//------------------------------------------------------------------------------
// TASK FUNCTIONS
//
//  All three tasks accept a NULL pvParameters argument.
//  Stack sizes and priorities are defined in main.c (STACK_* / PRIO_*).
//------------------------------------------------------------------------------

/**
 * @brief UART Rx task.
 *
 * Woken by the UART0 ISR via task notification.  Snapshots the ISR ring
 * buffer, reassembles CCSDS Space Packets across wakeups, and posts parsed
 * radioPacket_t entries to commsRxQueue.
 *
 * Must run at PRIO_HIGH (2) to drain the hardware FIFO before overflow.
 */
void commsReceiverTask(void *pvParameters);

/**
 * @brief UART command handler task.
 *
 * Drains commsRxQueue.  Dispatches received CCSDS TC packets to the
 * appropriate subsystem handler based on APID and function code.
 */
void commsHandlerTask(void *pvParameters);

/**
 * @brief UART Tx task.
 *
 * Drains commsTxQueue.  Wraps each radioPacket_t payload in a CCSDS TM
 * Space Packet (using ccsds_build_packet()) and transmits it over UART0
 * in polled mode.
 */
void commsTransmitterTask(void *pvParameters);

//------------------------------------------------------------------------------
// UTILITY FUNCTIONS
//------------------------------------------------------------------------------

/**
 * @brief Queue raw bytes for CCSDS downlink.
 *
 * Allocates a radioPacket_t on the heap, copies up to
 * sizeof(radioPacket_t.data) bytes, and posts the pointer to commsTxQueue.
 * The transmitter task will wrap it in a CCSDS TM packet before sending.
 *
 * @param data  Pointer to the bytes to send.
 * @param type  SpaceToGroundMessageType_t value (mapped to APID by transmitter).
 * @param len   Number of bytes (clamped to sizeof(radioPacket_t.data)).
 */
void sendRawData(uint8_t *data, uint16_t type, int len);

/**
 * @brief Send a null-terminated debug string to the ground.
 *
 * Before the FreeRTOS scheduler starts (preRtosPrintRaw == 1) this writes
 * directly over polled UART.  After scheduler start it queues a
 * MSG_TYPE_DEBUG_STRING radioPacket_t on commsTxQueue (non-blocking; the
 * message is dropped if the queue is full).
 *
 * @param msg  Null-terminated string to send.
 */
void printToTerminal(char *msg);

#endif /* INCLUDE_TASKS_COMMS_HANDLER_H_ */
