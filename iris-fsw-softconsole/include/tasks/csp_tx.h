#ifndef TASKS_CSP_TX_H_
#define TASKS_CSP_TX_H_
//------------------------------------------------------------------------------
// ArctisSat Flight Software — CSP Transmit Task
//
// File Description:
//  Declares the CSP transmit task (vCspTxTask).  This task blocks on txQueue,
//  opens a CSP connection to the destination address stored in each satPacket,
//  sends the packet, and closes the connection.
//
// History
// 2026-07-28 by Brendan
// - Extracted from main.c into its own task module.
//------------------------------------------------------------------------------

#include "FreeRTOS.h"
#include "task.h"

//------------------------------------------------------------------------------
// FUNCTION PROTOTYPES
//------------------------------------------------------------------------------

/*
 * FreeRTOS task that drains txQueue and sends each satPacket over CSP/CAN.
 *
 * Stack size : STACK_CSP_TX (200 words) — simple queue receive + csp_send
 * Priority   : PRIO_NORMAL (1)
 * Parameters : unused (pass NULL)
 */
void vCspTxTask(void *pvParameters);

#endif /* TASKS_CSP_TX_H_ */
