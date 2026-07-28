//------------------------------------------------------------------------------
// ArctisSat Flight Software — CSP Transmit Task
//
// File Description:
//  Implements vCspTxTask.  The task blocks indefinitely on txQueue waiting for
//  outbound satPacket entries.  For each packet it opens a CSP connection to
//  the destination address, sends the packet, and closes the connection.
//  If the connection cannot be established the CSP buffer is freed immediately
//  to prevent a buffer leak.
//
// History
// 2026-07-28 by Brendan
// - Extracted from main.c into its own task module.
//------------------------------------------------------------------------------

//------------------------------------------------------------------------------
// INCLUDES
//------------------------------------------------------------------------------
#include "tasks/csp_tx.h"
#include "tasks/csp_server.h"   /* satPacket, txQueue, sendData */

#include <csp/csp.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "tasks/telemetry.h"    /* printToTerminal */

//------------------------------------------------------------------------------
// TASK IMPLEMENTATION
//------------------------------------------------------------------------------

void vCspTxTask(void *pvParameters) {
    (void)pvParameters;

    /* Wait for the CSP stack to finish initialising in vCSP_Server before
     * attempting any connections. */
    vTaskDelay(pdMS_TO_TICKS(2000));

    printToTerminal("CSP Tx task started\n");

    satPacket     pkt;
    csp_packet_t *cspPkt;
    csp_conn_t   *conn;

    for (;;) {
        /* Block until there is something to send */
        if (xQueueReceive(txQueue, &pkt, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        cspPkt = pkt.packet;

        conn = csp_connect(CSP_PRIO_NORM, 0, pkt.dest, 1000, CSP_O_NONE);
        if (conn != NULL) {
            csp_send(conn, cspPkt, 0);
            csp_close(conn);
        } else {
            /* Connection unavailable — free the buffer to avoid a CSP buffer leak */
            csp_buffer_free(cspPkt);
            printToTerminal("CSP Tx: connect failed, packet dropped\n");
        }
    }
}
