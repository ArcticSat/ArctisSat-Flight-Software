#ifndef RTOSDEMO_INCLUDE_UART_H_
#define RTOSDEMO_INCLUDE_UART_H_
//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// File Description:
//  UART tasks and functions for the project. Created using the demo project given as a starting point:
//	- https://www.digikey.com/eewiki/display/microcontroller/Getting+Started+with+the+Microsemi+SmartFusion+2+Maker-Board
//
// History
// 2019-01-16 by Tamkin Rahman and Joseph Howarth
// - Removed UART1 and IoT node code.
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

/*
 * uart.h
 *
 *  Created on: Oct 26, 2017
 *      Author: Taylor
 */

#include "drivers/mss_uart/mss_uart.h"
#include <FreeRTOS-Kernel/include/FreeRTOS.h>
#include <FreeRTOS-Kernel/include/task.h>

volatile uint8_t uart0buffer[256];
volatile size_t uxUART0UnreadBytes;


void vInitializeUARTs(uint32_t baud0);
void vTaskUARTBridge(void *pvParameters);
void prvUARTSend(mss_uart_instance_t *pxUART, const uint8_t *pcBuffer, size_t xBufferLength);

/* Internal ISR callback — file-scope in uart.c but must be forward-declared
 * before vInitializeUARTs() calls MSS_UART_set_rx_handler().
 * Not intended for use outside uart.c. */
static void prvUARTRxNotificationHandler(mss_uart_instance_t *pxUART);
static void prvProcessUART0(uint8_t *pcBuffer, uint32_t ulNumBytes);

/**
 * @brief Register the FreeRTOS task handle that the UART0 ISR should notify
 *        when new bytes arrive.  Must be called before the scheduler starts.
 *
 * @param task  Handle of the commsReceiverTask.
 */
void setTaskToNotify(TaskHandle_t task);

#endif /* RTOSDEMO_INCLUDE_UART_H_ */
