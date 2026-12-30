#ifndef RS485_H
#define RS485_H
//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// File Description:
//  Driver for a full-duplex RS-485 port on one of the MSS UARTs.
//
//  The transceiver must have its driver and receiver permanently enabled, like U18 (ADM2463E) on the CDH board, so there is no direction control here.
//  A half-duplex transceiver such as U17 (ADM2461E) also needs its DE and nRE pins switched around each write, which this driver does not do.
//
//  Each port must be used by one task at a time.
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

#include <FreeRTOS-Kernel/include/FreeRTOS.h>
#include <FreeRTOS-Kernel/include/queue.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "drivers/mss_uart/mss_uart.h"

// Bytes buffered between the receive interrupt and rs485_read(). 512 bytes is 44 ms of continuous data at 115200 baud.
#define RS485_RX_BUFFER_SIZE 512

// Must be zero-initialized (e.g. static) before the first call to rs485_init().
typedef struct {
    mss_uart_instance_t *uart;
    QueueHandle_t rx_queue;
    volatile uint32_t rx_dropped;  // Bytes lost because the receive buffer was full.
    volatile uint8_t line_errors;  // MSS_UART_*_ERROR bits seen since rs485_init().
} rs485_port_t;

// Set up the UART (8 data bits, no parity, 1 stop bit) and start receiving. The port takes over the UART's receive interrupt.
// Returns false if the receive buffer could not be allocated.
bool rs485_init(rs485_port_t *port, mss_uart_instance_t *uart, uint32_t baud_rate);

// Send len bytes, blocking the calling task until the last stop bit has left the UART. The scheduler must be running.
// Returns false if the UART did not finish in time, in which case it has been reset.
bool rs485_write(rs485_port_t *port, const uint8_t *data, size_t len);

// Wait up to timeout ticks for data, then return what has arrived, up to len bytes. Returns the number of bytes read, or 0 on timeout.
size_t rs485_read(rs485_port_t *port, uint8_t *data, size_t len, TickType_t timeout);

// Discard all received data that has not been read yet.
void rs485_flush_rx(rs485_port_t *port);

#endif  // RS485_H
