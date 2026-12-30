//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// File Description:
//  Driver for a full-duplex RS-485 port on one of the MSS UARTs.
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

#include "drivers/protocol/rs485.h"

#include <FreeRTOS-Kernel/include/task.h>

#define BITS_PER_BYTE 10  // Start bit + 8 data bits + stop bit.
#define TX_TIMEOUT_MARGIN_MS 20

// The UART driver only passes the UART to the receive handler, so keep track of which port owns each one.
static rs485_port_t *uart_owner[2];

static rs485_port_t **owner_of(const mss_uart_instance_t *uart)
{
    return &uart_owner[(uart == &g_mss_uart1) ? 1 : 0];
}

static void rx_handler(mss_uart_instance_t *uart)
{
    rs485_port_t *port = *owner_of(uart);
    BaseType_t task_woken = pdFALSE;
    uint8_t data[16];  // The size of the UART's receive FIFO.

    size_t len = MSS_UART_get_rx(uart, data, sizeof(data));
    port->line_errors |= MSS_UART_get_rx_status(uart);

    for (size_t i = 0; i < len; i++) {
        if (xQueueSendFromISR(port->rx_queue, &data[i], &task_woken) != pdTRUE) {
            port->rx_dropped++;
        }
    }
    portYIELD_FROM_ISR(task_woken);
}

static void configure_uart(mss_uart_instance_t *uart, uint32_t baud_rate)
{
    MSS_UART_init(uart, baud_rate, MSS_UART_DATA_8_BITS | MSS_UART_NO_PARITY | MSS_UART_ONE_STOP_BIT);

    // The receive handler uses the FreeRTOS API, so its priority must not be above configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY.
    NVIC_SetPriority(uart->irqn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
    MSS_UART_set_rx_handler(uart, rx_handler, MSS_UART_FIFO_SINGLE_BYTE);
}

bool rs485_init(rs485_port_t *port, mss_uart_instance_t *uart, uint32_t baud_rate)
{
    if (port->rx_queue == NULL) {
        port->rx_queue = xQueueCreate(RS485_RX_BUFFER_SIZE, sizeof(uint8_t));
        if (port->rx_queue == NULL) {
            return false;
        }
    }

    port->uart = uart;
    port->rx_dropped = 0;
    port->line_errors = 0;
    *owner_of(uart) = port;

    configure_uart(uart, baud_rate);
    rs485_flush_rx(port);
    return true;
}

bool rs485_write(rs485_port_t *port, const uint8_t *data, size_t len)
{
    if (len == 0) {
        return true;
    }

    const uint32_t baud_rate = port->uart->baudrate;
    const TickType_t limit = pdMS_TO_TICKS((len * BITS_PER_BYTE * 1000U) / baud_rate + TX_TIMEOUT_MARGIN_MS);
    const TickType_t start = xTaskGetTickCount();

    MSS_UART_irq_tx(port->uart, data, len);
    while (!MSS_UART_tx_complete(port->uart)) {
        if ((xTaskGetTickCount() - start) > limit) {
            // Reset the UART so that its interrupt stops using the caller's buffer. MSS_UART_disable_irq() is not used
            // because it also enables every interrupt in the UART's IEM register.
            configure_uart(port->uart, baud_rate);
            return false;
        }
        vTaskDelay(1);
    }
    return true;
}

size_t rs485_read(rs485_port_t *port, uint8_t *data, size_t len, TickType_t timeout)
{
    size_t count = 0;

    // Only wait for the first byte.
    while ((count < len) && (xQueueReceive(port->rx_queue, &data[count], (count == 0) ? timeout : 0) == pdTRUE)) {
        count++;
    }
    return count;
}

void rs485_flush_rx(rs485_port_t *port)
{
    xQueueReset(port->rx_queue);
}
