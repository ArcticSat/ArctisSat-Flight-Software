//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// File Description:
//  Functions for Rocket Lab ST16
//
// History
// 2026-08-06 Riley Sweeney
// - Created
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

#include "drivers/ST_16_driver.h"

#include <FreeRTOS-Kernel/include/FreeRTOS.h>
#include <FreeRTOS-Kernel/include/task.h>

#include <string.h>

/* The ICD does not say how long the application takes to start */
#define APP_START_ATTEMPTS   10
#define APP_START_RETRY_MS   100

/* ------- Initialisation ------- */
void st_set_address(st_driver_t *drv, uint8_t supervisor_addr)
{
    drv->st_supervisor_addr = supervisor_addr;
    drv->st_functional_addr = supervisor_addr + 1;
}

void st_init(st_driver_t *drv, rs485_port_t *port,
             uint8_t my_addr, uint8_t supervisor_addr)
{
    drv->port        = port;
    drv->my_nsp_addr = my_addr;
    drv->last_sent   = false;
    st_set_address(drv, supervisor_addr);
    nsp_slip_decoder_init(&drv->slip_dec);
}

/* ------- Sending commands and receiving replies ------- */
static bool send_to_port(void *context, const uint8_t *buf, size_t len)
{
    return rs485_write((rs485_port_t *)context, buf, len);
}

void st_send_command(st_driver_t *drv,
                     uint8_t dest, st_command_code_t cmd,
                     const uint8_t *data, uint16_t data_len,
                     bool poll)
{
    uint8_t control = (uint8_t)(cmd & NSP_CTRL_CMD_MASK);
    if (poll)
        control |= NSP_CTRL_PF;

    rs485_flush_rx(drv->port);
    nsp_slip_decoder_init(&drv->slip_dec);

    drv->last_dest = dest;
    drv->last_cmd  = control & NSP_CTRL_CMD_MASK;
    drv->last_sent = nsp_slip_send(dest, drv->my_nsp_addr, control, data, data_len,
                                   send_to_port, drv->port);
}

static bool is_expected_reply(const st_driver_t *drv, const nsp_message_t *msg)
{
    return msg->src == drv->last_dest &&
           msg->dest == drv->my_nsp_addr &&
           (msg->control & NSP_CTRL_CMD_MASK) == drv->last_cmd;
}

st_status_t st_wait_reply(st_driver_t *drv, nsp_message_t *reply, uint32_t timeout_ms)
{
    const TickType_t timeout = pdMS_TO_TICKS(timeout_ms);
    const TickType_t start = xTaskGetTickCount();
    TickType_t elapsed = 0;
    uint8_t b;

    if (!drv->last_sent)
        return ST_ERR_TX;

    /* Read one byte at a time, so that a following message stays in the port's buffer */
    while (elapsed <= timeout && rs485_read(drv->port, &b, 1, timeout - elapsed) == 1) {
        if (nsp_slip_decode_byte(&drv->slip_dec, b, reply) && is_expected_reply(drv, reply))
            return (reply->control & NSP_CTRL_ACK) ? ST_OK : ST_ERR_NACK;
        elapsed = xTaskGetTickCount() - start;
    }
    return ST_ERR_TIMEOUT;
}

st_status_t st_find_address(st_driver_t *drv, uint32_t timeout_ms)
{
    /* 0x0E first: that is the address this harness answers on (see the header) */
    static const uint8_t addresses[] = { ST_SUPERVISOR_ADDR_RX1_TX0, ST_SUPERVISOR_ADDR_RX0_TX1 };
    const uint8_t original = drv->st_supervisor_addr;
    st_status_t status = ST_ERR_TIMEOUT;
    nsp_message_t reply;

    for (size_t i = 0; i < (sizeof(addresses) / sizeof(addresses[0])); i++) {
        st_set_address(drv, addresses[i]);
        st_ping(drv, drv->st_supervisor_addr);
        status = st_wait_reply(drv, &reply, timeout_ms);
        if (status == ST_OK)
            return ST_OK;
    }
    st_set_address(drv, original);
    return status;
}

st_status_t st_start_application(st_driver_t *drv, uint32_t timeout_ms)
{
    nsp_message_t reply;

    /* READ TIME is rejected by the bootloader but accepted by the application (Table 29) */
    st_read_time(drv);
    st_status_t status = st_wait_reply(drv, &reply, timeout_ms);
    if (status != ST_ERR_NACK)
        return status;

    st_init_run(drv, drv->st_supervisor_addr, ST_SUPERVISOR_APP_ADDR);
    status = st_wait_reply(drv, &reply, timeout_ms);
    if (status != ST_OK)
        return status;

    for (int i = 0; i < APP_START_ATTEMPTS; i++) {
        vTaskDelay(pdMS_TO_TICKS(APP_START_RETRY_MS));
        st_read_time(drv);
        status = st_wait_reply(drv, &reply, timeout_ms);
        if (status == ST_OK)
            break;
    }
    return status;
}

/* ------- Convenience wrappers ------- */
void st_ping(st_driver_t *drv, uint8_t dest)
{
    st_send_command(drv, dest, ST_CMD_PING, NULL, 0, true);
}

void st_init_reboot(st_driver_t *drv, uint8_t dest)
{
    st_send_command(drv, dest, ST_CMD_INIT, NULL, 0, true);
}

void st_init_run(st_driver_t *drv, uint8_t dest, uint32_t address)
{
    uint8_t data[4];
    data[0] = address & 0xFF;
    data[1] = (address >> 8) & 0xFF;
    data[2] = (address >> 16) & 0xFF;
    data[3] = (address >> 24) & 0xFF;
    st_send_command(drv, dest, ST_CMD_INIT, data, 4, true);
}

void st_peek(st_driver_t *drv, uint8_t dest, uint32_t address, uint8_t len)
{
    /* Short PEEK format (ICD Table 21): 32-bit LE address + 1-byte length. */
    uint8_t data[5];
    data[0] = address & 0xFF;
    data[1] = (address >> 8) & 0xFF;
    data[2] = (address >> 16) & 0xFF;
    data[3] = (address >> 24) & 0xFF;
    data[4] = len;
    st_send_command(drv, dest, ST_CMD_PEEK, data, 5, true);
}

void st_go(st_driver_t *drv, uint8_t go_code)
{
    st_send_command(drv, drv->st_supervisor_addr, ST_CMD_GO, &go_code, 1, true);
}

void st_read_result_short(st_driver_t *drv, uint16_t result_addr, uint8_t len)
{
    uint8_t data[3];
    data[0] = result_addr & 0xFF;
    data[1] = (result_addr >> 8) & 0xFF;
    data[2] = len;   // 0 = 256
    st_send_command(drv, drv->st_supervisor_addr, ST_CMD_READ_RESULT, data, 3, true);
}

void st_read_result_long(st_driver_t *drv, uint16_t result_addr, uint16_t len)
{
    uint8_t data[4];
    data[0] = result_addr & 0xFF;
    data[1] = (result_addr >> 8) & 0xFF;
    data[2] = len & 0xFF;
    data[3] = (len >> 8) & 0xFF;
    st_send_command(drv, drv->st_supervisor_addr, ST_CMD_READ_RESULT, data, 4, true);
}

void st_read_edac_short(st_driver_t *drv, uint16_t edac_addr, uint8_t len)
{
    uint8_t data[3];
    data[0] = edac_addr & 0xFF;
    data[1] = (edac_addr >> 8) & 0xFF;
    data[2] = len;
    st_send_command(drv, drv->st_supervisor_addr, ST_CMD_READ_EDAC, data, 3, true);
}

void st_read_edac_long(st_driver_t *drv, uint16_t edac_addr, uint16_t len)
{
    uint8_t data[4];
    data[0] = edac_addr & 0xFF;
    data[1] = (edac_addr >> 8) & 0xFF;
    data[2] = len & 0xFF;
    data[3] = (len >> 8) & 0xFF;
    st_send_command(drv, drv->st_supervisor_addr, ST_CMD_READ_EDAC, data, 4, true);
}

void st_write_edac(st_driver_t *drv, uint16_t edac_addr, const uint8_t *wdata, uint16_t len)
{
    /* Command data = address (2 bytes) + payload */
    uint8_t data[2 + len];
    data[0] = edac_addr & 0xFF;
    data[1] = (edac_addr >> 8) & 0xFF;
    memcpy(&data[2], wdata, len);
    st_send_command(drv, drv->st_supervisor_addr, ST_CMD_WRITE_EDAC, data, 2 + len, true);
}

void st_combination(st_driver_t *drv, uint8_t go_code, uint32_t bitmap)
{
    uint8_t data[4];
    data[0] = go_code;
    data[1] = bitmap & 0xFF;
    data[2] = (bitmap >> 8) & 0xFF;
    data[3] = (bitmap >> 16) & 0xFF;
    st_send_command(drv, drv->st_supervisor_addr, ST_CMD_COMBINATION, data, 4, true);
    /* Note: reply may be multiple messages; use reply callback to collect */
}

void st_image(st_driver_t *drv, uint8_t dest, const uint8_t *data, uint16_t len)
{
    /* IMAGE is accepted by the functional processor in Application state only
       (ICD 6.5.16); byte 0 of the data field is the subcommand of Table 118. */
    st_send_command(drv, dest, ST_CMD_IMAGE, data, len, true);
}

void st_read_time(st_driver_t *drv)
{
    st_send_command(drv, drv->st_supervisor_addr, ST_CMD_READ_TIME, NULL, 0, true);
}

void st_write_time(st_driver_t *drv, const uint8_t time_us_since_j2000[7])
{
    st_send_command(drv, drv->st_supervisor_addr, ST_CMD_WRITE_TIME,
                    time_us_since_j2000, 7, true);
}

void st_write_keps(st_driver_t *drv,
                   float e, float i, float raan, float argp,
                   float mean_motion, const uint8_t time_perigee[7])
{
    uint8_t data[27];
    /* Floats in little-endian */
    memcpy(&data[0],  &e, 4);
    memcpy(&data[4],  &i, 4);
    memcpy(&data[8],  &raan, 4);
    memcpy(&data[12], &argp, 4);
    memcpy(&data[16], &mean_motion, 4);
    memcpy(&data[20], time_perigee, 7);  /* 56-bit time */
    st_send_command(drv, drv->st_supervisor_addr, ST_CMD_WRITE_KEPS, data, sizeof(data), true);
}
