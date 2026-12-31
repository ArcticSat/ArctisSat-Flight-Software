#ifndef STAR_TRACKER_DRIVER_H
#define STAR_TRACKER_DRIVER_H

#include <stdint.h>
#include <stdbool.h>
#include "protocol/nsp_slip.h"
#include "protocol/rs485.h"

/* ------ Default addresses (can be changed at runtime through st_driver_t) ------ */
/*
 * Supervisor NSP addresses (ICD 6.3.4, Table 9). The address selects which
 * ports a command is received on and which port the reply leaves on:
 *
 *   0x08 : commands in on RS485-1, replies out on RS485-1  (half duplex)
 *   0x0A : commands in on RS485-0, replies out on RS485-0  (half duplex)
 *   0x0C : commands in on RS485-0, replies out on RS485-1  (full duplex)
 *   0x0E : commands in on RS485-1, replies out on RS485-0  (full duplex)
 *
 * Bench measurement (22 Dec): the tracker answers on 0x0E and keeps answering
 * there for the rest of the session, so commands go in on tracker RS485-1 and
 * replies come out on tracker RS485-0 - i.e. this harness has our TX wired to
 * tracker RS485-1 and our RX wired to tracker RS485-0. 0x0E is therefore the
 * first address probed (see st_find_address() in ST_16_driver.c) and the
 * fallback used when probing is disabled; the remaining three are Table 9
 * fallbacks for a differently wired harness. st16_test.c still runs its own
 * sweep over all four so the bench log shows which of them answer.
 *
 * The functional processor address is always supervisor + 1 (Table 10):
 * 0x08 -> 0x09, 0x0A -> 0x0B, 0x0C -> 0x0D, 0x0E -> 0x0F.
 */

#define ST_SUPERVISOR_ADDR_RX1_TX1    0x08   /* Commands and replies on RS485-1 (half duplex) */
#define ST_SUPERVISOR_ADDR_RX0_TX0    0x0A   /* Commands and replies on RS485-0 (half duplex) */
#define ST_SUPERVISOR_ADDR_RX0_TX1    0x0C   /* Commands on RS485-0, replies on RS485-1 (full duplex) */
#define ST_SUPERVISOR_ADDR_RX1_TX0    0x0E   /* Commands on RS485-1, replies on RS485-0 (full duplex) */

#define ST_SUPERVISOR_ADDR_DEFAULT    ST_SUPERVISOR_ADDR_RX1_TX0
#define ST_FUNCTIONAL_ADDR_DEFAULT    0x0F   /* Derived from supervisor, Table 10 */

/* Address of the supervisor program: the INIT payload that leaves the bootloader
   (ICD Tables 12/17). st16_test.c sends the same value as ST16_TEST_INIT_IDLE_ADDR,
   so the two must stay in step. Only st_start_application() uses it; the test does
   its own INIT. */
#define ST_SUPERVISOR_APP_ADDR        0x00002000UL

/* ------ Command codes (Table 29) ------ */
typedef enum {
    ST_CMD_PING         = 0x00,
    ST_CMD_INIT         = 0x01,
    ST_CMD_PEEK         = 0x02,
    ST_CMD_POKE         = 0x03,
    ST_CMD_DIAGNOSTIC   = 0x04,
    ST_CMD_STORE        = 0x05,
    ST_CMD_CRC          = 0x06,   /* supervisor only */
    ST_CMD_FLASH        = 0x06,   /* functional only */
    ST_CMD_READ_FILE    = 0x07,
    ST_CMD_WRITE_FILE   = 0x08,
    ST_CMD_READ_EDAC    = 0x09,
    ST_CMD_WRITE_EDAC   = 0x0A,
    ST_CMD_GO           = 0x0B,
    ST_CMD_GATHER_RESULT= 0x0C,
    ST_CMD_READ_RESULT  = 0x0D,
    ST_CMD_IMAGE        = 0x10,
    ST_CMD_COMBINATION  = 0x12,
    ST_CMD_READ_TIME    = 0x13,
    ST_CMD_WRITE_TIME   = 0x14,
    ST_CMD_WRITE_KEPS   = 0x15
} st_command_code_t;

typedef enum {
    ST_OK = 0,
    ST_ERR_TIMEOUT,   /* No valid reply arrived in time */
    ST_ERR_NACK,      /* The star tracker replied that it cannot execute the command */
    ST_ERR_TX         /* The command could not be sent */
} st_status_t;

/* ------ Context structure ------ */
typedef struct {
    rs485_port_t *port;
    nsp_slip_decoder_t slip_dec;
    uint8_t my_nsp_addr;              /* our address (e.g., flight computer) */
    uint8_t st_supervisor_addr;
    uint8_t st_functional_addr;       /* always the supervisor address + 1 (Table 24) */
    /* Last command sent, used to recognise its reply */
    uint8_t last_dest;
    uint8_t last_cmd;
    bool last_sent;
} st_driver_t;

/* ------ API ------
   The star tracker only speaks when spoken to, so every exchange is a command
   followed by its reply:

       st_read_time(&drv);
       status = st_wait_reply(&drv, &reply, 500);

   A driver must only be used by one task at a time. */

/* Initialise the driver on a port that rs485_init() has already set up */
void st_init(st_driver_t *drv, rs485_port_t *port,
             uint8_t my_addr, uint8_t supervisor_addr);

/* Point the driver at another supervisor address, e.g. the one that answered a
   ping sweep. The functional processor address follows it (supervisor + 1). */
void st_set_address(st_driver_t *drv, uint8_t supervisor_addr);

/* Wait for the reply to the last command. On ST_OK and ST_ERR_NACK, reply holds
   the message, and reply->data is valid until the next call to the driver.
   READ RESULT and COMBINATION can send several messages: call this again until
   reply->control has NSP_CTRL_PF set. */
st_status_t st_wait_reply(st_driver_t *drv, nsp_message_t *reply, uint32_t timeout_ms);

/* Find which way round the two RS485 pairs are wired by pinging both full-duplex
   addresses, and use the one that answers. timeout_ms applies to each ping. */
st_status_t st_find_address(st_driver_t *drv, uint32_t timeout_ms);

/* The star tracker powers up in its bootloader, which only accepts a few commands.
   Start the application program, unless it is already running. The star tracker
   then only answers the current supervisor address until it is reset. */
st_status_t st_start_application(st_driver_t *drv, uint32_t timeout_ms);

/* Generic command sender (poll = true -> expects reply, final flag).
   Discards any unread reply to an earlier command. */
void st_send_command(st_driver_t *drv,
                     uint8_t dest, st_command_code_t cmd,
                     const uint8_t *data, uint16_t data_len,
                     bool poll);

/* ------ Convenience command wrappers ------ */

/* PING – returns human-readable string */
void st_ping(st_driver_t *drv, uint8_t dest);

/* INIT – reboot (no data) or run program at address (4 bytes LE) */
void st_init_reboot(st_driver_t *drv, uint8_t dest);
void st_init_run(st_driver_t *drv, uint8_t dest, uint32_t address);

/* PEEK – short form (ICD Table 21/23): 4-byte LE address + 1-byte length
   (length 0 = 256 bytes). Reply carries the 4-byte address followed by the
   data. The supervisor accepts any length/alignment; the functional processor
   only accepts 1 byte (any address), 2 bytes (even address) and 4N bytes
   (32-bit aligned address). */
void st_peek(st_driver_t *drv, uint8_t dest, uint32_t address, uint8_t len);

/* GO – transition states (GO code byte) */
void st_go(st_driver_t *drv, uint8_t go_code);

/* READ RESULT – short (result_addr, len) or long (result_addr, 16-bit len) */
void st_read_result_short(st_driver_t *drv, uint16_t result_addr, uint8_t len);
void st_read_result_long (st_driver_t *drv, uint16_t result_addr, uint16_t len);

/* READ EDAC */
void st_read_edac_short(st_driver_t *drv, uint16_t edac_addr, uint8_t len);
void st_read_edac_long (st_driver_t *drv, uint16_t edac_addr, uint16_t len);

/* WRITE EDAC */
void st_write_edac(st_driver_t *drv, uint16_t edac_addr, const uint8_t *data, uint16_t len);

/* COMBINATION (one-shot GO + result) */
void st_combination(st_driver_t *drv, uint8_t go_code, uint32_t bitmap);

/* IMAGE (ICD 6.5.16) – functional processor only, Application state only.
   The first byte of the data field selects the subcommand (Table 118:
   0 draw rectangle, 1 rectangular poke, 2 draw ellipse, 3 blank image
   buffer, 4 sequenced poke); the reply echoes the subcommand. */
void st_image(st_driver_t *drv, uint8_t dest, const uint8_t *data, uint16_t len);

/* READ TIME / WRITE TIME */
void st_read_time(st_driver_t *drv);
void st_write_time(st_driver_t *drv, const uint8_t time_us_since_j2000[7]);

/* WRITE KEPS (6 floats + 7-byte time) – see Section 6.5.20 */
void st_write_keps(st_driver_t *drv,
                   float e, float i, float raan, float argp,
                   float mean_motion, const uint8_t time_perigee[7]);

#endif /* STAR_TRACKER_DRIVER_H */
