#ifndef NSP_SLIP_H
#define NSP_SLIP_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* Maximum data payload for the star tracker application process (ICD section 7.2) */
#define NSP_MAX_DATA_APP    1028
/* Maximum total NSP message length (without SLIP overhead) */
#define NSP_MAX_MSG_APP     (5 + NSP_MAX_DATA_APP)  /* 1033 bytes */

/* SLIP special characters per RFC 1055 */
#define SLIP_FEND           0xC0
#define SLIP_FESC           0xDB
#define SLIP_TFEND          0xDC
#define SLIP_TFESC          0xDD

/* Received NSP message */
typedef struct {
    uint8_t dest;               /* Destination address */
    uint8_t src;                /* Source address */
    uint8_t control;            /* Command code & flags */
    const uint8_t *data;        /* Data payload, held in the decoder's buffer */
    uint16_t data_len;          /* Length of data in bytes */
} nsp_message_t;

/* NSP control byte bit definitions (ICD 6.3.5, Table 11) */
#define NSP_CTRL_PF             (1 << 7)   /* "Poll/Final" bit */
#define NSP_CTRL_B              (1 << 6)   /* "B" bit, copied unchanged from command to reply */
#define NSP_CTRL_ACK            (1 << 5)   /* "ACK" bit: set in replies = command executed */
#define NSP_CTRL_CMD_MASK       0x1F        /* Command code bits */

/* ----- SLIP decoder state (use one instance per UART) ----- */
typedef struct {
    uint8_t buf[NSP_MAX_MSG_APP];
    size_t  idx;
    bool    escape;   /* true if previous byte was FESC */
    bool    overflow; /* true if the current frame is too long to be valid */
} nsp_slip_decoder_t;

/* ---- API ---- */

/* Initialise SLIP decoder */
void nsp_slip_decoder_init(nsp_slip_decoder_t *dec);

/* Feed one received byte into the decoder.
   Returns true and fills in msg when the byte completes a valid NSP message.
   msg->data is only valid until the next byte is decoded; copy if needed. */
bool nsp_slip_decode_byte(nsp_slip_decoder_t *dec, uint8_t b, nsp_message_t *msg);

/* Hardware‑specific function that transmits a byte buffer. Returns false on failure. */
typedef bool (*nsp_send_func_t)(void *context, const uint8_t *buf, size_t len);

/* Build a complete NSP message and send it as a SLIP‑encoded frame.
   send_func is called several times per frame, and is passed context unchanged.
   Returns false if data_len is over NSP_MAX_DATA_APP or send_func fails. */
bool nsp_slip_send(uint8_t dest, uint8_t src, uint8_t control,
                   const uint8_t *data, uint16_t data_len,
                   nsp_send_func_t send_func, void *context);

/* Compute NSP 16‑bit CRC (CCITT polynomial, LSB first) */
uint16_t nsp_crc16(const uint8_t *buf, size_t len);

#endif /* NSP_SLIP_H */
