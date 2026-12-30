//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// File Description:
//  Functions for NSP SLIP protocol used by Rocket Lab ST16
//
// History
// 2026-08-06 Riley Sweeney
// - Created
//-------------------------------------------------------------------------------------------------------------------------------------------------------------


#include "drivers/protocol/nsp_slip.h"

/* ---------------------------------------------------------------
   CRC-16 as specified in Section 6.3.7 (same polynomial, LSB first)
   --------------------------------------------------------------- */
#define POLY 0x8408  /* bits reversed for LSB first */

static uint16_t crc16_update(uint16_t crc, const uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        uint8_t ch = buf[i];
        for (int j = 0; j < 8; j++) {
            if ((ch ^ crc) & 0x01)
                crc = (crc >> 1) ^ POLY;
            else
                crc >>= 1;
            ch >>= 1;
        }
    }
    return crc;
}

uint16_t nsp_crc16(const uint8_t *buf, size_t len)
{
    return crc16_update(0xFFFF, buf, len);
}

/* ---------------------------------------------------------------
   SLIP decoder
   --------------------------------------------------------------- */
void nsp_slip_decoder_init(nsp_slip_decoder_t *dec)
{
    dec->idx = 0;
    dec->escape = false;
    dec->overflow = false;
}

/* Check the frame that has just ended, and fill in msg if it is a valid NSP message */
static bool parse_frame(const nsp_slip_decoder_t *dec, nsp_message_t *msg)
{
    if (dec->overflow || dec->idx < 5)
        return false;

    uint16_t received_crc = (dec->buf[dec->idx - 1] << 8) |
                            dec->buf[dec->idx - 2];
    if (received_crc != nsp_crc16(dec->buf, dec->idx - 2))
        return false;

    msg->dest     = dec->buf[0];
    msg->src      = dec->buf[1];
    msg->control  = dec->buf[2];
    msg->data     = &dec->buf[3];
    msg->data_len = dec->idx - 5;  /* header and CRC are not data */
    return true;
}

bool nsp_slip_decode_byte(nsp_slip_decoder_t *dec, uint8_t b, nsp_message_t *msg)
{
    if (b == SLIP_FEND) {
        bool valid = parse_frame(dec, msg);
        nsp_slip_decoder_init(dec);  /* does not touch dec->buf, so msg->data stays valid */
        return valid;
    }

    if (dec->escape) {
        /* Translate escaped byte */
        if (b == SLIP_TFEND)      b = SLIP_FEND;
        else if (b == SLIP_TFESC) b = SLIP_FESC;
        dec->escape = false;
    } else if (b == SLIP_FESC) {
        dec->escape = true;
        return false;
    }

    if (dec->idx < sizeof(dec->buf))
        dec->buf[dec->idx++] = b;
    else
        dec->overflow = true;
    return false;
}

/* ---------------------------------------------------------------
   SLIP encoder & sender
   --------------------------------------------------------------- */

/* Frames are sent in small chunks, so that a task does not need stack space for a whole frame */
typedef struct {
    uint8_t buf[64];
    size_t idx;
    nsp_send_func_t send_func;
    void *context;
    bool ok;
} slip_encoder_t;

static void flush_chunk(slip_encoder_t *enc)
{
    if (enc->ok && enc->idx > 0)
        enc->ok = enc->send_func(enc->context, enc->buf, enc->idx);
    enc->idx = 0;
}

static void put_raw(slip_encoder_t *enc, uint8_t b)
{
    enc->buf[enc->idx++] = b;
    if (enc->idx == sizeof(enc->buf))
        flush_chunk(enc);
}

static void put_escaped(slip_encoder_t *enc, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        if (data[i] == SLIP_FEND) {
            put_raw(enc, SLIP_FESC);
            put_raw(enc, SLIP_TFEND);
        } else if (data[i] == SLIP_FESC) {
            put_raw(enc, SLIP_FESC);
            put_raw(enc, SLIP_TFESC);
        } else {
            put_raw(enc, data[i]);
        }
    }
}

bool nsp_slip_send(uint8_t dest, uint8_t src, uint8_t control,
                   const uint8_t *data, uint16_t data_len,
                   nsp_send_func_t send_func, void *context)
{
    if (data_len > NSP_MAX_DATA_APP)
        return false;

    const uint8_t header[3] = { dest, src, control };
    uint16_t crc = nsp_crc16(header, sizeof(header));
    crc = crc16_update(crc, data, data_len);
    const uint8_t crc_bytes[2] = { crc & 0xFF, crc >> 8 };  /* little endian */

    slip_encoder_t enc = { .send_func = send_func, .context = context, .ok = true };
    put_raw(&enc, SLIP_FEND);
    put_escaped(&enc, header, sizeof(header));
    put_escaped(&enc, data, data_len);
    put_escaped(&enc, crc_bytes, sizeof(crc_bytes));
    put_raw(&enc, SLIP_FEND);
    flush_chunk(&enc);
    return enc.ok;
}
