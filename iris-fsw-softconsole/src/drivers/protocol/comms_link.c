//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// File Description:
//  COMMS-CDH serial link: COBS framing, CRC and Space Packet parsing (COMMS-CDH Link ICD, Draft D).
//  No RTOS or hardware dependencies; unit-tested on the host by tools/test_comms_link.c.
//
// History
// 2026-12 by Brendan
// - Created.
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

#include <string.h>
#include "drivers/protocol/comms_link.h"

uint16_t clink_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

size_t clink_cobs_encode(const uint8_t *in, size_t len, uint8_t *out)
{
    size_t  read = 0;
    size_t  write = 1;
    size_t  code_pos = 0;
    uint8_t code = 1;

    while (read < len) {
        if (in[read] == 0) {
            out[code_pos] = code;
            code_pos = write++;
            code = 1;
            read++;
        } else {
            out[write++] = in[read++];
            code++;
            if (code == 0xFF) {
                out[code_pos] = code;
                code_pos = write++;
                code = 1;
            }
        }
    }
    out[code_pos] = code;
    return write;
}

int clink_cobs_decode(const uint8_t *in, size_t len, uint8_t *out, size_t out_max)
{
    size_t read = 0;
    size_t write = 0;

    while (read < len) {
        uint8_t code = in[read];
        if (code == 0) return -1;                       // zeros never appear inside a frame
        if (read + code > len) {
            // The last group may be cut short only if it is exactly the final group; anything
            // else is a malformed frame.
            return -1;
        }
        read++;
        for (uint8_t i = 1; i < code; i++) {
            if (in[read] == 0) return -1;
            if (write >= out_max) return -1;
            out[write++] = in[read++];
        }
        if (code != 0xFF && read != len) {
            if (write >= out_max) return -1;
            out[write++] = 0;
        }
    }
    return (int)write;
}

size_t clink_build(uint8_t type, uint8_t seq, uint16_t apid,
                   const uint8_t *data, uint16_t len,
                   uint8_t *wire, size_t wire_max)
{
    // The body is assembled at the end of the wire buffer and encoded towards its start, so no
    // second 1 KB buffer is needed. COBS output never overtakes its unread input when the body
    // starts at least (overhead + 1) octets later, which this layout guarantees.
    size_t body_len = CLINK_HDR_LEN + (size_t)len + CLINK_CRC_LEN;
    size_t enc_max = CLINK_COBS_MAX(body_len);

    if (len > CLINK_DATA_MAX) return 0;
    if (wire_max < enc_max + 2u) return 0;

    uint8_t *body = wire + wire_max - body_len;
    body[0] = type;
    body[1] = seq;
    clink_put_u16(&body[2], (uint16_t)(apid & 0x07FFu));
    clink_put_u16(&body[4], len);
    if (len) memmove(&body[CLINK_HDR_LEN], data, len);
    clink_put_u16(&body[CLINK_HDR_LEN + len], clink_crc16(body, CLINK_HDR_LEN + len));

    wire[0] = 0x00;
    size_t enc_len = clink_cobs_encode(body, body_len, &wire[1]);
    wire[1 + enc_len] = 0x00;
    return enc_len + 2u;
}

void clink_rx_reset(clink_rx_t *rx)
{
    rx->len = 0;
    rx->overflow = 0;
}

int clink_rx_byte(clink_rx_t *rx, uint8_t b)
{
    if (b == 0x00) {
        int complete = (rx->len > 0 && !rx->overflow);
        if (!complete) clink_rx_reset(rx);              // empty message or overflow: drop
        return complete;                                // caller parses, then calls clink_rx_reset()
    }
    if (rx->overflow) return 0;
    if (rx->len >= sizeof(rx->buf)) {
        rx->overflow = 1;
        return 0;
    }
    rx->buf[rx->len++] = b;
    return 0;
}

int clink_parse(const uint8_t *enc, size_t enc_len,
                uint8_t *scratch, size_t scratch_max, clink_msg_t *out)
{
    int n = clink_cobs_decode(enc, enc_len, scratch, scratch_max);
    if (n < (int)(CLINK_HDR_LEN + CLINK_CRC_LEN)) return -1;

    uint16_t len = clink_get_u16(&scratch[4]);
    if ((size_t)n != CLINK_HDR_LEN + (size_t)len + CLINK_CRC_LEN) return -1;
    if (clink_crc16(scratch, CLINK_HDR_LEN + len) != clink_get_u16(&scratch[CLINK_HDR_LEN + len])) return -1;

    out->type = scratch[0];
    out->seq  = scratch[1];
    out->apid = clink_get_u16(&scratch[2]);
    out->len  = len;
    out->data = &scratch[CLINK_HDR_LEN];
    return 0;
}

int clink_parse_tc(const uint8_t *pkt, uint16_t len, clink_tc_t *out)
{
    if (len < CLINK_SP_HDR_LEN + CLINK_TC_MIN_DATA) return -1;

    uint16_t w0 = clink_get_u16(&pkt[0]);
    uint16_t w1 = clink_get_u16(&pkt[2]);
    uint16_t w2 = clink_get_u16(&pkt[4]);

    if ((w0 >> 13) != 0) return -1;                     // version 0
    if (((w0 >> 12) & 1u) != 1u) return -1;             // type 1 = TC
    if ((uint32_t)w2 + 1u + CLINK_SP_HDR_LEN != len) return -1;

    out->apid      = w0 & 0x07FFu;
    out->seq_count = w1 & 0x3FFFu;
    out->cmd_id    = pkt[CLINK_SP_HDR_LEN];
    memcpy(out->exec_time, &pkt[CLINK_SP_HDR_LEN + 1], CLINK_TC_EXEC_TIME_LEN);
    out->args      = &pkt[CLINK_SP_HDR_LEN + CLINK_TC_MIN_DATA];
    out->args_len  = (uint16_t)(len - CLINK_SP_HDR_LEN - CLINK_TC_MIN_DATA);
    return 0;
}

int clink_exec_time_is_now(const uint8_t exec_time[CLINK_TC_EXEC_TIME_LEN])
{
    for (int i = 0; i < (int)CLINK_TC_EXEC_TIME_LEN; i++) {
        if (exec_time[i] != 0) return 0;
    }
    return 1;
}
