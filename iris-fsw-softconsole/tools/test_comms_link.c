// Host unit test for src/drivers/protocol/comms_link.c against the examples in
// COMMS-CDH Link ICD Draft D, section 8.
//
//   gcc -std=c99 -Wall -Iinclude tools/test_comms_link.c src/drivers/protocol/comms_link.c -o test_comms_link
//   ./test_comms_link
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "drivers/protocol/comms_link.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

static size_t hex(const char *s, uint8_t *out)
{
    size_t n = 0;
    while (*s) {
        while (*s == ' ') s++;
        if (!*s) break;
        out[n++] = (uint8_t)strtoul(s, (char **)&s, 16);
    }
    return n;
}

static void check_build(uint8_t type, uint8_t seq, uint16_t apid, const char *data_hex, const char *wire_hex)
{
    uint8_t data[300], want[400], wire[CLINK_WIRE_MAX];
    size_t dlen = data_hex ? hex(data_hex, data) : 0;
    size_t wlen = hex(wire_hex, want);
    size_t n = clink_build(type, seq, apid, data, (uint16_t)dlen, wire, sizeof(wire));
    CHECK(n == wlen && memcmp(wire, want, wlen) == 0);
    if (n != wlen || memcmp(wire, want, wlen) != 0) {
        printf("  built: ");
        for (size_t i = 0; i < n; i++) printf("%02X ", wire[i]);
        printf("\n  want : %s\n", wire_hex);
    }

    // And it must parse back through the octet-by-octet receiver.
    clink_rx_t rx; clink_rx_reset(&rx);
    uint8_t scratch[CLINK_RX_BODY_MAX];
    int got = 0;
    for (size_t i = 0; i < wlen; i++) {
        if (clink_rx_byte(&rx, want[i])) {
            clink_msg_t m;
            int r = clink_parse(rx.buf, rx.len, scratch, sizeof(scratch), &m);
            CHECK(r == 0);
            if (r == 0) {
                CHECK(m.type == type && m.seq == seq && m.apid == apid && m.len == dlen);
                CHECK(dlen == 0 || memcmp(m.data, data, dlen) == 0);
                got++;
            }
            clink_rx_reset(&rx);
        }
    }
    CHECK(got == 1);
}

int main(void)
{
    // CRC check value.
    CHECK(clink_crc16((const uint8_t *)"123456789", 9) == 0x29B1);

    // ICD section 8 examples (wire = delimiters included).
    check_build(0x03, 7, 0x000, NULL, "00 03 03 07 01 01 01 03 A7 24 00");                      // POLL seq 7
    check_build(0x82, 7, 0x000, "00 00", "00 03 82 07 01 01 02 02 01 03 34 3D 00");              // ACK OK, 0 waiting
    check_build(0x01, 8, 0x040, "01 12 34", "00 03 01 08 02 40 07 03 01 12 34 38 B1 00");       // TM_DATA
    check_build(0x82, 8, 0x040, "00 01", "00 03 82 08 02 40 02 02 04 01 BF 9D 00");              // ACK OK, 1 waiting
    check_build(0x03, 9, 0x000, NULL, "00 03 03 09 01 01 01 03 68 8C 00");                      // POLL seq 9
    check_build(0x81, 9, 0x011,
                "10 11 C0 05 00 0C 20 00 00 00 00 00 00 1E 0E 03 0F 07 EB",
                "00 03 81 09 02 11 06 13 10 11 C0 05 03 0C 20 01 01 01 01 01 09 1E 0E 03 0F 07 EB F9 08 00");
    check_build(0x02, 10, 0x000, "41", "00 03 02 0A 01 01 05 01 41 7C FB 00");                   // COMMS_CMD
    check_build(0x83, 10, 0x000, "00 3C 41", "00 03 83 0A 01 01 02 03 05 3C 41 98 39 00");       // STATUS

    // TC Space Packet from the example: CDH_SET_TIME (0x20), execute now.
    {
        uint8_t pkt[32];
        size_t n = hex("10 11 C0 05 00 0C 20 00 00 00 00 00 00 1E 0E 03 0F 07 EB", pkt);
        clink_tc_t tc;
        CHECK(clink_parse_tc(pkt, (uint16_t)n, &tc) == 0);
        CHECK(tc.apid == 0x011 && tc.seq_count == 5 && tc.cmd_id == 0x20);
        CHECK(clink_exec_time_is_now(tc.exec_time));
        CHECK(tc.args_len == 6 && tc.args[0] == 0x1E && tc.args[5] == 0xEB);
        pkt[5] ^= 1;                                     // wrong length field
        CHECK(clink_parse_tc(pkt, (uint16_t)n, &tc) == -1);
        pkt[5] ^= 1; pkt[0] &= ~0x10;                    // TM, not TC
        CHECK(clink_parse_tc(pkt, (uint16_t)n, &tc) == -1);
    }

    // COBS round trip over awkward lengths and zero patterns, including runs of 254/255 non-zeros.
    {
        static uint8_t in[1100], enc[1200], dec[1100];
        unsigned seed = 1;
        for (int trial = 0; trial < 3000; trial++) {
            size_t len = (size_t)(trial < 600 ? (unsigned)trial : (seed = seed * 1103515245u + 12345u) % 1027);
            for (size_t i = 0; i < len; i++) {
                seed = seed * 1103515245u + 12345u;
                int mode = trial % 3;
                in[i] = (uint8_t)(mode == 0 ? (seed >> 16) : mode == 1 ? ((seed >> 16) % 7 == 0 ? 0 : 0xAA) : 0x55);
            }
            size_t e = clink_cobs_encode(in, len, enc);
            CHECK(e <= CLINK_COBS_MAX(len));
            for (size_t i = 0; i < e; i++) CHECK(enc[i] != 0);
            int d = clink_cobs_decode(enc, e, dec, sizeof(dec));
            CHECK(d == (int)len && memcmp(in, dec, len) == 0);
        }
    }

    // Maximum-size message: 1018 data octets -> 1033 on the wire.
    {
        static uint8_t data[CLINK_DATA_MAX], wire[CLINK_WIRE_MAX];
        for (int i = 0; i < (int)CLINK_DATA_MAX; i++) data[i] = (uint8_t)(i * 7);
        size_t n = clink_build(CLINK_TYPE_TM_DATA, 1, CLINK_APID_CDH_TM, data, CLINK_DATA_MAX, wire, sizeof(wire));
        CHECK(n > 0 && n <= CLINK_WIRE_MAX);
        CHECK(clink_build(CLINK_TYPE_TM_DATA, 1, CLINK_APID_CDH_TM, data, CLINK_DATA_MAX + 1, wire, sizeof(wire)) == 0);
    }

    // Corruption: every single-bit flip of a valid frame is rejected (or split into frames that
    // are all rejected).
    {
        uint8_t wire[64], scratch[CLINK_RX_BODY_MAX];
        size_t wlen = hex("00 03 82 08 02 40 02 02 04 01 BF 9D 00", wire);
        for (size_t i = 1; i + 1 < wlen; i++) {
            for (int bit = 0; bit < 8; bit++) {
                uint8_t w[64];
                memcpy(w, wire, wlen);
                w[i] ^= (uint8_t)(1u << bit);
                clink_rx_t rx; clink_rx_reset(&rx);
                int accepted = 0;
                for (size_t k = 0; k < wlen; k++) {
                    if (clink_rx_byte(&rx, w[k])) {
                        clink_msg_t m;
                        if (clink_parse(rx.buf, rx.len, scratch, sizeof(scratch), &m) == 0) accepted++;
                        clink_rx_reset(&rx);
                    }
                }
                CHECK(accepted == 0);
            }
        }
    }

    // An over-long frame is dropped and the receiver recovers at the next zero.
    {
        clink_rx_t rx; clink_rx_reset(&rx);
        for (int i = 0; i < 2000; i++) CHECK(clink_rx_byte(&rx, 0x11) == 0);
        CHECK(clink_rx_byte(&rx, 0x00) == 0);
        uint8_t wire[16], scratch[CLINK_RX_BODY_MAX];
        size_t wlen = hex("03 03 07 01 01 01 03 A7 24 00", wire);
        int ok = 0;
        for (size_t k = 0; k < wlen; k++) {
            if (clink_rx_byte(&rx, wire[k])) {
                clink_msg_t m;
                ok = clink_parse(rx.buf, rx.len, scratch, sizeof(scratch), &m) == 0 && m.type == CLINK_TYPE_POLL;
                clink_rx_reset(&rx);
            }
        }
        CHECK(ok);
    }

    printf("%s (%d failures)\n", failures ? "FAILED" : "all comms_link tests passed", failures);
    return failures ? 1 : 0;
}
