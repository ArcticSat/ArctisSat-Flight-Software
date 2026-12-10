#ifndef INCLUDE_DRIVERS_PROTOCOL_COMMS_LINK_H_
#define INCLUDE_DRIVERS_PROTOCOL_COMMS_LINK_H_
//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// File Description:
//  COMMS-CDH serial link: message framing and Space Packet parsing (COMMS-CDH Link ICD, Draft D).
//
//  Pure C, no RTOS or hardware dependencies, so it can be unit-tested on the host
//  (see tools/test_comms_link.c). The bus-master task that uses it is in tasks/comms_handler.c.
//
//  Wire format of every message (ICD section 4):
//      0x00 | COBS(body) | 0x00
//      body = type u8 | seq u8 | apid u16 | len u16 | data[len] | crc u16       (big-endian)
//      crc  = CRC-16/CCITT-FALSE over type..end of data (check value of "123456789" = 0x29B1)
//
// History
// 2026-12 by Brendan
// - Created from the COMMS-CDH Link ICD Draft D.
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

#include <stdint.h>
#include <stddef.h>

//------------------------------------------------------------------------------
// Message types (ICD section 5)
//------------------------------------------------------------------------------
#define CLINK_TYPE_TM_DATA      0x01u   // CDH -> COMMS: Space Packet data field to downlink
#define CLINK_TYPE_COMMS_CMD    0x02u   // CDH -> COMMS: COMMS command
#define CLINK_TYPE_POLL         0x03u   // CDH -> COMMS: fetch the oldest waiting TC
#define CLINK_TYPE_TC_PACKET    0x81u   // COMMS -> CDH: one complete TC Space Packet
#define CLINK_TYPE_ACK          0x82u   // COMMS -> CDH: status u8, TCs waiting u8
#define CLINK_TYPE_STATUS       0x83u   // COMMS -> CDH: result u8, reply data

// ACK status
#define CLINK_ACK_OK            0x00u
#define CLINK_ACK_BUSY          0x01u   // TM buffer full (offer the same data again later) or command running
#define CLINK_ACK_ERR           0x02u   // Refused: wrong APID, length or type

// STATUS result
#define CLINK_STATUS_OK         0u
#define CLINK_STATUS_UNKNOWN    1u
#define CLINK_STATUS_PARAM      2u
#define CLINK_STATUS_REFUSED    3u
#define CLINK_STATUS_FAILED     4u
#define CLINK_STATUS_PENDING    5u

//------------------------------------------------------------------------------
// APIDs (ICD section 5 / 6.2)
//------------------------------------------------------------------------------
#define CLINK_APID_CDH_TM       0x010u
#define CLINK_APID_CDH_TC       0x011u
#define CLINK_APID_ADCS_TM      0x030u
#define CLINK_APID_ADCS_TC      0x031u
#define CLINK_APID_POWER_TM     0x040u
#define CLINK_APID_POWER_TC     0x041u
#define CLINK_APID_PAYLOAD_TM   0x050u
#define CLINK_APID_PAYLOAD_TC   0x051u

//------------------------------------------------------------------------------
// Sizes
//------------------------------------------------------------------------------
#define CLINK_HDR_LEN           6u      // type, seq, apid, len
#define CLINK_CRC_LEN           2u
#define CLINK_DATA_MAX          1018u
#define CLINK_BODY_MAX          (CLINK_HDR_LEN + CLINK_DATA_MAX + CLINK_CRC_LEN)    // 1026
#define CLINK_COBS_MAX(n)       ((n) + ((n) / 254u) + 1u)
#define CLINK_WIRE_MAX          (CLINK_COBS_MAX(CLINK_BODY_MAX) + 2u)               // 1033

// Largest reply the CDH ever accepts: a STATUS with 288 octets of data. TC_PACKETs are at most
// 197 octets. Anything longer is discarded, which keeps the receive buffers small.
#define CLINK_RX_DATA_MAX       288u
#define CLINK_RX_BODY_MAX       (CLINK_HDR_LEN + CLINK_RX_DATA_MAX + CLINK_CRC_LEN)
#define CLINK_RX_ENC_MAX        CLINK_COBS_MAX(CLINK_RX_BODY_MAX)

// Space Packet (TC) layout inside a TC_PACKET (ICD section 6.2):
//   primary header (6) | Command ID (1) | execution time (6) | arguments
#define CLINK_SP_HDR_LEN        6u
#define CLINK_TC_EXEC_TIME_LEN  6u
#define CLINK_TC_MIN_DATA       (1u + CLINK_TC_EXEC_TIME_LEN)

//------------------------------------------------------------------------------
// Types
//------------------------------------------------------------------------------
typedef struct {
    uint8_t        type;
    uint8_t        seq;
    uint16_t       apid;
    uint16_t       len;
    const uint8_t *data;    // points into the decode buffer passed to clink_parse()
} clink_msg_t;

// Collects the octets between two zero delimiters.
typedef struct {
    uint8_t  buf[CLINK_RX_ENC_MAX];
    uint16_t len;
    uint8_t  overflow;      // frame longer than buf: discard it at the next zero
} clink_rx_t;

typedef struct {
    uint16_t       apid;
    uint16_t       seq_count;
    uint8_t        cmd_id;
    uint8_t        exec_time[CLINK_TC_EXEC_TIME_LEN];  // minute, hour, month, day u8, year u16; all 0 = now
    const uint8_t *args;
    uint16_t       args_len;
} clink_tc_t;

//------------------------------------------------------------------------------
// Functions
//------------------------------------------------------------------------------

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, not reflected, no final XOR.
uint16_t clink_crc16(const uint8_t *data, size_t len);

// COBS (Cheshire & Baker). Encode never fails; out must hold CLINK_COBS_MAX(len) octets.
// Returns the encoded length.
size_t clink_cobs_encode(const uint8_t *in, size_t len, uint8_t *out);

// Returns the decoded length, or -1 if the input is not valid COBS or doesn't fit in out_max.
int clink_cobs_decode(const uint8_t *in, size_t len, uint8_t *out, size_t out_max);

// Builds a complete message, delimiters included, into wire (wire_max octets).
// Returns the number of octets to send, or 0 if len is too large or wire too small.
size_t clink_build(uint8_t type, uint8_t seq, uint16_t apid,
                   const uint8_t *data, uint16_t len,
                   uint8_t *wire, size_t wire_max);

// Feeds one received octet. Returns 1 when a complete, non-empty frame (the octets between two
// zeros) is in rx->buf / rx->len; the caller then parses it before feeding the next octet.
int clink_rx_byte(clink_rx_t *rx, uint8_t b);
void clink_rx_reset(clink_rx_t *rx);

// Decodes one frame (the COBS octets between delimiters) into scratch and checks len and CRC.
// Returns 0 and fills *out on success, -1 if the frame must be discarded.
int clink_parse(const uint8_t *enc, size_t enc_len,
                uint8_t *scratch, size_t scratch_max, clink_msg_t *out);

// Parses a TC Space Packet (the data of a TC_PACKET). Checks version 0, type TC, length field,
// and that the data field holds at least a Command ID and an execution time.
// Returns 0 on success, -1 otherwise.
int clink_parse_tc(const uint8_t *pkt, uint16_t len, clink_tc_t *out);

// 1 if all six execution-time octets are zero ("execute now").
int clink_exec_time_is_now(const uint8_t exec_time[CLINK_TC_EXEC_TIME_LEN]);

// Big-endian helpers.
static inline uint16_t clink_get_u16(const uint8_t *p) { return (uint16_t)(((uint16_t)p[0] << 8) | p[1]); }
static inline uint32_t clink_get_u32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}
static inline void clink_put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static inline void clink_put_u32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}

#endif /* INCLUDE_DRIVERS_PROTOCOL_COMMS_LINK_H_ */
