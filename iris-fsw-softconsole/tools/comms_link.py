"""COMMS-CDH link framing (COMMS-CDH Link ICD, Draft D), shared by ota_uart.py and sim_ota.py.

Wire format: 0x00 | COBS(body) | 0x00
body = type u8 | seq u8 | apid u16 | len u16 | data | crc u16   (big-endian)
crc  = CRC-16/CCITT-FALSE over type..data  (binascii.crc_hqx(x, 0xFFFF))

Mirrors src/drivers/protocol/comms_link.c; the ICD's section 8 examples are checked by
self_test() below and by tools/test_comms_link.c on the C side.
"""
import binascii
import struct

TM_DATA, COMMS_CMD, POLL = 0x01, 0x02, 0x03
TC_PACKET, ACK, STATUS = 0x81, 0x82, 0x83
REQUEST_TYPES = (TM_DATA, COMMS_CMD, POLL)

ACK_OK, ACK_BUSY, ACK_ERR = 0, 1, 2
ST_OK, ST_UNKNOWN, ST_PARAM, ST_REFUSED, ST_FAILED, ST_PENDING = range(6)

APID_CDH_TM, APID_CDH_TC = 0x010, 0x011
APID_ADCS_TM, APID_ADCS_TC = 0x030, 0x031
APID_POWER_TM, APID_POWER_TC = 0x040, 0x041
APID_PAYLOAD_TM, APID_PAYLOAD_TC = 0x050, 0x051
TM_APIDS = (APID_CDH_TM, APID_ADCS_TM, APID_POWER_TM, APID_PAYLOAD_TM)
TC_APIDS = (APID_CDH_TC, APID_ADCS_TC, APID_POWER_TC, APID_PAYLOAD_TC)

DATA_MAX = 1018
TC_QUEUE_MAX = 64
EXEC_NOW = bytes(6)


def crc16(data):
    return binascii.crc_hqx(bytes(data), 0xFFFF)


def cobs_encode(data):
    out = bytearray([0])
    code_pos, code = 0, 1
    for b in data:
        if b == 0:
            out[code_pos] = code
            code_pos, code = len(out), 1
            out.append(0)
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_pos] = code
                code_pos, code = len(out), 1
                out.append(0)
    out[code_pos] = code
    return bytes(out)


def cobs_decode(data):
    """Returns the decoded bytes, or None if data isn't valid COBS."""
    out = bytearray()
    i, n = 0, len(data)
    while i < n:
        code = data[i]
        if code == 0 or i + code > n:
            return None
        chunk = data[i + 1:i + code]
        if 0 in chunk:
            return None
        out += chunk
        i += code
        if code != 0xFF and i != n:
            out.append(0)
    return bytes(out)


def build(mtype, seq, apid, data=b""):
    """A complete message, delimiters included."""
    data = bytes(data)
    if len(data) > DATA_MAX:
        raise ValueError("data longer than %d" % DATA_MAX)
    body = struct.pack(">BBHH", mtype, seq & 0xFF, apid & 0x7FF, len(data)) + data
    body += struct.pack(">H", crc16(body))
    return b"\x00" + cobs_encode(body) + b"\x00"


class Msg:
    __slots__ = ("type", "seq", "apid", "data")

    def __init__(self, mtype, seq, apid, data):
        self.type, self.seq, self.apid, self.data = mtype, seq, apid, data

    def key(self):
        return (self.type, self.seq, self.apid, self.data)

    def __repr__(self):
        return "Msg(type=%02X seq=%d apid=%03X data=%s)" % (self.type, self.seq, self.apid, self.data.hex())


def parse(frame):
    """frame = the COBS octets between two zeros. Returns a Msg, or None if it must be discarded."""
    body = cobs_decode(frame)
    if body is None or len(body) < 8:
        return None
    mtype, seq, apid, length = struct.unpack(">BBHH", body[:6])
    if len(body) != 6 + length + 2:
        return None
    if crc16(body[:6 + length]) != struct.unpack(">H", body[6 + length:])[0]:
        return None
    return Msg(mtype, seq, apid, body[6:6 + length])


class FrameReader:
    """Feed it received octets; it returns the complete frames (zeros stripped)."""

    def __init__(self, max_len=2100):
        self.buf = bytearray()
        self.max_len = max_len
        self.overflow = False

    def feed(self, data):
        frames = []
        for b in data:
            if b == 0:
                if self.buf and not self.overflow:
                    frames.append(bytes(self.buf))
                self.buf.clear()
                self.overflow = False
            elif not self.overflow:
                if len(self.buf) >= self.max_len:
                    self.overflow = True
                else:
                    self.buf.append(b)
        return frames


def build_tc(apid, seq_count, cmd_id, args=b"", exec_time=EXEC_NOW):
    """A TC Space Packet: primary header (type 1, no secondary header, standalone) |
    Command ID | execution time (6) | args."""
    data = bytes([cmd_id]) + bytes(exec_time) + bytes(args)
    w0 = (0 << 13) | (1 << 12) | (apid & 0x7FF)
    w1 = (0b11 << 14) | (seq_count & 0x3FFF)
    return struct.pack(">HHH", w0, w1, len(data) - 1) + data


def parse_tc(pkt):
    """Returns (apid, seq_count, cmd_id, exec_time, args) or None."""
    if len(pkt) < 13:
        return None
    w0, w1, w2 = struct.unpack(">HHH", pkt[:6])
    if w0 >> 13 != 0 or (w0 >> 12) & 1 != 1 or w2 + 1 + 6 != len(pkt):
        return None
    return w0 & 0x7FF, w1 & 0x3FFF, pkt[6], pkt[7:13], pkt[13:]


def self_test():
    """The examples of ICD Draft D section 8."""
    h = bytes.fromhex
    assert crc16(b"123456789") == 0x29B1
    cases = [
        ((POLL, 7, 0, b""), "00 03 03 07 01 01 01 03 A7 24 00"),
        ((ACK, 7, 0, h("0000")), "00 03 82 07 01 01 02 02 01 03 34 3D 00"),
        ((TM_DATA, 8, 0x040, h("011234")), "00 03 01 08 02 40 07 03 01 12 34 38 B1 00"),
        ((ACK, 8, 0x040, h("0001")), "00 03 82 08 02 40 02 02 04 01 BF 9D 00"),
        ((TC_PACKET, 9, 0x011, h("1011C005000C20000000000000" "1E0E030F07EB")),
         "00 03 81 09 02 11 06 13 10 11 C0 05 03 0C 20 01 01 01 01 01 09 1E 0E 03 0F 07 EB F9 08 00"),
        ((COMMS_CMD, 10, 0, h("41")), "00 03 02 0A 01 01 05 01 41 7C FB 00"),
        ((STATUS, 10, 0, h("003C41")), "00 03 83 0A 01 01 02 03 05 3C 41 98 39 00"),
    ]
    for args, wire in cases:
        w = h(wire.replace(" ", ""))
        assert build(*args) == w, (args, build(*args).hex(" "), wire)
        frames = FrameReader().feed(w)
        assert len(frames) == 1
        m = parse(frames[0])
        assert m and (m.type, m.seq, m.apid, m.data) == args
    tc = parse_tc(h("1011C005000C20000000000000" "1E0E030F07EB"))
    assert tc == (0x011, 5, 0x20, EXEC_NOW, h("1E0E030F07EB"))
    assert build_tc(0x011, 5, 0x20, h("1E0E030F07EB")) == h("1011C005000C20000000000000" "1E0E030F07EB")
    return True


if __name__ == "__main__":
    self_test()
    print("comms_link.py: ICD section 8 examples OK")
