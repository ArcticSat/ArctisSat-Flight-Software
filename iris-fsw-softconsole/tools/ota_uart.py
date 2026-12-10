#!/usr/bin/env python3
"""
ArctisSat CDH firmware update (OTA) on the bench, over the COMMS-CDH link (ICD Draft D).

The CDH is the bus master on that link: it polls COMMS for TCs and pushes its telemetry to COMMS.
So on the bench this tool plays COMMS. Connect the CDH's COMMS UART (UART0) to the PC, through a
USB-RS-485 adapter or a plain USB-serial adapter, and the tool:

  * answers the CDH's POLL / TM_DATA / COMMS_CMD exactly as COMMS does (COBS framing, CRC,
    seq-echo, retry cache, a 64-packet TC queue, ACK with the count of waiting TCs),
  * plays the ground: builds TC Space Packets for the CDH (APID 0x011, Command ID | execution
    time | args) and reads the CDH's telemetry (APID 0x010, Command ID first).

The firmware upload follows the ICD's proposal 9.1: CDH_FW_RX_FW announces the image, then
CDH_FW_BLOCKs with no reply each, then CDH_FW_GET_STATUS lists the missing blocks, which are sent
again until none are missing.

Command IDs are read from the firmware headers at runtime (fw_update_mgr.h, comms_handler.h,
telemetry.h), so the tool stays in step with the firmware.

    python tools/ota_uart.py --port COM5 listen                 # be COMMS, print what the CDH sends
    python tools/ota_uart.py --port COM5 status
    python tools/ota_uart.py --port COM5 upload golden.spi --slot golden --design-ver 1
    python tools/ota_uart.py --port COM5 ota new.spi --slot update --design-ver 2
    python tools/ota_uart.py selftest                           # no hardware needed

The .spi file is the SPI programming file exported from Libero. On a fresh board upload BOTH slots
before arming: pre-verify requires every image and its backup to verify.

Requires pyserial (pip install pyserial).
"""

import argparse
import collections
import math
import re
import struct
import sys
import threading
import time
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import comms_link as cl  # noqa: E402

FSW_ROOT = Path(__file__).resolve().parents[1]
FWMGR_H = FSW_ROOT / "include" / "tasks" / "fw_update_mgr.h"
FWMGR_C = FSW_ROOT / "src" / "tasks" / "fw_update_mgr.c"
COMMS_H = FSW_ROOT / "include" / "tasks" / "comms_handler.h"
TELEMETRY_H = FSW_ROOT / "include" / "tasks" / "telemetry.h"

STATE_NAMES = ["IDLE", "RX_FW", "PRE_VER", "ARMED", "EXECUTE", "EXECUTE_CONFIRM", "POST_VER"]
DEFAULT_BLOCK = 144     # ICD 9.1: 6 + 1 + 6 + 2 + 144 = 159 octets, the TC packet limit in a CLTU
DEFAULT_RATE = 24.0     # blocks a second, the uplink rate of a bulk upload (ICD 6.2)


# ----------------------------------------------------------------------------------------------
# Firmware header parsing
# ----------------------------------------------------------------------------------------------
def _strip_c_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _defines(path, prefix):
    out = {}
    for m in re.finditer(r"^\s*#define\s+(%s\w*)\s+\(?\s*(0x[0-9A-Fa-f]+|\d+)u?\s*\)?" % prefix,
                         path.read_text(errors="replace"), flags=re.M):
        out[m.group(1)] = int(m.group(2), 0)
    return out


def _enum(path, name):
    text = _strip_c_comments(path.read_text(errors="replace"))
    end = re.search(r"\}\s*%s\s*;" % name, text)
    start = text.rfind("{", 0, end.start()) if end else -1
    if start < 0:
        raise RuntimeError("enum %s not found in %s" % (name, path))
    out, value = {}, -1
    for item in text[start + 1:end.start()].split(","):
        item = item.strip()
        if not item:
            continue
        if "=" in item:
            key, expr = (s.strip() for s in item.split("=", 1))
            value = int(expr.rstrip("uU"), 0)
        else:
            key, value = item, value + 1
        out[key] = value
    return out


class Ids:
    def __init__(self):
        self.fw = _defines(FWMGR_H, "CDH_FW_")            # CDH_FW_*_TC
        self.st = _defines(COMMS_H, "CDH_ST_")
        self.tm = _defines(COMMS_H, "CDH_TM_")
        self.result = _enum(FWMGR_H, "fwResult_t")
        self.cmd = _enum(TELEMETRY_H, "CommandId_t")      # legacy CDH command IDs
        names = re.search(r"fwFileNames\[4\]\s*=\s*\{(.*?)\}", FWMGR_C.read_text(errors="replace"), re.S)
        files = re.findall(r'"([^"]+)"', names.group(1)) if names else ["goldenFW.spi", "updateFW.spi"]
        self.slot_files = {"golden": files[0], "update": files[1]}
        self.result_name = {v: k for k, v in self.result.items()}
        self.st_name = {v: k for k, v in self.st.items()}
        for k in ("CDH_FW_GET_STATUS_TC", "CDH_FW_RX_FW_TC", "CDH_FW_BLOCK_TC", "CDH_FW_ARM_TC",
                  "CDH_FW_EXECUTE_TC", "CDH_FW_EXECUTE_CONFIRM_TC"):
            if k not in self.fw:
                raise RuntimeError("%s missing from %s" % (k, FWMGR_H))

    def status_name(self, st):
        return self.st_name.get(st, "0x%02X" % st) if st is not None else "no reply"


# ----------------------------------------------------------------------------------------------
# COMMS emulator (the slave side of the link)
# ----------------------------------------------------------------------------------------------
class SerialTransport:
    def __init__(self, port, baud):
        import serial  # pyserial
        self.ser = serial.Serial(port, baud, timeout=0.02)

    def read(self):
        return self.ser.read(self.ser.in_waiting or 1)

    def write(self, data):
        self.ser.write(data)
        self.ser.flush()

    def close(self):
        self.ser.close()


class CommsEmulator:
    """Behaves as COMMS does on the CDH link (ICD sections 4 to 7)."""

    RETRY_WINDOW = 2.0
    HK_NOW, SET_PA_LIMITS = 0x02, 0x41

    def __init__(self, transport, on_tm=None, tm_buffer=4096, session_open=True, reply_delay=0.0008):
        self.t = transport
        self.on_tm = on_tm or (lambda apid, data: None)
        self.tm_buffer = tm_buffer
        self.session_open = session_open
        self.reply_delay = reply_delay
        self.lock = threading.Lock()
        self.tcq = collections.deque()
        self.held_tm = collections.deque()
        self.held_bytes = 0
        self.cache = {}             # request key -> (time, reply octets)
        self.reader = cl.FrameReader()
        self.stats = collections.Counter()
        self.last_request = 0.0
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    # ground side --------------------------------------------------------------------------
    def queue_tc(self, pkt):
        with self.lock:
            if len(self.tcq) >= cl.TC_QUEUE_MAX:
                self.stats["tc_overflow"] += 1
                return False
            self.tcq.append(bytes(pkt))
            return True

    def tcs_waiting(self):
        with self.lock:
            return len(self.tcq)

    def set_session(self, open_):
        deliver = []
        with self.lock:
            self.session_open = open_
            if open_:
                deliver = list(self.held_tm)
                self.held_tm.clear()
                self.held_bytes = 0
        for apid, data in deliver:
            self.on_tm(apid, data)

    def cdh_alive(self, within=3.0):
        return time.monotonic() - self.last_request < within

    def stop(self):
        self.running = False

    # link side ----------------------------------------------------------------------------
    def _run(self):
        while self.running:
            try:
                data = self.t.read()
            except Exception:
                if not self.running:
                    return
                raise
            if not data:
                continue
            for frame in self.reader.feed(data):
                m = cl.parse(frame)
                if m is None:
                    self.stats["rx_errors"] += 1
                    continue
                reply = self._handle(m)
                if reply is not None:
                    time.sleep(self.reply_delay)   # >= 0.5 ms turnaround (ICD 3)
                    self.t.write(reply)

    def _ack(self, m, status):
        return cl.build(cl.ACK, m.seq, m.apid, bytes([status, min(len(self.tcq), cl.TC_QUEUE_MAX)]))

    def _handle(self, m):
        now = time.monotonic()
        self.last_request = now
        deliver = None
        with self.lock:
            for k in [k for k, (t, _) in self.cache.items() if now - t > self.RETRY_WINDOW]:
                del self.cache[k]
            key = m.key()
            if key in self.cache:
                self.stats["retries"] += 1
                return self.cache[key][1]

            if m.type == cl.TM_DATA:
                if m.apid not in cl.TM_APIDS or not 1 <= len(m.data) <= cl.DATA_MAX:
                    self.stats["tm_refused"] += 1
                    return self._ack(m, cl.ACK_ERR)
                if not self.session_open:
                    if self.held_bytes + len(m.data) > self.tm_buffer:
                        self.stats["tm_busy"] += 1
                        return self._ack(m, cl.ACK_BUSY)
                    self.held_tm.append((m.apid, m.data))
                    self.held_bytes += len(m.data)
                else:
                    deliver = (m.apid, m.data)
                self.stats["tm_accepted"] += 1
                reply = self._ack(m, cl.ACK_OK)
            elif m.type == cl.POLL:
                if not self.tcq:
                    return self._ack(m, cl.ACK_OK)          # empty POLLs aren't remembered
                pkt = self.tcq.popleft()
                self.stats["tc_delivered"] += 1
                reply = cl.build(cl.TC_PACKET, m.seq, cl.parse_tc(pkt)[0], pkt)
            elif m.type == cl.COMMS_CMD:
                cmd = m.data[0] if m.data else None
                if cmd == self.HK_NOW:
                    hk = bytes([0x01, 0x02]) + bytes(266)
                    reply = cl.build(cl.STATUS, m.seq, m.apid, bytes([cl.ST_OK]) + hk)
                elif cmd == self.SET_PA_LIMITS and len(m.data) == 1:
                    reply = cl.build(cl.STATUS, m.seq, m.apid, bytes([cl.ST_OK, 60, 65]))
                else:
                    reply = cl.build(cl.STATUS, m.seq, m.apid, bytes([cl.ST_UNKNOWN]))
            else:
                self.stats["bad_type"] += 1
                return self._ack(m, cl.ACK_ERR)
            self.cache[key] = (now, reply)
        if deliver:
            self.on_tm(*deliver)
        return reply


# ----------------------------------------------------------------------------------------------
# Ground side
# ----------------------------------------------------------------------------------------------
class OtaError(Exception):
    pass


class Ground:
    def __init__(self, emu, ids, quiet_fsw=False, log=print):
        self.emu = emu
        self.ids = ids
        self.quiet_fsw = quiet_fsw
        self.log = log
        self.seq_count = 0
        self.cond = threading.Condition()
        self.tm = collections.deque(maxlen=500)
        self.events = []
        self.fsw_line = ""
        emu.on_tm = self._on_tm

    # telemetry ------------------------------------------------------------------------------
    def _on_tm(self, apid, data):
        if apid == cl.APID_CDH_TM and data and data[0] == self.ids.tm["CDH_TM_DEBUG_ID"]:
            self.fsw_line += data[1:].decode("ascii", "replace")
            while "\n" in self.fsw_line:
                line, self.fsw_line = self.fsw_line.split("\n", 1)
                if not self.quiet_fsw:
                    self.log("  FSW| " + line)
            return
        with self.cond:
            if apid == cl.APID_CDH_TM and len(data) >= 3 and data[0] == self.ids.tm["CDH_TM_FW_EVENT_ID"]:
                self.events.append((time.monotonic(), data[1], data[2]))
                self.log("  event: %s (state %s)" % (self.ids.result_name.get(data[1], data[1]),
                                                     STATE_NAMES[data[2]] if data[2] < 7 else data[2]))
            else:
                self.tm.append((apid, bytes(data)))
            self.cond.notify_all()

    def wait_tm(self, pred, timeout):
        end = time.monotonic() + timeout
        with self.cond:
            while True:
                for i, (apid, data) in enumerate(self.tm):
                    if pred(apid, data):
                        del self.tm[i]
                        return data
                left = end - time.monotonic()
                if left <= 0:
                    return None
                self.cond.wait(left)

    def discard_replies(self, cmd):
        with self.cond:
            self.tm = collections.deque(((a, d) for a, d in self.tm
                                         if not (a == cl.APID_CDH_TM and d and d[0] == cmd)), maxlen=500)

    def event_since(self, results, since, state=None):
        """The first event in results reported after since (and in state, if given), or None."""
        with self.cond:
            for t, r, s in self.events:
                if t >= since and r in results and (state is None or s == state):
                    return r
        return None

    def wait_event(self, results, since, timeout):
        end = time.monotonic() + timeout
        with self.cond:
            while True:
                for t, r, s in self.events:
                    if t >= since and r in results:
                        return r
                left = end - time.monotonic()
                if left <= 0:
                    return None
                self.cond.wait(left)

    # telecommands ---------------------------------------------------------------------------
    def send_tc(self, cmd, args=b"", apid=cl.APID_CDH_TC):
        """Hands a TC to COMMS. Waits while COMMS's queue is full (it would lose the TC)."""
        pkt = cl.build_tc(apid, self.seq_count, cmd, args)
        self.seq_count = (self.seq_count + 1) & 0x3FFF
        while True:
            while self.emu.tcs_waiting() >= cl.TC_QUEUE_MAX:
                time.sleep(0.02)
            if self.emu.queue_tc(pkt):
                return

    def command(self, cmd, args=b"", timeout=10.0, attempts=3, what=None):
        """Sends a CDH command and waits for its [cmd][status] reply. Returns (status, data) or (None, None)."""
        what = what or "0x%02X" % cmd
        for attempt in range(attempts):
            self.discard_replies(cmd)
            self.send_tc(cmd, args)
            data = self.wait_tm(lambda a, d: a == cl.APID_CDH_TM and len(d) >= 2 and d[0] == cmd, timeout)
            if data is not None:
                return data[1], data[2:]
            self.log("  no reply to %s (attempt %d/%d)" % (what, attempt + 1, attempts))
        return None, None

    def get_status(self, timeout=5.0, attempts=3):
        cmd = self.ids.fw["CDH_FW_GET_STATUS_TC"]
        for _ in range(attempts):
            self.discard_replies(cmd)
            self.send_tc(cmd)
            # Behind a batch of blocks the reply can take a while: wait for COMMS's queue to empty.
            t_end = time.monotonic() + timeout + self.emu.tcs_waiting() / 10.0
            d = self.wait_tm(lambda a, d: a == cl.APID_CDH_TM and len(d) >= 10 and d[0] == cmd,
                             max(0.1, t_end - time.monotonic()))
            if d is None:
                continue
            state, size, nblocks, received = struct.unpack(">BIHH", d[1:10])
            ranges = [struct.unpack(">HH", d[i:i + 4]) for i in range(10, len(d) - 3, 4)]
            return {"state": state, "size": size, "nblocks": nblocks, "received": received, "ranges": ranges}
        return None

    def wait_link(self, timeout=10.0):
        end = time.monotonic() + timeout
        while not self.emu.cdh_alive():
            if time.monotonic() > end:
                raise OtaError("the CDH isn't polling: check the wiring, baud rate and that it's running")
            time.sleep(0.1)


def describe_status(ids, s):
    if s is None:
        return "no reply to CDH_FW_GET_STATUS"
    text = "state %s, image %d octets, %d/%d blocks" % (
        STATE_NAMES[s["state"]] if s["state"] < 7 else s["state"], s["size"], s["received"], s["nblocks"])
    if s["ranges"]:
        shown = ", ".join("%d+%d" % r for r in s["ranges"][:6])
        text += ", missing %s%s" % (shown, " ..." if len(s["ranges"]) > 6 else "")
    return text


# ----------------------------------------------------------------------------------------------
# OTA steps
# ----------------------------------------------------------------------------------------------
def upload(g, image, slot, block_size=DEFAULT_BLOCK, rate=DEFAULT_RATE, max_rounds=30, crc=None):
    """crc: override the announced CRC-32 (testing only)."""
    ids = g.ids
    name = ids.slot_files[slot].encode("ascii")
    size = len(image)
    crc = (zlib.crc32(image) & 0xFFFFFFFF) if crc is None else crc
    nblocks = math.ceil(size / block_size)
    rx_args = struct.pack(">IIB", size, crc, block_size) + name
    g.log("Uploading %d octets to %s: %d blocks of %d, CRC-32 %08X" % (size, name.decode(), nblocks, block_size, crc))

    def start():
        # Erasing takes ~45 ms per 4 KB sector on the CDH before it replies.
        st, _ = g.command(ids.fw["CDH_FW_RX_FW_TC"], rx_args, timeout=10 + size / 4096 * 0.1, what="RX_FW")
        if st != ids.st["CDH_ST_OK"]:
            raise OtaError("RX_FW refused: %s" % ids.status_name(st))

    since = time.monotonic()
    start()
    missing = list(range(nblocks))
    t0 = time.monotonic()
    restarts = 0
    final_failures = {ids.result[k] for k in ("FW_RESULT_RX_CRC_FAIL", "FW_RESULT_RX_FS_ERROR",
                                              "FW_RESULT_RX_ABORTED")}
    for rnd in range(max_rounds):
        send_blocks(g, image, block_size, missing, rate)
        s = g.get_status(timeout=10)
        if s is None:
            g.log("  no status reply, asking again")
            continue
        g.log("  round %d: %s" % (rnd + 1, describe_status(ids, s)))
        if s["size"] != size or s["nblocks"] != nblocks:
            # The CDH gave up on the upload (reported as an event in IDLE), or lost it (reset,
            # another RX_FW): stop, or start again.
            r = g.event_since(final_failures, since, state=0)
            if r is not None:
                raise OtaError("upload failed: %s" % ids.result_name[r])
            restarts += 1
            if restarts > 3:
                raise OtaError("the CDH dropped the upload %d times" % restarts)
            g.log("  the CDH isn't receiving this image any more; restarting the upload")
            since = time.monotonic()
            start()
            missing = list(range(nblocks))
            continue
        if s["state"] == 0 and s["received"] == nblocks:
            r = g.wait_event({ids.result["FW_RESULT_RX_OK"], ids.result["FW_RESULT_RX_FS_ERROR"],
                              ids.result["FW_RESULT_RX_CRC_FAIL"]}, since, 5)
            if r is not None and r != ids.result["FW_RESULT_RX_OK"]:
                raise OtaError("upload failed: %s" % ids.result_name[r])
            g.log("Upload complete and verified by the CDH in %.1f s." % (time.monotonic() - t0))
            return
        if s["state"] != 1:
            raise OtaError("upload ended with %s" % describe_status(ids, s))
        missing = [b for first, count in s["ranges"] for b in range(first, first + count)]
        if not missing:
            missing = list(range(nblocks))   # shouldn't happen: received < nblocks with no ranges
    raise OtaError("upload not complete after %d rounds" % max_rounds)


def send_blocks(g, image, block_size, blocks, rate):
    cmd = g.ids.fw["CDH_FW_BLOCK_TC"]
    gap = 1.0 / rate if rate > 0 else 0.0
    t_next = time.monotonic()
    last_print = 0
    for i, b in enumerate(blocks):
        if gap:
            now = time.monotonic()
            if t_next > now:
                time.sleep(t_next - now)
            t_next = max(t_next, now) + gap
        g.send_tc(cmd, struct.pack(">H", b) + image[b * block_size:(b + 1) * block_size])
        if time.monotonic() - last_print > 5:
            last_print = time.monotonic()
            g.log("  sent %d/%d blocks" % (i + 1, len(blocks)))
    # Let the CDH fetch them before asking for the status.
    end = time.monotonic() + 30
    while g.emu.tcs_waiting() and time.monotonic() < end:
        time.sleep(0.05)


def set_design_ver(g, slot, ver):
    cmd = g.ids.cmd["CDH_FW_SET_DESVER_CMD"]
    g.send_tc(cmd, bytes([0 if slot == "golden" else 1, ver & 0xFF]))
    end = time.monotonic() + 10
    while g.emu.tcs_waiting() and time.monotonic() < end:
        time.sleep(0.05)
    g.log("Design version of %s set to %d." % (slot, ver))


def simple(g, key, what, timeout, ok_states=()):
    """Sends a no-argument FW command. A refusal while already in one of ok_states counts as done
    (the command arrived before and only its reply was lost)."""
    ids = g.ids
    st, data = g.command(ids.fw[key], timeout=timeout, what=what)
    if st == ids.st["CDH_ST_OK"]:
        return data
    if st == ids.st["CDH_ST_REFUSED"] and ok_states:
        s = g.get_status()
        if s and s["state"] in ok_states:
            return b""
    raise OtaError("%s: %s" % (what, ids.status_name(st)))


def arm(g):
    g.log("Arming (pre-verifies every image; can take a minute)...")
    simple(g, "CDH_FW_ARM_TC", "ARM", timeout=180, ok_states=(3,))
    g.log("Armed.")


def execute(g, yes=False, post_verify_timeout=600):
    ids = g.ids
    data = simple(g, "CDH_FW_EXECUTE_TC", "EXECUTE", timeout=10, ok_states=(4,))
    target = ("golden", "update")[data[0]] if data else "the last uploaded image"
    g.log("EXECUTE accepted: target %s." % target)
    if not yes:
        answer = input("Type 'yes' to reprogram the CDH with %s now: " % target)
        if answer.strip().lower() != "yes":
            simple(g, "CDH_FW_IDLE_TC", "IDLE", timeout=10)
            raise OtaError("cancelled; manager back to IDLE")
    since = time.monotonic()
    done = {ids.result[k] for k in ("FW_RESULT_POSTVERIFY_OK", "FW_RESULT_POSTVERIFY_FAIL",
                                     "FW_RESULT_UPDATE_FAIL", "FW_RESULT_UPDATE_REJECTED",
                                     "FW_RESULT_ARM_TIMEOUT")}
    st, _ = g.command(ids.fw["CDH_FW_EXECUTE_CONFIRM_TC"], timeout=15, attempts=1, what="EXECUTE_CONFIRM")
    if st not in (None, ids.st["CDH_ST_OK"]):
        raise OtaError("EXECUTE_CONFIRM: %s" % ids.status_name(st))
    g.log("Confirmed. Waiting for the CDH to reprogram, reboot and post-verify...")
    end = time.monotonic() + post_verify_timeout
    while time.monotonic() < end:
        r = g.wait_event(done, since, 10)
        if r is not None:
            if r != ids.result["FW_RESULT_POSTVERIFY_OK"]:
                raise OtaError("update result: %s" % ids.result_name[r])
            g.log("Post-verify OK: the CDH is running the new image.")
            return
        if not g.emu.cdh_alive(1.0) or time.monotonic() - since < 20:
            continue
        # No result yet and the CDH is up. Where is it?
        s = g.get_status(timeout=3, attempts=1)
        if s is None:
            continue                        # busy (IAP running) or the reply was lost
        if s["state"] == 4:
            # The CONFIRM (or its reply) was lost and the CDH is still waiting for it.
            st, _ = g.command(ids.fw["CDH_FW_EXECUTE_CONFIRM_TC"], timeout=15, attempts=1, what="EXECUTE_CONFIRM")
        elif s["state"] == 0:
            # Back in IDLE: it rebooted and post-verified, but the event didn't reach us. Ask again.
            st2, _ = g.command(ids.fw["CDH_FW_POST_VER_TC"], timeout=60, what="POST_VER")
            if st2 == ids.st["CDH_ST_OK"]:
                g.log("Post-verify OK: the CDH is running the new image.")
                return
            if st2 is not None:
                raise OtaError("post-verify: %s" % ids.status_name(st2))
    raise OtaError("no post-verify result within %d s" % post_verify_timeout)


# ----------------------------------------------------------------------------------------------
# CLI
# ----------------------------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--port", help="serial port connected to the CDH's COMMS link (e.g. COM5, /dev/ttyUSB0)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--quiet-fsw", action="store_true", help="don't print the CDH's debug text")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("listen", help="act as COMMS and print what the CDH sends")
    p.add_argument("--seconds", type=float, default=0, help="0 = until Ctrl+C")
    sub.add_parser("status", help="CDH_FW_GET_STATUS")
    for name in ("idle", "pre-verify", "arm", "post-verify"):
        sub.add_parser(name)
    p = sub.add_parser("execute", help="EXECUTE + EXECUTE_CONFIRM on the last uploaded image")
    p.add_argument("--yes", action="store_true")
    for name in ("upload", "ota"):
        p = sub.add_parser(name)
        p.add_argument("image", type=Path)
        p.add_argument("--slot", choices=("golden", "update"), required=True)
        p.add_argument("--design-ver", type=int, help="FPGA design version of the image (Libero)")
        p.add_argument("--block", type=int, default=DEFAULT_BLOCK, help="block size, 1..255 (default 144)")
        p.add_argument("--rate", type=float, default=DEFAULT_RATE,
                       help="blocks a second (default 24, the radio's rate; 0 = as fast as the CDH takes them)")
        if name == "ota":
            p.add_argument("--yes", action="store_true")
    p = sub.add_parser("tc", help="send a raw TC: Command ID and args in hex")
    p.add_argument("cmd_id")
    p.add_argument("args", nargs="?", default="")
    p.add_argument("--apid", default="0x011")
    p.add_argument("--wait", type=float, default=3, help="seconds to print telemetry afterwards")
    sub.add_parser("selftest", help="check the framing against the ICD examples (no hardware)")
    a = ap.parse_args(argv)

    if a.cmd == "selftest":
        cl.self_test()
        Ids()
        print("framing OK (ICD section 8 examples), firmware headers parsed OK")
        return 0
    if not a.port:
        ap.error("--port is required")

    ids = Ids()
    emu = CommsEmulator(SerialTransport(a.port, a.baud))
    g = Ground(emu, ids, quiet_fsw=a.quiet_fsw)

    def print_tm(apid, data):
        print("  TM APID 0x%03X: %s" % (apid, data.hex(" ")))
    try:
        if a.cmd == "listen":
            end = time.monotonic() + a.seconds if a.seconds else None
            while end is None or time.monotonic() < end:
                d = g.wait_tm(lambda *_: True, 0.5)
                if d is not None:
                    print_tm(cl.APID_CDH_TM, d)
            return 0
        g.wait_link()
        if a.cmd == "status":
            print(describe_status(ids, g.get_status()))
        elif a.cmd == "idle":
            simple(g, "CDH_FW_IDLE_TC", "IDLE", timeout=60)
            print("IDLE")
        elif a.cmd == "pre-verify":
            simple(g, "CDH_FW_PRE_VER_TC", "PRE_VER", timeout=180)
            print("Pre-verify OK")
        elif a.cmd == "arm":
            arm(g)
        elif a.cmd == "post-verify":
            simple(g, "CDH_FW_POST_VER_TC", "POST_VER", timeout=60)
            print("Post-verify OK")
        elif a.cmd == "execute":
            execute(g, a.yes)
        elif a.cmd in ("upload", "ota"):
            image = a.image.read_bytes()
            if not 1 <= a.block <= 255:
                ap.error("--block must be 1..255")
            upload(g, image, a.slot, a.block, a.rate)
            if a.design_ver is not None:
                set_design_ver(g, a.slot, a.design_ver)
            if a.cmd == "ota":
                arm(g)
                execute(g, a.yes)
        elif a.cmd == "tc":
            g.send_tc(int(a.cmd_id, 16), bytes.fromhex(a.args), apid=int(a.apid, 0))
            end = time.monotonic() + a.wait
            while time.monotonic() < end:
                d = g.wait_tm(lambda *_: True, 0.2)
                if d is not None:
                    print_tm(cl.APID_CDH_TM, d)
        return 0
    except OtaError as e:
        print("ERROR: %s" % e)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        emu.stop()
        print("link: %s" % dict(emu.stats))


if __name__ == "__main__":
    sys.exit(main())
