#!/usr/bin/env python3
"""
End-to-end simulation of a firmware update over the COMMS-CDH link, with faults.

    ground (ota_uart.Ground: upload/arm/execute)          <- the real tool code
      |  radio: TCs and TMs can be lost
    COMMS (ota_uart.CommsEmulator)                         <- the real tool code
      |  virtual RS-485 wire: messages dropped / corrupted
    CDH link master (CdhModel below)                       <- a Python copy of src/tasks/comms_handler.c
      |
    FW manager (tools/hostsim/fw_mgr_host.c)               <- the real src/tasks/fw_update_mgr.c,
                                                              compiled for the host with fake flash/fs

Run from the repo root (needs gcc on PATH):  python tools/sim_ota.py  [--quick] [--keep]
"""
import argparse
import os
import random
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import zlib
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
import comms_link as cl  # noqa: E402
import ota_uart as ota   # noqa: E402

INCLUDES = ["-I.", "-ILibraries", "-ILibraries/FreeRTOS-Kernel/include",
            "-ILibraries/FreeRTOS-Kernel/portable/GCC/ARM_CM3", "-ILibraries/libcrc/include",
            "-ILibraries/libcsp/build", "-ILibraries/libcsp/build/include", "-ILibraries/libcsp/include",
            "-ILibraries/littlefs", "-Ifirmware", "-Ifirmware/hal", "-Ifirmware/hal/CortexM3/GNU",
            "-Iinclude", "-Itests"]


def build_harness(outdir):
    """Compiles the real fw_update_mgr.c for the host (hostsim/stubinc stands in for CMSIS)."""
    stub = HERE / "hostsim" / "stubinc"
    exe = outdir / ("fw_mgr_host" + (".exe" if os.name == "nt" else ""))
    cmd = (["gcc", "-std=gnu99", "-O1", "-w", "-DMSS_CAN_USER_ISR", "-I" + str(stub)] + INCLUDES +
           ["tools/hostsim/fw_mgr_host.c", "Libraries/libcrc/src/crc32.c",
            "src/drivers/protocol/comms_link.c", "-o", str(exe)])
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit("harness build failed:\n" + r.stderr[-3000:])
    return exe


# ----------------------------------------------------------------------------------------------
# The FW manager process
# ----------------------------------------------------------------------------------------------
class Harness:
    def __init__(self, exe, statedir, env=None, log=None):
        self.proc = subprocess.Popen([str(exe), str(statedir)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=log or subprocess.DEVNULL, text=True, bufsize=1,
                                     env=dict(os.environ, **(env or {})))
        self.boot_tm, _ = self._read()

    def _read(self):
        tms, event = [], None
        while True:
            line = self.proc.stdout.readline()
            if not line:
                return tms, "exit"
            line = line.strip()
            if line == "ok":
                return tms, event
            if line.startswith("tm "):
                _, apid, hexdata = line.split(" ", 2)
                tms.append((int(apid, 16), bytes.fromhex(hexdata)))
            elif line.startswith("iap"):
                event = "iap"

    def call(self, line):
        try:
            self.proc.stdin.write(line + "\n")
            self.proc.stdin.flush()
        except OSError:
            return [], "exit"
        return self._read()

    def kill(self):
        try:
            self.proc.kill()
            self.proc.wait(5)
        except Exception:
            pass


# ----------------------------------------------------------------------------------------------
# Virtual wire with faults
# ----------------------------------------------------------------------------------------------
class Pipe:
    def __init__(self, rng, drop=0.0, corrupt=0.0):
        self.rng, self.drop, self.corrupt = rng, drop, corrupt
        self.buf = bytearray()
        self.cond = threading.Condition()
        self.dropped = self.corrupted = 0

    def write(self, data):
        data = bytearray(data)
        r = self.rng.random()
        if r < self.drop:
            self.dropped += 1
            return
        if r < self.drop + self.corrupt:
            data[self.rng.randrange(len(data))] ^= 1 << self.rng.randrange(8)
            self.corrupted += 1
        with self.cond:
            self.buf += data
            self.cond.notify_all()

    def read(self, timeout=0.02):
        with self.cond:
            if not self.buf:
                self.cond.wait(timeout)
            data, self.buf = bytes(self.buf), bytearray()
            return data


class End:
    """One end of the wire: what the CommsEmulator (or the CDH) reads and writes."""

    def __init__(self, rx, tx):
        self.rx, self.tx = rx, tx

    def read(self):
        return self.rx.read()

    def write(self, data):
        self.tx.write(data)


# ----------------------------------------------------------------------------------------------
# CDH: a Python copy of the link master and TC routing in src/tasks/comms_handler.c
# ----------------------------------------------------------------------------------------------
class CdhModel:
    REPLY_TIMEOUT, ATTEMPTS = 0.3, 3
    MIN_SPACING = 0.009                          # LINK_MIN_SPACING_MS: no seq reuse within 2 s
    POLL_IDLE, BUSY_BACKOFF, DOWN_BACKOFF = 1.0, 5.0, 1.0
    RXQ_LEN, TXQ_LEN = 6, 16

    def __init__(self, end, exe, statedir, ids, env=None, log=None, warp=1.0):
        self.end, self.exe, self.statedir, self.ids = end, exe, statedir, ids
        self.env, self.log, self.warp = env, log, warp
        self.reader = cl.FrameReader()
        self.seq = 0
        self.tmq, self.rxq = [], []
        self.stats = {"reboots": 0, "timeouts": 0, "tm_dropped": 0, "dup_tcs": 0}
        self.seen_tc = set()
        self.trace = []                          # non-block TCs and every TM, for failure reports
        self.last_start = 0.0
        self.running = True
        self.kill_after_blocks = None
        self.blocks_seen = 0
        self._boot()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _boot(self):
        self.h = Harness(self.exe, self.statedir, self.env, self.log)
        self.tmq, self.rxq = [], []
        self.pending = None
        self.tcs_waiting, self.poll_again, self.last_poll = 0, True, 0.0
        self.tm_hold = self.dbg_hold = 0.0
        self.last_tick = time.monotonic()
        self._queue_tm(self.h.boot_tm)

    def reboot(self, silent=1.5):
        self.h.kill()
        self.stats["reboots"] += 1
        time.sleep(silent)                       # no replies while the CDH starts
        self._boot()

    def _queue_tm(self, tms):
        for apid, data in tms:
            if data and data[0] != self.ids.fw["CDH_FW_GET_STATUS_TC"]:
                self.trace.append("%.1f TM  %s" % (time.monotonic(), data.hex()[:24]))
            if len(self.tmq) >= self.TXQ_LEN:
                self.stats["tm_dropped"] += 1
            else:
                self.tmq.append((apid, data))

    def transact(self, mtype, apid, data=b""):
        wait = self.last_start + self.MIN_SPACING - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        self.last_start = time.monotonic()
        self.seq = (self.seq + 1) & 0xFF
        wire = cl.build(mtype, self.seq, apid, data)
        for _ in range(self.ATTEMPTS):
            self.reader = cl.FrameReader()
            self.end.rx.read(0)                  # discard stale octets
            self.end.write(wire)
            end = time.monotonic() + self.REPLY_TIMEOUT
            while time.monotonic() < end:
                for f in self.reader.feed(self.end.rx.read(0.01)):
                    m = cl.parse(f)
                    if m and m.type & 0x80 and m.seq == self.seq:
                        return m
            self.stats["timeouts"] += 1
        return None

    def _route(self, pkt):
        tc = cl.parse_tc(pkt)
        if tc is None:
            return
        apid, seq_count, cmd, exec_time, args = tc
        if (apid, seq_count, bytes(pkt)) in self.seen_tc:
            self.stats["dup_tcs"] += 1           # the same TC handed over twice
        self.seen_tc.add((apid, seq_count, bytes(pkt)))
        if cmd != self.ids.fw["CDH_FW_BLOCK_TC"]:
            self.trace.append("%.1f TC  seq %d cmd %02X %s" % (time.monotonic(), seq_count, cmd, args.hex()[:24]))
        if exec_time != cl.EXEC_NOW:
            self._queue_tm([(cl.APID_CDH_TM, bytes([cmd, self.ids.st["CDH_ST_BAD_ARG"]]))])
            return
        if apid != cl.APID_CDH_TC:
            return
        if cmd in self.ids.fw.values():
            if cmd == self.ids.fw["CDH_FW_BLOCK_TC"]:
                self.blocks_seen += 1
                if self.kill_after_blocks is not None and self.blocks_seen >= self.kill_after_blocks:
                    self.kill_after_blocks = None
                    self.reboot()                # power cycle in the middle of the upload
                    return
            tms, ev = self.h.call("tc %02x %s" % (cmd, args.hex() or "-"))
            self._queue_tm(tms)
            if ev in ("iap", "exit"):
                self.reboot()
        elif cmd == self.ids.cmd["CDH_FW_SET_DESVER_CMD"] and len(args) >= 2:
            self._queue_tm(self.h.call("desver %d %d" % (args[0], args[1]))[0])
        else:
            self._queue_tm([(cl.APID_CDH_TM, bytes([cmd, self.ids.st["CDH_ST_UNKNOWN_ID"]]))])

    def _run(self):
        while self.running:
            now = time.monotonic()
            did = False
            if now - self.last_tick >= 0.1:
                ms = int((now - self.last_tick) * 1000 * self.warp)
                self.last_tick = now
                tms, ev = self.h.call("tick %d" % ms)
                self._queue_tm(tms)

            # 1. TM, in order; BUSY keeps it.
            if self.pending is None and self.tmq:
                self.pending = self.tmq.pop(0)
            if self.pending is not None and now >= self.tm_hold:
                did = True
                r = self.transact(cl.TM_DATA, *self.pending)
                if r and r.type == cl.ACK and len(r.data) >= 2:
                    self.tcs_waiting = r.data[1]
                    if r.data[0] == cl.ACK_BUSY:
                        self.tm_hold = time.monotonic() + self.BUSY_BACKOFF
                    else:
                        self.pending = None
                else:
                    self.tm_hold = time.monotonic() + self.DOWN_BACKOFF

            # 2. Poll while there is room for the TC.
            now = time.monotonic()
            if ((self.poll_again or self.tcs_waiting or now - self.last_poll >= self.POLL_IDLE)
                    and len(self.rxq) < self.RXQ_LEN):
                did = True
                self.last_poll, self.poll_again = now, False
                r = self.transact(cl.POLL, 0)
                if r is None:
                    self.tcs_waiting = 0
                elif r.type == cl.TC_PACKET:
                    tc = cl.parse_tc(r.data)
                    if tc and tc[0] == r.apid and len(r.data) <= 200:
                        self.rxq.append(r.data)
                    self.poll_again = True
                elif r.type == cl.ACK and len(r.data) >= 2:
                    self.tcs_waiting = r.data[1]

            # The handler task.
            while self.rxq:
                self._route(self.rxq.pop(0))
            if not did:
                time.sleep(0.005)

    def stop(self):
        self.running = False
        self.thread.join(5)
        self.h.call("quit")
        self.h.kill()


# ----------------------------------------------------------------------------------------------
# Test cases
# ----------------------------------------------------------------------------------------------
class Radio:
    """Loss between the ground and COMMS (independent of the wire)."""

    def __init__(self, emu, rng, up_loss, down_loss):
        self.rng = rng
        self.lost_up = self.lost_down = 0
        orig_queue = emu.queue_tc

        def queue_tc(pkt):
            if self.rng.random() < up_loss:
                self.lost_up += 1
                return True                      # the ground thinks it went
            return orig_queue(pkt)
        emu.queue_tc = queue_tc
        self.down_loss = down_loss


def image(rng, n):
    return bytes(rng.getrandbits(8) for _ in range(n))


def run_case(exe, ids, name, seed, sizes=(30000, 41000), block=144, wire=(0, 0), radio=(0, 0),
             kill_after=None, iap_fail=False, bad_crc=False, busy_first=0.0, arm_timeout=False,
             expect_error=None, keep=False):
    rng = random.Random(seed)
    statedir = Path(tempfile.mkdtemp(prefix="fwsim_"))
    (statedir / "fs").mkdir()
    logf = open(statedir / "fw_mgr.log", "w")
    to_comms, to_cdh = Pipe(rng, *wire), Pipe(rng, *wire)
    env = {"FWSIM_IAP_FAIL": "1"} if iap_fail else None
    cdh = CdhModel(End(to_cdh, to_comms), exe, statedir, ids, env, logf, warp=60.0 if arm_timeout else 1.0)
    emu = ota.CommsEmulator(End(to_comms, to_cdh), session_open=busy_first == 0)
    out = []
    g = ota.Ground(emu, ids, quiet_fsw=True, log=out.append)
    radio_ = Radio(emu, rng, *radio)
    orig_on_tm = emu.on_tm

    def lossy_on_tm(apid, data):
        if rng.random() < radio_.down_loss:
            radio_.lost_down += 1
            return
        orig_on_tm(apid, data)
    emu.on_tm = lossy_on_tm
    if busy_first:
        threading.Timer(busy_first, emu.set_session, (True,)).start()

    golden, update = image(rng, sizes[0]), image(rng, sizes[1])
    t0 = time.monotonic()
    err = None
    try:
        g.wait_link(5)
        ota.upload(g, golden, "golden", block, rate=0)
        ota.set_design_ver(g, "golden", 1)
        if kill_after:
            cdh.kill_after_blocks = cdh.blocks_seen + kill_after
        ota.upload(g, update, "update", block, rate=0,
                   crc=(zlib.crc32(update) ^ 1) if bad_crc else None)
        ota.set_design_ver(g, "update", 2)
        ota.arm(g)
        if arm_timeout:
            r = g.wait_event({ids.result["FW_RESULT_ARM_TIMEOUT"]}, t0, 20)
            if r is None:
                raise ota.OtaError("no ARM_TIMEOUT")
            st, _ = g.command(ids.fw["CDH_FW_EXECUTE_TC"], what="EXECUTE")
            if st != ids.st["CDH_ST_REFUSED"]:
                raise ota.OtaError("EXECUTE after timeout not refused: %s" % ids.status_name(st))
            raise ota.OtaError("ARM_TIMEOUT")
        ota.execute(g, yes=True, post_verify_timeout=60)
    except ota.OtaError as e:
        err = str(e)
    dt = time.monotonic() - t0

    problems = []
    fs = statedir / "fs"
    if expect_error:
        if not err or expect_error not in err:
            problems.append("expected error containing %r, got %r" % (expect_error, err))
    else:
        if err:
            problems.append("error: " + err)
        for fname, img in (("goldenFW.spi", golden), ("updateFW.spi", update),
                           ("goldenFW_bak.spi", golden), ("updateFW_bak.spi", update)):
            p = fs / fname
            if not p.exists() or p.read_bytes() != img:
                problems.append("%s wrong or missing" % fname)
        rc = statedir / "running_crc"
        if not rc.exists() or int.from_bytes(rc.read_bytes(), "little") != zlib.crc32(update):
            problems.append("the running design isn't the new update image")
    if iap_fail or bad_crc:
        # The failed image must not have replaced anything, and program flash must be back in step.
        pf = (statedir / "progflash.bin").read_bytes()
        if bad_crc and (fs / "updateFW.spi").exists():
            problems.append("a bad-CRC image was committed")
        if pf[0x1000:0x1000 + len(golden)] != golden:
            problems.append("golden image in program flash damaged")

    emu.stop()
    cdh.stop()
    logf.close()
    if cdh.stats["dup_tcs"]:
        problems.append("%d TCs reached the CDH twice" % cdh.stats["dup_tcs"])
    ok = not problems
    print("[%s] %-34s %5.1fs  wire drop/corrupt %d/%d, radio lost up/down %d/%d, CDH timeouts %d, reboots %d, link %s%s"
          % ("PASS" if ok else "FAIL", name, dt, to_comms.dropped + to_cdh.dropped,
             to_comms.corrupted + to_cdh.corrupted, radio_.lost_up, radio_.lost_down,
             cdh.stats["timeouts"], cdh.stats["reboots"], dict(emu.stats),
             "" if ok else "\n       " + "\n       ".join(problems)))
    if not ok:
        print("       ground log (last 25):\n         " + "\n         ".join(out[-25:]))
        print("       CDH trace (last 15):\n         " + "\n         ".join(cdh.trace[-15:]))
        print("       COMMS TC queue %d, CDH TM pending %s, TM queue %d"
              % (emu.tcs_waiting(), cdh.pending, len(cdh.tmq)))
        print("       state dir: %s" % statedir)
    elif not keep:
        shutil.rmtree(statedir, ignore_errors=True)
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true", help="fewer, smaller cases")
    ap.add_argument("--keep", action="store_true", help="keep the state directories")
    a = ap.parse_args()
    os.chdir(ROOT)
    build_dir = Path(tempfile.mkdtemp(prefix="fwsim_build_"))
    exe = build_harness(build_dir)
    ids = ota.Ids()
    small = (6000, 9000)
    cases = [
        ("clean", dict(seed=1)),
        ("wire noise 5% drop 3% corrupt", dict(seed=2, wire=(0.05, 0.03))),
        ("radio loss 10% up 10% down", dict(seed=3, radio=(0.10, 0.10))),
        ("everything, block 100, odd sizes", dict(seed=4, sizes=(20011, 30007), block=100,
                                                  wire=(0.05, 0.03), radio=(0.08, 0.08))),
        ("CDH reset mid-upload", dict(seed=5, kill_after=60)),
        ("COMMS BUSY for 6 s", dict(seed=6, sizes=small, busy_first=6.0)),
        ("bad CRC announced", dict(seed=7, sizes=small, bad_crc=True, expect_error="RX_CRC_FAIL")),
        ("IAP fails", dict(seed=8, sizes=small, iap_fail=True, expect_error="UPDATE_FAIL")),
        ("arm timeout", dict(seed=9, sizes=small, arm_timeout=True, expect_error="ARM_TIMEOUT")),
    ]
    if not a.quick:
        cases += [("heavy: 10%% wire, 15%% radio, seed %d" % s,
                   dict(seed=s, sizes=small, wire=(0.07, 0.03), radio=(0.15, 0.15))) for s in (10, 11, 12)]
    results = [run_case(exe, ids, n, keep=a.keep, **kw) for n, kw in cases]
    shutil.rmtree(build_dir, ignore_errors=True)
    print("\n%d/%d passed" % (sum(results), len(results)))
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
