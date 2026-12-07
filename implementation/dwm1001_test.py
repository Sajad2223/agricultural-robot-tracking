#!/usr/bin/env python3
"""
dwm1001_test.py - standalone bring-up and diagnosis for one Qorvo DWM1001-DEV.

    python3 dwm1001_test.py                  # full sweep
    python3 dwm1001_test.py -t 30            # longer rate samples
    python3 dwm1001_test.py --skip-shell     # TLV only, much quicker
    python3 dwm1001_test.py --port /dev/serial/by-id/usb-SEGGER_J-Link_...-if00

Nothing here imports acc_robot.py: it needs only pyserial and the standard
library, so it can be copied to the Pi on its own.

WHAT WE LEARNED ON UGV1 (2026-09-07), which is why this script is shaped the
way it is:

  * The BINARY TLV API works perfectly. dwm_loc_get returns a position with
    qf ~80 and, in the same reply, the range and surveyed position of every
    anchor the tag can hear. The anchor addresses and positions in that reply
    matched `la` exactly.

  * The UART SHELL is unreachable. Nine different carriage-return sequences -
    the documented 80 ms pair, single write, 300/700 ms gaps, CRLF, a 0xFF
    wake byte, and three that resynchronise the TLV parser first - all came
    back as 40 01 01, a TLV return code with error 1, or as nothing at all.
    0x0D is not only CR: it is also the type byte of dwm_baddr_set, so a CR
    pair reads as "baddr_set, length 13" and the parser answers "bad frame"
    instead of the shell detector ever seeing it.

  So the shell is not the path on this board, and `quit` - which is the one
  command that drops the board OUT of the shell and into TLV mode - is a trap:
  leaving is one word, coming back does not work. This script never sends it
  unless you pass --leave tlv.

SAFETY
    Every TLV command sent by default is a read: dwm_loc_get (0x0C),
    dwm_pos_get (0x02), dwm_upd_rate_get (0x04). The update rate is only
    WRITTEN if you pass --set-rate, and then only when it already differs.
    The resync filler is 0x00, an invalid type that is answered with an error.
    No reset, no factory reset - nothing here can lose your surveyed anchors.
"""

import argparse
import glob
import os
import statistics
import struct
import sys
import time

MONO = time.monotonic

try:
    import serial
except ImportError:
    sys.exit("pyserial missing:  sudo apt install python3-serial")

BAUD = 115200
PROMPT = "dwm>"

# --- TLV, from the DWM1001 Firmware API Guide --------------------------------
TLV_POS_GET  = 0x02         # read-only
TLV_UR_SET   = 0x03         # writes config - only with --set-rate
TLV_UR_GET   = 0x04         # read-only
TLV_LOC_GET  = 0x0C         # read-only: position + every anchor range
TLV_RC       = 0x40         # return code: 0 ok, non-zero error
TLV_POS      = 0x41         # x,y,z int32 mm little endian + qf u8
TLV_RNG      = 0x49         # count u8, then 20 bytes per anchor
TLV_UR       = 0x45         # update rate reply

RC_TEXT = {0: "ok", 1: "unknown command / bad frame", 2: "internal error",
           3: "invalid parameter", 4: "busy", 5: "permission denied"}


# =============================================================================
#  small helpers
# =============================================================================
def hexs(b, limit=64):
    b = bytes(b)
    s = " ".join(f"{x:02X}" for x in b[:limit])
    return s + (f" ... (+{len(b) - limit} more)" if len(b) > limit else "")


def printable(b, limit=200):
    return " ".join(bytes(b)[:limit].decode("ascii", "replace").split())


def rule(title=""):
    print("\n" + "=" * 72)
    if title:
        print(f"  {title}")
        print("=" * 72)


def ok(m):
    print(f"  [ ok ] {m}")


def bad(m):
    print(f"  [FAIL] {m}")


def note(m):
    print(f"         {m}")


# =============================================================================
#  port
# =============================================================================
def inventory():
    ids = sorted(glob.glob("/dev/serial/by-id/*"))
    print("  serial ports the Pi is offering:")
    if not ids:
        print("    (none under /dev/serial/by-id/)")
    for p in ids:
        print(f"    {p}\n        -> {os.path.realpath(p)}")
    return ids


def find_port(spec):
    ids = inventory()
    if spec:
        return spec
    seg = [p for p in ids if "segger" in os.path.basename(p).lower()
           or "j-link" in os.path.basename(p).lower()]
    if len(seg) == 1:
        return seg[0]
    if len(seg) > 1:
        print("\n  more than one SEGGER port; choose with --port.")
        sys.exit(2)
    print("\n  no SEGGER/J-Link port found. Pass one with --port.")
    sys.exit(2)


def open_port(path):
    try:
        return serial.Serial(path, BAUD, timeout=0.15, write_timeout=1.0,
                             exclusive=True)
    except TypeError:                       # pyserial < 3.3
        return serial.Serial(path, BAUD, timeout=0.15, write_timeout=1.0)
    except serial.SerialException as e:
        print(f"\n  cannot open {path}: {e}")
        note("Something else holds it. A detached `screen` is the usual one:")
        note("    screen -ls      then     screen -X -S <id> quit")
        sys.exit(2)


class Link:
    def __init__(self, s):
        self.s = s
        self.total = 0

    def write(self, data):
        """One write == one USB packet. That matters: this board's TLV parser
        is packet oriented (section 3 measures it), so a frame split across
        two writes is not understood."""
        self.s.write(data)

    def flush_in(self):
        self.s.reset_input_buffer()

    def drain(self, seconds):
        out = bytearray()
        end = MONO() + seconds
        while MONO() < end:
            n = self.s.in_waiting
            c = self.s.read(n if n else 1)
            if c:
                out.extend(c)
                self.total += len(c)
        return bytes(out)

    def request(self, frame, want=TLV_POS, timeout=0.4):
        """Write one complete TLV frame and read until the wanted reply lands.

        Returning on the FRAME rather than on a timer is the whole difference
        between 6 Hz and the board's real rate."""
        self.flush_in()
        self.write(frame)
        buf = bytearray()
        end = MONO() + timeout
        while MONO() < end:
            n = self.s.in_waiting
            c = self.s.read(n if n else 1)
            if c:
                buf.extend(c)
                self.total += len(c)
                frames, _ = tlv_frames(bytes(buf))
                if any(t == want for t, _ in frames):
                    return frames, bytes(buf)
                if want is None and frames:
                    return frames, bytes(buf)
        return tlv_frames(bytes(buf))[0], bytes(buf)

    def close(self):
        try:
            self.s.close()
        except Exception:
            pass


# =============================================================================
#  TLV decoding
# =============================================================================
def tlv_frames(raw):
    i, out = 0, []
    while i + 1 < len(raw):
        t, ln = raw[i], raw[i + 1]
        if i + 2 + ln > len(raw):
            break
        out.append((t, raw[i + 2:i + 2 + ln]))
        i += 2 + ln
    return out, raw[i:]


def decode_pos(v):
    x, y, z = struct.unpack("<iii", v[0:12])
    return x / 1000.0, y / 1000.0, z / 1000.0, v[12]


def decode_ranges(v):
    """count u8, then per anchor 20 bytes:
       addr u16 | dist u32 mm | dist qf u8 | x,y,z int32 mm | pos qf u8
    Verified against `la` on UGV1: 4 anchors, 1 + 4*20 = 81 bytes."""
    if not v:
        return 0, []
    cnt, out, off = v[0], [], 1
    while off + 20 <= len(v) and len(out) < cnt:
        a = v[off:off + 20]
        x, y, z = struct.unpack("<iii", a[7:19])
        out.append(dict(addr=int.from_bytes(a[0:2], "little"),
                        dist=int.from_bytes(a[2:6], "little") / 1000.0,
                        dist_qf=a[6], pos=(x / 1000.0, y / 1000.0, z / 1000.0),
                        pos_qf=a[19]))
        off += 20
    return cnt, out


def describe(t, v):
    if t == TLV_RC:
        c = v[0] if v else -1
        return f"return code {c} ({RC_TEXT.get(c, '?')})"
    if t == TLV_POS and len(v) >= 13:
        x, y, z, qf = decode_pos(v)
        return f"POSITION x={x:+.3f} y={y:+.3f} z={z:+.3f} m  qf={qf}"
    if t == TLV_RNG:
        cnt, an = decode_ranges(v)
        return f"RANGES to {cnt} anchors ({len(v)} bytes)"
    if t == TLV_UR and len(v) >= 4:
        ur, urs = struct.unpack("<HH", v[0:4])
        return (f"update rate: moving {ur} ({100*ur} ms = {10.0/ur:.1f} Hz), "
                f"stationary {urs}")
    return f"type 0x{t:02X}, {len(v)} bytes: {hexs(v, 16)}"


# =============================================================================
#  1. listen
# =============================================================================
def classify(raw):
    t = raw.decode("ascii", "replace")
    if "POS," in t or "DIST," in t:
        return "stream"
    if PROMPT in t:
        return "shell"
    if not raw:
        return "silent"
    if any(b > 0x7E or (b < 0x09 and b != 0) for b in raw):
        return "binary"
    return "text"


def phase_listen(link, seconds):
    rule("1. LISTEN - what is the board doing before we touch it?")
    raw = link.drain(seconds)
    state = classify(raw)
    print(f"  {len(raw)} bytes in {seconds:.1f} s")
    if raw:
        print(f"  hex   : {hexs(raw)}")
        print(f"  ascii : {printable(raw)!r}")
    ok("state: " + {
        "stream": "SHELL with a stream running. `lep` is a toggle - sending "
                  "the word now would switch it OFF.",
        "shell":  "SHELL, idle at the dwm> prompt.",
        "silent": "silent. TLV mode with nothing asked of it, most likely.",
        "binary": "talking BINARY - TLV mode.",
        "text":   "textual, but not a prompt.",
    }[state])
    return state


# =============================================================================
#  2. TLV
# =============================================================================
def phase_tlv(link):
    rule("2. TLV - the binary API")
    # "silent" is ambiguous: a shell sitting at a prompt says nothing either.
    # Ask with ONE carriage return before pushing binary at it - a prompt
    # answers a prompt. Skipping this is how an earlier version of this
    # script wrote 0C 00 into a live shell and got "Command not found".
    link.flush_in()
    link.write(b"\r")
    first = link.drain(0.4)
    if PROMPT in first.decode("ascii", "replace"):
        ok("one CR produced a prompt: this is the SHELL, idle. Skipping TLV.")
        note("(TLV and the shell are mutually exclusive - binary bytes sent "
             "to a shell are just mistyped commands.)")
        return "shell"
    frames, raw = link.request(bytes([TLV_LOC_GET, 0]))
    if not raw:
        bad("dwm_loc_get (0C 00) got no answer at all.")
        note("If section 1 said SHELL, that is expected - 0x0C is not a shell "
             "command. Otherwise the link itself is dead.")
        return None
    print(f"  reply ({len(raw)} bytes): {hexs(raw, 40)}")
    pos = anchors = None
    for t, v in frames:
        print(f"    {describe(t, v)}")
        if t == TLV_POS and len(v) >= 13:
            pos = decode_pos(v)
        elif t == TLV_RNG:
            anchors = decode_ranges(v)
    if not pos:
        bad("the board answered TLV but gave no position.")
        note("Talking, but the location engine produced nothing: that is an "
             "anchor or line-of-sight problem, not a link problem.")
        return None
    ok(f"position ({pos[0]:+.3f}, {pos[1]:+.3f}, {pos[2]:+.3f}) m  qf={pos[3]}")
    if anchors:
        cnt, an = anchors
        ok(f"and the SAME reply carries ranges to {cnt} anchors:")
        for a in an:
            print(f"         0x{a['addr']:04X}  {a['dist']:6.3f} m  "
                  f"qf={a['dist_qf']:3d}   surveyed at "
                  f"({a['pos'][0]:6.2f},{a['pos'][1]:6.2f},{a['pos'][2]:5.2f})")
        note("acc_robot.py's shell path never had this - it reported "
             "anchors=0 always. TLV gives it for free.")
    return dict(pos=pos, anchors=anchors)


def phase_parser(link):
    """Is the TLV parser packet oriented? If a frame split across two writes
    is not understood, the driver must always emit one frame per write()."""
    rule("3. TLV PARSER - can a frame be split across two writes?")
    link.flush_in()
    link.write(bytes([TLV_LOC_GET]))            # type only
    time.sleep(0.15)
    link.write(bytes([0]))                      # length, in a second packet
    raw = link.drain(0.5)
    split_ok = any(t == TLV_POS for t, _ in tlv_frames(raw)[0])
    if split_ok:
        ok("a split frame IS understood - the parser buffers across packets.")
    else:
        ok("a split frame is NOT understood (reply: "
           f"{hexs(raw, 12) if raw else 'nothing'}).")
        note("Packet oriented. The driver must write each TLV frame in ONE")
        note("write() call, and this is also why two carriage returns can")
        note("never reach the shell detector: the first is read as a type")
        note("byte, the second as its length.")
    # leave the parser clean
    link.flush_in()
    link.write(b"\x00" * 8)
    link.drain(0.3)
    return split_ok


def phase_rate(link, seconds, want_rate):
    """Two numbers matter, and they are not the same one.

    POLL rate is how often we can complete a round trip. DISTINCT rate is how
    often the answer actually CHANGES - the location engine runs at its own
    update rate, so polling faster than that just returns the same cached fix
    again. A driver that treats every reply as a fresh measurement feeds the
    EKF the same position several times and lies to it about how much
    independent information it has."""
    rule(f"4. TLV POLL RATE - {seconds:.0f} s of dwm_loc_get")
    frames, _ = link.request(bytes([TLV_UR_GET, 0]), want=None, timeout=0.4)
    for t, v in frames:
        if t == TLV_UR:
            ok(describe(t, v))

    target = want_rate or 10.0
    period = 1.0 / target
    polls = n = 0
    qfs, lat, xs, ys, gaps = [], [], [], [], []
    last_key = None
    last_new = None
    t0 = MONO()
    nxt = t0
    end = t0 + seconds
    while MONO() < end:
        now = MONO()
        if now < nxt:
            time.sleep(min(0.002, nxt - now))
            continue
        nxt += period
        polls += 1
        a0 = MONO()
        fr, _ = link.request(bytes([TLV_LOC_GET, 0]), timeout=0.4)
        for t, v in fr:
            if t == TLV_POS and len(v) >= 13:
                x, y, z, qf = decode_pos(v)
                lat.append(MONO() - a0)
                key = (x, y, z, qf)
                if key != last_key:
                    last_key = key
                    n += 1
                    qfs.append(qf); xs.append(x); ys.append(y)
                    if last_new is not None:
                        gaps.append(MONO() - last_new)
                    last_new = MONO()
    el = MONO() - t0
    if not lat:
        bad("no positions came back at all.")
        return 0.0
    if not n:
        bad("replies arrived but the position never changed.")
        return 0.0
    ok(f"{polls} polls in {el:.1f} s = {polls/el:.2f} Hz asked, "
       f"{len(lat)} answered")
    ok(f"{n} DISTINCT fixes = {n/el:.2f} Hz of real measurement")
    if len(lat) > n * 1.3:
        note(f"{len(lat)-n} replies repeated the previous fix. Polling faster "
             "than the tag updates")
        note("buys nothing - acc_robot.py must drop duplicates, not count "
             "them as new data.")
    print(f"  latency  : median {statistics.median(lat)*1e3:.0f} ms  "
          f"max {max(lat)*1e3:.0f} ms")
    if gaps:
        print(f"  fix gaps : median {statistics.median(gaps)*1e3:.0f} ms  "
              f"max {max(gaps)*1e3:.0f} ms")
    print(f"  quality  : min {min(qfs)} median {statistics.median(qfs):.0f} "
          f"max {max(qfs)}")
    if min(qfs) < 50:
        note(f"{sum(1 for q in qfs if q < 50)} of {len(qfs)} are below "
             "QF_MIN=50 and acc_robot.py would reject them.")
    if len(xs) > 4:
        print(f"  spread   : x sd {statistics.pstdev(xs)*100:.1f} cm  "
              f"y sd {statistics.pstdev(ys)*100:.1f} cm  "
              "(only meaningful if the tag was still)")
    if n / el < target * 0.8:
        note(f"Below {target:.0f} Hz. Either the tag's own update rate caps "
             "it - re-run with")
        note("--set-rate 10 - or the round trip is too slow to keep up.")
    return n / el


def phase_set_rate(link, hz):
    rule(f"4b. SET UPDATE RATE to {hz:.0f} Hz  (this WRITES config)")
    n = max(1, int(round(10.0 / hz)))
    frames, _ = link.request(bytes([TLV_UR_GET, 0]), want=None, timeout=0.4)
    cur = None
    for t, v in frames:
        if t == TLV_UR and len(v) >= 4:
            cur = struct.unpack("<HH", v[0:4])
    if cur == (n, n):
        ok(f"already {cur[0]} / {cur[1]}; nothing written.")
        return
    print(f"  currently {cur}, writing ({n}, {n})")
    frames, raw = link.request(
        bytes([TLV_UR_SET, 4]) + struct.pack("<HH", n, n), want=None,
        timeout=0.5)
    for t, v in frames:
        print(f"    {describe(t, v)}")
    ok("written.")


# =============================================================================
#  5. shell (kept because it is free to check, and it would be the nicer path)
# =============================================================================
def entry_strategies():
    return [
        ("two CRs, 80 ms apart (the documented sequence)",
         [(b"\r", 0.08), (b"\r", 0.0)]),
        ("two CRs in a single write",
         [(b"\r\r", 0.0)]),
        ("two CRs, 300 ms apart",
         [(b"\r", 0.30), (b"\r", 0.0)]),
        ("two CRs, 700 ms apart",
         [(b"\r", 0.70), (b"\r", 0.0)]),
        ("CR LF CR LF",
         [(b"\r\n", 0.10), (b"\r\n", 0.0)]),
        ("wake byte 0xFF, 20 ms, then two CRs",
         [(b"\xff", 0.02), (b"\r", 0.08), (b"\r", 0.0)]),
        ("LF twice",
         [(b"\n", 0.10), (b"\n", 0.0)]),
        ("TLV resync (40x 0x00), then two CRs",
         [(b"\x00" * 40, 0.40), (b"\r", 0.08), (b"\r", 0.0)]),
        ("TLV resync, then eight CRs at 60 ms",
         [(b"\x00" * 40, 0.40)] + [(b"\r", 0.06)] * 8),
        ("TLV resync, then one CR every 1.2 s, six times "
         "(past any inter-byte timeout)",
         [(b"\x00" * 40, 0.40)] + [(b"\r", 1.2)] * 6),
    ]


def phase_enter(link, state, s):
    rule("5. SHELL ENTRY - can we get the dwm> prompt at all?")
    if state == "stream":
        note("A stream is running, so we are in the shell already. Stopping "
             "it with its own toggle word - never with `quit`.")
        if stop_stream(link):
            ok("stream stopped, shell retained.")
            return "already in the shell", True
        bad("could not stop the stream with any toggle word.")
        return None, False
    if state == "shell":
        ok("already at the prompt.")
        return "already in the shell", True

    for name, steps in entry_strategies():
        link.flush_in()
        for data, gap in steps:
            link.write(data)
            if gap:
                time.sleep(gap)
        raw = link.drain(0.6)
        got = PROMPT in raw.decode("ascii", "replace")
        print(f"  [{' ok ' if got else '    '}] {name}")
        if raw:
            print(f"          reply: {hexs(raw, 24)}  {printable(raw, 48)!r}")
        if got:
            ok(f"THIS ONE WORKS: {name}")
            return name, True

    # last resort: does the modem control line do anything?
    try:
        s.dtr = False; s.rts = False; time.sleep(0.25)
        s.dtr = True; s.rts = True; time.sleep(0.5)
        link.flush_in()
        link.write(b"\r"); time.sleep(0.1); link.write(b"\r")
        raw = link.drain(0.8)
        got = PROMPT in raw.decode("ascii", "replace")
        print(f"  [{' ok ' if got else '    '}] DTR/RTS toggle, then two CRs")
        if raw:
            print(f"          reply: {hexs(raw, 24)}")
        if got:
            ok("THIS ONE WORKS: DTR/RTS toggle, then two CRs")
            return "DTR/RTS toggle, then two CRs", True
    except Exception as e:
        note(f"(DTR/RTS not supported here: {e})")

    bad("no sequence produced a prompt. The shell is not reachable.")
    note("40 01 01 is a TLV return code, error 1: the carriage returns are")
    note("being parsed as a malformed dwm_baddr_set (0x0D is both CR and")
    note("that command's type byte), so the shell detector never sees them.")
    note("This is not a fault to fix - TLV is the supported binary API and")
    note("it gives us more than the shell did. Use it.")
    return None, False


def stop_stream(link, tries=2):
    for word in ("lep", "lec", "les"):
        for _ in range(tries):
            link.write(word.encode() + b"\r")
            if classify(link.drain(0.7)) != "stream":
                return True
    return False


def shell_cmd(link, text, settle=0.6):
    link.flush_in()
    link.write(text.encode() + b"\r")
    return link.drain(settle)


def phase_shell(link):
    rule("6. SHELL COMMANDS")
    out = {}
    for cmd, settle in (("si", 0.9), ("aurg", 0.5), ("la", 0.9), ("apg", 0.5)):
        raw = shell_cmd(link, cmd, settle)
        out[cmd] = raw.decode("ascii", "replace")
        print(f"\n  dwm> {cmd}")
        for line in out[cmd].splitlines():
            line = line.strip()
            if line and line != PROMPT:
                print(f"       {line}")
    if "mode: tn" in out.get("si", ""):
        ok("configured as a TAG with the location engine on.")
    elif "mode: an" in out.get("si", "") or "mode: ai" in out.get("si", ""):
        bad("this board is an ANCHOR, not a tag. `nmt` makes it a tag.")
    return out


def phase_stream(link, word, seconds):
    rule(f"7. `{word}` STREAM - {seconds:.0f} s")
    link.flush_in()
    link.write(word.encode() + b"\r")
    raw = bytearray()
    t0 = MONO(); end = t0 + seconds
    while MONO() < end:
        n = link.s.in_waiting
        c = link.s.read(n if n else 1)
        if c:
            raw.extend(c)
    el = MONO() - t0
    crlf = raw.count(b"\r\n")
    lf = raw.count(b"\n") - crlf
    cr = raw.count(b"\r") - crlf
    print(f"  {len(raw)} bytes in {el:.1f} s")
    print(f"  line endings: CRLF {crlf}, bare LF {lf}, bare CR {cr}")
    if cr and not crlf and not lf:
        note("BARE CR ONLY - a reader that splits on '\\n' sees one endless "
             "line and reports zero.")
    lines = [l.strip() for l in
             raw.replace(b"\r\n", b"\n").replace(b"\r", b"\n")
                .decode("ascii", "replace").split("\n") if l.strip()]
    pos = [l for l in lines if "POS," in l]
    if not pos:
        bad(f"`{word}` produced no POS lines.")
        print(f"  raw: {hexs(raw, 48)}  {printable(raw, 120)!r}")
        note("If a stream was already running, that word just switched it "
             "off. Run again.")
        return 0.0
    qfs = []
    for l in pos:
        try:
            t = l[l.index("POS,"):].split(",")
            qfs.append(int(float(t[4])) if len(t) > 4 else 0)
        except (ValueError, IndexError):
            pass
    ok(f"{len(pos)} POS lines in {el:.1f} s = {len(pos)/el:.2f} Hz")
    print(f"  first: {pos[0]}")
    print(f"  last : {pos[-1]}")
    if qfs:
        print(f"  qf   : min {min(qfs)} median {statistics.median(qfs):.0f}")
    return len(pos) / el


# =============================================================================
#  main
# =============================================================================
def main():
    ap = argparse.ArgumentParser(description="Standalone DWM1001-DEV test.")
    ap.add_argument("--port", default="")
    ap.add_argument("-t", "--seconds", type=float, default=10.0)
    ap.add_argument("--stream", default="lep", choices=["lep", "lec", "les"])
    ap.add_argument("--leave", default="shell",
                    choices=["shell", "stream", "tlv", "asis"])
    ap.add_argument("--skip-shell", action="store_true",
                    help="TLV only - the shell is known not to work here")
    ap.add_argument("--set-rate", type=float, default=0.0, metavar="HZ",
                    help="WRITE the tag update rate (e.g. --set-rate 10)")
    a = ap.parse_args()

    path = find_port(a.port)
    print(f"\n  using : {path}")
    s = open_port(path)
    link = Link(s)
    print(f"  opened at {BAUD} 8N1, exclusive")

    sm = {}
    try:
        state = phase_listen(link, 2.0)
        sm["initial state"] = state

        tlv = None
        if state in ("silent", "binary"):
            tlv = phase_tlv(link)
            if tlv == "shell":
                state, tlv = "shell", None
            sm["tlv position"] = bool(tlv)
            if tlv:
                phase_parser(link)
                if a.set_rate:
                    phase_set_rate(link, a.set_rate)
                sm["tlv rate Hz"] = round(
                    phase_rate(link, a.seconds, a.set_rate or 10.0), 2)
                if tlv.get("anchors"):
                    sm["anchors heard"] = tlv["anchors"][0]

        in_shell = False
        if a.skip_shell:
            sm["shell"] = "not attempted (--skip-shell)"
        else:
            how, in_shell = phase_enter(link, state, s)
            sm["shell entry"] = how or "UNREACHABLE"
            if in_shell:
                phase_shell(link)
                sm[f"{a.stream} stream Hz"] = round(
                    phase_stream(link, a.stream, a.seconds), 2)

        rule("8. LEAVING THE BOARD")
        if not in_shell:
            ok("left in TLV mode, parser at a frame boundary - which is where "
               "we found it.")
        elif a.leave == "asis":
            ok("left exactly as it was (--leave asis).")
        elif a.leave == "tlv":
            link.write(b"quit\r"); link.drain(0.5)
            ok("left in TLV mode (--leave tlv).")
            note("Coming back to the shell is the step that does not work on "
                 "this board.")
        elif a.leave == "stream":
            ok(f"left in the shell with `{a.stream}` streaming.")
        else:
            if sm.get(f"{a.stream} stream Hz", 0) > 0:
                stop_stream(link)
            ok("left in the shell, idle, no stream running.")

        rule("SUMMARY")
        for k, v in sm.items():
            print(f"  {k:22s} : {v}")
        print(f"  {'total bytes read':22s} : {link.total}")

        rule("WHAT TO DO WITH acc_robot.py")
        if sm.get("tlv rate Hz", 0) > 1.0:
            ok(f"Use the TLV path: {sm['tlv rate Hz']:.1f} Hz, "
               f"{sm.get('anchors heard', '?')} anchors, positions and ranges "
               "in one reply.")
            note("    python3 acc_robot.py uwb --set UWB_MODE=tlv")
            note("Say the word and I will make TLV the default and rewrite")
            note("_Tag around it - one frame per write, return on the frame,")
            note("and n_anch filled in from the 0x49 ranges TLV.")
        elif sm.get(f"{a.stream} stream Hz", 0) > 1.0:
            ok(f"`{a.stream}` streaming works at "
               f"{sm[f'{a.stream} stream Hz']:.1f} Hz. Keep UWB_MODE=shell.")
        else:
            bad("no path produced positions. Look at the anchors next.")
        return 0
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
