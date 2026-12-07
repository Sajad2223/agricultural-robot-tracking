#!/usr/bin/env python3
"""
Why can this host RECEIVE from the STM32 but not SEND to it?

Context this was written for: an ACC 2027 Nucleo-F722ZE reaches the Pi over the
on-board ST-LINK/V2-1 virtual COM port. Telemetry arrives perfectly - hundreds
of frames, zero CRC errors - but no command ever reaches the board, so the
handshake times out. The same board, cable and script work from a Mac, which
rules out the firmware, the solder bridges, PD8/PD9 and the wire format, and
leaves the host's USB write path.

This walks every knob on that path and reports which, if any, gets a reply.

    python3 stm32_writeprobe.py                     # auto-detect the ST-LINK
    python3 stm32_writeprobe.py --port /dev/ttyACM1
    python3 stm32_writeprobe.py --baud 115200       # if you reflashed to match

Only pyserial is needed. Nothing here arms the board or moves a motor: it sends
CMD_HELLO and CMD_PING, which the firmware answers unconditionally.
"""

import argparse
import struct
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial missing:  sudo apt install python3-serial")

CMD_HELLO, CMD_PING = 0x01, 0x09
TLM_PONG, TLM_TEXT, TLM_HELLO = 0x83, 0x84, 0x85
TLM_STATE = 0x81
S_HELLO = struct.Struct("<HHI")


# ---------------------------------------------------------------- wire format
def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data):
    out = bytearray(b"\0")
    idx, code = 0, 1
    for b in data:
        if b == 0:
            out[idx] = code
            idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[idx] = code
                idx = len(out)
                out.append(0)
                code = 1
    out[idx] = code
    return bytes(out)


def cobs_decode(data):
    out = bytearray()
    i, n = 0, len(data)
    while i < n:
        code = data[i]
        if code == 0:
            return None
        i += 1
        end = i + code - 1
        if end > n:
            return None
        out.extend(data[i:end])
        i = end
        if code != 0xFF and i < n:
            out.append(0)
    return out


def frame(msg_id, seq, payload=b""):
    body = struct.pack("<BHB", msg_id, seq & 0xFFFF, len(payload)) + payload
    body += struct.pack("<H", crc16(body))
    return cobs_encode(body) + b"\x00"


class Decoder:
    def __init__(self):
        self.buf = bytearray()
        self.ok = self.bad = 0

    def feed(self, chunk):
        self.buf.extend(chunk)
        while True:
            try:
                cut = self.buf.index(0)
            except ValueError:
                if len(self.buf) > 800:
                    del self.buf[:-200]
                return
            raw = bytes(self.buf[:cut])
            del self.buf[:cut + 1]
            if not raw:
                continue
            body = cobs_decode(raw)
            if body is None or len(body) < 6:
                self.bad += 1
                continue
            if crc16(body[:-2]) != struct.unpack_from("<H", body, len(body) - 2)[0]:
                self.bad += 1
                continue
            mid, _seq, ln = struct.unpack_from("<BHB", body, 0)
            if ln != len(body) - 6:
                self.bad += 1
                continue
            self.ok += 1
            yield mid


# ------------------------------------------------------------------- the test
def attempt(port, baud, label, *, flush=False, exclusive=None, dtr=None,
            rts=None, drip=False, empty_payload=False, settle=0.0,
            seconds=1.8, reopen_delay=0.0):
    """Open with one configuration, ask, and see whether the board answers."""
    kw = dict(baudrate=baud, timeout=0.1, write_timeout=1.0)
    if exclusive is not None:
        kw["exclusive"] = exclusive
    try:
        sp = serial.Serial(port, **kw)
    except TypeError:                       # pyserial < 3.3 has no `exclusive`
        kw.pop("exclusive", None)
        sp = serial.Serial(port, **kw)
    except Exception as e:
        return None, f"open failed: {e}"

    try:
        if dtr is not None:
            sp.dtr = dtr
        if rts is not None:
            sp.rts = rts
        if settle:
            time.sleep(settle)
        sp.reset_input_buffer()
        sp.reset_output_buffer()

        payload = b"" if empty_payload else S_HELLO.pack(4, 0, 0)
        dec = Decoder()
        got = set()
        n_rx = 0
        end = time.monotonic() + seconds
        seq = 0
        next_tx = 0.0

        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_tx:
                next_tx = now + 0.25
                for mid, pl in ((CMD_HELLO, payload),
                                (CMD_PING, struct.pack("<I", int(now * 1e6) & 0xFFFFFFFF))):
                    w = frame(mid, seq, pl)
                    seq = (seq + 1) & 0xFFFF
                    try:
                        if drip:
                            for b in w:      # one byte at a time, 0.5 ms apart
                                sp.write(bytes([b]))
                                sp.flush()
                                time.sleep(0.0005)
                        else:
                            sp.write(w)
                            if flush:
                                sp.flush()
                    except Exception as e:
                        return None, f"write failed: {e}"
            k = sp.in_waiting
            chunk = sp.read(k if k else 1)
            n_rx += len(chunk)
            for mid in dec.feed(chunk):
                got.add(mid)
        return (n_rx, dec, got), None
    finally:
        try:
            sp.close()
        except Exception:
            pass
        if reopen_delay:
            time.sleep(reopen_delay)


def describe(res):
    n_rx, dec, got = res
    replied = bool(got & {TLM_HELLO, TLM_PONG})
    names = {TLM_STATE: "STATE", 0x82: "PARAM", TLM_PONG: "PONG",
             TLM_TEXT: "TEXT", TLM_HELLO: "HELLO"}
    seen = ",".join(sorted(names.get(m, hex(m)) for m in got)) or "-"
    return replied, (f"rx={n_rx:6d}B frames={dec.ok:4d} bad={dec.bad:3d}  saw: {seen}")


def pick_port(explicit):
    if explicit:
        return explicit
    best = None
    for p in list_ports.comports():
        blob = " ".join(filter(None, [p.device, p.description, p.manufacturer,
                                      p.product, p.hwid])).lower()
        if "stlink" in blob or "st-link" in blob or "stm32" in blob:
            best = p.device
            if "if02" in (p.hwid or "").lower():
                break
    if not best:
        sys.exit("no ST-LINK port found; pass --port /dev/ttyACM1")
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=921600)
    a = ap.parse_args()
    port = pick_port(a.port)

    print(f"\n  port {port}   baud {a.baud}")
    print("  Each row opens the port fresh, sends CMD_HELLO and CMD_PING four")
    print("  times over ~1.8 s, and watches for a reply the firmware always"
          " gives.\n")

    trials = [
        ("baseline (pyserial defaults)",      dict()),
        ("+ flush() after every write",       dict(flush=True)),
        ("+ 200 ms settle after open",        dict(settle=0.2)),
        ("zero-length HELLO payload",         dict(empty_payload=True)),
        ("exclusive=True  (TIOCEXCL)",        dict(exclusive=True)),
        ("exclusive=False",                   dict(exclusive=False)),
        ("DTR low",                           dict(dtr=False)),
        ("DTR high (explicit)",               dict(dtr=True)),
        ("RTS low",                           dict(rts=False)),
        ("RTS high (explicit)",               dict(rts=True)),
        ("DTR+RTS both low",                  dict(dtr=False, rts=False)),
        ("DTR+RTS both high",                 dict(dtr=True, rts=True)),
        ("byte-at-a-time, 0.5 ms apart",      dict(drip=True)),
    ]

    winners, rx_any = [], False
    for label, kw in trials:
        res, err = attempt(port, a.baud, label, reopen_delay=0.15, **kw)
        if err:
            print(f"  {label:34s}  {err}")
            continue
        replied, detail = describe(res)
        rx_any = rx_any or res[0] > 0
        print(f"  {'REPLY ' if replied else '  --  '} {label:34s}  {detail}")
        if replied:
            winners.append(label)

    print()
    if winners:
        print("  A configuration got through:")
        for w in winners:
            print(f"      {w}")
        print("\n  That is the difference. Tell Claude which row won and it can")
        print("  make acc_robot.py open the port that way.")
    elif rx_any:
        print("  Nothing got through, but telemetry arrives on every row.")
        print("  The host's USB bulk-OUT to the ST-LINK is the fault, not any")
        print("  serial setting. Next, in order:")
        print("      1. Move the Nucleo to a different USB socket - on a Pi 5 the")
        print("         blue USB-3 and black USB-2 ports take different paths.")
        print("      2. dmesg | grep -i -E 'acm|stlink' | tail -30")
        print("      3. Upgrade the ST-LINK firmware (STSW-LINK007). Old V2-1")
        print("         builds stall their OUT endpoint under Linux while")
        print("         working fine on macOS - which is exactly this.")
        print("      4. Skip the ST-LINK: build acc_firmware.c with")
        print("         CFG_LINK_UART = LINK_USART6_HDR and wire PG14/PG9 to the")
        print("         Pi's GPIO14/15. No USB in the path at all.")
    else:
        print("  Nothing was received either. That is a different fault from the")
        print("  one this script was written for - check the port and the baud.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
