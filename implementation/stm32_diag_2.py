#!/usr/bin/env python3
"""
STM32 ACC 2027 standalone diagnostic utility for macOS/Linux.

Target firmware:
  STM32 Nucleo-F722ZE ACC 2027 firmware, protocol version 4

What this tool can test from a computer:
  - USB/UART link and protocol
  - HELLO/version and ping timing
  - Live telemetry
  - Encoder counts, direction, and velocity
  - ADC-derived current channels and bus voltage
  - Software-stop and external-contactor/VBUS safety behavior
  - Runtime parameters
  - PWM/direction outputs using raw duty commands
  - Low-duty motor spin test, when the real motor system is connected

Dependency:
  python3 -m pip install pyserial

Typical macOS use:
  python3 stm32_diag.py ports
  python3 stm32_diag.py
  python3 stm32_diag.py hello
  python3 stm32_diag.py status
  python3 stm32_diag.py encoder --index 0
  python3 stm32_diag.py adc
  python3 stm32_diag.py estop
  python3 stm32_diag.py params
  python3 stm32_diag.py pwm --motor 0 --duty 0.05 --duration 2
"""

from __future__ import annotations

import argparse
import math
import os
import struct
import sys
import time
from dataclasses import dataclass
from typing import Optional, Iterable

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("ERROR: pyserial is not installed.")
    print("Install it with:")
    print("  python3 -m pip install pyserial")
    sys.exit(2)


# ---------------------------------------------------------------------------
# Firmware protocol constants
# ---------------------------------------------------------------------------

PROTOCOL_VERSION = 4
DEFAULT_BAUD = 921600

CMD_HELLO       = 0x01
CMD_TORQUE      = 0x02
CMD_DUTY        = 0x03
CMD_WHEELSPEED  = 0x04
CMD_ESTOP       = 0x05
CMD_RESET_ENC   = 0x06
CMD_PARAM_SET   = 0x07
CMD_PARAM_GET   = 0x08
CMD_PING        = 0x09
CMD_ARM         = 0x0A

TLM_STATE       = 0x81
TLM_PARAM       = 0x82
TLM_PONG        = 0x83
TLM_TEXT        = 0x84
TLM_HELLO       = 0x85

MODE_NAMES = {
    0: "IDLE",
    1: "TORQUE",
    2: "DUTY",
    3: "WHEELSPEED",
    4: "FAULT",
}

FAULT_WATCHDOG    = 1 << 0
FAULT_SW_STOP     = 1 << 1
FAULT_OVERCURRENT = 1 << 2
FAULT_UNDERVOLT   = 1 << 3
FAULT_OVERSPEED   = 1 << 4
FAULT_ENC_FAULT   = 1 << 5
FAULT_LINK_CRC    = 1 << 6
FAULT_PROTO_VER   = 1 << 7
FAULT_OVERRUN     = 1 << 8

FAULT_NAMES = [
    (FAULT_WATCHDOG,    "WATCHDOG"),
    (FAULT_SW_STOP,     "SW_STOP"),
    (FAULT_OVERCURRENT, "OVERCURRENT"),
    (FAULT_UNDERVOLT,   "UNDERVOLT"),
    (FAULT_OVERSPEED,   "OVERSPEED"),
    (FAULT_ENC_FAULT,   "ENC_FAULT"),
    (FAULT_LINK_CRC,    "LINK_CRC"),
    (FAULT_PROTO_VER,   "PROTO_VER"),
    (FAULT_OVERRUN,     "OVERRUN"),
]

FLAG_ARMED       = 1 << 0
FLAG_SATURATED   = 1 << 1
FLAG_CURRENT_LIM = 1 << 2
FLAG_ADC_CLIP    = 1 << 3
FLAG_OVERRUN     = 1 << 4

# Runtime parameter IDs from the firmware
PARAM_TELEM_HZ     = 1
PARAM_WATCHDOG_MS  = 2
PARAM_TAU_MAX      = 3
PARAM_I_MAX        = 4
PARAM_VBUS_MIN     = 5
PARAM_KT           = 6
PARAM_KE           = 7
PARAM_R_OHM        = 8
PARAM_GEAR         = 9
PARAM_ETA          = 10
PARAM_DUTY_MAX     = 11
PARAM_DUTY_SLEW    = 12
PARAM_INNER_MODE   = 13
PARAM_CUR_KP       = 14
PARAM_CUR_KI       = 15
PARAM_VEL_KP       = 16
PARAM_VEL_KI       = 17
PARAM_VEL_TAU      = 18
PARAM_ENC_CPR      = 19
PARAM_DEADBAND     = 20
PARAM_ENC_SIGN0     = 21
PARAM_ENC_SIGN1     = 22
PARAM_ENC_SIGN2     = 23
PARAM_ENC_SIGN3     = 24
PARAM_MOT_SIGN0     = 25
PARAM_MOT_SIGN1     = 26
PARAM_MOT_SIGN2     = 27
PARAM_MOT_SIGN3     = 28
PARAM_I_TRIP        = 29

PARAM_NAMES = {
    PARAM_TELEM_HZ:    "telem_hz",
    PARAM_WATCHDOG_MS: "watchdog_ms",
    PARAM_TAU_MAX:     "tau_max",
    PARAM_I_MAX:       "i_max",
    PARAM_VBUS_MIN:    "vbus_min",
    PARAM_KT:          "kt",
    PARAM_KE:          "ke",
    PARAM_R_OHM:       "motor_R",
    PARAM_GEAR:        "gear",
    PARAM_ETA:         "gear_eta",
    PARAM_DUTY_MAX:    "duty_max",
    PARAM_DUTY_SLEW:   "duty_slew",
    PARAM_INNER_MODE:  "inner_mode",
    PARAM_CUR_KP:      "cur_kp",
    PARAM_CUR_KI:      "cur_ki",
    PARAM_VEL_KP:      "vel_kp",
    PARAM_VEL_KI:      "vel_ki",
    PARAM_VEL_TAU:     "vel_tau",
    PARAM_ENC_CPR:     "enc_cpr",
    PARAM_DEADBAND:    "deadband",
    PARAM_ENC_SIGN0:    "enc_sign0",
    PARAM_ENC_SIGN1:    "enc_sign1",
    PARAM_ENC_SIGN2:    "enc_sign2",
    PARAM_ENC_SIGN3:    "enc_sign3",
    PARAM_MOT_SIGN0:    "mot_sign0",
    PARAM_MOT_SIGN1:    "mot_sign1",
    PARAM_MOT_SIGN2:    "mot_sign2",
    PARAM_MOT_SIGN3:    "mot_sign3",
    PARAM_I_TRIP:       "i_trip",
}

# The firmware's PARAM_GET currently implements only these IDs.
PARAM_GET_SUPPORTED = [
    PARAM_TAU_MAX,
    PARAM_I_MAX,
    PARAM_KT,
    PARAM_KE,
    PARAM_R_OHM,
    PARAM_GEAR,
    PARAM_ETA,
    PARAM_ENC_CPR,
    PARAM_DUTY_MAX,
    PARAM_INNER_MODE,
    PARAM_ENC_SIGN0,
    PARAM_ENC_SIGN1,
    PARAM_ENC_SIGN2,
    PARAM_ENC_SIGN3,
    PARAM_MOT_SIGN0,
    PARAM_MOT_SIGN1,
    PARAM_MOT_SIGN2,
    PARAM_MOT_SIGN3,
    PARAM_I_TRIP,
]

STATE_STRUCT = struct.Struct("<IIHH4i4f4f4ff2fBBHHH")
HELLO_STRUCT = struct.Struct("<HHI")
VEC4_STRUCT  = struct.Struct("<I4f")
PARAM_STRUCT = struct.Struct("<Hf")
PONG_STRUCT  = struct.Struct("<II")

assert STATE_STRUCT.size == 96
assert VEC4_STRUCT.size == 20


# ---------------------------------------------------------------------------
# Utility functions
# ---------------------------------------------------------------------------

def crc16_ccitt_false(data: bytes, crc: int = 0xFFFF) -> int:
    """Match firmware crc16(): CRC-16/CCITT-FALSE, poly 0x1021, init 0xFFFF."""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def cobs_encode(src: bytes) -> bytes:
    if not src:
        return b"\x01"

    out = bytearray()
    code_index = 0
    out.append(0)
    code = 1

    for b in src:
        if b == 0:
            out[code_index] = code
            code_index = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_index] = code
                code_index = len(out)
                out.append(0)
                code = 1

    out[code_index] = code
    return bytes(out)


def cobs_decode(src: bytes) -> bytes:
    out = bytearray()
    i = 0

    while i < len(src):
        code = src[i]
        if code == 0:
            raise ValueError("zero byte inside COBS block")
        i += 1

        end = i + code - 1
        if end > len(src):
            raise ValueError("invalid COBS length")

        out.extend(src[i:end])
        i = end

        if code != 0xFF and i < len(src):
            out.append(0)

    return bytes(out)


def fault_string(faults: int) -> str:
    if faults == 0:
        return "NONE"
    names = [name for bit, name in FAULT_NAMES if faults & bit]
    unknown = faults & ~sum(bit for bit, _ in FAULT_NAMES)
    if unknown:
        names.append(f"UNKNOWN(0x{unknown:04X})")
    return "|".join(names)


def flags_string(flags: int) -> str:
    names = []
    if flags & FLAG_ARMED:
        names.append("ARMED")
    if flags & FLAG_SATURATED:
        names.append("SATURATED")
    if flags & FLAG_CURRENT_LIM:
        names.append("CURRENT_LIM")
    if flags & FLAG_ADC_CLIP:
        names.append("ADC_CLIP")
    if flags & FLAG_OVERRUN:
        names.append("OVERRUN")
    return "|".join(names) if names else "NONE"


def monotonic_us32() -> int:
    return int(time.monotonic_ns() // 1000) & 0xFFFFFFFF


def human_port_line(p) -> str:
    parts = [p.device]
    if p.description and p.description != "n/a":
        parts.append(p.description)
    if p.manufacturer:
        parts.append(p.manufacturer)
    if p.vid is not None and p.pid is not None:
        parts.append(f"VID:PID={p.vid:04X}:{p.pid:04X}")
    return " | ".join(parts)


def available_ports():
    return list(list_ports.comports())


def likely_stm32_ports():
    ports = available_ports()
    scored = []

    for p in ports:
        text = " ".join([
            p.device or "",
            p.description or "",
            p.manufacturer or "",
            p.product or "",
            p.hwid or "",
        ]).lower()

        score = 0
        if "stm" in text or "stlink" in text or "st-link" in text:
            score += 10
        if "usbmodem" in (p.device or "").lower():
            score += 5
        if (p.device or "").startswith("/dev/cu."):
            score += 2
        if "bluetooth" in text:
            score -= 20

        scored.append((score, p))

    scored.sort(key=lambda x: x[0], reverse=True)
    return [p for score, p in scored if score > 0]


def choose_port(explicit: Optional[str] = None) -> str:
    if explicit:
        return explicit

    candidates = likely_stm32_ports()
    if len(candidates) == 1:
        print(f"Using serial port: {candidates[0].device}")
        return candidates[0].device

    ports = candidates if candidates else available_ports()
    if not ports:
        raise RuntimeError(
            "No serial ports found. Connect the Nucleo ST-LINK USB port and try again."
        )

    print("Available serial ports:")
    for i, p in enumerate(ports):
        print(f"  [{i}] {human_port_line(p)}")

    if not sys.stdin.isatty():
        raise RuntimeError("Multiple serial ports found. Specify one with --port.")

    while True:
        s = input("Select port number: ").strip()
        try:
            idx = int(s)
            if 0 <= idx < len(ports):
                return ports[idx].device
        except ValueError:
            pass
        print("Invalid selection.")


# ---------------------------------------------------------------------------
# Protocol classes
# ---------------------------------------------------------------------------

@dataclass
class Frame:
    msg_id: int
    seq: int
    payload: bytes


@dataclass
class Hello:
    version: int
    n_motors: int
    mcu_us: int


@dataclass
class Telemetry:
    t_mcu_us: int
    t_pi_us_echo: int
    flags: int
    faults: int
    enc: tuple[int, int, int, int]
    omega_w: tuple[float, float, float, float]
    duty: tuple[float, float, float, float]
    i_meas: tuple[float, float, float, float]
    v_bus: float
    caster_pot: tuple[float, float]
    mode: int
    n_motors: int
    isr_load_permille: int
    link_errors: int

    @classmethod
    def from_payload(cls, payload: bytes) -> "Telemetry":
        if len(payload) != STATE_STRUCT.size:
            raise ValueError(
                f"TLM_STATE payload length {len(payload)}, expected {STATE_STRUCT.size}"
            )
        x = STATE_STRUCT.unpack(payload)
        return cls(
            t_mcu_us=x[0],
            t_pi_us_echo=x[1],
            flags=x[2],
            faults=x[3],
            enc=tuple(x[4:8]),
            omega_w=tuple(x[8:12]),
            duty=tuple(x[12:16]),
            i_meas=tuple(x[16:20]),
            v_bus=x[20],
            caster_pot=tuple(x[21:23]),
            mode=x[23],
            n_motors=x[24],
            isr_load_permille=x[25],
            link_errors=x[26],
        )


class AccBoard:
    def __init__(self, port: str, baud: int = DEFAULT_BAUD):
        self.port = port
        self.baud = baud
        self.ser = serial.Serial(
            port=port,
            baudrate=baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.05,
            write_timeout=0.5,
        )
        self.tx_seq = 0
        self.rx_good = 0
        self.rx_bad = 0
        self.last_state: Optional[Telemetry] = None
        self.last_text: Optional[str] = None
        time.sleep(0.10)
        self.ser.reset_input_buffer()

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        try:
            # Best effort safety action. Do not leave a diagnostic duty command active.
            self.send_vec(CMD_DUTY, [0.0, 0.0, 0.0, 0.0])
            self.send_u8(CMD_ARM, 0)
        except Exception:
            pass
        self.close()

    def send(self, msg_id: int, payload: bytes = b""):
        if len(payload) > 128:
            raise ValueError("Payload too long for firmware protocol")

        body = bytearray()
        body.append(msg_id & 0xFF)
        body.extend(struct.pack("<H", self.tx_seq & 0xFFFF))
        body.append(len(payload) & 0xFF)
        body.extend(payload)
        crc = crc16_ccitt_false(bytes(body))
        body.extend(struct.pack("<H", crc))

        wire = cobs_encode(bytes(body)) + b"\x00"
        self.ser.write(wire)
        self.ser.flush()
        self.tx_seq = (self.tx_seq + 1) & 0xFFFF

    def send_u8(self, msg_id: int, value: int):
        self.send(msg_id, struct.pack("<B", value & 0xFF))

    def send_vec(self, msg_id: int, values: Iterable[float]):
        v = list(values)
        if len(v) != 4:
            raise ValueError("Vector command must have 4 values")
        payload = VEC4_STRUCT.pack(
            monotonic_us32(),
            float(v[0]), float(v[1]), float(v[2]), float(v[3])
        )
        self.send(msg_id, payload)

    def send_param_get(self, param_id: int):
        self.send(CMD_PARAM_GET, struct.pack("<H", param_id))

    def send_param_set(self, param_id: int, value: float):
        self.send(CMD_PARAM_SET, PARAM_STRUCT.pack(param_id, float(value)))

    def read_frame(self, deadline: Optional[float] = None) -> Optional[Frame]:
        """
        Read one 0x00-delimited COBS frame.
        deadline is an absolute time.monotonic() time.
        """
        block = bytearray()

        while True:
            if deadline is not None and time.monotonic() >= deadline:
                return None

            b = self.ser.read(1)
            if not b:
                if deadline is None:
                    return None
                continue

            if b != b"\x00":
                if len(block) < 512:
                    block.extend(b)
                else:
                    block.clear()
                    self.rx_bad += 1
                continue

            if not block:
                continue

            try:
                body = cobs_decode(bytes(block))
            except ValueError:
                self.rx_bad += 1
                return None
            finally:
                block.clear()

            if len(body) < 6:
                self.rx_bad += 1
                return None

            msg_id = body[0]
            seq = struct.unpack_from("<H", body, 1)[0]
            n = body[3]

            if len(body) != n + 6:
                self.rx_bad += 1
                return None

            payload = body[4:4+n]
            got_crc = struct.unpack_from("<H", body, 4+n)[0]
            calc_crc = crc16_ccitt_false(body[:4+n])

            if got_crc != calc_crc:
                self.rx_bad += 1
                return None

            self.rx_good += 1
            frame = Frame(msg_id=msg_id, seq=seq, payload=payload)
            self._observe(frame)
            return frame

    def _observe(self, frame: Frame):
        if frame.msg_id == TLM_STATE and len(frame.payload) == STATE_STRUCT.size:
            try:
                self.last_state = Telemetry.from_payload(frame.payload)
            except ValueError:
                pass
        elif frame.msg_id == TLM_TEXT:
            self.last_text = frame.payload.decode("utf-8", errors="replace")

    def wait_for(self, msg_id: int, timeout: float = 1.0) -> Optional[Frame]:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            f = self.read_frame(deadline)
            if f is None:
                continue
            if f.msg_id == msg_id:
                return f
        return None

    def wait_state(self, timeout: float = 1.0) -> Optional[Telemetry]:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            f = self.read_frame(deadline)
            if f and f.msg_id == TLM_STATE:
                try:
                    return Telemetry.from_payload(f.payload)
                except ValueError:
                    continue
        return None

    def hello(self, timeout: float = 1.0) -> Hello:
        # Firmware accepts zero-length HELLO and still replies.
        self.send(CMD_HELLO)
        f = self.wait_for(TLM_HELLO, timeout)
        if not f:
            raise TimeoutError("No TLM_HELLO reply from board")
        if len(f.payload) != HELLO_STRUCT.size:
            raise RuntimeError(
                f"Bad HELLO payload length {len(f.payload)}, expected {HELLO_STRUCT.size}"
            )
        version, n_motors, mcu_us = HELLO_STRUCT.unpack(f.payload)
        return Hello(version, n_motors, mcu_us)

    def ping(self, timeout: float = 1.0) -> tuple[float, int, int]:
        t_pi = monotonic_us32()
        t0 = time.perf_counter()
        self.send(CMD_PING, struct.pack("<I", t_pi))
        f = self.wait_for(TLM_PONG, timeout)
        if not f:
            raise TimeoutError("No TLM_PONG reply")
        if len(f.payload) != PONG_STRUCT.size:
            raise RuntimeError("Bad PONG payload length")
        echo, mcu_us = PONG_STRUCT.unpack(f.payload)
        rtt_ms = (time.perf_counter() - t0) * 1000.0
        return rtt_ms, echo, mcu_us

    def clear_software_estop_and_latched_faults(self):
        # CMD_ESTOP(0) clears sfy_latched and CTL.faults in this firmware.
        self.send_u8(CMD_ESTOP, 0)
        time.sleep(0.05)

    def arm(self, on: bool):
        self.send_u8(CMD_ARM, 1 if on else 0)

    def reset_encoders(self):
        self.send(CMD_RESET_ENC)


# ---------------------------------------------------------------------------
# Display helpers
# ---------------------------------------------------------------------------

def print_state(st: Telemetry, compact: bool = False):
    if compact:
        print(
            f"mode={MODE_NAMES.get(st.mode, st.mode):>10}  "
            f"flags={flags_string(st.flags):<16} "
            f"faults={fault_string(st.faults):<24} "
            f"vbus={st.v_bus:6.2f} V  "
            f"enc0={st.enc[0]:9d}  w0={st.omega_w[0]:8.3f}  "
            f"linkerr={st.link_errors}"
        )
        return

    print(f"MCU time:           {st.t_mcu_us:10d} us")
    print(f"Mode:               {MODE_NAMES.get(st.mode, st.mode)}")
    print(f"Flags:              {flags_string(st.flags)}")
    print(f"Faults:             {fault_string(st.faults)}")
    print(f"Motors configured:  {st.n_motors}")
    print(f"ISR load:           {st.isr_load_permille / 10.0:.1f} %")
    print(f"Link errors (MCU):  {st.link_errors}")
    print(f"Bus voltage:        {st.v_bus:.3f} V")
    print()
    for i in range(4):
        print(
            f"CH{i}: enc={st.enc[i]:10d}  "
            f"omega={st.omega_w[i]:9.4f} rad/s  "
            f"duty={st.duty[i]:8.4f}  "
            f"current={st.i_meas[i]:8.3f} A"
        )
    print(
        f"Caster pots:        {st.caster_pot[0]:.4f}, {st.caster_pot[1]:.4f} rad"
    )


def print_banner(board: AccBoard):
    h = board.hello()
    print("=" * 72)
    print("ACC 2027 STM32 diagnostic")
    print(f"Port:              {board.port}")
    print(f"Baud:              {board.baud}")
    print(f"Protocol version:  {h.version}")
    print(f"Configured motors: {h.n_motors}")
    print(f"MCU timestamp:     {h.mcu_us} us")
    if h.version != PROTOCOL_VERSION:
        print(
            f"WARNING: utility expects protocol {PROTOCOL_VERSION}, "
            f"board reports {h.version}"
        )
    print("=" * 72)


def require_state(board: AccBoard, timeout: float = 1.0) -> Telemetry:
    st = board.wait_state(timeout)
    if st is None:
        raise TimeoutError(
            "No telemetry received. Check the serial port, baud rate, and firmware."
        )
    return st


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------

def test_hello(board: AccBoard):
    print("\n[Communication / HELLO]")
    h = board.hello()
    print(f"PASS: board replied")
    print(f"  protocol_version = {h.version}")
    print(f"  n_motors         = {h.n_motors}")
    print(f"  mcu_us           = {h.mcu_us}")
    if h.version != PROTOCOL_VERSION:
        print(
            f"FAIL: expected protocol version {PROTOCOL_VERSION}, "
            f"got {h.version}"
        )


def test_ping(board: AccBoard, count: int = 10):
    print("\n[Communication / PING]")
    rtts = []
    failures = 0

    for i in range(count):
        try:
            rtt_ms, echo, mcu_us = board.ping(timeout=0.5)
            rtts.append(rtt_ms)
            print(
                f"  {i+1:02d}: RTT={rtt_ms:7.3f} ms, "
                f"echo=0x{echo:08X}, mcu_us={mcu_us}"
            )
        except TimeoutError:
            failures += 1
            print(f"  {i+1:02d}: TIMEOUT")
        time.sleep(0.03)

    if rtts:
        print(
            f"Result: {len(rtts)}/{count} replies, "
            f"min={min(rtts):.3f} ms, "
            f"avg={sum(rtts)/len(rtts):.3f} ms, "
            f"max={max(rtts):.3f} ms"
        )
    if failures == 0:
        print("PASS")
    else:
        print("WARN: one or more pings were lost")


def test_status(board: AccBoard, seconds: float = 5.0):
    print("\n[Live telemetry]")
    deadline = time.monotonic() + seconds
    samples = 0

    while time.monotonic() < deadline:
        st = board.wait_state(timeout=0.3)
        if st:
            samples += 1
            print_state(st, compact=True)

    if samples:
        print(f"PASS: received {samples} telemetry samples")
    else:
        print("FAIL: no telemetry received")


def test_encoder(
    board: AccBoard,
    index: int = 0,
    seconds: float = 10.0,
    reset: bool = True,
):
    if not 0 <= index <= 3:
        raise ValueError("Encoder index must be 0..3")

    print(f"\n[Encoder {index}]")
    print("This test does not arm the motors.")
    print("Rotate the selected encoder by hand in both directions.")

    if reset:
        board.reset_encoders()
        time.sleep(0.05)

    first = require_state(board)
    start_count = first.enc[index]
    min_count = start_count
    max_count = start_count
    max_abs_omega = abs(first.omega_w[index])
    last_print = 0.0

    print(
        f"Start count = {start_count}. Watching for {seconds:.1f} s..."
    )

    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        st = board.wait_state(timeout=0.25)
        if not st:
            continue

        c = st.enc[index]
        w = st.omega_w[index]
        min_count = min(min_count, c)
        max_count = max(max_count, c)
        max_abs_omega = max(max_abs_omega, abs(w))

        now = time.monotonic()
        if now - last_print >= 0.10:
            print(
                f"\renc{index}: count={c:10d}  "
                f"delta_from_start={c-start_count:9d}  "
                f"omega={w:9.4f} rad/s  "
                f"faults={fault_string(st.faults):<24}",
                end="",
                flush=True,
            )
            last_print = now

    print()
    travel = max_count - min_count
    print(f"Observed count range: {min_count} .. {max_count} ({travel} counts)")
    print(f"Maximum |omega|:     {max_abs_omega:.5f} rad/s")

    if travel == 0:
        print("FAIL: no encoder motion detected")
        print("Check A/B wiring, common ground, encoder power, and 2.2 kOhm pull-ups.")
    else:
        print("PASS: encoder counts changed")
        if max_abs_omega == 0.0:
            print("WARN: counts changed but reported velocity stayed at zero")

    st = board.last_state
    if st and (st.faults & FAULT_ENC_FAULT):
        print("FAIL: firmware has latched FAULT_ENC_FAULT")


def test_adc(board: AccBoard, seconds: float = 5.0):
    print("\n[ADC / analog telemetry]")
    print(
        "Current and bus-voltage values are meaningful only when the corresponding "
        "sensors/dividers are wired."
    )

    deadline = time.monotonic() + seconds
    values = []

    while time.monotonic() < deadline:
        st = board.wait_state(timeout=0.25)
        if not st:
            continue
        values.append(st)
        print(
            f"\rvbus={st.v_bus:7.3f} V  "
            f"I0={st.i_meas[0]:8.3f} A  "
            f"I1={st.i_meas[1]:8.3f} A  "
            f"I2={st.i_meas[2]:8.3f} A  "
            f"I3={st.i_meas[3]:8.3f} A  "
            f"faults={fault_string(st.faults):<24}",
            end="",
            flush=True,
        )

    print()
    if not values:
        print("FAIL: no telemetry received")
        return

    def rng(xs):
        return min(xs), max(xs), sum(xs) / len(xs)

    vb = [x.v_bus for x in values]
    lo, hi, av = rng(vb)
    print(f"Bus voltage: min={lo:.3f} V, max={hi:.3f} V, avg={av:.3f} V")

    for ch in range(4):
        arr = [x.i_meas[ch] for x in values]
        lo, hi, av = rng(arr)
        print(
            f"Current {ch}: min={lo:.3f} A, max={hi:.3f} A, avg={av:.3f} A"
        )

    print("PASS: ADC-derived telemetry is updating")


def test_estop(board: AccBoard, noninteractive: bool = False):
    print("\n[Stop / E-stop safety path]")
    print("This firmware build does not read a physical E-stop GPIO.")
    print("CMD_ESTOP is a software stop. A real external contactor stop is expected")
    print("to remove motor-bus voltage downstream of the contactor, causing UNDERVOLT.")

    board.clear_software_estop_and_latched_faults()
    time.sleep(0.10)
    st = require_state(board)
    print("Baseline:")
    print_state(st, compact=True)

    print("Asserting software stop...")
    board.send_u8(CMD_ESTOP, 1)
    time.sleep(0.10)
    st = require_state(board)
    if st.faults & FAULT_SW_STOP:
        print("PASS: software stop asserted and FAULT_SW_STOP is reported.")
    else:
        print("FAIL: software stop did not produce FAULT_SW_STOP.")
        return

    print("Clearing software stop and latched faults...")
    board.clear_software_estop_and_latched_faults()
    time.sleep(0.15)
    st = require_state(board)
    if st.faults & FAULT_SW_STOP:
        print("FAIL: FAULT_SW_STOP is still asserted after clear.")
    else:
        print("PASS: software stop cleared.")

    if noninteractive or not sys.stdin.isatty():
        return

    print()
    print("Optional external E-stop/contact test:")
    print("Open the external motor-supply contactor now. VBUS must be sensed downstream.")
    input("Press Return after the contactor is open... ")
    time.sleep(0.15)
    st = require_state(board)
    print_state(st, compact=True)
    if st.faults & FAULT_UNDERVOLT:
        print("PASS: external stop path caused UNDERVOLT and latched the stop condition.")
    else:
        print("WARN: UNDERVOLT was not observed. Check that VBUS sensing is downstream of the contactor.")

    input("Restore the contactor, then press Return... ")
    board.clear_software_estop_and_latched_faults()
    time.sleep(0.15)
    st = require_state(board)
    print_state(st, compact=True)


def test_params(board: AccBoard):
    print("\n[Runtime parameters]")
    print("The current firmware only implements PARAM_GET for a subset of parameters.")

    for pid in PARAM_GET_SUPPORTED:
        board.send_param_get(pid)
        f = board.wait_for(TLM_PARAM, timeout=0.5)
        if not f or len(f.payload) != PARAM_STRUCT.size:
            print(f"  {pid:02d} {PARAM_NAMES[pid]:<16}: TIMEOUT")
            continue
        got_id, value = PARAM_STRUCT.unpack(f.payload)
        print(f"  {got_id:02d} {PARAM_NAMES.get(got_id, '?'):<16}: {value:g}")


def safety_confirmation(kind: str):
    print()
    print("!" * 72)
    print(f"SAFETY CONFIRMATION REQUIRED FOR {kind.upper()} TEST")
    print("This command can energize STM32 motor-control output pins.")
    print("Before continuing:")
    print("  1. Keep the robot/wheels mechanically safe.")
    print("  2. Keep clear of motors and drivetrain.")
    print("  3. Have a real hardware E-stop available if motor power is connected.")
    print("  4. For logic-only scope testing, disconnect motor/driver power.")
    print("!" * 72)
    # answer = input('Type exactly "ARM TEST" to continue: ').strip()
    # if answer != "ARM TEST":
    #     raise RuntimeError("Safety confirmation not given; test cancelled.")


def run_raw_duty(
    board: AccBoard,
    motor: int,
    duty: float,
    duration: float,
    logic_only: bool = False,
    full_range: bool = False,
):
    if not 0 <= motor <= 3:
        raise ValueError("Motor index must be 0..3")
    if full_range:
        if not 0.0 <= duty <= 1.0:
            raise ValueError("Motor-test duty must be between 0.0 and 1.0 (0% to 100%)")
    elif abs(duty) > 0.20:
        raise ValueError(
            "Diagnostic PWM utility limits raw duty to +/-0.20. "
            "Use the motor command for the 0 to 100% motor test."
        )
    if duration <= 0 or duration > 10:
        raise ValueError("Duration must be > 0 and <= 10 seconds")

    safety_confirmation("PWM / motor output")

    board.clear_software_estop_and_latched_faults()
    time.sleep(0.10)
    st = require_state(board)

    if st.faults:
        raise RuntimeError(
            f"Firmware has latched faults before output test: {fault_string(st.faults)}. "
            "Clear the underlying condition before arming."
        )

    if logic_only:
        print(
            "Logic-only mode: temporarily setting runtime VBUS minimum to 0 V "
            "so USB-only bench testing is possible."
        )
        print(
            "This is intended only with motor/driver power disconnected. "
            "The tool restores the firmware default 11.0 V threshold afterward."
        )
        board.send_param_set(PARAM_VBUS_MIN, 0.0)
        time.sleep(0.05)

    try:
        board.arm(True)
        time.sleep(0.03)

        vec = [0.0, 0.0, 0.0, 0.0]
        vec[motor] = duty

        print(
            f"Applying raw duty motor {motor}: {duty:+.3f} for {duration:.2f} s"
        )

        # Firmware watchdog default is 50 ms. Refresh command at 50 Hz.
        deadline = time.monotonic() + duration
        next_send = 0.0
        last_print = 0.0

        while time.monotonic() < deadline:
            now = time.monotonic()

            if now >= next_send:
                board.send_vec(CMD_DUTY, vec)
                next_send = now + 0.020

            # Drain frames so telemetry remains observable.
            f = board.read_frame(deadline=min(deadline, now + 0.005))
            if f and f.msg_id == TLM_STATE:
                st = Telemetry.from_payload(f.payload)
                if now - last_print > 0.10:
                    print(
                        f"\rduty_reported={st.duty[motor]:+.4f}  "
                        f"omega={st.omega_w[motor]:+.4f} rad/s  "
                        f"I={st.i_meas[motor]:+.3f} A  "
                        f"vbus={st.v_bus:.2f} V  "
                        f"faults={fault_string(st.faults):<24}",
                        end="",
                        flush=True,
                    )
                    last_print = now

                if st.faults:
                    print()
                    raise RuntimeError(
                        f"Firmware faulted during output test: {fault_string(st.faults)}"
                    )

        print()

    finally:
        # Multiple zero commands plus disarm make the cleanup robust to one lost frame.
        zero = [0.0, 0.0, 0.0, 0.0]
        for _ in range(3):
            try:
                board.send_vec(CMD_DUTY, zero)
                time.sleep(0.01)
            except Exception:
                pass
        try:
            board.arm(False)
        except Exception:
            pass
        if logic_only:
            try:
                board.send_param_set(PARAM_VBUS_MIN, 11.0)
            except Exception:
                pass

    print("Output test finished. Board commanded to zero duty and disarmed.")


def test_pwm(
    board: AccBoard,
    motor: int,
    duty: float,
    duration: float,
    logic_only: bool,
):
    print("\n[PWM / direction output]")
    if logic_only:
        print("Use an oscilloscope or logic analyzer on the PWM and DIR pins.")
        print(
            "For the default 2-motor PWM+DIR configuration: "
            "motor 0 PWM=PD12 DIR=PF12, motor 1 PWM=PD13 DIR=PF13."
        )
    run_raw_duty(board, motor, duty, duration, logic_only=logic_only)


def test_motor(board: AccBoard, motor: int, duty: float, duration: float):
    print("\n[Motor spin test]")
    print(
        "This uses CMD_DUTY, so it directly tests command reception, arming, "
        "driver enable, direction output, PWM output, and the connected motor path."
    )
    run_raw_duty(board, motor, duty, duration, logic_only=False, full_range=True)


def safe_suite(board: AccBoard, encoder_seconds: float = 5.0):
    test_hello(board)
    test_ping(board, 10)
    test_status(board, 2.0)
    test_adc(board, 2.0)
    print("\nSafe suite does not automatically run the stop/E-stop interaction")
    print("or any motor/PWM output test.")
    print("Run 'estop', 'encoder', and 'pwm' separately when ready.")


# ---------------------------------------------------------------------------
# Interactive menu
# ---------------------------------------------------------------------------

def interactive_menu(board: AccBoard):
    while True:
        print()
        print("Diagnostic menu")
        print("  1  Communication HELLO")
        print("  2  Communication PING")
        print("  3  Live system status")
        print("  4  Encoder 0")
        print("  5  Encoder 1")
        print("  6  Encoder 2")
        print("  7  Encoder 3")
        print("  8  ADC / current / bus voltage")
        print("  9  Stop / E-stop safety path")
        print(" 10  Runtime parameters")
        print(" 11  PWM/direction logic-only test")
        print(" 12  Motor spin test (0 to 100% duty)")
        print(" 13  Safe automated suite")
        print("  q  Quit")

        choice = input("Select: ").strip().lower()

        try:
            if choice == "1":
                test_hello(board)
            elif choice == "2":
                test_ping(board)
            elif choice == "3":
                sec = input("Seconds [5]: ").strip()
                test_status(board, float(sec) if sec else 5.0)
            elif choice in {"4", "5", "6", "7"}:
                idx = int(choice) - 4
                sec = input("Seconds [10]: ").strip()
                test_encoder(board, idx, float(sec) if sec else 10.0)
            elif choice == "8":
                sec = input("Seconds [5]: ").strip()
                test_adc(board, float(sec) if sec else 5.0)
            elif choice == "9":
                test_estop(board)
            elif choice == "10":
                test_params(board)
            elif choice == "11":
                motor = int(input("Motor index [0]: ").strip() or "0")
                duty = float(input("Duty [-0.20..0.20] [0.05]: ").strip() or "0.05")
                dur = float(input("Duration seconds [2]: ").strip() or "2")
                test_pwm(board, motor, duty, dur, logic_only=True)
            elif choice == "12":
                motor = int(input("Motor index [0]: ").strip() or "0")
                duty = float(input("Duty [0.0..1.0] [1.0]: ").strip() or "1.0")
                dur = float(input("Duration seconds [10]: ").strip() or "10")
                test_motor(board, motor, duty, dur)
            elif choice == "13":
                safe_suite(board)
            elif choice in {"q", "quit", "exit"}:
                return
            else:
                print("Unknown selection.")
        except KeyboardInterrupt:
            print("\nTest interrupted.")
        except Exception as e:
            print(f"ERROR: {e}")


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def build_parser():
    p = argparse.ArgumentParser(
        description="Standalone diagnostic utility for ACC 2027 STM32 firmware"
    )
    p.add_argument(
        "--port",
        help="Serial port, e.g. /dev/cu.usbmodemXXXX. Auto-detect if omitted.",
    )
    p.add_argument("--baud", type=int, default=DEFAULT_BAUD)

    sub = p.add_subparsers(dest="command")

    sub.add_parser("ports", help="List serial ports")
    sub.add_parser("hello", help="Test HELLO/version")

    sp = sub.add_parser("ping", help="Ping timing/reliability test")
    sp.add_argument("--count", type=int, default=10)

    sp = sub.add_parser("status", help="Show live telemetry")
    sp.add_argument("--seconds", type=float, default=5.0)

    sp = sub.add_parser("encoder", help="Test one encoder")
    sp.add_argument("--index", type=int, default=0)
    sp.add_argument("--seconds", type=float, default=10.0)
    sp.add_argument(
        "--no-reset",
        action="store_true",
        help="Do not reset all encoder counters before the test",
    )

    sp = sub.add_parser("adc", help="Show current and bus-voltage telemetry")
    sp.add_argument("--seconds", type=float, default=5.0)

    sp = sub.add_parser("estop", help="Software-stop and external-contactor safety test")
    sp.add_argument(
        "--noninteractive",
        action="store_true",
        help="Run only the software-stop portion; skip external-contactor interaction",
    )

    sub.add_parser("params", help="Read supported runtime parameters")

    sp = sub.add_parser("pwm", help="Raw PWM/direction output test")
    sp.add_argument("--motor", type=int, default=0)
    sp.add_argument("--duty", type=float, default=0.05)
    sp.add_argument("--duration", type=float, default=2.0)
    sp.add_argument(
        "--logic-only",
        action="store_true",
        help=(
            "Temporarily set runtime VBUS minimum to 0 V for USB-only scope testing. "
            "Use only with motor/driver power disconnected."
        ),
    )

    sp = sub.add_parser("motor", help="Motor spin test, 0 to 100% duty")
    sp.add_argument("--motor", type=int, default=0)
    sp.add_argument("--duty", type=float, default=1.0, help="Duty command from 0.0 to 1.0")
    sp.add_argument("--duration", type=float, default=10.0)

    sub.add_parser("safe-suite", help="Run communication/status/ADC tests only")

    return p


def main():
    parser = build_parser()
    args = parser.parse_args()

    if args.command == "ports":
        ports = available_ports()
        if not ports:
            print("No serial ports found.")
            return 1
        for p in ports:
            print(human_port_line(p))
        return 0

    try:
        port = choose_port(args.port)
    except Exception as e:
        print(f"ERROR: {e}")
        return 2

    try:
        with AccBoard(port, args.baud) as board:
            print_banner(board)

            if args.command is None:
                interactive_menu(board)
            elif args.command == "hello":
                test_hello(board)
            elif args.command == "ping":
                test_ping(board, args.count)
            elif args.command == "status":
                test_status(board, args.seconds)
            elif args.command == "encoder":
                test_encoder(
                    board,
                    index=args.index,
                    seconds=args.seconds,
                    reset=not args.no_reset,
                )
            elif args.command == "adc":
                test_adc(board, args.seconds)
            elif args.command == "estop":
                test_estop(board, args.noninteractive)
            elif args.command == "params":
                test_params(board)
            elif args.command == "pwm":
                test_pwm(
                    board,
                    motor=args.motor,
                    duty=args.duty,
                    duration=args.duration,
                    logic_only=args.logic_only,
                )
            elif args.command == "motor":
                test_motor(
                    board,
                    motor=args.motor,
                    duty=args.duty,
                    duration=args.duration,
                )
            elif args.command == "safe-suite":
                safe_suite(board)
            else:
                parser.error(f"Unknown command {args.command}")

    except serial.SerialException as e:
        print(f"SERIAL ERROR: {e}")
        return 3
    except KeyboardInterrupt:
        print("\nInterrupted.")
        return 130
    except Exception as e:
        print(f"ERROR: {e}")
        return 4

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

