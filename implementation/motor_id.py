#!/usr/bin/env python3
# =============================================================================
#  motor_id.py - stand-alone identification of MOTOR_R, MOTOR_KE, MOTOR_KT
#                (and, optionally, GEAR_ETA) for the ACC 2027 robot.
#
#  Why this file exists
#  --------------------
#  `acc_robot.py calib motor` prints nan for k_e often enough to be useless.
#  Its routine has five separate ways to collect nothing and then say so only
#  at the very end, when the wheels have already stopped and the operator has
#  no idea which of them fired:
#
#    1. It never checks that the board actually ARMED. ctl_arm() in
#       acc_firmware.c refuses silently - it only writes a line into the MCU's
#       text queue - when a fault is latched, when the bus is low, or when an
#       encoder still reads a plausibility fault. `_arm()` in acc_robot.py
#       does not read FLAG_ARMED afterwards and does not drain that queue, so
#       a refused arm looks exactly like a successful one. Every duty command
#       is then ignored, the wheels never turn, w_motor stays below the
#       1.0 rad/s gate, the k_e list ends up empty and `_stat` prints nan.
#       THIS IS THE MOST LIKELY CAUSE OF WHAT YOU ARE SEEING.
#
#    2. The resistance stage drives duty 0.05/0.08/0.11 and demands at least
#       0.1 A. If the bridge, the gearbox or a stiff wheel needs more than
#       11% duty to draw measurable current, all three points are rejected,
#       R comes back nan, and the k_e stage then silently substitutes R = 0.
#
#    3. It averages the two motors together (`|cur[:2]|.mean()`), so one dead
#       channel - a disconnected encoder, an unplugged current sensor, a
#       driver that never enabled - is hidden behind the healthy one instead
#       of being named.
#
#    4. It computes k_e pointwise as (d*vb - i*R)/wm. Every error in R, every
#       bridge voltage drop and every current-sensor offset lands directly in
#       k_e, and the spread across four points is reported as if it were
#       measurement noise.
#
#    5. It uses the COMMANDED duty as the terminal voltage. The firmware slew-
#       limits duty at CFG_DUTY_SLEW_PER_S and saturates it at CFG_DUTY_MAX,
#       and reports what it actually applied in st.duty. That is the number
#       the motor saw.
#
#  What this file does instead
#  ---------------------------
#  Same physics, none of the silent failures:
#
#    * verifies FLAG_ARMED after arming and prints whatever the firmware said
#      about it; refuses to continue rather than driving a disarmed board;
#    * identifies each motor SEPARATELY, so a dead channel names itself;
#    * sweeps both polarities and fits, rather than dividing point by point:
#
#          locked rotor (w = 0):   d*vb  =  R*i + V0*sign(d)
#          free spin:              d*vb - R*i - V0*sign(d)  =  ke*w_motor
#
#      V0 is the bridge/brush drop, which the old routine folded into R and
#      which is the reason a one-point R = V/I is always too large;
#    * uses the APPLIED duty from telemetry, not the commanded one;
#    * never throws a measurement away without printing the gate that ate it,
#      and prints a diagnosis section when a fit has too little data;
#    * saves every point to JSON so the fit can be redone offline (`replay`);
#    * has a `check` stage that finds the usual causes BEFORE any wheel turns,
#      and a `selftest` that validates the fitting maths with no hardware.
#
#  k_t = k_e exactly, in SI units, for any DC machine - it is one constant
#  written two ways. This file reports it as one number and does not pretend
#  the two were measured independently. The optional `torque` stage measures
#  the product k_t*eta against a scale, which is what actually identifies
#  GEAR_ETA.
#
#  Usage
#  -----
#      python3 motor_id.py check          # no motion: link, sensors, encoders
#      python3 motor_id.py lock           # locked rotor  -> R, V0
#      python3 motor_id.py spin           # free spin     -> k_e = k_t
#      python3 motor_id.py all            # lock, then spin, then the summary
#      python3 motor_id.py torque         # optional lever arm + scale -> eta
#      python3 motor_id.py selftest       # fitting maths only, no robot
#      python3 motor_id.py replay F.json  # refit a saved run
#
#  Hardware needed for `all`:
#      (a) the robot ON BLOCKS, both rear wheels free to spin;
#      (b) something that can hold ONE rear wheel completely still against a
#          few newton-metres - a clamp, a bar through the spokes, a strap.
#          Not a hand.
#
#  Everything this file needs from acc_robot.py is the link layer (Mcu) and
#  the CONFIG constants. It does NOT construct Robot(), so it needs no UWB, no
#  IMU and no ground truth, and it does NOT call push_params(), so a CONFIG
#  block that still holds nan for MOTOR_KE cannot block it. Duty mode is
#  INNER_RAW_DUTY in the firmware: it uses none of the constants being
#  identified here, which is what makes this measurement independent.
# =============================================================================

import argparse
import glob
import importlib
import json
import math
import os
import signal
import struct
import sys
import time
from datetime import datetime

import numpy as np

MONO = time.monotonic
ABORT = {"flag": False}


# --- the module next door ----------------------------------------------------
def load_acc():
    """Import the main program as a library.

    It is called acc_robot.py in this tree and acc_robot2.py in some working
    copies, so try both plus anything else matching. Importing is safe: every
    entry point sits behind `if __name__ == '__main__'`, and no port is opened
    until Mcu() is constructed."""
    here = os.path.dirname(os.path.abspath(__file__))
    if here not in sys.path:
        sys.path.insert(0, here)
    seen, names = set(), []
    for n in ["acc_robot2", "acc_robot"] + sorted(
            os.path.splitext(os.path.basename(p))[0]
            for p in glob.glob(os.path.join(here, "acc_robot*.py"))):
        if n not in seen and os.path.exists(os.path.join(here, n + ".py")):
            seen.add(n); names.append(n)
    errs = []
    for n in names:
        try:
            return importlib.import_module(n)
        except Exception as e:                      # noqa: BLE001
            errs.append(f"    {n}.py: {type(e).__name__}: {e}")
    raise SystemExit(
        "motor_id.py needs acc_robot.py (or acc_robot2.py) in the same "
        f"directory: {here}\n"
        + ("  tried:\n" + "\n".join(errs) if errs else "  found none."))


ar = load_acc()

GEAR = float(ar.GEAR_RATIO)
NMOT = int(ar.N_MOTORS)
LOOP_HZ = 100.0                 # command rate; the firmware watchdog is 50 ms
ZERO4 = np.zeros(4)

# --- tunables ---------------------------------------------------------------
# Locked rotor. The ACS712-30A wired direct saturates the ADC at +12.1 A
# (see the analogue front end block in acc_firmware.c), so everything here
# stays well under that: a clipped reading is a floor, not a measurement, and
# it would bias R low without ever looking wrong.
LOCK_D_START = 0.03
LOCK_D_STEP = 0.02
LOCK_D_MAX = 0.30
LOCK_I_TARGET = 6.0             # stop stepping up once this current is reached
LOCK_I_ABORT = 9.5              # hard stop; ADC clips at 12.1 A
LOCK_W_MAX = 0.25               # rad/s at the wheel that still counts as held
LOCK_SECONDS = 0.8
LOCK_SETTLE = 0.35
LOCK_COOL = 1.5                 # zero-duty pause between points; windings heat

# Free spin.
SPIN_DUTIES = (0.20, 0.30, 0.40, 0.50, 0.60, 0.70)
SPIN_SECONDS = 2.5
SPIN_SETTLE = 1.2
SPIN_W_MIN = 0.5                # rad/s at the wheel below which a point is
                                # useless for a slope through the origin
OUT_DIR = "motor_id_runs"


# =============================================================================
#  small helpers
# =============================================================================
def bits(word, table):
    got = [v for k, v in sorted(table.items()) if word & k]
    return "|".join(got) if got else "none"


def col(x, w=9, p=3):
    return "nan".rjust(w) if x is None or not np.isfinite(x) else f"{x:{w}.{p}f}"


def lsq(A, y, names):
    """Least squares with the diagnostics that decide whether to believe it.

    Returns None when the design is rank-deficient or has fewer rows than
    parameters - the case the old routine met as an empty list and reported as
    nan with no explanation."""
    A = np.atleast_2d(np.asarray(A, float))
    if A.shape[0] == 1 and len(names) > 1:
        A = A.T
    y = np.asarray(y, float)
    if A.ndim == 1:
        A = A[:, None]
    n, k = A.shape
    if n < k:
        return None
    sol, _, rank, _ = np.linalg.lstsq(A, y, rcond=None)
    if rank < k:
        return None
    r = y - A @ sol
    dof = max(n - k, 1)
    s2 = float(r @ r) / dof
    try:
        se = np.sqrt(np.diag(s2 * np.linalg.inv(A.T @ A)))
    except np.linalg.LinAlgError:
        se = np.full(k, np.nan)
    sst = float(((y - y.mean()) ** 2).sum())
    return dict(names=list(names), x=sol, se=se, n=n,
                rms=math.sqrt(float(r @ r) / n),
                r2=(1.0 - float(r @ r) / sst) if sst > 1e-12 else float("nan"),
                cond=float(np.linalg.cond(A)), resid=r)


def show_fit(fit, indent="    "):
    if fit is None:
        print(indent + "fit impossible: not enough independent points"); return
    for nm, v, s in zip(fit["names"], fit["x"], fit["se"]):
        pct = 100 * s / abs(v) if abs(v) > 1e-12 and np.isfinite(s) else float("nan")
        print(f"{indent}{nm:<22s} = {v:12.5g}  +/- {s:.3g} ({pct:.1f}%)")
    print(f"{indent}n={fit['n']}  R^2={fit['r2']:.4f}  rms={fit['rms']:.4g}  "
          f"cond={fit['cond']:.1f}")


# =============================================================================
#  link
# =============================================================================
class Refused(RuntimeError):
    pass


def connect(push=False):
    mcu = ar.Mcu()
    print(f"  [mcu] port    : {mcu.port}")
    hello = mcu.handshake()
    print(f"  [mcu] hello   : {hello}")
    mcu.ensure_link()
    if push:
        # Only on request. push_params sends MOTOR_KT/KE/R from the CONFIG
        # block, and it raises on nan - which is exactly the state this tool
        # exists to get you out of. Duty mode uses none of them.
        mcu.push_params()
        print("  [mcu] params  : pushed from the CONFIG block")
    else:
        print("  [mcu] params  : NOT pushed (duty mode ignores kt/ke/R; the "
              "firmware defaults for CPR and the signs match the CONFIG "
              "block)")
    mcu.drain_text()
    return mcu


def param_get(mcu, pid, timeout=0.4):
    mcu.params.pop(pid, None)
    mcu.send(ar.CMD_PARAM_GET, struct.pack("<H", pid))
    end = MONO() + timeout
    while MONO() < end:
        if pid in mcu.params:
            return mcu.params[pid]
        time.sleep(0.002)
    return None


def idle(mcu, seconds):
    """Sit for `seconds` with the link fed but no duty commanded."""
    end = MONO() + seconds
    while MONO() < end and not ABORT["flag"]:
        mcu.service()
        time.sleep(0.01)


def feed(mcu, seconds):
    """Sit for `seconds` sending zero duty. Zero duty is a command: it stamps
    the watchdog, which silence does not."""
    dt = 1.0 / LOOP_HZ
    end = MONO() + seconds
    while MONO() < end and not ABORT["flag"]:
        mcu.service(); mcu.duty(ZERO4)
        time.sleep(dt)


def arm(mcu, on=True, timeout=1.5):
    """Arm and CONFIRM it, or raise.

    The whole point of this function. ctl_arm() refuses silently through the
    text queue; a caller that does not look at FLAG_ARMED afterwards will
    happily run an entire calibration against a disarmed board and blame the
    result on noise."""
    if not on:
        mcu.duty(ZERO4); mcu.arm(False); time.sleep(0.05)
        mcu.drain_text("  [mcu] ")
        return False

    mcu.estop(False)
    time.sleep(0.08)
    mcu.arm(True)
    end = MONO() + timeout
    while MONO() < end:
        mcu.service(); mcu.duty(ZERO4)
        time.sleep(0.01)
        if mcu.latest().flags & ar.FLAG_ARMED:
            mcu.drain_text("  [mcu] ")
            return True
    said = mcu.drain_text("  [mcu] ")
    st = mcu.latest()
    raise Refused(
        "the board did not arm within "
        f"{timeout:.1f} s.\n"
        f"    flags={bits(st.flags, ar.FLAG_NAMES)}  "
        f"faults={bits(st.faults, ar.FAULTS)}  v_bus={st.v_bus:.2f} V  "
        f"telemetry age={st.age*1e3:.0f} ms\n"
        + ("    the firmware said: " + " / ".join(said) + "\n" if said else
           "    the firmware said nothing, so the CMD_ARM frame may not have "
           "arrived at all.\n")
        + "    ctl_arm() refuses for exactly four reasons: a latched fault or "
          "an asserted stop,\n"
          "    a bus below the minimum, an encoder plausibility fault, or a "
          "wheel still turning.\n"
          "    THIS is what makes `calib motor` print nan: it never checks, "
          "so it drives a\n"
          "    disarmed board for a minute and reports an empty list.")


def drive(mcu, duty_by_motor, seconds, settle, i_abort=LOCK_I_ABORT,
          w_abort=None):
    """Hold a constant duty and collect telemetry.

    Returns (rows, stop_reason). Duty goes out every tick whatever happens:
    the watchdog is 50 ms and a missed command coasts the bridge, which on a
    locked rotor looks like a resistance that drifts upward."""
    d = np.zeros(4)
    for m, v in duty_by_motor.items():
        d[m] = v
    rows, stop = [], "completed"
    dt = 1.0 / LOOP_HZ
    t0 = deadline = MONO()
    last = None
    while MONO() - t0 < seconds:
        deadline += dt
        time.sleep(max(deadline - MONO(), 0.0))
        mcu.service(); mcu.duty(d)
        st = mcu.latest()
        if not st.valid or st.t_pi == last:
            continue
        last = st.t_pi
        rows.append(dict(t=MONO() - t0, duty=st.duty.copy(), w=st.w.copy(),
                         cur=st.cur.copy(), vb=float(st.v_bus),
                         flags=int(st.flags), faults=int(st.faults)))
        if ABORT["flag"]:
            stop = "operator abort"; break
        if st.faults:
            stop = "fault " + bits(st.faults, ar.FAULTS); break
        if st.flags & ar.FLAG_ADC_CLIP:
            stop = "ADC_CLIP: the current sensor ran off the top of its range"
            break
        if i_abort and np.max(np.abs(st.cur[:NMOT])) > i_abort:
            stop = f"current above {i_abort:.1f} A"; break
        if w_abort and np.max(np.abs(st.w[:NMOT])) > w_abort:
            stop = f"wheel above {w_abort:.1f} rad/s"; break
    mcu.duty(ZERO4)
    if ABORT["flag"]:
        raise KeyboardInterrupt("aborted mid-point")
    return rows, stop


def summarize(rows, settle, m, duty_cmd):
    """Steady-state statistics for motor m over the settled part of a point."""
    keep = [r for r in rows if r["t"] >= settle]
    if len(keep) < 5:
        keep = rows[-max(len(rows) // 3, 1):] if rows else []
    if not keep:
        return dict(n=0, ok=False, why="no telemetry arrived during the point")
    t = np.array([r["t"] for r in keep])
    du = np.array([r["duty"][m] for r in keep])
    i = np.array([r["cur"][m] for r in keep])
    w = np.array([r["w"][m] for r in keep])
    vb = np.array([r["vb"] for r in keep])
    slope = float(np.polyfit(t, w, 1)[0]) if len(t) > 3 and np.ptp(t) > 1e-3 else 0.0
    # How much of the averaged window was still transient. A point whose speed
    # moved 20% while it was being averaged is not a steady-state point and
    # biases a slope through the origin.
    drift = abs(slope) * float(np.ptp(t)) if len(t) > 1 else 0.0
    fl = 0
    fa = 0
    for r in keep:
        fl |= r["flags"]; fa |= r["faults"]
    return dict(
        n=len(keep), ok=True, motor=m, duty_cmd=float(duty_cmd),
        duty=float(du.mean()), duty_sd=float(du.std()),
        i=float(i.mean()), i_sd=float(i.std()),
        w=float(w.mean()), w_sd=float(w.std()), w_slope=slope,
        w_drift=float(drift),
        wm=float(w.mean()) * GEAR, vb=float(vb.mean()),
        v_term=float((du * vb).mean()), flags=int(fl), faults=int(fa))


def prompt(mcu, msg):
    """Ask the operator with the motors DISARMED. input() blocks for as long
    as a person takes and the watchdog is 50 ms."""
    if mcu is not None:
        arm(mcu, False)
    try:
        return input(msg)
    except EOFError:
        return ""


# =============================================================================
#  stage: check  (no motion)
# =============================================================================
def stage_check(mcu, quick=False):
    print("\n" + "=" * 72)
    print("  CHECK - everything that makes `calib motor` fail, before any "
          "wheel turns")
    print("=" * 72)
    out = {}

    # -- telemetry --
    st0 = mcu.latest()
    n0, m0 = mcu.n_rx, mcu.n_miss
    idle(mcu, 1.0)
    st = mcu.latest()
    rate = mcu.n_rx - n0
    print(f"\n  telemetry   : {rate} frames/s  (expect ~{ar.MCU_TELEM_HZ}), "
          f"{mcu.n_miss - m0} missed, age {st.age*1e3:.0f} ms")
    print(f"  link        : {mcu.stats()}")
    print(f"  mode        : {st.mode}   flags={bits(st.flags, ar.FLAG_NAMES)}   "
          f"faults={bits(st.faults, ar.FAULTS)}")
    out["telem_hz"] = rate
    out["faults"] = int(st.faults)
    if rate < 0.5 * ar.MCU_TELEM_HZ:
        print("  !! telemetry is arriving at less than half the requested "
              "rate. Every average below is built from whatever got through.")

    # -- bus --
    print(f"\n  v_bus       : {st.v_bus:.2f} V")
    out["v_bus"] = float(st.v_bus)
    if st.v_bus < 10.5:
        print("  !! below 10.5 V. ctl_arm() refuses on bus_ok(), and back-EMF "
              "identification\n"
              "     at a sagging bus is biased: the applied voltage is "
              "duty*v_bus and a battery\n"
              "     that droops under load makes every point disagree with "
              "every other.")

    # -- current sensing --
    print("\n  current sensors at rest (disarmed, nothing should be moving)")
    rows, _ = drive(mcu, {}, 1.5, 0.0, i_abort=None)
    for m in range(NMOT):
        i = np.array([r["cur"][m] for r in rows])
        if not i.size:
            print(f"    motor {m}: NO SAMPLES"); continue
        print(f"    motor {m}: mean {i.mean():+7.3f} A   sd {i.std():.3f} A   "
              f"range [{i.min():+.3f}, {i.max():+.3f}] A")
        out[f"i_rest_{m}"] = float(i.mean())
        if abs(i.mean()) > 0.5:
            print(f"      !! {i.mean():+.2f} A of offset at rest. It "
                  "subtracts straight from every\n"
                  "         reading below. The firmware re-zeroes at each arm "
                  "(CFG_ISENSE_AUTOZERO)\n"
                  "         but REFUSES the capture when the pre-arm reading "
                  "is more than\n"
                  "         CFG_ISENSE_ZERO_TOL_A = 2.5 A off quiescent - see "
                  "the zero_bad word below.")
        if i.std() < 1e-4:
            print("      !! dead flat. A channel reading exactly one value is "
                  "not wired, or\n"
                  "         CFG_USE_CURRENT_SENSE is 0 in the firmware. No "
                  "current means no R,\n"
                  "         and the k_e correction term is then guesswork.")

    zb = param_get(mcu, ar.P_ISENSE_ZERO_BAD)
    offs = [param_get(mcu, ar.P_ISENSE_OFF0 + m) for m in range(NMOT)]
    print(f"\n  isense zero-capture rejected (bitmask): "
          f"{'?' if zb is None else int(zb)}")
    for m, o in enumerate(offs):
        print(f"    motor {m}: stored offset {col(o, 7, 4)} V   "
              f"(quiescent should be near 2.500 V)")
    out["isense_zero_bad"] = None if zb is None else int(zb)
    if zb:
        print("    !! the firmware REFUSED to re-zero these channels at the "
              "last arm, and kept\n"
              "       the boot-time offset. Something was drawing current "
              "when you armed.")

    # -- driver / PWM read-back --
    en = param_get(mcu, ar.P_MOT_ENABLED)
    arr = param_get(mcu, ar.P_PWM_ARR)
    ccr = [param_get(mcu, ar.P_PWM_CCR0 + m) for m in range(NMOT)]
    print(f"\n  driver enable pin : {col(en, 5, 0)}     PWM ARR: {col(arr, 7, 0)}")
    print(f"  PWM compare regs  : " + "  ".join(col(c, 7, 0) for c in ccr)
          + "   (all zero while disarmed is correct)")
    out["mot_enabled"] = None if en is None else float(en)
    if arr in (None, 0):
        print("    !! the PWM timer reads ARR=0. Nothing the bridge is told "
              "can reach the motors.")

    # -- encoders --
    print("\n  encoders")
    e0 = mcu.latest().enc.copy()
    if quick:
        print("    skipped the by-hand test (--quick).")
    else:
        prompt(mcu, "    Turn BOTH rear wheels forward by hand a full turn, "
                    "then press Enter. ")
        e1 = mcu.latest().enc.copy()
        cpr = ar.ENC_PPR * ar.ENC_QUAD * (GEAR if ar.ENC_ON_MOTOR else 1.0)
        for m in range(NMOT):
            d = float(e1[m] - e0[m])
            print(f"    motor {m}: {d:+9.0f} counts = {d/cpr:+.2f} wheel turns")
            out[f"enc_turn_{m}"] = d
            if abs(d) < 0.1 * cpr:
                print("      !! barely moved. A wheel whose encoder does not "
                      "count reads w = 0 forever,\n"
                      "         which is the OTHER way `calib motor` ends up "
                      "with an empty k_e list:\n"
                      "         its w_motor >= 1.0 rad/s gate rejects every "
                      "point without saying so.")
            elif d < 0:
                print("      !! counts DOWN when pushed forward. Flip "
                      "ENC_SIGN for this wheel in the\n"
                      "         CONFIG block (`calib deadband` tells you the "
                      "same thing).")

    # -- can it arm at all --
    print("\n  arming")
    try:
        arm(mcu, True)
        st = mcu.latest()
        print(f"    ARMED ok. flags={bits(st.flags, ar.FLAG_NAMES)}")
        out["can_arm"] = True
    except Refused as e:
        print("    REFUSED: " + str(e))
        out["can_arm"] = False
    finally:
        arm(mcu, False)

    print("\n  check complete.")
    return out


# =============================================================================
#  stage: lock  (locked rotor -> R and the bridge drop V0)
# =============================================================================
def stage_lock(mcu, motors, i_target=LOCK_I_TARGET, d_max=LOCK_D_MAX):
    print("\n" + "=" * 72)
    print("  LOCKED ROTOR - winding resistance R and the bridge drop V0")
    print("=" * 72)
    print("""
  Model, with the rotor held still so there is no back-EMF:

        duty_applied * v_bus  =  R * i  +  V0 * sign(duty)

  V0 is the drop across the two conducting devices in the H bridge. It is a
  volt or so and it does not scale with current, so a single-point R = V/I
  charges it to R and comes out high - by 40% at 2 A on a 0.25 ohm winding.
  Fitting a line over a current sweep separates them.

  Both polarities are driven. A current-sensor offset that survived the
  firmware's zero capture is then visible as a constant term in the fit
  rather than as an error hiding inside R.

  !! ONE wheel at a time must be held COMPLETELY STILL against several
  !! newton-metres. Use a clamp or a bar through the spokes. Not a hand.
  !! Points are short bursts with a cooldown between them: a stalled winding
  !! heats fast, and copper gains ~0.4% of its resistance per kelvin.
""")
    per_motor = {}
    for m in motors:
        print(f"\n  -- motor {m} " + "-" * 56)
        ans = prompt(mcu, f"    Block wheel {m} solid, then press Enter "
                          f"(or 's' to skip this motor): ")
        if ans.strip().lower().startswith("s"):
            print("    skipped."); continue
        pts, notes = [], []
        try:
            arm(mcu, True)
        except Refused as e:
            print("    cannot arm: " + str(e)); continue
        try:
            duties = []
            d = LOCK_D_START
            while d <= d_max + 1e-9:
                duties.append(round(d, 4))
                rows, stop = drive(mcu, {m: d}, LOCK_SECONDS, LOCK_SETTLE,
                                   w_abort=3.0)
                s = summarize(rows, LOCK_SETTLE, m, d)
                s["stop"] = stop
                pts.append(s)
                _report_lock_point(s, notes)
                feed(mcu, LOCK_COOL)
                if not s["ok"]:
                    break
                if stop != "completed":
                    notes.append(f"duty {d:+.3f}: stopped early ({stop})")
                    break
                if abs(s["i"]) >= i_target:
                    break
                d += LOCK_D_STEP
            # mirror the same duties negative, so the fit is symmetric
            for d in list(duties):
                rows, stop = drive(mcu, {m: -d}, LOCK_SECONDS, LOCK_SETTLE,
                                   w_abort=3.0)
                s = summarize(rows, LOCK_SETTLE, m, -d)
                s["stop"] = stop
                pts.append(s)
                _report_lock_point(s, notes)
                feed(mcu, LOCK_COOL)
                if stop != "completed":
                    notes.append(f"duty {-d:+.3f}: stopped early ({stop})")
                    break
        finally:
            arm(mcu, False)
        per_motor[m] = dict(points=pts, notes=notes)
    return per_motor


def _report_lock_point(s, notes):
    if not s["ok"]:
        print(f"    duty {s.get('duty_cmd', float('nan')):+.3f}: "
              + s.get("why", "no data"))
        notes.append(s.get("why", "no data")); return
    tag = ""
    if abs(s["w"]) > LOCK_W_MAX:
        tag = "  << WHEEL TURNED, not a locked-rotor point"
        notes.append(f"duty {s['duty_cmd']:+.3f}: the wheel turned at "
                     f"{s['w']:+.2f} rad/s, so this point carries back-EMF "
                     f"and is excluded")
    elif abs(s["i"]) < 0.15:
        tag = "  << current too small to carry information"
        notes.append(f"duty {s['duty_cmd']:+.3f}: only {s['i']:+.3f} A - the "
                     "bridge may not be conducting at this duty")
    print(f"    duty {s['duty_cmd']:+.3f} -> applied {s['duty']:+.3f}  "
          f"V={s['v_term']:+6.3f} V  I={s['i']:+7.3f} A  "
          f"w={s['w']:+6.2f} rad/s  n={s['n']}{tag}")


def fit_lock(points):
    """d*vb = R*i + V0*sign(d) + c.

    The constant c should be zero. What it actually measures is -R*i_offset,
    so it is reported as a current-sensor offset estimate rather than absorbed
    silently."""
    use = [p for p in points if p.get("ok") and abs(p["w"]) <= LOCK_W_MAX
           and abs(p["i"]) >= 0.15]
    if len(use) < 3:
        return None, use
    i = np.array([p["i"] for p in use])
    v = np.array([p["v_term"] for p in use])
    sg = np.sign([p["duty"] for p in use])
    fit3 = lsq(np.stack([i, sg, np.ones_like(i)], 1), v, ["R [ohm]", "V0 [V]", "c [V]"])
    fit2 = lsq(np.stack([i, sg], 1), v, ["R [ohm]", "V0 [V]"])
    return dict(full=fit3, use=fit2), use


# =============================================================================
#  stage: spin  (free running -> k_e = k_t)
# =============================================================================
def stage_spin(mcu, motors, R, V0, duties=SPIN_DUTIES,
               seconds=SPIN_SECONDS):
    print("\n" + "=" * 72)
    print("  FREE SPIN - back-EMF constant k_e, which IS k_t")
    print("=" * 72)
    known = np.isfinite(R) and np.isfinite(V0)
    print(f"""
  Model, with the wheel free so the current is only what friction demands:

        duty_applied * v_bus - R*i - V0*sign(duty)  =  k_e * w_motor

  k_e comes out as the SLOPE of a line through the origin over a duty sweep in
  both directions, not as a division at each point. A slope is insensitive to
  the offsets that ruin a pointwise ratio, and its scatter is a real standard
  error rather than four numbers that happen to disagree.

  w_motor = w_wheel * GEAR_RATIO ({GEAR:g}). The firmware reports wheel-side
  rad/s in st.omega_w, so the gear ratio has to go back in here.

  !! ROBOT ON BLOCKS. Both rear wheels spin free, nothing near them. !!
""")
    if known:
        print(f"  using R = {R:.4f} ohm and V0 = {V0:.3f} V from the locked-"
              "rotor stage.")
    else:
        print("  NO locked-rotor result available, so the R*i term is dropped.\n"
              "  At no load i is around an amp, so this biases k_e HIGH by "
              "roughly i*R/(duty*v_bus),\n"
              "  a few percent. The size of the neglected term is printed per "
              "point so you can\n"
              "  judge it. Run `lock` if you need better than that.")
        R = V0 = 0.0

    per_motor = {}
    for m in motors:
        print(f"\n  -- motor {m} " + "-" * 56)
        ans = prompt(mcu, f"    Wheel {m} free and clear, press Enter "
                          f"(or 's' to skip): ")
        if ans.strip().lower().startswith("s"):
            print("    skipped."); continue
        pts, notes = [], []
        try:
            arm(mcu, True)
        except Refused as e:
            print("    cannot arm: " + str(e)); continue
        try:
            for d in [+x for x in duties] + [-x for x in duties]:
                settle = min(SPIN_SETTLE, 0.5 * seconds)
                rows, stop = drive(mcu, {m: d}, seconds, settle,
                                   i_abort=LOCK_I_ABORT)
                s = summarize(rows, settle, m, d)
                s["stop"] = stop
                s["ir_term"] = s.get("i", 0.0) * R if s["ok"] else float("nan")
                pts.append(s)
                _report_spin_point(s, R, V0, notes, seconds)
                feed(mcu, 0.6)
                if stop != "completed":
                    notes.append(f"duty {d:+.2f}: stopped early ({stop})")
                    break
        finally:
            arm(mcu, False)
        per_motor[m] = dict(points=pts, notes=notes)
    return per_motor


def _report_spin_point(s, R, V0, notes, seconds=SPIN_SECONDS):
    if not s["ok"]:
        print(f"    duty {s.get('duty_cmd', float('nan')):+.2f}: "
              + s.get("why", "no data"))
        notes.append(s.get("why", "no data")); return
    y = s["v_term"] - s["i"] * R - V0 * np.sign(s["duty"])
    ke = y / s["wm"] if abs(s["wm"]) > 1e-6 else float("nan")
    tag = ""
    if abs(s["w"]) < SPIN_W_MIN:
        tag = "  << WHEEL DID NOT SPIN"
        notes.append(f"duty {s['duty_cmd']:+.2f}: the wheel reached only "
                     f"{s['w']:+.3f} rad/s. Either it is not free, the driver "
                     f"is not conducting, or that encoder does not count.")
    elif _unsettled(s):
        tag = "  << still accelerating, excluded from the fit"
        notes.append(f"duty {s['duty_cmd']:+.2f}: w drifted "
                     f"{s['w_drift']:.2f} rad/s across the averaging window "
                     f"({100*s['w_drift']/max(abs(s['w']),1e-9):.0f}% of its "
                     f"own value) - raise --seconds")
    print(f"    duty {s['duty_cmd']:+.2f} -> applied {s['duty']:+.3f}  "
          f"V={s['v_term']:+6.3f}  I={s['i']:+6.2f} A  "
          f"w_m={s['wm']:+7.1f} rad/s  k_e={ke:+.5f}{tag}")


def _unsettled(p, frac=0.08):
    """True when the speed was still climbing while the point was averaged."""
    return abs(p.get("w_drift", 0.0)) > frac * max(abs(p.get("w", 0.0)), 1e-9)


def fit_spin(points, R, V0):
    """Slope through the origin of (V - R*i - V0*sign) against w_motor.

    A second fit WITH an intercept is run as a check: a real k_e leaves that
    intercept near zero, and a large one says the R/V0 correction is wrong or
    the current sensor has an offset."""
    spun = [p for p in points if p.get("ok") and abs(p["w"]) >= SPIN_W_MIN]
    # Prefer the settled points, but never let that gate leave nothing: an
    # empty result with no number is the failure this whole file is about.
    settled = [p for p in spun if not _unsettled(p)]
    use = settled if len(settled) >= 3 else spun
    if len(use) < 2:
        return None, use
    wm = np.array([p["wm"] for p in use])
    y = np.array([p["v_term"] - p["i"] * R - V0 * np.sign(p["duty"])
                  for p in use])
    thru = lsq(wm[:, None], y, ["k_e [V s/rad]"])
    with_c = lsq(np.stack([wm, np.ones_like(wm)], 1), y,
                 ["k_e [V s/rad]", "offset [V]"])
    return dict(thru=thru, with_c=with_c), use


# =============================================================================
#  stage: torque  (optional; identifies k_t*eta, hence GEAR_ETA)
# =============================================================================
def stage_torque(mcu, motors, ke):
    print("\n" + "=" * 72)
    print("  STALL TORQUE (optional) - the product k_t*eta, hence GEAR_ETA")
    print("=" * 72)
    print("""
  k_t equals k_e in SI units; there is nothing left to measure about it. What
  IS unmeasured is the gearbox efficiency, and this stage gets it:

        tau_wheel = k_t * i * GEAR_RATIO * eta        [N m at the wheel]

  Clamp a rigid arm to the wheel, horizontal, resting its far end on a kitchen
  or luggage scale. Command a duty, read the scale, and note the current this
  tool prints. tau_wheel = m_scale * g * L, so

        eta = m*g*L / (k_e * i * GEAR_RATIO)

  Keep the arm horizontal and the wheel from turning; measure the length L
  from the wheel's axis to the contact point.
""")
    if not np.isfinite(ke):
        print("  no k_e available, so eta cannot be computed. Run `spin` "
              "first."); return {}
    try:
        L = float(prompt(mcu, "  lever arm length from the axle [m]: "))
    except ValueError:
        print("  not a number; skipping."); return {}
    out = {}
    for m in motors:
        print(f"\n  -- motor {m} " + "-" * 56)
        rows_out = []
        try:
            arm(mcu, True)
        except Refused as e:
            print("    cannot arm: " + str(e)); continue
        try:
            for d in (0.10, 0.15, 0.20):
                print(f"    holding duty {d:+.2f} for 3 s - read the scale NOW")
                rows, stop = drive(mcu, {m: d}, 3.0, 1.0, w_abort=2.0)
                s = summarize(rows, 1.0, m, d)
                if not s["ok"]:
                    print("      no data"); continue
                print(f"      I = {s['i']:+.2f} A, w = {s['w']:+.2f} rad/s "
                      f"({stop})")
                arm(mcu, False)
                try:
                    kg = float(prompt(mcu, "      scale reading [kg]: "))
                except ValueError:
                    print("      skipped"); arm(mcu, True); continue
                tau = kg * ar.G * L
                eta = tau / (ke * s["i"] * GEAR) if abs(s["i"]) > 1e-6 else float("nan")
                print(f"      tau_wheel = {tau:.2f} N m  ->  eta = {eta:.3f}")
                rows_out.append(dict(duty=d, i=s["i"], kg=kg, tau=tau, eta=eta))
                arm(mcu, True)
        finally:
            arm(mcu, False)
        etas = [r["eta"] for r in rows_out if np.isfinite(r["eta"])]
        if etas:
            print(f"    motor {m}: eta = {np.mean(etas):.3f} "
                  f"(n={len(etas)}, sd={np.std(etas):.3f})")
        out[m] = rows_out
    return out


# =============================================================================
#  reporting
# =============================================================================
def report(lock_res, spin_res):
    print("\n" + "=" * 72)
    print("  RESULTS")
    print("=" * 72)
    Rm, V0m, Kem = {}, {}, {}

    for m, d in sorted((lock_res or {}).items()):
        print(f"\n  motor {m} - locked rotor ({len(d['points'])} points)")
        fits, use = fit_lock(d["points"])
        if fits is None:
            print("    NOT ENOUGH USABLE POINTS to fit R.")
            _why(d["points"], d["notes"], "locked-rotor")
            continue
        print(f"    fit over {len(use)} points, V = R*i + V0*sign(duty) + c:")
        show_fit(fits["full"], "      ")
        f2 = fits["use"]
        print("    reduced fit (c forced to zero), the numbers to use:")
        show_fit(f2, "      ")
        if fits["full"] is not None and abs(fits["full"]["x"][0]) > 1e-9:
            i_off = -fits["full"]["x"][2] / fits["full"]["x"][0]
            print(f"      the constant implies a current-sensor offset of "
                  f"{i_off:+.3f} A")
            if abs(i_off) > 0.4:
                print("      !! that is large enough to matter. Re-zero the "
                      "sensors: disarm, make sure\n"
                      "         nothing draws current, and arm again "
                      "(CFG_ISENSE_AUTOZERO re-captures then).")
        if f2 is not None:
            Rm[m], V0m[m] = float(f2["x"][0]), float(f2["x"][1])
            if Rm[m] <= 0:
                print("    !! a NEGATIVE resistance is not a measurement. The "
                      "current sign is inverted\n"
                      "       relative to the duty sign: set "
                      "CFG_ISENSE_INVERT_n in acc_firmware.c.")
        for n in d["notes"]:
            print("      note: " + n)

    R_use = float(np.mean(list(Rm.values()))) if Rm else float("nan")
    V0_use = float(np.mean(list(V0m.values()))) if V0m else float("nan")

    for m, d in sorted((spin_res or {}).items()):
        print(f"\n  motor {m} - free spin ({len(d['points'])} points)")
        R = Rm.get(m, R_use if np.isfinite(R_use) else 0.0)
        V0 = V0m.get(m, V0_use if np.isfinite(V0_use) else 0.0)
        fits, use = fit_spin(d["points"], R, V0)
        if fits is None:
            print("    NOT ENOUGH USABLE POINTS to fit k_e.")
            _why(d["points"], d["notes"], "free-spin")
            continue
        spun = [p for p in d["points"] if p.get("ok")
                and abs(p["w"]) >= SPIN_W_MIN]
        dropped = len(spun) - len(use)
        print(f"    slope through the origin over {len(use)} points"
              + (f" ({dropped} dropped as unsettled):" if dropped > 0
                 else ":"))
        if len(use) == len(spun) and any(_unsettled(p) for p in use):
            print("      !! every point that spun was still accelerating, so "
                  "they are all in the fit.\n"
                  "         Raise --seconds and rerun before you trust this "
                  "number.")
        show_fit(fits["thru"], "      ")
        print("    same data with an intercept (a sanity check; the intercept "
              "should be near zero):")
        show_fit(fits["with_c"], "      ")
        if fits["thru"] is not None:
            Kem[m] = float(fits["thru"]["x"][0])
            wc = fits["with_c"]
            if wc is not None and abs(wc["x"][1]) > 0.5:
                print(f"      !! the intercept is {wc['x'][1]:+.2f} V. "
                      "Something unmodelled is in there -\n"
                      "         usually a bridge drop that the locked-rotor "
                      "stage did not capture, or a\n"
                      "         current offset. k_e is still the better of "
                      "the two slopes, but treat\n"
                      "         its last digit as decoration.")
        for n in d["notes"]:
            print("      note: " + n)

    print("\n" + "-" * 72)
    if not Kem and not Rm:
        print("  NOTHING WAS IDENTIFIED. The per-stage notes above say which "
              "gate rejected\n"
              "  each point - that is the question to answer, not the fit. "
              "Start with\n"
              "  `python3 motor_id.py check`.")
        return {}

    if len(Kem) > 1:
        v = np.array(list(Kem.values()))
        sp = 100 * (v.max() - v.min()) / max(abs(v.mean()), 1e-12)
        print(f"  k_e per motor: " + ", ".join(f"{m}:{k:.5f}" for m, k in
                                               sorted(Kem.items()))
              + f"   spread {sp:.1f}%")
        if sp > 10:
            print("  !! more than 10% apart. Two motors of the same part "
                  "number do not differ that\n"
                  "     much: suspect one encoder, one current sensor or one "
                  "bridge before you\n"
                  "     average them.")
    if len(Rm) > 1:
        v = np.array(list(Rm.values()))
        print(f"  R   per motor: " + ", ".join(f"{m}:{r:.4f}" for m, r in
                                               sorted(Rm.items()))
              + f"   spread "
                f"{100*(v.max()-v.min())/max(abs(v.mean()),1e-12):.1f}%")

    ke = float(np.mean(list(Kem.values()))) if Kem else float("nan")
    R = R_use
    asked = sorted(set(list((lock_res or {}).keys()) + list((spin_res or {}).keys())))
    if Kem and len(Kem) < len(asked):
        missing = [m for m in asked if m not in Kem]
        print(f"  !! k_e below comes from motor(s) {sorted(Kem)} ONLY. Motor(s) "
              f"{missing} produced nothing;\n"
              "     the notes above say why. Do not paste a number identified "
              "on one motor and\n"
              "     assume the other matches it - that is the assumption the "
              "old routine made\n"
              "     silently by averaging the pair.")

    print("\n  Paste into the CONFIG block (drivetrain section) of "
          "acc_robot.py,")
    print("  and into acc_firmware.c if you want the firmware defaults to "
          "match:\n")
    if np.isfinite(R):
        print(f"  MOTOR_R      = {R:.4f}")
    else:
        print("  MOTOR_R      = <not measured; run `lock`>")
    if np.isfinite(ke):
        print(f"  MOTOR_KE     = {ke:.5f}")
        print(f"  MOTOR_KT     = {ke:.5f}     # k_t = k_e exactly, in SI")
    else:
        print("  MOTOR_KE     = <not measured; run `spin`>")

    if np.isfinite(ke):
        print("\n  sanity checks against the motor's data sheet:")
        print(f"    no-load speed at 12 V   ~ {12.0/ke:.0f} rad/s at the motor "
              f"= {12.0/ke*60/(2*math.pi):.0f} rpm")
        print(f"    wheel speed there       ~ {12.0/ke/GEAR:.1f} rad/s "
              f"= {12.0/ke/GEAR*ar.R_WHEEL:.2f} m/s at r={ar.R_WHEEL:.3f} m")
        print(f"    torque at I_MAX={ar.I_MAX:.0f} A     "
              f"{ke*ar.I_MAX:.2f} N m at the motor, "
              f"{ke*ar.I_MAX*GEAR*ar.GEAR_ETA:.1f} N m at the wheel "
              f"(eta={ar.GEAR_ETA:g})")
        if np.isfinite(R):
            print(f"    stall current at 12 V   {12.0/R:.0f} A "
                  f"(I_TRIP is {ar.I_TRIP:.0f} A)")
            w_half = 0.5 * ar.V_BUS / ke        # half the no-load speed
            need = (0.95 * ar.V_BUS - ke * w_half) / max(ar.I_MAX, 1e-9)
            print(f"    to push I_MAX={ar.I_MAX:.0f} A at half no-load speed "
                  f"on a {ar.V_BUS:g} V bus, R must be\n"
                  f"      below {need:.2f} ohm - measured {R:.3f} ohm, so "
                  + ("that headroom exists." if R <= need else
                     "IT DOES NOT. The current limit\n"
                     "      will not be reachable at speed; the CONFIG block "
                     "note about a 24 V-class R\n"
                     "      is about exactly this."))
    return dict(R=R, V0=V0_use, ke=ke, kt=ke, per_motor_R=Rm,
                per_motor_ke=Kem)


def _why(points, notes, what):
    """Name the gate that ate each point.

    Grouped by reason: twelve identical lines saying the wheel never turned
    are one fact, and printing it twelve times buries the one line that
    differs."""
    print(f"    why the {what} fit has nothing to work with:")
    if not points:
        print("      not a single point was collected - the stage never ran, "
              "or you skipped the motor.")
    groups = {}
    for p in points:
        if not p.get("ok"):
            key = p.get("why", "no telemetry arrived")
        else:
            why = []
            if what.startswith("locked"):
                if abs(p["w"]) > LOCK_W_MAX:
                    why.append(f"the wheel turned (|w| > {LOCK_W_MAX} rad/s), "
                               "so the point carries back-EMF")
                if abs(p["i"]) < 0.15:
                    why.append("the current stayed below 0.15 A")
            elif abs(p["w"]) < SPIN_W_MIN:
                why.append(f"the wheel never reached {SPIN_W_MIN} rad/s")
            if not why:
                continue
            key = "; ".join(why)
        groups.setdefault(key, []).append(p)
    for key, ps in groups.items():
        duties = ", ".join(f"{p.get('duty_cmd', float('nan')):+.3f}"
                           for p in ps[:6]) + (" ..." if len(ps) > 6 else "")
        print(f"      {len(ps)} point(s) at duty {duties}")
        print(f"        {key}")
        ex = ps[0]
        if ex.get("ok"):
            print(f"        e.g. applied {ex['duty']:+.3f} -> "
                  f"I={ex['i']:+.3f} A, w={ex['w']:+.3f} rad/s, "
                  f"v_bus={ex['vb']:.2f} V")
    for n in notes:
        print("      " + n)


def save(path, payload):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w") as f:
        json.dump(payload, f, indent=1, default=float)


# =============================================================================
#  offline: replay and selftest
# =============================================================================
def cmd_replay(path):
    with open(path) as f:
        d = json.load(f)
    lock = {int(k): v for k, v in (d.get("lock") or {}).items()}
    spin = {int(k): v for k, v in (d.get("spin") or {}).items()}
    print(f"  replaying {path}  ({d.get('when', '?')})")
    report(lock, spin)
    return 0


def cmd_selftest():
    """Prove the fitting maths on data with known answers.

    Runs without a robot. If this passes and a real run still produces
    nothing, the problem is the measurement, not the arithmetic - which is
    precisely the distinction `calib motor` never let you make."""
    print("\n  selftest: synthetic motors, known constants, no hardware\n")
    rng = np.random.default_rng(7)
    R_true, V0_true, ke_true, vb = 0.243, 0.85, 0.0561, 12.4
    ok = True

    lock_pts = []
    for d in [0.03, 0.05, 0.07, 0.09, 0.11, 0.13]:
        for sgn in (+1, -1):
            dd = sgn * d
            # Below the bridge drop nothing conducts, which is why the
            # |i| gate in fit_lock exists: those points carry no information
            # about R and the old routine's V/I would have divided by them.
            i = 0.0 if abs(dd * vb) <= V0_true else \
                (dd * vb - V0_true * sgn) / R_true + rng.normal(0, 0.02)
            lock_pts.append(dict(ok=True, duty=dd, duty_cmd=dd, v_term=dd * vb,
                                 i=i, w=rng.normal(0, 0.01), wm=0.0, n=100))
    fits, use = fit_lock(lock_pts)
    R_hat, V0_hat = fits["use"]["x"]
    print(f"    R  : true {R_true:.4f}  fitted {R_hat:.4f}  "
          f"({100*abs(R_hat-R_true)/R_true:.2f}% off, {len(use)} points)")
    print(f"    V0 : true {V0_true:.4f}  fitted {V0_hat:.4f}")
    ok &= abs(R_hat - R_true) / R_true < 0.05

    spin_pts = []
    for d in [0.2, 0.3, 0.4, 0.5, 0.6, 0.7]:
        for sgn in (+1, -1):
            dd = sgn * d
            i = sgn * (0.8 + 0.4 * d) + rng.normal(0, 0.03)
            wm = (dd * vb - i * R_true - V0_true * sgn) / ke_true
            spin_pts.append(dict(ok=True, duty=dd, duty_cmd=dd, v_term=dd * vb,
                                 i=i, w=wm / GEAR, wm=wm, w_slope=0.0, n=100))
    fits, use = fit_spin(spin_pts, R_hat, V0_hat)
    ke_hat = fits["thru"]["x"][0]
    print(f"    k_e: true {ke_true:.5f}  fitted {ke_hat:.5f}  "
          f"({100*abs(ke_hat-ke_true)/ke_true:.2f}% off, {len(use)} points)")
    ok &= abs(ke_hat - ke_true) / ke_true < 0.03

    # And the failure the old routine hits: a wheel that never spins.
    dead = [dict(ok=True, duty=d, duty_cmd=d, v_term=d * vb, i=0.0, w=0.0,
                 wm=0.0, w_slope=0.0, n=100) for d in (0.2, 0.4, 0.6)]
    f, u = fit_spin(dead, R_hat, V0_hat)
    print(f"    a wheel that never spins -> fit refused: {f is None} "
          f"(and the reason is printed, not a bare nan)")
    ok &= f is None

    print("\n    selftest " + ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


# =============================================================================
#  main
# =============================================================================
def main():
    ap = argparse.ArgumentParser(
        description="Stand-alone identification of MOTOR_R, MOTOR_KE and "
                    "MOTOR_KT for the ACC 2027 robot.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""examples:
  python3 motor_id.py check              link, sensors and encoders, no motion
  python3 motor_id.py all                locked rotor, then free spin
  python3 motor_id.py spin --motors 0    one motor only
  python3 motor_id.py selftest           validate the maths with no robot
""")
    ap.add_argument("cmd", nargs="?", default="all",
                    choices=["check", "lock", "spin", "torque", "all",
                             "selftest", "replay"])
    ap.add_argument("file", nargs="?", help="replay: a saved run.json")
    ap.add_argument("--motors", default=",".join(str(i) for i in range(NMOT)),
                    help="which motors to identify, comma separated")
    ap.add_argument("--push", action="store_true",
                    help="also push the CONFIG block to the MCU (not needed: "
                         "duty mode ignores kt/ke/R)")
    ap.add_argument("--quick", action="store_true",
                    help="check: skip the turn-the-wheels-by-hand test")
    ap.add_argument("--i-target", type=float, default=LOCK_I_TARGET,
                    help=f"lock: stop stepping duty up at this current "
                         f"[A] (default {LOCK_I_TARGET})")
    ap.add_argument("--duty-lock-max", type=float, default=LOCK_D_MAX,
                    help=f"lock: never exceed this duty (default {LOCK_D_MAX})")
    ap.add_argument("--duties", default=None,
                    help="spin: comma-separated duty list, e.g. 0.3,0.5,0.7")
    ap.add_argument("--seconds", type=float, default=SPIN_SECONDS,
                    help="spin: seconds per point")
    ap.add_argument("--R", type=float, default=None,
                    help="spin: use this resistance instead of measuring it")
    ap.add_argument("--V0", type=float, default=0.0,
                    help="spin: bridge drop to use with --R")
    a = ap.parse_args()

    if a.cmd == "selftest":
        return cmd_selftest()
    if a.cmd == "replay":
        if not a.file:
            ap.error("replay needs a saved run.json")
        return cmd_replay(a.file)

    signal.signal(signal.SIGINT, lambda *_: ABORT.__setitem__("flag", True))
    motors = [int(x) for x in a.motors.split(",") if x.strip() != ""]
    for m in motors:
        if not 0 <= m < NMOT:
            ap.error(f"motor {m} does not exist: N_MOTORS is {NMOT}")
    duties = tuple(float(x) for x in a.duties.split(",")) if a.duties \
        else SPIN_DUTIES

    print("=" * 72)
    print("  motor_id.py - independent identification of the motor constants")
    print(f"  {datetime.now():%Y-%m-%d %H:%M:%S}   motors {motors}   "
          f"gear {GEAR:g}:1   loop {LOOP_HZ:g} Hz")
    print("=" * 72)

    mcu = None
    out = dict(when=datetime.now().isoformat(timespec="seconds"),
               cmd=a.cmd, motors=motors, gear=GEAR)
    try:
        try:
            getattr(ar, "set_realtime", lambda: None)()
        except Exception:                                  # noqa: BLE001
            pass
        mcu = connect(push=a.push)

        if a.cmd in ("check", "all"):
            out["check"] = stage_check(mcu, quick=a.quick)
            if a.cmd == "check":
                return 0

        lock_res, spin_res = {}, {}
        R, V0 = (a.R, a.V0) if a.R is not None else (float("nan"), float("nan"))

        if a.cmd in ("lock", "all"):
            lock_res = stage_lock(mcu, motors, a.i_target, a.duty_lock_max)
            out["lock"] = lock_res
            Rs, V0s = [], []
            for m, d in lock_res.items():
                f, _ = fit_lock(d["points"])
                if f and f["use"]:
                    Rs.append(f["use"]["x"][0]); V0s.append(f["use"]["x"][1])
            if Rs:
                R, V0 = float(np.mean(Rs)), float(np.mean(V0s))

        if a.cmd in ("spin", "all"):
            spin_res = stage_spin(mcu, motors, R, V0, duties,
                                  a.seconds)
            out["spin"] = spin_res

        if a.cmd == "torque":
            ke = float("nan")
            try:
                ke = float(prompt(mcu, "  k_e from a previous `spin` "
                                       "[V s/rad]: "))
            except ValueError:
                pass
            out["torque"] = stage_torque(mcu, motors, ke)
            return 0

        path = os.path.join(OUT_DIR,
                            f"run_{datetime.now():%Y%m%d_%H%M%S}.json")
        res = report(lock_res, spin_res)
        out["result"] = res
        save(path, out)
        print(f"\n  every point and every fit saved to {path}")
        print("  refit it later without the robot:  python3 "
              f"motor_id.py replay {path}")
        # A run that identified nothing must not exit 0. `calib motor`
        # returning success while printing nan is half of why a bad value
        # ever reached the CONFIG block.
        got = [res.get(k) for k in ("R", "ke")] if res else []
        return 0 if any(v is not None and np.isfinite(v) for v in got) else 3

    except Refused as e:
        print("\n  ARM REFUSED: " + str(e))
        return 2
    except KeyboardInterrupt:
        print("\n  interrupted - motors stopped.")
        return 130
    except Exception as e:                                 # noqa: BLE001
        # With the traceback. An unexpected exception in an identification
        # tool is a bug report, and "TypeError: ..." with no location is not
        # one.
        import traceback
        print(f"\n  {type(e).__name__}: {e}")
        traceback.print_exc()
        return 1
    finally:
        if mcu is not None:
            try:
                mcu.duty(ZERO4); mcu.arm(False); mcu.estop(True)
                mcu.drain_text("  [mcu] ")
            except Exception:                              # noqa: BLE001
                pass
            mcu.close()


if __name__ == "__main__":
    sys.exit(main())
