#!/usr/bin/env python3
# =============================================================================
#  deadband_id.py - stand-alone identification of the per-motor duty deadband
#                   for the ACC 2027 robot.
#
#  Why this file exists
#  --------------------
#  `acc_robot.py calib deadband` printed this on UGV1:
#
#      RIGHT: deadband duty = 0.100, encoder sign for +duty = +1
#      LEFT:  deadband duty = nan,   encoder sign for +duty = +0
#
#  while both motors demonstrably run at 100% PWM when driven directly. Its
#  routine is nine lines and every one of its limits is invisible from the
#  output:
#
#    1. IT NEVER LOOKS ABOVE DUTY 0.44.  `np.arange(0.02, 0.45, 0.01)` stops
#       there. A motor whose breakaway is 0.5 is reported as nan with no hint
#       that the sweep ran out of range rather than the motor being dead.
#       THIS IS THE FIRST THING TO RULE OUT, and this file sweeps to 0.95.
#
#    2. Its motion gate is |w| > 0.5 rad/s AT THE WHEEL, which is 6.5 rad/s at
#       the motor and 2483 encoder counts per second. A wheel that has broken
#       away and is creeping at 0.2 rad/s is putting out 993 counts/s - not a
#       marginal signal by any measure - and is still called "not moving".
#
#    3. It reads ONLY the encoder. A wheel that turns while its encoder does
#       not count is indistinguishable, in that output, from a wheel that
#       never turned. Those two faults live at opposite ends of the robot.
#
#    4. It never checks FLAG_ARMED. ctl_arm() refuses silently through the
#       MCU's text queue, and a refused arm makes every duty command a no-op,
#       which looks exactly like a motor that will not start.
#
#    5. It reports one number per side, from one pass, in one direction. Dry
#       stiction on a 13:1 gearbox scatters by 20-40% run to run, and the
#       forward and reverse breakaway are not the same number.
#
#    6. It prints nothing until it is finished, so a sweep that is quietly
#       finding nothing looks identical to one that is working.
#
#  What this file does instead
#  ---------------------------
#    * sweeps to duty 0.95 (--d-max), coarse to bracket then fine to resolve,
#      and SAYS SO when it hits the ceiling without seeing motion;
#    * calls a wheel "moving" from THREE independent signals - encoder speed,
#      net encoder displacement, and motor current - and prints all three per
#      step, so a dead encoder, a dead bridge and a genuinely stuck rotor are
#      three different-looking failures instead of one nan;
#    * verifies FLAG_ARMED before driving anything, and prints whatever the
#      firmware said if it refuses;
#    * measures BOTH thresholds, which are not the same physical quantity:
#          breakaway - the duty at which a wheel at rest starts turning
#                      (static friction; a one-time event per stop)
#          dropout   - the duty at which a wheel already turning stops
#                      (kinetic friction; what CFG_DEADBAND_DUTY should be)
#      and recommends the dropout, because the firmware adds the deadband to
#      EVERY nonzero command and the static value makes small commands lurch;
#    * drives both polarities and repeats, and reports the spread;
#    * streams a live table, one line per step, so you can watch it hunt;
#    * saves every sample to JSON for `replay`.
#
#  Usage
#  -----
#      python3 deadband_id.py check           # no motion: link, arm, encoders
#      python3 deadband_id.py manual 1 0.6    # hold motor 1 at duty 0.6 and
#                                             #   print live telemetry
#      python3 deadband_id.py probe --motors 1        # one slow staircase
#      python3 deadband_id.py sweep           # the real measurement (default)
#      python3 deadband_id.py replay F.json   # re-report a saved run
#      python3 deadband_id.py selftest        # the detection logic, no robot
#
#  START HERE for the nan above:
#      python3 deadband_id.py check
#      python3 deadband_id.py manual 1 0.6 --seconds 3
#  If `manual` turns the wheel but reports w = 0, the encoder is the fault and
#  no deadband sweep can succeed until it is fixed. If it neither turns nor
#  draws current, the bridge channel or the arm is the fault. If it turns and
#  reports speed, run `sweep` and the old nan was the 0.44 ceiling.
#
#  Hardware needed
#  ---------------
#      The robot ON BLOCKS. Both rear wheels must spin FREELY - this measures
#      the drivetrain's own friction, and a wheel touching the floor measures
#      the floor instead.
#
#  Everything this file needs from acc_robot.py is the link layer (Mcu) and
#  the CONFIG constants. It does NOT construct Robot(), so no UWB, no IMU and
#  no ground truth are required, and it does NOT call push_params().
#
#  It DOES set the firmware's PARAM_DEADBAND to zero for the duration of a run
#  and restore it on exit. That is not optional: mot_update() applies the
#  deadband after the inner-mode switch, so it is added to raw duty commands
#  as well as to torque commands. Run against firmware carrying a measured
#  0.100 and every commanded duty leaves 0.100 higher than it says - the
#  wheels break away on the first step, the tool reports a breakaway of 0.040,
#  and only the applied-duty column in the telemetry gives it away. That
#  happened on UGV1 on 2026-09-08. Warning about it was not enough.
#
#  CMD_DUTY forces INNER_RAW_DUTY in mot_update(), so with the deadband parked
#  what is measured here is the bridge and the gearbox, nothing else.
# =============================================================================

import argparse
import glob
import importlib
import json
import os
import signal
import struct
import sys
import time
from datetime import datetime

import numpy as np

MONO = time.monotonic
ABORT = {"flag": False}
SAVED_DEADBAND = {"v": None}    # firmware deadband parked by connect()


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
        except Exception as e:                              # noqa: BLE001
            errs.append(f"    {n}.py: {type(e).__name__}: {e}")
    raise SystemExit(
        "deadband_id.py needs acc_robot.py (or acc_robot2.py) in the same "
        f"directory: {here}\n"
        + ("  tried:\n" + "\n".join(errs) if errs else "  found none."))


ar = load_acc()

GEAR = float(ar.GEAR_RATIO)
NMOT = int(ar.N_MOTORS)
CPR = ar.ENC_PPR * ar.ENC_QUAD * (GEAR if ar.ENC_ON_MOTOR else 1.0)
LOOP_HZ = 100.0                 # command rate; the firmware watchdog is 50 ms
ZERO4 = np.zeros(4)
SIDE = {0: "RIGHT", 1: "LEFT", 2: "M2", 3: "M3"}

# --- tunables ----------------------------------------------------------------
# The staircase. Coarse brackets the threshold, fine resolves it. Two passes
# beat one fine pass because stiction has to be re-established from rest for
# every measurement anyway, so a 47-step fine sweep costs 24 s per polarity
# and tells you nothing the 19-step coarse pass did not already bracket.
D_START = 0.04
D_COARSE = 0.05
D_FINE = 0.01
D_MAX = 0.95                    # CFG_DUTY_MAX in the firmware is 0.95
STEP_SECONDS = 0.55             # per step; slew at 8.0/s crosses 0.05 in 6 ms
SETTLE_FRAC = 0.45              # ignore this fraction of each step as transient
REST_SECONDS = 1.2              # zero duty between passes, so stiction resets

# Motion gates. A wheel is moving if EITHER holds - speed for a wheel that is
# turning steadily, displacement for one that lurched a quarter turn and
# stopped. Both are far below `calib deadband`'s 0.5 rad/s, and both are far
# above encoder quantisation: 0.06 rad/s is 298 counts/s at 31200 counts/rev.
W_MOVE = 0.06                   # [rad/s] at the wheel, mean over the window
ENC_MOVE_REV = 0.01             # [wheel revolutions] net over the step

# Aborts. On blocks with nothing to push against, a motor that breaks away at
# duty 0.6 reaches 20 rad/s at the wheel in under a second; motion is detected
# far below that, so this only catches a step that detection somehow missed.
W_ABORT = 6.0                   # [rad/s] at the wheel
I_ABORT = 9.5                   # [A]. The ACS712-30A reading saturates at
                                # 12.1 A through the fitted 10k series
                                # resistor, so a bigger number here would be
                                # compared against a value that cannot rise.
OUT_DIR = "deadband_runs"


# =============================================================================
#  small helpers
# =============================================================================
def bits(word, table):
    got = [v for k, v in sorted(table.items()) if word & k]
    return "|".join(got) if got else "none"


def col(x, w=9, p=3):
    return "nan".rjust(w) if x is None or not np.isfinite(x) else f"{x:{w}.{p}f}"


def stat(vals, unit=""):
    """mean +/- sd over the finite entries, and how many there were."""
    v = np.array([x for x in vals if x is not None and np.isfinite(x)], float)
    if not v.size:
        return dict(n=0, mean=float("nan"), sd=float("nan"),
                    lo=float("nan"), hi=float("nan"), unit=unit)
    return dict(n=int(v.size), mean=float(v.mean()),
                sd=float(v.std(ddof=1)) if v.size > 1 else 0.0,
                lo=float(v.min()), hi=float(v.max()), unit=unit)


def show_stat(name, s, indent="    "):
    if not s["n"]:
        print(f"{indent}{name:<26s} NOT MEASURED")
        return
    print(f"{indent}{name:<26s} {s['mean']:.3f} +/- {s['sd']:.3f} "
          f"[{s['lo']:.3f} .. {s['hi']:.3f}] {s['unit']}  (n={s['n']})")


# =============================================================================
#  link  (same contract as motor_id.py: confirm everything, assume nothing)
# =============================================================================
class Refused(RuntimeError):
    pass


def connect():
    mcu = ar.Mcu()
    print(f"  [mcu] port    : {mcu.port}")
    hello = mcu.handshake()
    print(f"  [mcu] hello   : {hello}")
    mcu.ensure_link()
    # push_params() is deliberately NOT called. It would send PARAM_DEADBAND
    # from the CONFIG block, and mot_update() adds P.deadband to every duty it
    # applies - so a nonzero stored deadband would shift the very threshold
    # this file is trying to find, downward, by exactly itself.
    print("  [mcu] params  : NOT pushed - the firmware keeps its own "
          "CFG_DEADBAND_DUTY,")
    print("                  which must be 0 for this measurement to mean "
          "anything.")
    dead = param_get(mcu, ar.P_DEADBAND)
    print(f"  [mcu] deadband currently loaded in the firmware: {col(dead, 6, 3)}")
    if dead is not None and dead > 1e-4:
        # WARNING WAS NOT ENOUGH. On UGV1, 2026-09-08, a sweep was run against
        # firmware carrying the measured 0.100 and every commanded duty came
        # out 0.100 higher: the wheels broke away on the very first step, the
        # tool reported a breakaway of 0.040, and the telemetry's applied-duty
        # column said 0.140. A tool that measures a deadband cannot politely
        # ask the firmware to stop adding one - it has to turn it off.
        mcu.send(ar.CMD_PARAM_SET, ar.S_PARAM.pack(ar.P_DEADBAND, 0.0))
        time.sleep(0.05)
        back = param_get(mcu, ar.P_DEADBAND)
        if back is not None and back < 1e-4:
            SAVED_DEADBAND["v"] = float(dead)
            print(f"  [mcu] set to 0 for this run and restored to {dead:.3f} "
                  "on exit. The firmware\n"
                  "        adds the deadband to RAW DUTY commands as well as "
                  "to torque commands\n"
                  "        (mot_update applies it after the inner-mode "
                  "switch), so leaving it on\n"
                  "        would shift every threshold below by exactly "
                  "itself.")
        else:
            print("  !! COULD NOT ZERO IT - the firmware did not accept "
                  "PARAM_DEADBAND = 0.\n"
                  f"     Every duty below is really {dead:.3f} higher than it "
                  "says, and the\n"
                  "     thresholds are worthless. Flash CFG_DEADBAND_DUTY = "
                  "0.00f and re-run.")
    mcu.drain_text()
    return mcu


def restore_deadband(mcu):
    v = SAVED_DEADBAND["v"]
    if v is None or mcu is None:
        return
    try:
        mcu.send(ar.CMD_PARAM_SET, ar.S_PARAM.pack(ar.P_DEADBAND, float(v)))
        time.sleep(0.05)
        got = param_get(mcu, ar.P_DEADBAND)
        ok = got is not None and abs(got - v) < 1e-3
        print(f"  [mcu] deadband restored to {v:.3f}"
              if ok else
              f"  [mcu] !! FAILED to restore the deadband to {v:.3f} - "
              "power-cycle the Nucleo\n"
              "        before the next `run`, or the controller drives with "
              "none.")
    except Exception:                                       # noqa: BLE001
        print(f"  [mcu] !! could not restore the deadband to {v:.3f} - "
              "power-cycle the Nucleo.")
    finally:
        SAVED_DEADBAND["v"] = None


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
    """Arm and CONFIRM it, or raise."""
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
        f"the board did not arm within {timeout:.1f} s.\n"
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
          "    A DISARMED BOARD IGNORES EVERY DUTY COMMAND, which is "
          "indistinguishable\n"
          "    from a motor that will not start unless somebody checks - so "
          "this checks.")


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
#  one step of the staircase
# =============================================================================
def hold(mcu, motor, duty, seconds, stop_on_motion=True,
         w_abort=W_ABORT, i_abort=I_ABORT):
    """Command one motor at `duty` and watch it.

    Returns a dict describing the step. Duty goes out every tick whatever
    happens: the watchdog is 50 ms and a missed command coasts the bridge,
    which during a breakaway hunt looks exactly like a motor that fell back
    below its threshold.
    """
    d = np.zeros(4)
    d[motor] = duty
    dt = 1.0 / LOOP_HZ
    rows = []
    t0 = deadline = MONO()
    last_t = None
    enc0 = None
    enc_settle = None          # encoder reading when the settle window opens
    stop = "completed"
    moved_at = None

    while MONO() - t0 < seconds:
        deadline += dt
        time.sleep(max(deadline - MONO(), 0.0))
        mcu.service(); mcu.duty(d)
        st = mcu.latest()
        if not st.valid or st.t_pi == last_t:
            continue
        last_t = st.t_pi
        if enc0 is None:
            enc0 = float(st.enc[motor])
        t = MONO() - t0
        rows.append(dict(t=t,
                         duty=float(st.duty[motor]),
                         w=float(st.w[motor]),
                         cur=float(st.cur[motor]),
                         enc=float(st.enc[motor]) - enc0,
                         vb=float(st.v_bus),
                         flags=int(st.flags), faults=int(st.faults)))
        if ABORT["flag"]:
            stop = "operator abort"; break
        if st.faults:
            stop = "fault " + bits(st.faults, ar.FAULTS); break
        # Motion, checked live so a step can end the moment it is answered
        # rather than spinning the wheel up for the rest of its window.
        # Displacement is measured from the moment the settle window opens,
        # NOT from the start of the step. A step that begins with the wheel
        # already turning - every step of the dropout ladder does - spends its
        # transient decelerating, and those revolutions are not evidence that
        # the NEW duty sustains motion. Measured from t=0 they were: on UGV1 a
        # 0.16 -> 0.06 step logged 0.013 rev of coast with a settled speed of
        # 2e-8 rad/s and was scored as "moving", so the ladder never found a
        # dropout and walked off the bottom of its range.
        if enc_settle is None and t >= SETTLE_FRAC * seconds:
            enc_settle = float(st.enc[motor])
        if moved_at is None and enc_settle is not None:
            if abs(float(st.w[motor])) > W_MOVE or \
                    abs(float(st.enc[motor]) - enc_settle) > ENC_MOVE_REV * CPR:
                moved_at = t
                if stop_on_motion:
                    stop = "moved"; break
        if abs(float(st.w[motor])) > w_abort:
            stop = f"wheel above {w_abort:.1f} rad/s"; break
        if i_abort and abs(float(st.cur[motor])) > i_abort:
            stop = f"current above {i_abort:.1f} A"; break

    mcu.duty(ZERO4)
    if ABORT["flag"]:
        raise KeyboardInterrupt("aborted mid-step")
    return summarize(rows, motor, duty, seconds, stop, moved_at)


def summarize(rows, motor, duty_cmd, seconds, stop, moved_at):
    """Reduce one step to the numbers the decision is made on."""
    out = dict(motor=motor, duty_cmd=float(duty_cmd), stop=stop,
               n=len(rows), moved_at=moved_at)
    if not rows:
        out.update(ok=False, why="no telemetry arrived during the step",
                   moved=False, duty=float("nan"), w=float("nan"),
                   w_abs=float("nan"), cur=float("nan"), enc_rev=float("nan"),
                   vb=float("nan"), flags=0, faults=0, sign=0)
        return out
    keep = [r for r in rows if r["t"] >= SETTLE_FRAC * seconds] or rows[-3:]
    du = np.array([r["duty"] for r in keep])
    w = np.array([r["w"] for r in keep])
    i = np.array([r["cur"] for r in keep])
    vb = np.array([r["vb"] for r in keep])
    # Over the settled window only - see the note in hold().
    enc_rev = float(keep[-1]["enc"] - keep[0]["enc"]) / CPR
    enc_rev_all = float(rows[-1]["enc"]) / CPR      # including the transient
    fl = fa = 0
    for r in rows:
        fl |= r["flags"]; fa |= r["faults"]
    w_mean = float(w.mean())
    moved = bool(abs(w_mean) > W_MOVE or abs(enc_rev) > ENC_MOVE_REV)
    # The encoder sign is only meaningful once something actually turned, and
    # it must come from whichever signal saw the motion. A wheel that lurched
    # and stopped has a near-zero mean speed but an unambiguous displacement.
    if not moved:
        sign = 0
    elif abs(w_mean) > W_MOVE:
        sign = int(np.sign(w_mean))
    else:
        sign = int(np.sign(enc_rev))
    out.update(ok=True, moved=moved, enc_rev_all=enc_rev_all,
               duty=float(du.mean()),
               w=w_mean, w_abs=float(np.abs(w).mean()),
               w_max=float(np.abs(w).max()),
               cur=float(np.abs(i).mean()), cur_max=float(np.abs(i).max()),
               enc_rev=enc_rev, vb=float(vb.mean()),
               flags=int(fl), faults=int(fa), sign=sign)
    return out


STEP_HDR = ("    cmd    applied     I [A]   w [rad/s]   enc [rev]   moved  "
            "note")


def show_step(s):
    note = "" if s["stop"] in ("completed", "moved") else s["stop"]
    if not s["ok"]:
        note = s.get("why", "no data")
    print(f"    {s['duty_cmd']:.3f}  {col(s.get('duty'), 9, 3)} "
          f"{col(s.get('cur'), 9, 3)} {col(s.get('w'), 11, 3)} "
          f"{col(s.get('enc_rev'), 11, 3)}   "
          f"{'YES' if s.get('moved') else ' - ':>5}  {note}")


# =============================================================================
#  the two thresholds
# =============================================================================
def staircase_up(mcu, motor, polarity, d_start, d_stop, d_step, seconds):
    """Climb from rest until the wheel moves. Returns (duty_or_None, steps).

    Starts from a genuine standstill: the caller rests the motor first, so
    what this finds is the STATIC breakaway.
    """
    steps = []
    d = d_start
    while d <= d_stop + 1e-9:
        s = hold(mcu, motor, polarity * d, seconds, stop_on_motion=True)
        steps.append(s)
        show_step(s)
        if s["faults"]:
            break
        if s["moved"]:
            return float(d), steps
        d = round(d + d_step, 6)
    return None, steps


def find_dropout(mcu, motor, polarity, d_move, seconds):
    """Start with the wheel already turning and step DOWN until it stops.

    This is the KINETIC threshold, and it is the one CFG_DEADBAND_DUTY wants:
    the firmware adds the deadband to every nonzero command, so setting it to
    the static breakaway makes every small command lurch past the point where
    the wheel would have crept.

    Coarse then fine, like the climb. A pure fine walk down from a breakaway
    of 0.62 to a dropout of 0.40 is 25 steps, and repeated over two polarities
    and three passes on two motors that is most of the run time for a quantity
    that is far steadier than the stiction it is being compared against.

    `d_move` must be a duty already known to sustain motion.
    """
    steps = []
    last_moving = None
    stopped_at = None

    d = d_move
    while d > 0.0:
        s = hold(mcu, motor, polarity * d, seconds, stop_on_motion=False)
        steps.append(s); show_step(s)
        if s["faults"]:
            return (round(last_moving, 6) if last_moving else None), steps
        if not s["moved"]:
            stopped_at = d
            break
        last_moving = d
        d = round(d - D_COARSE, 6)

    if last_moving is None:
        return None, steps              # it was not turning to begin with
    if stopped_at is None:
        # The ladder reached the bottom of its range with the wheel still
        # scored as moving. Either the steps are too coarse, or something is
        # calling coast-down "motion" - which is exactly the bug the settle-
        # window displacement in summarize() fixes.
        print("       (the ladder ran below duty 0 without the wheel ever "
              "stopping)")
        return None, steps
    if D_COARSE <= D_FINE + 1e-9:
        return round(last_moving, 6), steps

    # The threshold is now bracketed in (stopped_at, last_moving]. Re-establish
    # motion before refining - the coarse pass ended with the wheel stopped, so
    # walking straight back up would be measuring stiction again, not friction.
    print("       (re-starting motion, then refining between "
          f"{stopped_at:.2f} and {last_moving:.2f})")
    feed(mcu, REST_SECONDS)
    s = hold(mcu, motor, polarity * d_move, seconds, stop_on_motion=False)
    steps.append(s); show_step(s)
    if not s["moved"]:
        return round(last_moving, 6), steps

    best = last_moving
    d = round(last_moving - D_FINE, 6)
    while d > stopped_at + 1e-9:
        s = hold(mcu, motor, polarity * d, seconds, stop_on_motion=False)
        steps.append(s); show_step(s)
        if s["faults"]:
            break
        if not s["moved"]:
            break
        best = d
        d = round(d - D_FINE, 6)
    return round(best, 6), steps


def measure_one(mcu, motor, polarity, d_start, d_max, seconds, want_dropout):
    """One complete measurement of one motor in one direction."""
    tag = f"motor {motor} ({SIDE.get(motor, motor)}) {'+' if polarity > 0 else '-'}"
    print(f"\n  -- {tag}: coarse pass, step {D_COARSE:.2f} to {d_max:.2f}")
    print(STEP_HDR)
    feed(mcu, REST_SECONDS)
    coarse, s1 = staircase_up(mcu, motor, polarity, d_start, d_max,
                              D_COARSE, seconds)
    out = dict(motor=motor, polarity=int(polarity), coarse=coarse,
               steps=s1, breakaway=None, dropout=None, sign=0)
    if coarse is None:
        out["why"] = (f"no motion anywhere from duty {d_start:.2f} to "
                      f"{d_max:.2f}")
        print(f"     -> NO MOTION up to duty {d_max:.2f}")
        return out

    lo = max(d_start, round(coarse - D_COARSE + D_FINE, 6))
    print(f"     -> moved at duty {coarse:.2f}; fine pass from {lo:.2f}, "
          f"step {D_FINE:.2f}")
    print(STEP_HDR)
    feed(mcu, REST_SECONDS)
    fine, s2 = staircase_up(mcu, motor, polarity, lo, coarse, D_FINE, seconds)
    out["steps"] = s1 + s2
    out["breakaway"] = fine if fine is not None else coarse
    # Majority vote, not a mean. A mean over per-step signs returns 0 both
    # when nothing moved and when the steps disagreed, and those are opposite
    # findings: the first is a wheel that never turned, the second is an
    # encoder that counted both ways for one commanded direction.
    votes = [s["sign"] for s in out["steps"] if s["moved"] and s["sign"]]
    npos, nneg = votes.count(1), votes.count(-1)
    out["sign"] = 0 if npos == nneg else (1 if npos > nneg else -1)
    out["sign_votes"] = [npos, nneg]
    print(f"     -> BREAKAWAY duty {out['breakaway']:.3f}  "
          f"(encoder sign for +duty = {out['sign'] * (1 if polarity > 0 else -1):+d})")

    if want_dropout:
        start = min(round(out["breakaway"] + 2 * D_FINE, 6), d_max)
        print(f"     -> dropout pass, stepping DOWN from {start:.2f}")
        print(STEP_HDR)
        drop, s3 = find_dropout(mcu, motor, polarity, start, seconds)
        out["steps"] = out["steps"] + s3
        out["dropout"] = drop
        if drop is not None:
            print(f"     -> DROPOUT duty {drop:.3f}  (lowest duty that still "
                  "sustained motion)")
        else:
            print("     -> no dropout found: the wheel either never started "
                  "for this pass or\n"
                  "        never stopped, even at duty 0. The second means it "
                  "is coasting on\n"
                  "        inertia inside one step - lengthen --seconds.")
    feed(mcu, REST_SECONDS)
    return out


# =============================================================================
#  stage: check  (no motion)
# =============================================================================
def stage_check(mcu, quick=False):
    print("\n" + "=" * 72)
    print("  CHECK - everything that turns a deadband sweep into a nan, "
          "before any wheel turns")
    print("=" * 72)
    out = {}

    n0, m0 = mcu.n_rx, mcu.n_miss
    idle(mcu, 1.0)
    st = mcu.latest()
    rate = mcu.n_rx - n0
    print(f"\n  telemetry   : {rate} frames/s (expect ~{ar.MCU_TELEM_HZ}), "
          f"{mcu.n_miss - m0} missed, age {st.age*1e3:.0f} ms")
    print(f"  link        : {mcu.stats()}")
    print(f"  mode        : {st.mode}   flags={bits(st.flags, ar.FLAG_NAMES)}   "
          f"faults={bits(st.faults, ar.FAULTS)}")
    print(f"  v_bus       : {st.v_bus:.2f} V")
    out.update(telem_hz=rate, v_bus=float(st.v_bus), faults=int(st.faults))
    if mcu.n_tx_err:
        print(f"  !! {mcu.n_tx_err} failed writes so far. On the ST-LINK USB "
              "path a 'Write timeout'\n"
              "     is the bridge's ring filling up; MCU_WRITE_TIMEOUT_S is "
              "3 ms by design so a\n"
              "     stalled link cannot eat a control tick. A handful is "
              "cosmetic. A run of\n"
              "     them during a sweep means duty commands are not arriving "
              "and the wheel is\n"
              "     coasting between them - the watchdog is 50 ms.")
    if st.v_bus < 10.5:
        print("  !! below 10.5 V. ctl_arm() refuses on bus_ok(), and a "
              "sagging bus lowers the\n"
              "     applied volts at every duty, which raises every threshold "
              "below.")

    # -- driver / PWM read-back --
    en = param_get(mcu, ar.P_MOT_ENABLED)
    arr = param_get(mcu, ar.P_PWM_ARR)
    ccr = [param_get(mcu, ar.P_PWM_CCR0 + m) for m in range(NMOT)]
    dirp = [param_get(mcu, ar.P_DIR_PIN0 + m) for m in range(NMOT)]
    print(f"\n  driver enable pin : {col(en, 5, 0)}     PWM ARR: {col(arr, 7, 0)}")
    print("  PWM compare regs  : " + "  ".join(col(c, 7, 0) for c in ccr)
          + "   (all zero while disarmed is correct)")
    print("  DIR pins          : " + "  ".join(col(c, 7, 0) for c in dirp))
    out["pwm_arr"] = None if arr is None else float(arr)
    if arr in (None, 0):
        print("    !! PWM ARR reads 0. Nothing the bridge is told can reach "
              "the motors, and\n"
              "       every duty in every sweep would be a no-op.")

    dmax = param_get(mcu, ar.P_DUTY_MAX)
    dslew = param_get(mcu, ar.P_DUTY_SLEW)
    print(f"\n  duty_max          : {col(dmax, 6, 3)}   "
          f"duty_slew: {col(dslew, 6, 2)} /s")
    out["duty_max"] = None if dmax is None else float(dmax)
    if dmax is not None and dmax < D_MAX:
        print(f"    note: the firmware clamps duty at {dmax:.2f}, so --d-max "
              f"above that is wasted.")

    # -- current at rest --
    print("\n  current sensors at rest (disarmed, nothing should be moving)")
    for m in range(NMOT):
        r = hold(mcu, m, 0.0, 1.0, stop_on_motion=False, i_abort=None)
        print(f"    motor {m} ({SIDE.get(m, m)}): |i| mean {r['cur']:.3f} A   "
              f"peak {r['cur_max']:.3f} A   w {r['w']:+.3f} rad/s")
        out[f"i_rest_{m}"] = r["cur"]
        if r["cur"] > 0.5:
            print(f"      !! {r['cur']:.2f} A of offset at rest. It subtracts "
                  "straight from every\n"
                  "         current reading in the sweep. The firmware "
                  "re-zeroes at each arm\n"
                  "         (CFG_ISENSE_AUTOZERO) but REFUSES the capture when "
                  "the pre-arm reading\n"
                  "         is more than CFG_ISENSE_ZERO_TOL_A = 2.5 A off "
                  "quiescent.")
        if r["cur"] < 1e-4:
            print("      !! dead flat. A channel reading exactly one value is "
                  "not wired, or\n"
                  "         CFG_USE_CURRENT_SENSE is 0. Without current, a "
                  "wheel that does not\n"
                  "         turn cannot be told from a bridge that is not "
                  "driving.")

    # -- encoders by hand --
    print("\n  encoders")
    if quick:
        print("    skipped the by-hand test (--quick).")
    else:
        e0 = mcu.latest().enc.copy()
        prompt(mcu, "    Turn BOTH rear wheels FORWARD by hand a full turn, "
                    "then press Enter. ")
        e1 = mcu.latest().enc.copy()
        for m in range(NMOT):
            d = float(e1[m] - e0[m])
            print(f"    motor {m} ({SIDE.get(m, m)}): {d:+9.0f} counts = "
                  f"{d/CPR:+.2f} wheel turns")
            out[f"enc_turn_{m}"] = d
            if abs(d) < 0.1 * CPR:
                print("      !! BARELY MOVED. This is the fault that makes a "
                      "deadband sweep print nan\n"
                      "         for a motor that runs perfectly: the wheel "
                      "turns, the encoder does not\n"
                      "         count, and every gate in every routine is "
                      "reading the encoder. Fix\n"
                      "         this before sweeping - no duty will ever look "
                      "like motion.")
            elif d < 0:
                print("      !! counts DOWN when pushed forward. Flip "
                      "ENC_SIGN for this wheel in\n"
                      "         the CONFIG block.")

    # -- can it arm --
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
#  stage: manual  (drive one motor at one duty and watch)
# =============================================================================
def stage_manual(mcu, motor, duty, seconds):
    """The 'I tested it at 100% PWM and it works' test, through THIS link.

    Separates the three failures that `calib deadband` reports identically:
    turns and counts (fine, the sweep ceiling was the problem), turns without
    counting (encoder), neither turns nor draws current (bridge or arm)."""
    print("\n" + "=" * 72)
    print(f"  MANUAL - motor {motor} ({SIDE.get(motor, motor)}) at duty "
          f"{duty:+.3f} for {seconds:.1f} s")
    print("=" * 72)
    print("  !! Wheels off the ground. WATCH THE WHEEL while this runs. !!")
    prompt(mcu, "  Press Enter when ready. ")
    arm(mcu, True)
    print("\n" + STEP_HDR)
    s = hold(mcu, motor, duty, seconds, stop_on_motion=False,
             w_abort=max(W_ABORT, 25.0))
    show_step(s)
    arm(mcu, False)

    print(f"\n  applied duty  {col(s.get('duty'), 7, 3)}   "
          f"(commanded {duty:+.3f}; the firmware slews at 8.0/s and clamps "
          "at duty_max)")
    print(f"  mean |current|{col(s.get('cur'), 7, 3)} A   "
          f"peak {col(s.get('cur_max'), 7, 3)} A")
    print(f"  mean speed    {col(s.get('w'), 7, 3)} rad/s at the wheel  "
          f"({col((s.get('w') or 0) * GEAR, 7, 2)} at the motor)")
    print(f"  net travel    {col(s.get('enc_rev'), 7, 3)} wheel revolutions")
    print(f"  flags {bits(s['flags'], ar.FLAG_NAMES)}   "
          f"faults {bits(s['faults'], ar.FAULTS)}   stop: {s['stop']}")

    turned = prompt(mcu, "\n  Did the wheel actually TURN? [y/N] ").strip().lower()
    turned = turned.startswith("y")
    moved = bool(s.get("moved"))
    drew = np.isfinite(s.get("cur", float("nan"))) and s["cur"] > 0.3

    print("\n  diagnosis")
    if turned and moved:
        print("    The wheel turned and the encoder saw it. Nothing is broken "
              "here - the nan\n"
              "    from `calib deadband` was its 0.44 duty ceiling or its "
              "0.5 rad/s gate.\n"
              "    Run:  python3 deadband_id.py sweep")
        verdict = "healthy"
    elif turned and not moved:
        print("    THE WHEEL TURNED AND THE ENCODER DID NOT COUNT. That is "
              "the fault. Every\n"
              "    routine in this project gates on encoder speed, so this "
              "motor will read as\n"
              "    dead in all of them. Check the A/B pair, the 5 V feed and "
              "the ground on\n"
              "    that encoder, and the TIM channel it lands on, then re-run "
              "`check`.")
        verdict = "encoder_dead"
    elif not turned and drew:
        print(f"    Current flowed ({s['cur']:.2f} A mean) but nothing "
              "turned. The bridge is\n"
              "    driving into a rotor that is not free: a mechanical bind, "
              "a brake still\n"
              "    engaged, or the wheel still on the ground. It is NOT an "
              "electrical fault.")
        verdict = "stuck"
    elif not turned and not drew:
        print("    No motion and no current. Nothing reached the motor at "
              "all. In order of\n"
              "    likelihood: the board refused to arm (this tool would have "
              "said so), the\n"
              "    driver enable line is low, that bridge channel's DIR/PWM "
              "pin is not wired,\n"
              "    or the motor lead is off. `check` prints the PWM compare "
              "registers and the\n"
              "    enable pin - read those next.")
        verdict = "no_drive"
    else:
        verdict = "unclear"
    return dict(motor=motor, duty=float(duty), seconds=float(seconds),
                step=s, operator_says_turned=turned, verdict=verdict)


# =============================================================================
#  stage: sweep
# =============================================================================
def stage_sweep(mcu, motors, repeats, d_start, d_max, seconds,
                polarities, want_dropout):
    print("\n" + "=" * 72)
    print("  SWEEP - breakaway and dropout duty, per motor, per direction")
    print("=" * 72)
    print("""
  Two different numbers are measured, and they are not interchangeable:

    breakaway  the duty at which a wheel AT REST starts turning. Static
               friction, plus whatever the gearbox was resting against. It
               scatters run to run, which is why this repeats.
    dropout    the duty at which a wheel ALREADY TURNING stops. Kinetic
               friction. Lower, steadier, and the one to put in
               CFG_DEADBAND_DUTY - mot_update() adds the deadband to every
               nonzero command, so the static value overshoots every small
               command into a lurch.
""")
    print("  !! Robot on blocks. Both rear wheels must spin FREELY. !!")
    prompt(mcu, "  Press Enter when the wheels are off the ground. ")
    arm(mcu, True)

    runs = []
    for m in motors:
        for pol in polarities:
            for k in range(repeats):
                if repeats > 1:
                    print(f"\n  === motor {m} ({SIDE.get(m, m)}) "
                          f"{'+' if pol > 0 else '-'}  repeat {k+1}/{repeats}")
                r = measure_one(mcu, m, pol, d_start, d_max, seconds,
                                want_dropout)
                r["repeat"] = k
                runs.append(r)
                if ABORT["flag"]:
                    break
            if ABORT["flag"]:
                break
        if ABORT["flag"]:
            break
    arm(mcu, False)
    return runs


# =============================================================================
#  reporting
# =============================================================================
def report(runs, motors):
    print("\n" + "=" * 72)
    print("  RESULT")
    print("=" * 72)
    res = {}
    for m in motors:
        mine = [r for r in runs if r["motor"] == m]
        name = SIDE.get(m, str(m))
        print(f"\n  motor {m} ({name})")
        if not mine:
            print("      NOT MEASURED: the sweep never ran for this motor")
            res[m] = dict(name=name, breakaway=stat([]), dropout=stat([]),
                          sign=0, n_runs=0)
            continue
        b_all = stat([r["breakaway"] for r in mine], "duty")
        d_all = stat([r["dropout"] for r in mine], "duty")
        show_stat("breakaway (static)", b_all)
        show_stat("dropout   (kinetic)", d_all)
        for pol, lbl in ((+1, "forward"), (-1, "reverse")):
            sub = [r for r in mine if r["polarity"] == pol]
            if sub:
                show_stat(f"breakaway {lbl}", stat([r["breakaway"] for r in sub],
                                                   "duty"), indent="      ")
        votes = [r["sign"] * r["polarity"] for r in mine if r["sign"]]
        npos, nneg = votes.count(1), votes.count(-1)
        nmute = len(mine) - len(votes)
        sign = 0 if npos == nneg else (1 if npos > nneg else -1)
        if npos and nneg:
            label = (f"CONTRADICTORY  ({npos} pass(es) one way, {nneg} the "
                     "other)")
        elif not votes:
            label = "not determined - no pass saw this wheel move"
        else:
            label = f"{sign:+d}" + (f"   ({nmute} pass(es) saw no motion)"
                                    if nmute else "")
        print(f"      {'encoder sign for +duty':<26s} " + label
              + ("   <-- flip ENC_SIGN for this wheel"
                 if sign < 0 and not (npos and nneg) else ""))
        if npos and nneg:
            print("        !! THE SAME COMMANDED DIRECTION COUNTED BOTH WAYS.")
            print("           A healthy encoder cannot do this: a forward "
                  "pass and a reverse pass\n"
                  "           both resolve to the same sign convention, so "
                  "every pass should agree.\n"
                  "           Disagreement means the quadrature is being "
                  "miscounted - one channel\n"
                  "           intermittent, A and B shorted or swapped part "
                  "of the time, or noise\n"
                  "           on a long unshielded run being counted as "
                  "edges. It also means the\n"
                  "           breakaway numbers above are the duty at which "
                  "the encoder first\n"
                  "           produced counts, which is not the same thing "
                  "as the duty at which\n"
                  "           the wheel first turned. Fix the encoder, then "
                  "re-run this.")
        if not b_all["n"]:
            worst = max((r for r in mine),
                        key=lambda r: len(r["steps"]), default=None)
            why = (worst or {}).get("why", "never moved")
            print(f"      NOT MEASURED: {why}")
        res[m] = dict(name=name, breakaway=b_all, dropout=d_all, sign=sign,
                      n_runs=len(mine))

    measured = {m: v for m, v in res.items()
                if v["breakaway"]["n"] or v["dropout"]["n"]}
    missing = [v["name"] for m, v in res.items() if m not in measured]

    print("\n" + "-" * 72)
    if not measured:
        print("""  NOTHING WAS MEASURED. In order of how often it is the cause:

    1. the sweep never reached the breakaway - re-run with a higher --d-max,
       and check the `applied` column: if it stops climbing, the firmware's
       duty_max is the ceiling, not this tool;
    2. the encoder does not count - run `manual` and answer the "did the
       wheel turn" question honestly; a yes there with w = 0 is the encoder;
    3. the board never armed - this tool raises on that, so you would have
       seen it;
    4. nothing is reaching the bridge - `check` prints the PWM compare
       registers and the enable pin.""")
        return res

    # The firmware takes ONE deadband for all motors, so the recommendation
    # has to be a single number, and it has to be the larger of the two sides
    # or the weaker motor never starts.
    kin = [v["dropout"]["mean"] for v in measured.values()
           if v["dropout"]["n"]]
    sta = [v["breakaway"]["mean"] for v in measured.values()
           if v["breakaway"]["n"]]
    rec = max(kin) if kin else max(sta)
    src = "dropout" if kin else "breakaway"

    if missing:
        # A paste-ready line followed by "but do not paste it" is exactly the
        # kind of output this file exists to replace. Withhold the line.
        print(f"  NO VALUE IS OFFERED. {', '.join(missing)} produced nothing, "
              "and one deadband\n"
              "  serves all motors - a number fitted to the side that works "
              "would leave the\n"
              "  other side dead below it. What the working side alone would "
              f"have given is\n"
              f"  {rec:.3f} ({src}); it is printed here to be read, not "
              "pasted.\n\n"
              "  Find out why the other side measured nothing:\n"
              "    python3 deadband_id.py manual "
              f"{[m for m, v in res.items() if v['name'] in missing][0]} 0.6 "
              "--seconds 3")
        return res

    print("  paste into acc_firmware.c (one deadband serves all motors, so "
          "this is the\n"
          "  largest of the per-motor values - a smaller one leaves the "
          "stiffer wheel dead):\n")
    print(f"    #define CFG_DEADBAND_DUTY     {rec:.3f}f")
    print(f"\n  taken from the {src} figures. ", end="")
    if src == "dropout":
        print("That is the right choice: mot_update() adds\n"
              "  this to every nonzero command, so the static breakaway "
              "would turn every\n"
              "  small command into a lurch. E3 is a study of zero crossings "
              "and would show it.")
    else:
        print("NOTE this is the STATIC value - the dropout\n"
              "  pass did not complete. It will over-compensate small "
              "commands. Re-run\n"
              "  without --no-dropout before trusting it.")
    if sta and kin:
        print(f"\n  static/kinetic ratio {max(sta)/max(kin):.2f}. Above about "
              "1.5 means the gearbox\n"
              "  is dry or a bearing is preloaded; it also means E0's "
              "rest-to-cruise start\n"
              "  will kick harder than the model expects.")
    spread = [v["breakaway"]["mean"] for v in measured.values()
              if v["breakaway"]["n"]]
    if len(spread) > 1 and min(spread) > 1e-6 and max(spread) / min(spread) > 1.4:
        print(f"\n  the two sides differ by {max(spread)/min(spread):.2f}x "
              f"({min(spread):.3f} vs {max(spread):.3f}). One deadband cannot "
              "suit both:\n"
              "  the loose wheel gets over-compensated by the difference. "
              "That asymmetry is\n"
              "  part of what RHO_TOTAL in the CONFIG block has to absorb, so "
              "check that the\n"
              "  0.35 there is still generous enough.")
    print("\n  Nothing here needs to go into the CONFIG block of acc_robot.py:"
          "\n  PARAM_DEADBAND is pushed from the firmware's own "
          "CFG_DEADBAND_DUTY.")
    return res


def save(path, payload):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w") as f:
        json.dump(payload, f, indent=1, default=float)


def cmd_replay(path):
    with open(path) as f:
        d = json.load(f)
    print(f"  replaying {path}  ({d.get('when', '?')})")
    runs = d.get("runs") or []
    motors = sorted({int(r["motor"]) for r in runs})
    if not runs:
        print("  that file holds no sweep runs.")
        return 1
    report(runs, motors)
    return 0


# =============================================================================
#  selftest - the detection logic, with no robot
# =============================================================================
def _fake(duty, w, enc_rev, cur=1.0, seconds=STEP_SECONDS):
    n = 40
    rows = [dict(t=seconds * (k + 1) / n, duty=duty, w=w, cur=cur,
                 enc=enc_rev * CPR * (k + 1) / n, vb=12.0, flags=0, faults=0)
            for k in range(n)]
    return summarize(rows, 0, duty, seconds, "completed", None)


def cmd_selftest():
    print("=" * 72)
    print("  selftest - motion detection and reporting, no hardware")
    print("=" * 72)
    ok = True

    s = _fake(0.10, 0.0, 0.0)
    print(f"\n  still wheel                      moved={s['moved']} "
          f"sign={s['sign']}")
    ok &= (not s["moved"]) and s["sign"] == 0

    # The case `calib deadband` calls "not moving": creeping at 0.2 rad/s,
    # which is a quarter of its 0.5 rad/s gate and 6240 encoder counts/s.
    s = _fake(0.30, 0.20, 0.05)
    print(f"  creeping at 0.20 rad/s           moved={s['moved']} "
          f"sign={s['sign']}   <- the old gate called this still")
    ok &= s["moved"] and s["sign"] == +1

    # Lurched a third of a turn and stopped: mean speed ~0, displacement large.
    s = _fake(0.30, 0.001, 0.33)
    print(f"  lurched 0.33 rev then stopped    moved={s['moved']} "
          f"sign={s['sign']}")
    ok &= s["moved"] and s["sign"] == +1

    s = _fake(-0.30, -0.40, -0.10)
    print(f"  reverse                          moved={s['moved']} "
          f"sign={s['sign']}")
    ok &= s["moved"] and s["sign"] == -1

    # A wheel that turns while its encoder is dead: no speed, no counts, but
    # real current. Detection must say "not moved" - and the manual stage's
    # operator question is the only thing that can tell this from a stuck
    # rotor, which is exactly why that question exists.
    s = _fake(0.30, 0.0, 0.0, cur=4.0)
    print(f"  dead encoder, 4 A flowing        moved={s['moved']} "
          f"cur={s['cur']:.1f} A  <- needs the operator to disambiguate")
    ok &= (not s["moved"]) and s["cur"] > 3.0

    # The 11:41 failure: a step entered with the wheel spinning, decelerating
    # through its transient and dead still once settled. Displacement measured
    # from t=0 called it "moving"; from the settle window it is not.
    n = 40
    coast = [dict(t=STEP_SECONDS * (k + 1) / n, duty=0.06, w=0.0, cur=0.3,
                  # 0.013 rev of coast, all of it before the settle window
                  enc=min((k + 1) / n / SETTLE_FRAC, 1.0) * 0.013 * CPR,
                  vb=12.2, flags=0, faults=0) for k in range(n)]
    s = summarize(coast, 0, 0.06, STEP_SECONDS, "completed", None)
    print(f"  coasted in, then still          moved={s['moved']}  "
          f"settled {s['enc_rev']:.4f} rev vs {s['enc_rev_all']:.4f} from t=0")
    ok &= (not s["moved"]) and s["enc_rev_all"] > ENC_MOVE_REV

    s = summarize([], 0, 0.2, STEP_SECONDS, "completed", None)
    print(f"  no telemetry at all              ok={s['ok']}  "
          f"why={s.get('why')}")
    ok &= not s["ok"]

    st = stat([0.30, 0.34, 0.28], "duty")
    print(f"\n  stat over three runs             {st['mean']:.3f} +/- "
          f"{st['sd']:.3f}  n={st['n']}")
    ok &= st["n"] == 3 and abs(st["mean"] - 0.30666) < 1e-3

    st = stat([None, float("nan")], "duty")
    print(f"  stat over nothing                n={st['n']} "
          f"(must be 0, not a nan mean pretending to be a result)")
    ok &= st["n"] == 0

    print("\n    selftest " + ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


# =============================================================================
#  main
# =============================================================================
def main():
    ap = argparse.ArgumentParser(
        description="Stand-alone identification of the per-motor duty "
                    "deadband for the ACC 2027 robot.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""examples:
  python3 deadband_id.py check              link, PWM, encoders - no motion
  python3 deadband_id.py manual 1 0.6       hold motor 1 at duty 0.6 and watch
  python3 deadband_id.py probe --motors 1   one staircase, forward only
  python3 deadband_id.py sweep              both motors, both ways, x3
  python3 deadband_id.py sweep --d-max 1.0 --seconds 0.9
  python3 deadband_id.py replay deadband_runs/run_*.json
  python3 deadband_id.py selftest           the detection logic, no robot

if `calib deadband` printed nan for one side, start with:
  python3 deadband_id.py check
  python3 deadband_id.py manual 1 0.6 --seconds 3
""")
    ap.add_argument("cmd", nargs="?", default="sweep",
                    choices=["check", "manual", "probe", "sweep",
                             "selftest", "replay"])
    ap.add_argument("args", nargs="*",
                    help="manual: MOTOR DUTY.  replay: a saved run.json")
    ap.add_argument("--motors", default=",".join(str(i) for i in range(NMOT)),
                    help="which motors, comma separated")
    ap.add_argument("--repeats", type=int, default=3,
                    help="sweep: passes per motor per direction (default 3); "
                         "stiction scatters, one pass is not a measurement")
    ap.add_argument("--d-start", type=float, default=D_START,
                    help=f"lowest duty to try (default {D_START})")
    ap.add_argument("--d-max", type=float, default=D_MAX,
                    help=f"highest duty to try (default {D_MAX}; "
                         "`calib deadband` stopped at 0.44, which is the bug)")
    ap.add_argument("--seconds", type=float, default=STEP_SECONDS,
                    help=f"seconds per step (default {STEP_SECONDS})")
    ap.add_argument("--reverse", action="store_true",
                    help="sweep: reverse direction only")
    ap.add_argument("--forward-only", action="store_true",
                    help="sweep: skip the reverse passes")
    ap.add_argument("--no-dropout", action="store_true",
                    help="skip the step-down pass (faster, but then only the "
                         "static breakaway is measured)")
    ap.add_argument("--quick", action="store_true",
                    help="check: skip the turn-the-wheels-by-hand test")
    a = ap.parse_args()

    if a.cmd == "selftest":
        return cmd_selftest()
    if a.cmd == "replay":
        if not a.args:
            ap.error("replay needs a saved run.json")
        return cmd_replay(a.args[0])

    signal.signal(signal.SIGINT, lambda *_: ABORT.__setitem__("flag", True))
    motors = [int(x) for x in a.motors.split(",") if x.strip() != ""]
    for m in motors:
        if not 0 <= m < NMOT:
            ap.error(f"motor {m} does not exist: N_MOTORS is {NMOT}")
    if a.d_max > 0.95:
        print("  note: CFG_DUTY_MAX in the firmware is 0.95; anything above "
              "that is clamped.")

    polarities = [-1] if a.reverse else ([+1] if a.forward_only else [+1, -1])
    if a.cmd == "probe":
        polarities = [-1] if a.reverse else [+1]

    # Validate `manual` BEFORE opening the port. Arguing with argparse after
    # the serial device is already claimed leaves the board armed-capable and
    # the port locked by TIOCEXCL for as long as it takes to notice.
    man = None
    if a.cmd == "manual":
        if len(a.args) < 2:
            ap.error("manual needs MOTOR and DUTY, e.g. "
                     "`deadband_id.py manual 1 0.6`")
        try:
            man = (int(a.args[0]), float(a.args[1]))
        except ValueError:
            ap.error("manual takes a motor index and a duty, e.g. `manual 1 0.6`")
        if not 0 <= man[0] < NMOT:
            ap.error(f"motor {man[0]} does not exist: N_MOTORS is {NMOT}")
        if not -1.0 <= man[1] <= 1.0:
            ap.error("duty must be between -1 and 1")

    print("=" * 72)
    print("  deadband_id.py - per-motor duty deadband, measured properly")
    print(f"  {datetime.now():%Y-%m-%d %H:%M:%S}   motors {motors}   "
          f"gear {GEAR:g}:1   {CPR:.0f} counts/wheel rev   loop {LOOP_HZ:g} Hz")
    print("=" * 72)

    mcu = None
    out = dict(when=datetime.now().isoformat(timespec="seconds"),
               cmd=a.cmd, motors=motors, gear=GEAR, cpr=CPR,
               d_start=a.d_start, d_max=a.d_max, seconds=a.seconds,
               w_move=W_MOVE, enc_move_rev=ENC_MOVE_REV)
    try:
        try:
            getattr(ar, "set_realtime", lambda: None)()
        except Exception:                                   # noqa: BLE001
            pass
        mcu = connect()

        if a.cmd == "check":
            out["check"] = stage_check(mcu, quick=a.quick)
            return 0

        if a.cmd == "manual":
            m, d = man
            out["manual"] = stage_manual(mcu, m, d, a.seconds
                                         if a.seconds != STEP_SECONDS else 2.0)
            path = os.path.join(
                OUT_DIR, f"manual_{datetime.now():%Y%m%d_%H%M%S}.json")
            save(path, out)
            print(f"\n  saved to {path}")
            return 0

        runs = stage_sweep(mcu, motors, max(1, a.repeats if a.cmd == "sweep"
                                            else 1),
                           a.d_start, a.d_max, a.seconds, polarities,
                           not a.no_dropout)
        out["runs"] = runs
        out["result"] = report(runs, motors)
        path = os.path.join(OUT_DIR,
                            f"run_{datetime.now():%Y%m%d_%H%M%S}.json")
        save(path, out)
        print(f"\n  every step saved to {path}")
        print("  re-report it later without the robot:  python3 "
              f"deadband_id.py replay {path}")
        # A run that measured nothing must not exit 0. `calib deadband`
        # returning success while printing nan is how the nan got taken
        # seriously in the first place.
        got = [v for v in (out["result"] or {}).values()
               if v["breakaway"]["n"] or v["dropout"]["n"]]
        return 0 if len(got) == len(motors) else 3

    except Refused as e:
        print("\n  ARM REFUSED: " + str(e))
        return 2
    except KeyboardInterrupt:
        print("\n  interrupted - motors stopped.")
        return 130
    except Exception as e:                                  # noqa: BLE001
        import traceback
        print(f"\n  {type(e).__name__}: {e}")
        traceback.print_exc()
        return 1
    finally:
        if mcu is not None:
            try:
                mcu.duty(ZERO4); mcu.arm(False); mcu.estop(True)
                restore_deadband(mcu)
                mcu.drain_text("  [mcu] ")
            except Exception:                               # noqa: BLE001
                pass
            mcu.close()


if __name__ == "__main__":
    sys.exit(main())
