#!/usr/bin/env python3
# =============================================================================
#  ACC 2027 - Caster-Aware Tracking Control of Heavy Agricultural Robots
#  Raspberry Pi 5 side of the stack (Raspberry Pi OS / Raspbian, Bookworm)
#
#  Pairs with acc_firmware.c on an STM32 Nucleo-F722ZE.
#  Implements Section III of paper/main.tex on hardware and runs experiments
#  E0-E4, which replace the simulation in Section V.
#
#  ---------------------------------------------------------------------------
#  THE FILES, and which one to edit
#
#      acc_config.py   EVERY tunable constant, and the only file to edit to
#                      change a value. Geometry, mass, friction, gains, the
#                      observer, the EKF, UWB, IMU, ground truth, the STM32
#                      link, the drivetrain, safety, the trajectories, the
#                      sweep grids, logging and real time. One value, one
#                      place, all five experiments.
#
#      acc_robot.py    THIS FILE: the engine. Links, drivers, estimator,
#                      observer, controller, reference library, logging,
#                      preflight, calibration, self-test, diagnostics. Also
#                      still the front end for everything that is not one
#                      experiment: check, selftest, calib, linkcheck, the
#                      smoke tests, and `analyze` over all five at once.
#
#      exp_E0.py       ONE FILE PER EXPERIMENT. Each holds only what is
#      exp_E1.py       specific to that experiment: which reference it
#      exp_E2.py       drives, how its --batch sweep is stepped through, and
#      exp_E3.py       how its trials become a figure. They import everything
#      exp_E4.py       else from here and read config through here, so
#                      --set still reaches them. Each runs on its own:
#                          python3 exp_E1.py --batch
#                      and `acc_robot.py run E1 --batch` still does the same
#                      thing by dispatching into it.
#
#  ---------------------------------------------------------------------------
#  INSTALL
#      sudo apt install python3-numpy python3-yaml python3-serial \
#                       python3-matplotlib python3-scipy python3-smbus
#      sudo usermod -aG dialout $USER          # then log out and back in
#      sudo setcap cap_sys_nice,cap_ipc_lock+ep $(readlink -f $(which python3))
#
#      Then, once, get Raspberry Pi OS out of the way of the serial ports:
#          python3 acc_robot.py linkcheck --write-udev
#          sudo cp 99-acc-serial.rules /etc/udev/rules.d/
#          sudo udevadm control --reload-rules && sudo udevadm trigger
#          sudo apt purge brltty                 # it grabs CH340/CP210x IMUs
#      and replug everything. Bookworm ships ModemManager enabled, and it
#      probes each new CDC-ACM device with AT commands for several seconds
#      after it enumerates - which is exactly when this program handshakes
#      with the STM32. It runs as root, so opening the port exclusively does
#      not stop it; the rule above is what tells it to keep away. `linkcheck`
#      reports this and the rest of the usual suspects: a stale `screen` still
#      holding the port, dialout group membership, USB autosuspend, and the
#      serial console sitting on the GPIO UART.
#
#  USAGE
#      python3 acc_robot.py check              # validate config, print bounds
#      python3 acc_robot.py selftest           # full software-in-the-loop check
#      python3 acc_robot.py linkcheck          # why the STM32 link misbehaves
#      python3 acc_robot.py mcu                # STM32 link smoke test
#      python3 acc_robot.py uwb                # DWM1001 smoke test
#      python3 acc_robot.py uwbnoise -t 300    # measure YOUR position noise
#      python3 acc_robot.py imu -t 20          # IMU + the two sign checks
#      python3 acc_robot.py calib heading      # yaw offset from the UWB track
#      python3 acc_robot.py calib deadband     # identification routines
#      python3 acc_robot.py run E1 --batch     # experiments
#      python3 acc_robot.py analyze            # figures + numbers for the paper
#
#      or, equivalently, one experiment at a time:
#      python3 exp_E1.py --batch               # same sweep, same trials
#      python3 exp_E1.py analyze               # rebuild only E1's figures,
#                                              # into results_summary_e1.txt
#
#      Any config constant can be overridden per run, from either entry point.
#      The value in acc_config.py is untouched; the override lives for that
#      process only and is recorded in every trial's meta.json:
#          python3 acc_robot.py run E1 --set PAYLOAD_KG=60 --set MODE=baseline
#          python3 exp_E1.py --batch --set PAYLOAD_KG=60 --mode baseline
#
#  =========================================================================
#  CONFIGURING THE DWM1001-DEV UWB SYSTEM        (read this before Stage 2)
#  =========================================================================
#  You need at least FOUR DWM1001-DEV boards: three or more ANCHORS (one of
#  them the "initiator") plus one TAG on the robot. Six to eight anchors is
#  much better - see the accuracy note at the end of this section.
#
#  A. Firmware
#     Boards ship with Qorvo's PANS firmware already loaded. Check with the
#     shell (below): `si` prints e.g. "cfg: mode=tn ...  fw2 ver=x455c0a1".
#     If a board is blank, flash DWM1001_PANS_R2.0.hex with a J-Link or with
#     the DRTLS Manager Android app over BLE.
#
#  B. Entering the shell (this is how you configure a board over USB)
#     Plug the board into the Pi. It enumerates as a Segger CDC device:
#         ls -l /dev/serial/by-id/          -> ...Segger_J-Link...
#         screen /dev/serial/by-id/usb-SEGGER_J-Link_*-if00 115200
#     Press ENTER TWICE within one second. You get the `dwm>` prompt.
#     (Two CRs is the documented shell entry sequence; one does nothing.)
#     Type `quit` to leave the shell and return to the binary TLV API - but
#     know that it is close to one way. From TLV mode on the bench board here,
#     ten different CR sequences all came back as 40 01 01, a TLV return code,
#     because 0x0D is both CR and the type byte of dwm_baddr_set: a CR pair
#     reads as "baddr_set, length 13" and the parser swallows the next 13
#     bytes, CRs included. This program never sends `quit` for that reason.
#
#  C. Useful shell commands
#         help            list everything
#         si              system info: mode, address, firmware version
#         nmi             set node to ANCHOR-INITIATOR   (exactly one board)
#         nma             set node to ANCHOR             (all other anchors)
#         nmt             set node to TAG                (the robot's board)
#         nmp             set node to TAG, passive
#         aurs 1 1        update rate: 1 = 100 ms, so this is 10 Hz
#                         (first number moving, second stationary)
#         acas 1 0 0 0 0 0    anchor config, initiator on
#         apg             get this node's position
#         aps X Y Z       set this node's position, MILLIMETRES, integers
#         la              list anchors this node can hear
#         les             stream position, human readable  (toggle)
#         lec             stream CSV: DIST,n,AN0,...,POS,x,y,z,qf  (toggle)
#         lep             stream CSV: POS,x,y,z,qf        (toggle)  <- used here
#         reset           reboot the node
#     Every mode change reboots the node; re-enter the shell afterwards.
#
#  D. Bring-up order
#     1. Pick a field-frame origin and axes. Write them on the floor with tape.
#     2. Anchor #1 -> `nmi` (initiator). Anchors #2..#N -> `nma`.
#     3. SURVEY each anchor with a tape measure or laser meter to +/- 1 cm and
#        enter it:  `aps 0 0 2100`  (x=0, y=0, z=2.1 m, in millimetres).
#        Do NOT rely on auto-positioning: it is convenient and it is the single
#        biggest source of the bias that will later look like tracking error.
#     4. Robot board -> `nmt`, then `aurs 1 1` for 10 Hz.
#     5. Verify:  `la` on the tag should list all anchors;  `apg` should return
#        a position with quality factor above ~70.
#     6. Leave the tag out of the shell, in it, or even streaming - this
#        program handles all three. Note WHY the last one matters:
#        `lep`/`lec`/`les` are TOGGLES, so a program that sends `lep` on top of
#        a stream a killed run left running switches it OFF and then reads
#        nothing for the whole trial. _Tag._enter_shell therefore stops any
#        stream it finds with that stream's own toggle word - staying in the
#        shell, never `quit` - and _start_stream checks that POS lines really
#        appear before __init__ returns.
#
#     7. When something is wrong, run the standalone tester next to this file:
#            python3 dwm1001_test.py -t 20
#        It classifies the board's state, decodes the binary API including the
#        per-anchor ranges, tries ten shell-entry sequences, and measures the
#        stream. Measured on UGV1 2026-09-07: lep 9.56 Hz, CRLF, qf 77-81,
#        four anchors.
#
#  E. Anchor placement, which decides whether E1 works at all
#     - Mount anchors ABOVE the robot, 2-3 m up, clear of metal and of the bins.
#     - Spread them around the perimeter, never along one wall. Put them at TWO
#       different heights: a coplanar anchor set has terrible vertical dilution
#       of precision and it leaks into x-y.
#     - Keep line of sight. A person standing between tag and anchor costs
#       ~20 cm; a steel bin costs more.
#     - More anchors is strictly better. Four is the minimum, eight is good.
#
#  F. Measure what you actually get, then set R_UWB_XY
#         python3 acc_robot.py uwbnoise -t 300
#     Park the robot at a surveyed point and leave it still for five minutes.
#     The command prints sigma and the R_UWB_XY line to paste in below.
#     WHY THIS MATTERS: measured on this exact controller against the paper's
#     plant, the proposed-vs-baseline improvement is
#         sigma 0.30 m -> 1.06x  (58% motor saturation)   experiment fails
#         sigma 0.10 m -> 1.84x  (42% saturation)         marginal
#         sigma 0.05 m -> 3.96x  (22% saturation)         works
#         simulation   -> 4.2x                            the paper's claim
#     Below 0.05 m the position noise, not the controller, sets the error
#     floor, and it also passes through K_X then K_V into ~21 N m of torque,
#     eating the 6.3 N m margin that Corollary 1 assumed.
#     Separately, NO UWB-only setup measures the E0/E2 per-flip heading kick to
#     better than 30-50%, because the estimator's heading error peaks at the
#     same instant as the physical kick (heading is unobservable at the
#     reversal standstill). For E0 and E2, feed an independent reference into
#     GT_ENABLE below - mocap, an overhead AprilTag camera, or dual-antenna
#     RTK - used for EVALUATION only, never by the controller.
#
#  G. Optional second tag for heading
#     Set UWB_TAG2_ENABLE. Mount it >= 0.5 m from the first along the body x
#     axis. Heading noise is about sigma*sqrt(2)/baseline: 1.5 deg at 0.6 m.
#     If you have the WT901C (section H) you do not need this.
#
#  =========================================================================
#  H. THE IMU: WitMotion WT901C-TTL          (this is what makes E0/E2 work)
#  =========================================================================
#  An MPU-9250 behind its own MCU running a Kalman filter. It talks UART, not
#  I2C, and it gives you a FUSED ATTITUDE ANGLE as well as the raw rates -
#  which is the whole reason it earns its place here.
#
#  H.1 Why an absolute yaw matters
#     E0 and E2 measure per-flip heading transients of 0.05-0.35 rad. UWB
#     cannot see heading at all when the robot is stationary, and a reversal is
#     exactly a moment of standstill, so the estimator's heading error peaks at
#     the same instant as the physical kick. Feeding an absolute yaw anchors it.
#     Measured on this controller against the plant (E2, 60 kg, UWB 0.10 m):
#
#       heading source                  RMS heading    error in the kick
#       gyro RATE only                     4.8 deg           47%
#       6-axis yaw, 1 deg/min drift        0.5 deg            1%
#       6-axis yaw, 3 deg/min drift        1.1 deg           10%
#       6-axis yaw, 10 deg/min drift       3.3 deg           34%
#       9-axis yaw, clean magnetics        0.4 deg           13%
#       9-axis yaw, 5 deg magnetic bias    5.0 deg           41%
#       9-axis yaw, 15 deg magnetic bias  15.0 deg           56%
#
#  H.2 USE 6-AXIS MODE. Read the 9-axis rows again.
#     With a magnetic bias the yaw does not merely mis-measure: the controller
#     STEERS on it, so the true kick grew from 0.079 to 0.390 rad. Two 25 A
#     motor loops and a steel crop bin produce 5-15 deg of bias without effort.
#     In 6-axis mode the magnetometer is out of the loop, the yaw is a free
#     integration constant, and the driver realigns it at the start of every
#     trial - so only one run's worth of drift ever accumulates.
#     Set it once with the WitMotion PC software: Config > Algorithm > 6 axis,
#     then Save. (There is a register for it, 0x24, but its encoding varies by
#     firmware, so this driver does not write it. IMU_ALGO here only tells the
#     DRIVER how to treat the yaw.)
#     Check your drift with `python3 acc_robot.py imu -t 60`; under 3 deg/min
#     is good, over 10 deg/min is no better than not using the yaw at all.
#
#  H.3 Wiring
#     The module has VCC / GND / TX / RX. Two ways in:
#       (a) the bundled USB-TTL adapter into a Pi USB port -> /dev/ttyUSB0.
#           Simplest, and isolated from the Pi's own UART. Recommended.
#       (b) the Pi's GPIO UART: module TX -> Pi GPIO15/RXD (pin 10),
#           module RX -> Pi GPIO14/TXD (pin 8), GND -> pin 6, VCC -> pin 4 (5V).
#           CROSS TX and RX. Then set enable_uart=1 in /boot/firmware/config.txt
#           and use IMU_PORT = "/dev/ttyAMA0".
#     The module runs on 3-6 V and its TTL levels are 3.3 V, so it connects to
#     the Pi directly. Mount it on the chassis with its X axis forward and Z up,
#     away from the motors and the battery cables, and rigidly - a loose IMU
#     turns chassis vibration into yaw noise.
#
#  H.4 Configuration this driver performs at every startup
#     It scans {9600, 115200, 230400, ...} for valid packets, then writes the
#     output rate (IMU_RATE_HZ), the packet selection, and the baud rate
#     (IMU_BAUD). Nothing is burned to flash unless IMU_SAVE_CONF is set, so
#     the module reverts on power-cycle and is simply re-detected next time.
#     Bandwidth: four packet types x 11 bytes x rate. 200 Hz needs about
#     8800 byte/s, so IMU_BAUD must be 230400; 115200 will drop packets.
#     If autoconfiguration fails, set the baud and rate once with the WitMotion
#     PC software, then set IMU_AUTOCONF = False.
#
#  H.5 The two sign checks, before you trust anything
#     Run `python3 acc_robot.py imu -t 20` and rotate the robot
#     COUNTER-CLOCKWISE seen from above. Both wz and yaw must go POSITIVE.
#     If wz is wrong, flip IMU_GZ_SIGN. If only yaw is wrong, flip
#     IMU_YAW_SIGN. Getting these wrong makes the EKF fight itself and is not
#     obvious from the tracking error.
# =============================================================================
"""ACC 2027 hardware stack, Raspberry Pi side. See the header comment."""

# #############################################################################
# #                                                                           #
# #   CONFIGURATION  ->  acc_config.py                                        #
# #                                                                           #
# #   Every constant that used to sit in this block now lives in the sibling  #
# #   file acc_config.py, which is the ONE place to edit a value: this file   #
# #   and the five experiment drivers exp_E0.py .. exp_E4.py all read the     #
# #   same names from it.                                                     #
# #                                                                           #
# #   The star import is deliberate. It makes every constant a global of      #
# #   THIS module, which is what --set, _use_paper()/_restore(), _bounds()    #
# #   and the config snapshot in Log.close() all rebind and read. Anything    #
# #   outside this file must therefore go through acc_robot (A.PAYLOAD_KG),   #
# #   never through acc_config, or it will miss those overrides.              #
# #                                                                           #
# #   Override any of it per run with:  --set NAME=value                      #
# #                                                                           #
# #############################################################################

from acc_config import *          # noqa: F401,F403  (see the note above)


import argparse
import ast
import glob
import json
import math
import os
import re
import signal
import socket
import struct
import sys
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime

import numpy as np

G = 9.81
MONO = time.monotonic
_ABORT = {"flag": False}

# Captured at import, BEFORE set_realtime() narrows the mask, so the I/O
# threads can be given the CPUs the control loop is not using. See
# io_thread_setup().
try:
    _ALL_CPUS = set(os.sched_getaffinity(0))
except (AttributeError, OSError):
    _ALL_CPUS = set()


def _serial():
    """Import pyserial lazily so `check`/`analyze` work without it."""
    try:
        import serial
        return serial
    except ImportError:
        raise SystemExit("pyserial missing:  sudo apt install python3-serial")


def io_thread_setup(name):
    """Take the calling thread back out of the real-time class.

    Robot.__init__ calls set_realtime() and only then builds Mcu, Uwb, Imu and
    GroundTruth. Linux gives a new thread the creator's scheduling policy and
    CPU mask (PTHREAD_INHERIT_SCHED), so every one of those four reader threads
    was coming up as SCHED_FIFO 80 pinned to the single isolated CPU 3 - five
    real-time threads fighting over the one core that isolcpus was supposed to
    reserve for the control loop, and a FIFO thread that ever stops blocking
    takes the loop down with it. They are I/O threads: they belong on the other
    cores at ordinary priority, where the scheduler can preempt them.
    """
    try:
        os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
    except (AttributeError, OSError):
        pass                    # not Linux, or already SCHED_OTHER
    cpus = set(int(c) for c in IO_THREAD_CPUS) if IO_THREAD_CPUS else \
        (_ALL_CPUS - set(int(c) for c in (CPU_AFFINITY or [])))
    if not cpus:                # every CPU is isolated for the loop: share it
        cpus = set(_ALL_CPUS)
    try:
        if cpus:
            os.sched_setaffinity(0, cpus)
    except (AttributeError, OSError):
        pass
    try:
        threading.current_thread().name = name
    except Exception:
        pass


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# =============================================================================
#  DERIVED CONSTANTS - the paper's certified bounds, from the config above
#  (mirrors code/params.py theory_bounds exactly)
# =============================================================================
@dataclass
class Derived:
    m: float; a: float; Ibar: float; N: np.ndarray; p_piv: np.ndarray
    Fbar: float; Mbar: float; ep_ss: float; Tf: float; dtheta_flip: float
    tau_star: float; tau_margin: float; cpr: float

    def summary(self):
        return (f"    m      = {self.m:8.2f} kg       a      = {self.a:6.3f} m\n"
                f"    Ibar   = {self.Ibar:8.2f} kg m^2   N_i    = {self.N[0]:6.1f} N\n"
                f"    Fbar   = {self.Fbar:8.2f} N        Mbar   = {self.Mbar:6.2f} N m\n"
                f"    B_e    = {self.ep_ss:8.3f} m        T_f    = {self.Tf:6.3f} s\n"
                f"    kick   = {self.dtheta_flip:8.3f} rad      tau_a* = {self.tau_star:6.2f} s\n"
                f"    Corollary 1 margin = {self.tau_margin:.2f} N m  "
                f"(needs sup|tau_ff| <= {TAU_MAX - self.tau_margin:.2f} N m)")


def derive(mp=None, vbar=0.5, eps0=0.05, delta=0.10) -> Derived:
    mp = PAYLOAD_KG if mp is None else float(mp)
    m = M0 + mp
    a = (M0 * A0 + mp * PAYLOAD_X) / m
    # PAYLOAD_I is the BIN's own yaw inertia and only exists when the bin is
    # on the robot. Added unconditionally it put 1.32 kg m^2 of an absent
    # crate into every unloaded bound - 8% of Ibar, and Ibar is most of what
    # B_e and the Corollary 1 margin are made of.
    Ibar = I0 + M0 * A0 ** 2 + ((PAYLOAD_I + mp * PAYLOAD_X ** 2)
                                if mp > 0.0 else 0.0)
    Nf = m * G * a / L_PIVOT
    N = np.array([Nf / 2.0, Nf / 2.0])
    p_piv = np.array([[L_PIVOT, +WC_HALF], [L_PIVOT, -WC_HALF]])
    kappa = MU_B_HAT * N * CP_PATCH / D_TRAIL
    per = kappa + C_RR_HAT * N
    Fbar = float(np.sum(per))
    Mbar = float(np.sum(per * np.linalg.norm(p_piv, axis=1)))
    vt = RHO_TOTAL * Fbar / (m * K_V)
    wt = RHO_TOTAL * Mbar / (Ibar * K_W)
    ep = (2.0 / min(K_X, K_TH)) * max(vt, wt)
    Tf = (D_TRAIL / vbar) * (math.log(1.0 / math.tan(eps0 / 2.0))
                             + math.log(1.0 / math.tan(delta / 2.0)))
    dth = (Mbar / (Ibar * K_W)) * (Tf + 1.0 / K_W)
    lam = min(K_X, K_TH, K_V, K_W) / 2.0
    cpr = ENC_PPR * ENC_QUAD * (GEAR_RATIO if ENC_ON_MOTOR else 1.0)
    return Derived(m, a, Ibar, N, p_piv, Fbar, Mbar, ep, Tf, dth,
                   Tf + math.log(2.0) / lam,
                   0.5 * R_WHEEL * (RHO_TOTAL * Fbar + RHO_TOTAL * Mbar / B_HALF),
                   cpr)


def validate():
    """Return a list of problems. Strings starting WARN are advisory."""
    p = []
    if FRONT_WHEEL_TYPE not in ("caster", "fixed"):
        p.append("FRONT_WHEEL_TYPE must be 'caster' or 'fixed'")
    if not (0 < A0 < L_PIVOT):
        p.append("A0 must satisfy 0 < A0 < L_PIVOT (CoM between the axles)")
    if MODE not in ("proposed", "baseline"):
        p.append("MODE must be 'proposed' or 'baseline'")
    # Everything that is used as a divisor somewhere. A zero here produces a
    # NaN torque, which the firmware now rejects at the link - but it would
    # still abort every trial, so catch it in `check` instead.
    for n, v in (("R_WHEEL", R_WHEEL), ("B_HALF", B_HALF), ("D_TRAIL", D_TRAIL),
                 ("MOTOR_KT", MOTOR_KT), ("MOTOR_KE", MOTOR_KE),
                 ("GEAR_RATIO", GEAR_RATIO), ("GEAR_ETA", GEAR_ETA),
                 ("CP_PATCH", CP_PATCH), ("EPS_PSI", EPS_PSI), ("EPS_S", EPS_S),
                 ("MU_B_HAT", MU_B_HAT), ("L_PIVOT", L_PIVOT), ("M0", M0),
                 ("I_MAX", I_MAX), ("V_BUS", V_BUS), ("TAU_FILT_S", TAU_FILT_S),
                 ("CTRL_HZ", CTRL_HZ), ("K_X", K_X), ("K_Y", K_Y),
                 ("K_TH", K_TH), ("K_V", K_V), ("K_W", K_W)):
        if not (isinstance(v, (int, float)) and math.isfinite(v) and v > 0):
            p.append(f"{n} must be a finite number > 0 (it is {v!r})")
    for n, v in (("C_RR_HAT", C_RR_HAT), ("RHO_TOTAL", RHO_TOTAL),
                 ("PAYLOAD_KG", PAYLOAD_KG), ("RAMP_IN_S", RAMP_IN_S)):
        if not (isinstance(v, (int, float)) and math.isfinite(v) and v >= 0):
            p.append(f"{n} must be a finite number >= 0 (it is {v!r})")
    if CTRL_HZ > 250:
        p.append("CTRL_HZ above 250 Hz is not achievable from CPython on a Pi 5")
    d = derive()
    if d.tau_margin >= TAU_MAX:
        p.append(f"Corollary 1 is vacuous: the residual margin {d.tau_margin:.1f} "
                 f"N m already exceeds TAU_MAX={TAU_MAX}. Reduce RHO_TOTAL or the "
                 "payload, or fit stronger motors.")
    tau_i = I_MAX * MOTOR_KT * GEAR_RATIO * GEAR_ETA
    if tau_i < 0.98 * TAU_MAX:
        p.append(f"WARN: I_MAX={I_MAX} A delivers only {tau_i:.1f} N m at the "
                 f"wheel but TAU_MAX={TAU_MAX}. The current limit binds first, so "
                 f"your real tau_max is {tau_i:.1f} N m - use THAT in Table I and "
                 "in Corollary 1, or raise I_MAX.")
    # Voltage budget: can the bus actually deliver TAU_MAX at V_MAX?
    #   V = R*i + k_e*omega_motor,  i = tau/(k_t G eta),  omega_motor = v/r*G
    i_full = TAU_MAX / max(MOTOR_KT * GEAR_RATIO * GEAR_ETA, 1e-9)
    bemf = MOTOR_KE * V_MAX / max(R_WHEEL, 1e-9) * GEAR_RATIO
    v_need = MOTOR_R * i_full + bemf
    v_avail = 0.95 * V_BUS
    if v_need > v_avail:
        ceil_r = max((v_avail - bemf) / max(i_full, 1e-9), 0.0)
        p.append(f"WARN: delivering TAU_MAX={TAU_MAX:.1f} N m at V_MAX={V_MAX} m/s "
                 f"needs {v_need:.1f} V ({MOTOR_R:.2f} ohm x {i_full:.1f} A = "
                 f"{MOTOR_R * i_full:.1f} V resistive plus {bemf:.1f} V back-EMF), "
                 f"but a {V_BUS} V bus offers only {v_avail:.1f} V. Either MOTOR_R "
                 f"must be <= {ceil_r:.2f} ohm, or the robot cannot make full torque "
                 "at full speed. Identify it with `calib motor`.")
    om = 2 * math.pi / max(LEMNI_T, 1e-6)
    v_ref = math.hypot(LEMNI_AX * om, 2 * LEMNI_AY * om)
    if v_ref > V_MAX:
        p.append(f"the reference peaks at {v_ref:.2f} m/s but V_MAX is {V_MAX}, so "
                 "the safety supervisor would abort the run. Raise V_MAX or LEMNI_T.")
    # Safety bands must nest: the reference inside the Pi's limits, the Pi's
    # limits inside the firmware's, and every abort threshold clear of the
    # certified bound it is supposed to be protecting.
    d_chk = derive()
    if EP_MAX < 3.0 * d_chk.ep_ss:
        p.append(f"EP_MAX={EP_MAX} m is only {EP_MAX / d_chk.ep_ss:.1f}x the "
                 f"certified bound B_e={d_chk.ep_ss:.3f} m; a legitimate "
                 "excursion inside the certificate would abort the run")
    if E_THETA_MAX < 3.0 * d_chk.dtheta_flip:
        p.append(f"E_THETA_MAX={E_THETA_MAX:.2f} rad is only "
                 f"{E_THETA_MAX / d_chk.dtheta_flip:.1f}x the certified per-flip "
                 f"kick {d_chk.dtheta_flip:.3f} rad; E2 would abort on a normal flip")
    w_worst = (V_MAX + B_HALF * W_MAX) / max(R_WHEEL, 1e-9)
    if w_worst > CFG_WHEEL_OMEGA_MAX_HINT:
        # NOT a warning. The firmware's overspeed trip is the last thing
        # between a runaway and a 74 kg robot, and it only works while every
        # limit above it is smaller. Once the Pi permits more than the
        # firmware tolerates, the trip stops being a backstop and becomes
        # something ordinary motion will hit. Seen on UGV1 on 2026-09-09 with
        # V_MAX raised to 10.0 m/s: the wheels would have reached 65 rad/s
        # against a trip at 20, and the speed abort meant to catch a runaway
        # sat above the robot's own top speed. Refuse to run.
        p.append(f"the safety bands do not nest: at V_MAX={V_MAX} m/s and "
                 f"W_MAX={W_MAX} rad/s together the wheels reach "
                 f"{w_worst:.1f} rad/s, but the firmware trips at "
                 f"{CFG_WHEEL_OMEGA_MAX_HINT:.0f} rad/s "
                 f"({CFG_WHEEL_OMEGA_MAX_HINT * R_WHEEL:.2f} m/s). Lower V_MAX "
                 f"to at most "
                 f"{CFG_WHEEL_OMEGA_MAX_HINT * R_WHEEL - B_HALF * W_MAX:.2f} m/s, "
                 "or raise CFG_WHEEL_OMEGA_MAX in acc_firmware.c and reflash - "
                 "but do not simply raise V_MAX to get a calibration ladder "
                 "past a range check.")
    elif w_worst > 0.8 * CFG_WHEEL_OMEGA_MAX_HINT:
        p.append(f"WARN: at V_MAX and W_MAX together the wheels reach "
                 f"{w_worst:.1f} rad/s, against the firmware's overspeed trip of "
                 f"{CFG_WHEEL_OMEGA_MAX_HINT:.0f}. The firmware limit is a runaway "
                 "detector and should sit well clear of anything the Pi allows - "
                 "raise CFG_WHEEL_OMEGA_MAX in acc_firmware.c.")
    if MCU_WATCHDOG_MS < 3000.0 / CTRL_HZ:
        p.append(f"WARN: MCU_WATCHDOG_MS={MCU_WATCHDOG_MS} is under three "
                 f"command periods ({3000.0 / CTRL_HZ:.0f} ms at {CTRL_HZ:g} Hz); "
                 "ordinary scheduling jitter will trip it")

    if math.sqrt(R_UWB_XY) > 0.05:
        p.append(f"WARN: R_UWB_XY implies sigma = {math.sqrt(R_UWB_XY):.3f} m. "
                 "Above 0.05 m the E1 improvement collapses toward 1x and the "
                 "motors saturate. See section F of the header.")
    if IMU_ENABLE and IMU_TYPE == "wt901":
        need = 4 * 11 * IMU_RATE_HZ * 10
        if IMU_BAUD < need:
            p.append(f"WARN: IMU_BAUD={IMU_BAUD} cannot carry {IMU_RATE_HZ} Hz "
                     f"of WT901C packets (~{need} baud needed); raise IMU_BAUD "
                     "to 230400 or lower IMU_RATE_HZ.")
        if IMU_ALGO not in (6, 9):
            p.append("IMU_ALGO must be 6 or 9")
        if IMU_ALGO == 9:
            p.append("WARN: IMU_ALGO=9 uses the magnetometer for yaw. On this "
                     "robot two 25 A motor loops and a steel bin bias it "
                     "easily, and a biased yaw does not merely mis-measure - "
                     "the controller steers on it. 5 deg of bias took the "
                     "measured heading from 0.4 to 5.0 deg RMS AND grew the "
                     "true per-flip kick from 0.079 to 0.188 rad. Use "
                     "IMU_ALGO=6 unless you have verified the field is clean.")
    if IMU_ENABLE and IMU_USE_YAW and IMU_TYPE != "wt901":
        p.append("IMU_USE_YAW needs IMU_TYPE='wt901'; the I2C fallbacks report "
                 "only a rate, not a fused angle")
    if IMU_ALIGN not in ("track", "session", "ref", "ekf", "manual", "none"):
        p.append("IMU_ALIGN must be track | session | ref | ekf | manual | none")
    if IMU_ALIGN == "track" and not (UWB_ENABLE or GT_ENABLE):
        p.append("IMU_ALIGN='track' measures the heading from the UWB track, "
                 "so it needs UWB_ENABLE (or GT_ENABLE)")
    if TRACK_D_MIN < 6 * math.sqrt(max(R_UWB_XY, 1e-12)):
        p.append(f"WARN: TRACK_D_MIN={TRACK_D_MIN} m is under 6 sigma of the "
                 f"UWB noise ({math.sqrt(R_UWB_XY):.3f} m). Course over "
                 "ground over that short a baseline is mostly noise; raise it "
                 "or raise TRACK_WIN_S.")
    if AUTO_ORIGIN not in ("off", "position", "pose"):
        p.append("AUTO_ORIGIN must be off | position | pose")
    if AUTO_ORIGIN == "pose" and IMU_ALIGN == "ref":  # noqa: SIM114
        p.append("AUTO_ORIGIN='pose' with IMU_ALIGN='ref' is circular: the "
                 "reference is rotated onto the estimated yaw and then the "
                 "yaw is re-pinned to that same reference, so nothing ever "
                 "ties the heading to the field frame. Use IMU_ALIGN="
                 "'session'.")
    if AUTO_ORIGIN == "pose" and not (IMU_ENABLE and IMU_USE_YAW):
        p.append("WARN: AUTO_ORIGIN='pose' without the IMU yaw. The EKF "
                 "heading is then gyro integration from an arbitrary zero, so "
                 "every trial will fall back to 'position'.")
    if AUTO_ORIGIN != "off" and not AUTO_ORIGIN_FENCE:
        p.append("WARN: AUTO_ORIGIN is on but AUTO_ORIGIN_FENCE is off - "
                 "nothing then checks that the re-anchored path stays inside "
                 "GEOFENCE before the motors are armed.")
    # Said out loud on every `check` and every run header. Turning the fence
    # off is a legitimate choice on a large open field, but it removes BOTH
    # position guards at once - the pre-arm path check and the mid-trial
    # breach abort - and every remaining abort is blind to where the robot is.
    # A config that prints "clean" while that is true is misleading.
    if not GEOFENCE_ON:
        p.append("WARN: GEOFENCE_ON is False - fence_check() and the "
                 "mid-trial geofence abort are both disabled, so nothing "
                 "checks where the robot or the re-anchored reference sits. "
                 "V_MAX, W_MAX, E_THETA_MAX, EP_MAX and the encoder/UWB "
                 "scale check still abort, but none of them knows the "
                 "robot's position. The operator is the only backstop.")

    if not GT_ENABLE:
        if IMU_ENABLE and IMU_USE_YAW and IMU_TYPE == "wt901" and IMU_ALGO == 6:
            p.append("WARN: no independent ground truth, but the WT901C yaw in "
                     "6-axis mode measures heading to ~0.5-1 deg, which is "
                     "enough for the E0/E2 kicks (1-10% error). e_p is still "
                     "limited by the UWB noise, so E1 accuracy still benefits "
                     "from GT_ENABLE.")
        else:
            p.append("WARN: GT_ENABLE is off, so e_p and e_theta are measured "
                     "by the same EKF that closes the loop. E0/E2 kicks will be "
                     "overstated by 30-50%. Either enable the WT901C yaw "
                     "(IMU_USE_YAW with IMU_ALGO=6) or set GT_ENABLE.")
    return p


# =============================================================================
#  WIRE PROTOCOL - byte-identical to the same section of acc_firmware.c
#  frame = COBS(msg_id:u8 | seq:u16 | len:u8 | payload | crc16:u16) + 0x00
#  CRC-16/CCITT-FALSE (0x1021, init 0xFFFF). COBS removes every 0x00 from the
#  body so a single 0x00 delimits frames and the stream resynchronises after
#  any corruption - which a 200 Hz USB-CDC telemetry stream will need.
# =============================================================================
PROTO_VER = 5
(CMD_HELLO, CMD_TORQUE, CMD_DUTY, CMD_WHEELSPEED, CMD_ESTOP, CMD_RESET_ENC,
 CMD_PARAM_SET, CMD_PARAM_GET, CMD_PING, CMD_ARM) = range(1, 11)
TLM_STATE, TLM_PARAM, TLM_PONG, TLM_TEXT, TLM_HELLO = 0x81, 0x82, 0x83, 0x84, 0x85
MODE_IDLE, MODE_TORQUE, MODE_DUTY, MODE_WHEELSPEED, MODE_FAULT = range(5)
FLAG_ARMED, FLAG_SAT, FLAG_CUR_LIM, FLAG_ADC_CLIP, FLAG_OVERRUN = 1, 2, 4, 8, 16
FLAG_NAMES = {1: "ARMED", 2: "SATURATED", 4: "CURRENT_LIM",
              8: "ADC_CLIP", 16: "ISR_OVERRUN"}
FAULTS = {1: "WATCHDOG", 2: "SW_STOP", 4: "OVERCURRENT", 8: "UNDERVOLT",
          # 64 is reserved: bad frames are simply dropped by the CRC, which
          # is the right response to a lossy USB link. It is not a fault.
          16: "OVERSPEED", 32: "ENC_FAULT", 64: "LINK_CRC_reserved",
          128: "PROTO_VER",
          256: "ISR_OVERRUN"}
(P_TELEM_HZ, P_WATCHDOG_MS, P_TAU_MAX, P_I_MAX, P_VBUS_MIN, P_KT, P_KE, P_R,
 P_GEAR, P_ETA, P_DUTY_MAX, P_DUTY_SLEW, P_INNER, P_CKP, P_CKI, P_VKP, P_VKI,
 P_VTAU, P_ENC_CPR, P_DEADBAND,
 P_ENC_SIGN0, P_ENC_SIGN1, P_ENC_SIGN2, P_ENC_SIGN3,
 P_MOT_SIGN0, P_MOT_SIGN1, P_MOT_SIGN2, P_MOT_SIGN3,
 P_I_TRIP,
 # read-only diagnostics
 P_ISENSE_OFF0, P_ISENSE_OFF1, P_ISENSE_OFF2, P_ISENSE_OFF3,
 P_ISENSE_ZERO_BAD,
 # read-only hardware read-backs (timer registers and GPIO input state)
 P_PWM_ARR, P_PWM_CCR0, P_PWM_CCR1, P_PWM_CCR2, P_PWM_CCR3,
 P_DIR_PIN0, P_DIR_PIN1, P_DIR_PIN2, P_DIR_PIN3,
 P_DRV_EN_PIN, P_MOT_ENABLED) = range(1, 46)

S_HELLO = struct.Struct("<HHI")
S_VEC4 = struct.Struct("<I4f")
S_PARAM = struct.Struct("<Hf")
S_PONG = struct.Struct("<II")
S_STATE = struct.Struct("<IIHH4i4f4f4f f2fBBHHH")   # 96 bytes
STATE_KEYS = ("t_mcu_us", "t_pi_echo", "flags", "faults",
              "e0", "e1", "e2", "e3", "w0", "w1", "w2", "w3",
              "d0", "d1", "d2", "d3", "i0", "i1", "i2", "i3",
              "v_bus", "pot0", "pot1", "mode", "n_motors", "isr",
              # link_err counts frames the MCU rejected or UART errors it hit;
              # tlm_drop (v5, the old padding word) counts TLM_STATE frames the
              # MCU chose not to build because its TX ring was already deep.
              # Together with the Pi's own miss/crc counters they say which end
              # of the ST-LINK bridge is losing data.
              "link_err", "tlm_drop")

_CRC = []
for _i in range(256):
    _c = _i << 8
    for _ in range(8):
        _c = ((_c << 1) ^ 0x1021) & 0xFFFF if _c & 0x8000 else (_c << 1) & 0xFFFF
    _CRC.append(_c)


def crc16(data, crc=0xFFFF):
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ _CRC[((crc >> 8) ^ b) & 0xFF]
    return crc


def cobs_encode(data):
    out = bytearray(b"\0"); idx, code = 0, 1
    for b in data:
        if b == 0:
            out[idx] = code; idx = len(out); out.append(0); code = 1
        else:
            out.append(b); code += 1
            if code == 0xFF:
                out[idx] = code; idx = len(out); out.append(0); code = 1
    out[idx] = code
    return out


def cobs_decode(data):
    out = bytearray(); i, n = 0, len(data)
    while i < n:
        code = data[i]
        if code == 0:
            return None
        i += 1
        end = i + code - 1
        if end > n:
            return None
        out.extend(data[i:end]); i = end
        if code != 0xFF and i < n:
            out.append(0)
    return out


def frame(msg_id, seq, payload=b""):
    body = struct.pack("<BHB", msg_id, seq & 0xFFFF, len(payload)) + payload
    body += struct.pack("<H", crc16(body))
    return bytes(cobs_encode(body)) + b"\x00"


class Decoder:
    def __init__(self):
        self.buf = bytearray(); self.ok = self.crc_err = self.cobs_err = 0

    def feed(self, chunk):
        self.buf.extend(chunk)
        while True:
            try:
                cut = self.buf.index(0)
            except ValueError:
                if len(self.buf) > 600:
                    del self.buf[:-150]
                return
            raw = bytes(self.buf[:cut]); del self.buf[:cut + 1]
            if not raw:
                continue
            body = cobs_decode(raw)
            if body is None or len(body) < 6:
                self.cobs_err += 1; continue
            if crc16(body[:-2]) != struct.unpack_from("<H", body, len(body) - 2)[0]:
                self.crc_err += 1; continue
            mid, seq, ln = struct.unpack_from("<BHB", body, 0)
            if ln != len(body) - 6:
                self.cobs_err += 1; continue
            self.ok += 1
            yield mid, seq, bytes(body[4:4 + ln])


def fault_str(f):
    return "|".join(n for b, n in FAULTS.items() if f & b) if f else "-"


def resolve_port(spec, hint="", exclude=None, serial_no=""):
    """'auto' -> a stable /dev/serial/by-id path. Never use /dev/ttyACM0: with
    the ST-LINK and the DWM1001 both plugged in the numbering is a coin flip.

    serial_no pins one physical board. by-id names embed the USB iSerial, so
    "0670FF565155" selects that Nucleo and no other - which is the difference
    between a repeatable bench with two boards on it and a coin flip that only
    shows up as "the robot drove the wrong experiment"."""
    exclude = [os.path.realpath(e) for e in (exclude or [])]
    if spec and spec != "auto":
        return spec
    ids = sorted(glob.glob("/dev/serial/by-id/*"))
    if serial_no:
        hit = [q for q in ids if serial_no.lower() in os.path.basename(q).lower()
               and os.path.realpath(q) not in exclude]
        if not hit:
            raise FileNotFoundError(
                f"no serial port with serial number {serial_no!r}. Present:\n"
                + _port_inventory()
                + "\nRun `python3 acc_robot.py linkcheck` for the full picture.")
        return hit[0]
    named = [q for q in ids
             if hint.lower() in os.path.basename(q).lower()
             and os.path.realpath(q) not in exclude]
    if len(named) > 1:
        print(f"  [port] WARNING {len(named)} ports match hint {hint!r}; taking "
              f"{named[0]}.\n         Set MCU_SERIAL to pin one board:\n"
              + "".join(f"           {q}\n" for q in named))
    for cand in (named, ids,
                 sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*"))):
        for q in cand:
            if os.path.realpath(q) not in exclude:
                return q
    raise FileNotFoundError(
        f"no serial port for spec={spec!r} hint={hint!r}. Present:\n"
        + _port_inventory()
        + "\nRun `python3 acc_robot.py linkcheck` for the full picture.")


def _port_inventory():
    """Every tty the Pi currently offers, with the by-id name that identifies
    it. Printed on any port failure: 'no serial port' with nothing else is the
    least useful message this program can produce at 6 am in a field."""
    ids = sorted(glob.glob("/dev/serial/by-id/*"))
    raw = sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*")) \
        + sorted(glob.glob("/dev/ttyAMA*"))
    if not ids and not raw:
        return ("    (none - is anything plugged in? `dmesg | tail -20` after "
                "replugging says whether the Pi saw it at all)")
    out = []
    seen = set()
    for q in ids:
        tgt = os.path.realpath(q)
        seen.add(tgt)
        out.append(f"    {q}\n        -> {tgt}")
    for q in raw:
        if os.path.realpath(q) not in seen:
            out.append(f"    {q}   (no by-id name: a GPIO UART, or udev has "
                       f"no serial number for it)")
    return "\n".join(out)


def _is_write_timeout(e):
    """pyserial's SerialTimeoutException subclasses OSError, so `except OSError`
    cannot tell "the buffer is full" from "the device is gone". Only the second
    justifies tearing the port down."""
    return type(e).__name__ == "SerialTimeoutException"


def _procs_named(*names):
    """PIDs whose comm matches, without shelling out to pgrep."""
    want = set(names); out = []
    for d in glob.glob("/proc/[0-9]*"):
        try:
            with open(os.path.join(d, "comm"), encoding="utf-8") as f:
                c = f.read().strip()
        except OSError:
            continue
        if c in want:
            out.append((int(os.path.basename(d)), c))
    return out


def _port_holder(port):
    """Which process has this tty open. Answers the single most confusing
    failure on this robot: a leftover `screen` or a second acc_robot.py takes
    half the telemetry bytes and the survivor sees a stream of CRC errors that
    looks exactly like electrical noise."""
    tgt = os.path.realpath(port); me = os.getpid(); hits = []
    for d in glob.glob("/proc/[0-9]*"):
        try:
            pid = int(os.path.basename(d))
        except ValueError:
            continue
        if pid == me:
            continue
        try:
            fds = os.listdir(os.path.join(d, "fd"))
        except OSError:
            continue                       # not ours to look at; skip quietly
        for fd in fds:
            try:
                if os.readlink(os.path.join(d, "fd", fd)) != tgt:
                    continue
                with open(os.path.join(d, "comm"), encoding="utf-8") as f:
                    hits.append(f"pid {pid} ({f.read().strip()})")
            except OSError:
                pass
            break
    return ", ".join(hits)


#  The rule that keeps Raspberry Pi OS out of the way. ModemManager ships
#  enabled on Bookworm and probes every new CDC-ACM device with AT commands
#  for several seconds after it enumerates - which is precisely when this
#  program is trying to handshake. It runs as root, so TIOCEXCL does not stop
#  it; it has to be told to leave the port alone.
UDEV_RULES = """\
# /etc/udev/rules.d/99-acc-serial.rules  -  ACC 2027 robot
# Install:  sudo cp 99-acc-serial.rules /etc/udev/rules.d/
#           sudo udevadm control --reload-rules && sudo udevadm trigger
#           then REPLUG each device.

# --- STM32 Nucleo, via the on-board ST-LINK/V2-1 virtual COM port ---
SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="374b", \\
  ENV{ID_MM_DEVICE_IGNORE}="1", ENV{ID_MM_PORT_IGNORE}="1", \\
  MODE="0660", GROUP="dialout", SYMLINK+="acc-stm32"
# --- the same board with an STLINK-V3E (the -Q / USB-C Nucleos) ---
SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="374e", \\
  ENV{ID_MM_DEVICE_IGNORE}="1", ENV{ID_MM_PORT_IGNORE}="1", \\
  MODE="0660", GROUP="dialout", SYMLINK+="acc-stm32"
SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="3752", \\
  ENV{ID_MM_DEVICE_IGNORE}="1", ENV{ID_MM_PORT_IGNORE}="1", \\
  MODE="0660", GROUP="dialout", SYMLINK+="acc-stm32"

# --- DWM1001-DEV UWB tag (Segger J-Link CDC) ---
SUBSYSTEM=="tty", ATTRS{idVendor}=="1366", \\
  ENV{ID_MM_DEVICE_IGNORE}="1", ENV{ID_MM_PORT_IGNORE}="1", \\
  MODE="0660", GROUP="dialout"

# --- WT901C IMU on a CH340 or CP2102 adapter ---
#     brltty ALSO claims these two chips on Bookworm and holds them for
#     about five seconds; `sudo apt purge brltty` is the reliable fix.
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", \\
  ENV{ID_MM_DEVICE_IGNORE}="1", ENV{ID_MM_PORT_IGNORE}="1", \\
  MODE="0660", GROUP="dialout"
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", \\
  ENV{ID_MM_DEVICE_IGNORE}="1", ENV{ID_MM_PORT_IGNORE}="1", \\
  MODE="0660", GROUP="dialout"

# --- never autosuspend the link ---
#     A suspended ST-LINK costs tens of milliseconds on the first transfer
#     after an idle gap, which lands as a telemetry stall between trials.
ACTION=="add", SUBSYSTEM=="usb", ATTR{idVendor}=="0483", \\
  TEST=="power/control", ATTR{power/control}="on"
ACTION=="add", SUBSYSTEM=="usb", ATTR{idVendor}=="1366", \\
  TEST=="power/control", ATTR{power/control}="on"
"""


# =============================================================================
#  STM32 LINK - background RX thread + clock synchronisation
# =============================================================================
@dataclass
class McuState:
    t_pi: float = 0.0
    enc: np.ndarray = field(default_factory=lambda: np.zeros(4))
    w: np.ndarray = field(default_factory=lambda: np.zeros(4))
    duty: np.ndarray = field(default_factory=lambda: np.zeros(4))
    cur: np.ndarray = field(default_factory=lambda: np.zeros(4))
    v_bus: float = 0.0
    pot: np.ndarray = field(default_factory=lambda: np.zeros(2))
    flags: int = 0; faults: int = 0; mode: int = 0; isr: int = 0
    link_err: int = 0; tlm_drop: int = 0
    valid: bool = False

    @property
    def armed(self):
        return bool(self.flags & FLAG_ARMED)

    @property
    def age(self):
        return MONO() - self.t_pi if self.valid else float("inf")


class Mcu:
    def __init__(self):
        self.dec = Decoder(); self.seq = 0
        self.st = McuState(); self.lock = threading.Lock()
        self.stop = threading.Event()
        self.hello = None; self.params = {}; self.text = []
        self.pend = {}; self.a, self.b = 1.0, 0.0; self.rtt = 0.0
        self._m, self._p = [], []
        self.n_tx = self.n_rx = self.n_miss = 0
        self.n_tx_err = 0; self.tx_err_run = 0; self.n_reopen = 0
        self.mcu_rebooted = False; self._mcu_up_us = None; self._backoff = 0.1
        self._last_seq = None; self._last_ping = 0.0
        self.s = None; self.port = None
        self.port, self.s = self._open_port()
        threading.Thread(target=self._rx, daemon=True,
                         name="mcu-rx").start()

    # -- port ----------------------------------------------------------------
    def _open_port(self):
        """Open the link with the settings a CDC-ACM port on Bookworm needs.

        exclusive=True takes TIOCEXCL, which stops a second copy of this
        program from opening the same board - the failure that looks like
        "half the telemetry frames fail CRC" rather than like two readers.
        It does NOT stop root, so ModemManager still needs the udev rule that
        `linkcheck` prints; ModemManager probing a freshly enumerated ACM port
        with AT commands is the usual reason the first handshake after a replug
        times out.
        """
        ser = _serial()
        port = resolve_port(MCU_PORT, MCU_HINT, serial_no=MCU_SERIAL)
        kw = dict(baudrate=MCU_BAUD,
                  timeout=0.2,              # a ceiling, not the wake-up: the
                                            # read loop wakes on the byte
                  write_timeout=MCU_WRITE_TIMEOUT_S,
                  rtscts=False, dsrdtr=False, xonxoff=False)
        try:
            s = ser.Serial(port, exclusive=bool(MCU_EXCLUSIVE), **kw)
        except TypeError:                   # pyserial < 3.3 has no `exclusive`
            s = ser.Serial(port, **kw)
        except OSError as e:
            holder = _port_holder(port)
            raise RuntimeError(
                f"cannot open {port}: {e}"
                + (f"\n  {holder} already has it open." if holder else "")
                + "\n  Run `python3 acc_robot.py linkcheck`.") from e
        # The ST-LINK hands over whatever was mid-flight when we last let go.
        # COBS resynchronises on the next 0x00 anyway, but starting clean keeps
        # the CRC counters honest as a health signal.
        s.reset_input_buffer(); s.reset_output_buffer()
        return port, s

    def _drop_link(self, why):
        """Close a port that has stopped working, so the RX thread reopens it."""
        with self.lock:
            s, self.s = self.s, None
        if s is not None:
            self.text.append(f"link down: {why}")
            try:
                s.close()
            except Exception:
                pass

    def _relink(self):
        """Reopen after a re-enumeration. Called from the RX thread only.

        A brown-out during a caster flip - exactly what section 7 of the
        firmware header warns about - drops the USB device and brings it back
        under a new /dev/ttyACM number. Before this, `_rx` sat in a 100 ms retry
        loop on a dead descriptor for the rest of the session while the trial
        ran on state that never updated again.
        """
        if not MCU_RECONNECT:
            self.stop.wait(0.5); return False
        self.stop.wait(self._backoff)
        self._backoff = min(self._backoff * 2.0, 2.0)
        try:
            port, s = self._open_port()
        except Exception:
            return False
        with self.lock:
            self.s = s; self.port = port
        # A fresh decoder for a fresh byte stream, but carry the counters: they
        # are the session's error history and stats() is what you read after a
        # trial to decide whether the link was healthy.
        d0, self.dec = self.dec, Decoder()
        self.dec.ok, self.dec.crc_err, self.dec.cobs_err = \
            d0.ok, d0.crc_err, d0.cobs_err
        self._last_seq = None          # the MCU's seq is unrelated across a
                                       # reopen; do not count the step as loss
        self._backoff = 0.1
        self.n_reopen += 1
        self.text.append(f"link back on {port} (reopen #{self.n_reopen})")
        # Ask who we are talking to. _dispatch compares the reported uptime
        # against the last one and sets mcu_rebooted if the board restarted,
        # because then its parameters are back at firmware defaults and
        # anything pushed before this point is a lie.
        self.send(CMD_HELLO, S_HELLO.pack(PROTO_VER, 0, 0))
        return True

    def ensure_link(self, timeout=5.0):
        """Between trials: confirm the link is up and the MCU is the one we
        configured. Re-handshakes and re-pushes parameters after a reboot.
        Never called from inside a trial - push_params blocks - so a mid-trial
        reboot aborts the trial instead, via the checks in Robot.trial."""
        end = MONO() + timeout
        while MONO() < end:
            if self.s is not None and self.st.valid and self.st.age < 0.5:
                break
            time.sleep(0.05)
        else:
            raise TimeoutError(
                f"no telemetry from {self.port} within {timeout:.0f} s "
                f"({self.stats()}). Run `python3 acc_robot.py linkcheck`.")
        if self.mcu_rebooted:
            print("  [mcu] the board restarted: re-handshaking and re-pushing "
                  "parameters, which are back at firmware defaults.")
            self.mcu_rebooted = False
            self.handshake(); self.push_params()
        return True

    # -- lifecycle -----------------------------------------------------------
    def handshake(self, timeout=3.0):
        end = MONO() + timeout
        while MONO() < end:
            self.send(CMD_HELLO, S_HELLO.pack(PROTO_VER, 0, 0))
            t0 = MONO()
            while MONO() - t0 < 0.25:
                if self.hello:
                    if self.hello["version"] != PROTO_VER:
                        raise RuntimeError(
                            f"protocol mismatch: MCU v{self.hello['version']}, "
                            f"Pi v{PROTO_VER}. Reflash acc_firmware.c.")
                    return self.hello
                time.sleep(0.005)
        if self.n_rx:
            # Frames are arriving, so the board, the baud rate, the cable and
            # the ST-LINK's TX path are all fine. Only the reverse direction
            # can be at fault, and saying so beats listing everything.
            raise TimeoutError(
                f"ONE-WAY LINK on {self.port} ({self.stats()}).\n"
                f"  {self.n_rx} frames arrived from the MCU, and {self.n_tx} "
                f"CMD_HELLO frames went out with {self.n_tx_err} write errors "
                "- so MCU -> Pi\n"
                "  is healthy and Pi -> MCU is dead. The firmware answers "
                "CMD_HELLO unconditionally, before\n"
                "  it checks the protocol version, so this is not a version "
                "mismatch either.\n"
                "  The receive half is PD9 (USART3_RX). Run "
                "`python3 acc_robot.py linkcheck` for the full\n"
                "  check order - LD1, then LD2, then the ST-LINK's TX -> PD9 "
                "solder bridge.")
        raise TimeoutError(
            f"no TLM_HELLO on {self.port} ({self.stats()}), and nothing at all "
            "arrived from the MCU. Check the\n"
            "  cable, the baud rate, and that LD1 blinks at 1 Hz. If the board "
            "is plainly alive, the Pi\n"
            "  side is in the way:\n"
            "      python3 acc_robot.py linkcheck")

    def push_params(self):
        """Send every runtime parameter and CHECK each acknowledgement.

        Two things this guards. A calibration routine that failed quietly can
        print `MOTOR_KE = nan` under "paste these into the CONFIG block"; pushed
        blind, kG becomes nan on the MCU and every torque after it is nan.
        And the firmware rejects out-of-range values by staying silent, so
        without reading the echo the Pi would believe a value it never set.
        """
        gear = GEAR_RATIO if ENC_ON_MOTOR else 1.0
        table = [
            (P_TELEM_HZ, MCU_TELEM_HZ), (P_WATCHDOG_MS, MCU_WATCHDOG_MS),
            (P_TAU_MAX, TAU_MAX), (P_I_MAX, I_MAX), (P_I_TRIP, I_TRIP),
            (P_KT, MOTOR_KT), (P_KE, MOTOR_KE), (P_R, MOTOR_R),
            (P_GEAR, GEAR_RATIO), (P_ETA, GEAR_ETA),
            (P_ENC_CPR, ENC_PPR * ENC_QUAD * gear),
        ]
        table += [(P_ENC_SIGN0 + i, float(ENC_SIGN[i])) for i in range(4)]
        table += [(P_MOT_SIGN0 + i, float(MOTOR_SIGN[i])) for i in range(4)]

        bad = [f"{n}={v!r}" for n, v in table
               if not (isinstance(v, (int, float)) and math.isfinite(v))]
        if bad:
            raise ValueError("refusing to push non-finite parameters to the "
                             "MCU: " + ", ".join(bad) + ". Check the CONFIG "
                             "block - a failed calibration prints nan.")

        rejected = []
        for pid, val in table:
            self.params.pop(pid, None)
            self.send(CMD_PARAM_SET, S_PARAM.pack(pid, float(val)))
            deadline = MONO() + 0.25
            while MONO() < deadline and pid not in self.params:
                time.sleep(0.002)
            got = self.params.get(pid)
            if got is None or abs(got - float(val)) > 1e-4 * max(abs(val), 1.0):
                rejected.append(f"0x{pid:04X} -> {val}"
                                + ("" if got is None else f" (echoed {got})"))
        self.drain_text()
        if rejected:
            raise RuntimeError("the MCU rejected these parameters: "
                               + "; ".join(rejected)
                               + ". They are out of range, or the firmware is "
                                 "older than this file.")

    def drain_text(self, prefix="  [mcu] "):
        """Print and clear anything the firmware said. It reports refusals this
        way - an unread queue is how an unarmed board ran a whole silent
        trial."""
        out = list(self.text)
        del self.text[:len(out)]
        for m in out:
            print(prefix + m)
        return out

    def arm(self, on=True):
        self.send(CMD_ARM, struct.pack("<B", 1 if on else 0))

    def estop(self, on=True):
        for _ in range(3):
            self.send(CMD_ESTOP, struct.pack("<B", 1 if on else 0))

    def reset_enc(self):
        self.send(CMD_RESET_ENC)

    def close(self):
        try:
            self.estop(True); self.arm(False); time.sleep(0.05)
        except Exception:
            pass
        # Set the flag first: the RX thread must see it and stop, or it treats
        # the close as a dead link and immediately reopens the board we are
        # trying to let go of.
        self.stop.set()
        s, self.s = self.s, None
        try:
            if s is not None:
                s.close()
        except Exception:
            pass

    def __enter__(self):
        return self

    def __exit__(self, *e):
        self.close()

    # -- commands ------------------------------------------------------------
    def send(self, mid, payload=b""):
        """Write one frame. Returns True if it reached the kernel.

        This runs in the control thread, so the write timeout is under one tick
        (MCU_WRITE_TIMEOUT_S): a stalled ST-LINK used to block here for the old
        50 ms, five ticks, and then throw the torque command away into a text
        buffer that only `drain_text` ever looked at. Now the failures are
        counted, a run of them aborts the trial, and an OSError - the shape a
        vanished USB device takes - hands the port to the reconnect path.
        """
        buf = frame(mid, self.seq, payload)
        self.seq = (self.seq + 1) & 0xFFFF
        s = self.s
        if s is None:
            self.n_tx_err += 1; self.tx_err_run += 1
            return False
        try:
            s.write(buf)
            if MCU_WRITE_FLUSH:
                s.flush()
        except Exception as e:
            self.n_tx_err += 1; self.tx_err_run += 1
            self.text.append(f"TX failed ({self.tx_err_run} in a row): {e}")
            # SerialTimeoutException means the buffer is full and the link is
            # merely slow; OSError/SerialException means the descriptor is
            # gone and only a reopen fixes it.
            if isinstance(e, OSError) and not _is_write_timeout(e):
                self._drop_link(f"write: {e}")
            return False
        self.n_tx += 1; self.tx_err_run = 0
        return True

    def _vec(self, mid, v):
        a = np.zeros(4); a[:len(v)] = v
        self.send(mid, S_VEC4.pack(int((MONO() % 4294.0) * 1e6),
                                   *a.astype(np.float32)))

    def torque(self, tau):
        self._vec(CMD_TORQUE, tau)

    def duty(self, d):
        self._vec(CMD_DUTY, np.clip(d, -1, 1))

    def wheelspeed(self, w):
        self._vec(CMD_WHEELSPEED, w)

    def service(self):
        """Call once per tick: keeps the clock-sync fit running."""
        if not CLOCK_SYNC:
            return
        now = MONO()
        if now - self._last_ping >= 1.0 / max(PING_HZ, 0.1):
            self._last_ping = now
            self.pend[self.seq] = now
            if len(self.pend) > 32:
                self.pend.pop(next(iter(self.pend)))
            self.send(CMD_PING, struct.pack("<I", int((now % 4294.0) * 1e6)))

    def latest(self):
        with self.lock:
            return self.st

    def stats(self):
        """One line naming WHERE frames are being lost.

        miss  - sequence gaps in TLM_STATE: the frame left the MCU's ring and
                never arrived, so the ST-LINK bridge or the Pi ate it.
        mdrop - the MCU declined to build the frame because its TX ring was
                already deep (firmware telem_dropped). That is backpressure,
                not corruption: the link is slower than MCU_TELEM_HZ.
        crc / cobs - it arrived damaged. Electrical, or a baud mismatch.
        Splitting these is the difference between "lower MCU_TELEM_HZ" and
        "stop using the ST-LINK VCP".
        """
        return (f"tx={self.n_tx} rx={self.n_rx} miss={self.n_miss} "
                f"mdrop={self.st.tlm_drop} "
                f"crc={self.dec.crc_err} cobs={self.dec.cobs_err} "
                f"txerr={self.n_tx_err} reopen={self.n_reopen} "
                f"rtt={self.rtt * 1e3:.2f}ms skew={(self.a - 1) * 1e6:+.0f}ppm")

    # -- internals -----------------------------------------------------------
    def _rx(self):
        """Drain the port into the frame decoder, waking on the byte.

        The old loop was `read(4096)` against a 10 ms timeout. pyserial returns
        from that on the TIMER, not on the data, so 200 Hz telemetry arrived in
        two-frame clumps carrying up to 10 ms of age that the Pi then charged
        to the MCU - straight into st.age, the 0.2 s staleness abort, and the
        clock-sync fit that E2's flip anatomy depends on. `in_waiting or 1`
        blocks in select() until the first byte and then takes everything the
        kernel has, so a frame is decoded when it lands.
        """
        io_thread_setup("mcu-rx")
        while not self.stop.is_set():
            s = self.s
            if s is None:
                if not self._relink():
                    continue
                s = self.s
                if s is None:
                    continue
            try:
                n = s.in_waiting
                chunk = s.read(n if n else 1)
            except Exception as e:
                if not self.stop.is_set():
                    self._drop_link(f"read: {e}")
                continue
            if not chunk:
                continue
            now = MONO()
            for mid, seq, pl in self.dec.feed(chunk):
                self.n_rx += 1
                self._dispatch(mid, seq, pl, now)

    def _dispatch(self, mid, seq, pl, now):
        if mid == TLM_STATE and len(pl) == S_STATE.size:
            d = dict(zip(STATE_KEYS, S_STATE.unpack(pl)))
            s = McuState(t_pi=now, valid=True)
            # No sign applied here: the firmware owns it (PARAM_ENC_SIGN*),
            # because its copy is what feeds the back-EMF feedforward.
            s.enc = np.array([d["e0"], d["e1"], d["e2"], d["e3"]], float)
            s.w = np.array([d["w0"], d["w1"], d["w2"], d["w3"]])
            s.duty = np.array([d["d0"], d["d1"], d["d2"], d["d3"]])
            s.cur = np.array([d["i0"], d["i1"], d["i2"], d["i3"]])
            s.v_bus, s.pot = d["v_bus"], np.array([d["pot0"], d["pot1"]])
            s.flags, s.faults, s.mode, s.isr = d["flags"], d["faults"], d["mode"], d["isr"]
            s.link_err = d["link_err"]; s.tlm_drop = d["tlm_drop"]
            if self._last_seq is not None:
                gap = (seq - self._last_seq) & 0xFFFF
                if gap != 1:
                    self.n_miss += max(gap - 1, 0)
            self._last_seq = seq
            with self.lock:
                self.st = s
        elif mid == TLM_PONG and len(pl) == S_PONG.size:
            echo, mcu_us = S_PONG.unpack(pl)
            t_tx = self.pend.pop(seq, None)
            if t_tx is None:
                for k, t in list(self.pend.items()):
                    if abs(int((t % 4294.0) * 1e6) - echo) < 2000:
                        t_tx = self.pend.pop(k); break
            if t_tx is not None:
                self._clock(mcu_us * 1e-6, t_tx, now)
        elif mid == TLM_PARAM and len(pl) == S_PARAM.size:
            pid, v = S_PARAM.unpack(pl); self.params[pid] = v
        elif mid == TLM_HELLO and len(pl) == S_HELLO.size:
            v, n, u = S_HELLO.unpack(pl)
            # The MCU reports its own uptime. If it went backwards the board
            # reset while we were not looking - a brown-out, or somebody's
            # thumb on the black button - and every parameter push_params sent
            # is back at its firmware default. Say so rather than driving a
            # robot whose torque constant is whatever the firmware ships with.
            if self._mcu_up_us is not None and u < self._mcu_up_us:
                self.mcu_rebooted = True
                self.text.append("the board restarted: parameters are back at "
                                 "firmware defaults")
            self._mcu_up_us = u
            self.hello = dict(version=v, n_motors=n, mcu_us=u)
        elif mid == TLM_TEXT:
            self.text.append(pl.decode("ascii", "replace").rstrip("\0"))

    def _clock(self, t_mcu, t_tx, t_rx):
        """Least-squares t_pi = a*t_mcu + b from round-trip midpoints. Keeps the
        E2 flip anatomy honest: T_f is 0.6 s and the raw clock offset is tens of
        milliseconds."""
        self.rtt = t_rx - t_tx
        if self.rtt > 0.05:
            return
        self._m.append(t_mcu); self._p.append(0.5 * (t_tx + t_rx))
        if len(self._m) > 60:
            self._m.pop(0); self._p.pop(0)
        if len(self._m) < 4:
            self.b = self._p[-1] - self._m[-1]; return
        m, p = np.asarray(self._m), np.asarray(self._p)
        if m[-1] - m[0] < 1.0:
            self.a, self.b = 1.0, float(np.mean(p - m))
        else:
            sol, *_ = np.linalg.lstsq(np.stack([m, np.ones_like(m)], 1), p, rcond=None)
            self.a = float(np.clip(sol[0], 1 - 5e-4, 1 + 5e-4))
            self.b = float(np.mean(p - self.a * m))


# =============================================================================
#  UWB - Qorvo DWM1001-DEV.  See sections B-G of the header comment.
# =============================================================================
@dataclass
class Fix:
    t: float = 0.0
    xy: np.ndarray = field(default_factory=lambda: np.zeros(2))
    z: float = 0.0; qf: int = 0; n_anch: int = 0; seq: int = 0; valid: bool = False

    @property
    def age(self):
        return MONO() - self.t


class _Tag:
    """One DWM1001 on one port, read by a background thread.

    The board can be in THREE states when we open the port, not two: the
    binary TLV mode it boots into, an idle `dwm>` prompt, or a `lep` stream
    that a killed run - or a `screen` session someone walked away from - left
    running. `lep` is a TOGGLE: the shell has no separate start and stop, only
    the word. So configuring on top of a live stream sent `lep` and turned the
    stream OFF, and the reader then sat there for the whole run reporting
    lines=0, bad=0, err='' while the board itself was perfectly healthy and
    `apg` in a terminal answered instantly. That silence is what this class
    now refuses: _enter_shell leaves the board AT a prompt with nothing
    streaming, _start_stream proves the stream came up before __init__
    returns, and health() reports the raw byte count so "the port said
    nothing" and "the port said something I could not parse" stop looking
    identical.

    Measured on UGV1 (2026-09-07) with dwm1001_test.py: `lep` streams at
    9.56 Hz, CRLF terminated, qf 77-81, four anchors heard. That is the path.

    Two things about the OTHER direction, both learned the hard way:

    * Never send `quit`. Leaving the shell is one word; coming back is not
      reliable. With the board in TLV mode, ten different carriage-return
      sequences came back as 40 01 01 - a TLV return code, error 1 - because
      0x0D is not only CR, it is also the type byte of dwm_baddr_set, so a CR
      pair reads as "baddr_set, length 13" and the thirteen bytes the parser
      then swallows include every CR sent after it. A board this program
      cannot re-enter is worse than one left streaming.

    * If we DO find ourselves in TLV mode, feed the parser filler to finish
      whatever frame our own CRs started, and try again. Failing that, TLV is
      a working fallback, not a dead end: dwm_loc_get answers with a position
      AND the range and surveyed position of every anchor - more than `lep`
      ever gave us. _configure degrades to it rather than aborting the run.
    """
    TLV_LOC_GET, TLV_UR_SET, TLV_RC, TLV_POS, TLV_RNG = \
        0x0C, 0x03, 0x40, 0x41, 0x49
    PROMPT = "dwm>"
    # `apg` answers  "apg: x:3186 y:3781 z:-1419 qf:84"  - MILLIMETRES.
    APG = re.compile(r"x:\s*(-?\d+)\s+y:\s*(-?\d+)\s+z:\s*(-?\d+)\s+qf:\s*(\d+)")

    def __init__(self, port, name="tag"):
        ser = _serial()
        self.name, self.port = name, port
        self.s = ser.Serial(port, UWB_BAUD, timeout=0.2, write_timeout=0.5)
        self.fix = Fix(); self.lock = threading.Lock(); self.stop = threading.Event()
        self.buf = bytearray(); self.seq = 0
        self.n_lines = self.n_bad = self.n_bytes = self.n_dup = 0
        self._n_anch = 0            # from the TLV ranges frame
        self._last_key = None       # duplicate suppression, polled paths only
        self.err = ""
        self.mode = UWB_MODE          # "shell" may degrade to "poll" below
        self.last_raw = ""            # last thing the board said, for diagnosis
        self._configure()
        threading.Thread(target=self._loop, daemon=True).start()

    # -- bring-up ------------------------------------------------------------
    @staticmethod
    def _streaming(txt):
        return "POS," in txt or "DIST," in txt

    @staticmethod
    def _tail(txt, n=140):
        return " ".join(txt.split())[-n:]

    def _drain(self, seconds):
        """Everything the board says for `seconds`. read() carries its own
        0.2 s timeout and blocks in select() until the first byte, so this
        paces itself and returns promptly on a talkative port."""
        out = bytearray(); end = MONO() + seconds
        while MONO() < end:
            c = self.s.read(self.s.in_waiting or 1)
            if c:
                out.extend(c)
        return out.decode("ascii", "replace")

    def _probe(self):
        """Two CRs within one second is the documented shell entry sequence.
        At an existing prompt it prints two more prompts; under a live stream
        it prints neither. All three answers are informative."""
        self.s.reset_input_buffer()
        self.s.write(b"\r"); time.sleep(0.08); self.s.write(b"\r")
        return self._drain(0.45)

    @staticmethod
    def _tlv_reply(txt):
        """'@\x01\x01' is 40 01 01: a TLV return code. Seeing one means our
        carriage returns went to the binary parser, not to the shell."""
        return "\x40\x01" in txt or "@\x01" in txt

    def _enter_shell(self):
        """Leave the board AT the prompt with NOTHING streaming.

        Returns True on success. The caller decides what a failure means -
        _configure falls back to TLV rather than aborting the run."""
        self.last_raw = ""
        for attempt in range(10):
            txt = self._probe()
            if txt:
                self.last_raw = self._tail(txt)
            if self._streaming(txt):
                # Stop it with its own toggle word and STAY in the shell.
                self.s.write(("lep", "lec", "les")[min(attempt // 3, 2)]
                             .encode() + b"\r")
                self._drain(0.4)
                continue
            if self.PROMPT in txt:
                return True
            if self._tlv_reply(txt) or (attempt >= 2 and not txt):
                # We are in the binary API, and its parser is very likely
                # halfway through the malformed dwm_baddr_set our own CR pair
                # started. Filler finishes that frame; 0x00 is not a valid
                # command type, so what it completes is rejected rather than
                # executed. Then the next CR pair meets an idle parser.
                self.s.write(b"\x00" * 32)
                self._drain(0.5)
        return False

    def _cmd(self, text, settle=0.3):
        self.s.write(text.encode() + b"\r")
        return self._drain(settle)

    def _start_stream(self):
        """Send the toggle and PROVE the stream came up. The old code sent it
        once and assumed; if the word had in fact switched a running stream
        off, nothing said so for the rest of the run."""
        for _ in range(3):
            out = self._cmd(UWB_STREAM, 1.2)
            self.last_raw = self._tail(out)
            if self._streaming(out):
                del self.buf[:]
                return True
        return False

    def _tlv_alive(self):
        """Does the binary API answer? One complete frame in ONE write - this
        board's parser reads a frame per packet, so a type byte and its length
        split across two writes is not understood."""
        self.s.reset_input_buffer()
        self.s.write(bytes([self.TLV_LOC_GET, 0]))
        end = MONO() + 0.6
        buf = bytearray()
        while MONO() < end:
            c = self.s.read(self.s.in_waiting or 1)
            if c:
                buf.extend(c)
                if self._tlv_has_pos(bytes(buf)):
                    return True
        return False

    @classmethod
    def _tlv_has_pos(cls, raw):
        i = 0
        while i + 1 < len(raw):
            t, ln = raw[i], raw[i + 1]
            if i + 2 + ln > len(raw):
                return False
            if t == cls.TLV_POS and ln >= 13:
                return True
            i += 2 + ln
        return False

    def _configure_tlv(self):
        n = max(1, int(round(10.0 / max(UWB_RATE_HZ, 0.1))))
        self.s.reset_input_buffer()
        self.s.write(bytes([self.TLV_UR_SET, 4]) +
                     n.to_bytes(2, "little") + n.to_bytes(2, "little"))
        self._drain(0.3)
        self.mode = "tlv"

    def _configure(self):
        n = max(1, int(round(10.0 / max(UWB_RATE_HZ, 0.1))))
        if UWB_MODE == "tlv":
            self._configure_tlv()
            return
        if not self._enter_shell():
            # No prompt. Before giving up, ask the binary API - it is the
            # state the board boots into and the one `quit` leaves it in, and
            # it answers with more than `lep` does. A degraded run beats none.
            if self._tlv_alive():
                self._configure_tlv()
                print("  [uwb] WARNING no dwm> prompt, but the binary TLV API "
                      "answers. Using TLV.")
                print(f"  [uwb] last thing the board said: {self.last_raw!r}")
                return
            raise RuntimeError(
                f"{self.name}: no '{self.PROMPT}' prompt on {self.port} after "
                f"10 tries, and the binary TLV API does not answer either. "
                f"The last thing the board said was {self.last_raw!r}. Check "
                "it is flashed with PANS and set to TAG (dwm> nmt), that "
                "nothing else holds the port (close screen/minicom), and run "
                "dwm1001_test.py for the full picture.")
        out = self._cmd(f"aurs {n} {n}")
        if "err" in out.lower() or "not found" in out.lower():
            print(f"  [uwb] WARNING the board refused 'aurs {n} {n}': "
                  f"{self._tail(out)!r}")
        if self._start_stream():
            return
        # The stream will not run. `apg` polling costs a round trip per fix
        # and tops out lower than 10 Hz, but it is the same location engine
        # behind it, and a slow fix beats a run that logs nothing at all.
        if not UWB_POLL_FALLBACK:
            raise RuntimeError(
                f"{self.name}: '{UWB_STREAM}' produced no POS lines on "
                f"{self.port}. Last thing the board said: {self.last_raw!r}. "
                "Try it by hand: screen the port, two CRs, then `lep`.")
        # Three toggles leave the stream ON if the board was toggling and we
        # simply never saw it. Get back to a known prompt before polling, or
        # `apg` replies and POS lines would interleave.
        self._enter_shell()
        self.mode = "poll"
        print(f"  [uwb] WARNING '{UWB_STREAM}' produced no POS lines; polling "
              f"`apg` instead. Last line: {self.last_raw!r}")

    # -- reading -------------------------------------------------------------
    def _loop(self):
        io_thread_setup(f"uwb-{self.name}")
        period = 1.0 / max(UWB_RATE_HZ, 0.1); nxt = MONO()
        while not self.stop.is_set():
            try:
                if self.mode == "tlv":
                    # Never block past the next poll deadline. read() honours
                    # the port's 0.2 s timeout, so a blocking read between
                    # polls caps the rate at 5 Hz no matter what period says -
                    # that is exactly the 6 Hz the bench measured before.
                    if MONO() >= nxt:
                        nxt = MONO() + period
                        self.s.write(bytes([self.TLV_LOC_GET, 0]))
                    if self.s.in_waiting:
                        self._read_tlv()
                    else:
                        time.sleep(0.002)
                elif self.mode == "poll":
                    if MONO() >= nxt:
                        nxt = MONO() + period
                        self._poll_apg()
                    else:
                        time.sleep(0.002)
                else:
                    self._read_shell()
            except Exception as e:
                self.err = str(e); time.sleep(0.05)

    def _read_shell(self):
        chunk = self.s.read(self.s.in_waiting or 1)
        if not chunk:
            return
        self.n_bytes += len(chunk)
        self.buf.extend(chunk)
        if len(self.buf) > 8192:        # a board talking gibberish must not
            del self.buf[:-4096]        # grow this without bound
        # PANS terminates with CRLF, but a board that is echoing, or one just
        # out of reset, can emit a bare CR. Splitting on '\n' alone left the
        # whole stream sitting in the buffer as one unterminated line.
        parts = re.split(rb"[\r\n]+", bytes(self.buf))
        self.buf = bytearray(parts.pop())       # keep the unterminated tail
        for p in parts:
            line = p.decode("ascii", "replace").strip()
            if line:
                self.last_raw = line[-140:]
                self._parse(line)

    def _poll_apg(self):
        """One `apg` round trip: 'apg: x:3186 y:3781 z:-1419 qf:84' in mm."""
        self.s.reset_input_buffer()
        self.s.write(b"apg\r")
        txt = ""; end = MONO() + 0.4
        while MONO() < end:
            c = self.s.read(self.s.in_waiting or 1)
            if c:
                self.n_bytes += len(c)
                txt += c.decode("ascii", "replace")
                if "qf:" in txt:
                    break
        self.last_raw = self._tail(txt)
        m = self.APG.search(txt)
        if not m:
            self.n_bad += 1; return
        self.n_lines += 1
        x, y, z, qf = (int(g) for g in m.groups())
        self._pub(x / 1000.0, y / 1000.0, z / 1000.0, qf, 0, dedupe=True)

    def _parse(self, line):
        # lep: POS,x,y,z,qf     lec: DIST,n,AN0,...,POS,x,y,z,qf
        if "POS," not in line:
            return
        self.n_lines += 1
        try:
            t = line[line.index("POS,"):].split(",")
            x, y, z = float(t[1]), float(t[2]), float(t[3])
            qf = int(float(t[4])) if len(t) > 4 else 0
        except (ValueError, IndexError):
            self.n_bad += 1; return
        na = 0
        if "DIST," in line:             # lec, possibly behind a log prefix
            try:
                na = int(line[line.index("DIST,"):].split(",")[1])
            except (ValueError, IndexError):
                na = 0
        self._pub(x, y, z, qf, na)

    def _read_tlv(self):
        c = self.s.read(self.s.in_waiting or 1)   # only called when waiting
        if c:
            self.n_bytes += len(c)
            self.buf.extend(c)
        while len(self.buf) >= 2:
            t, ln = self.buf[0], self.buf[1]
            if len(self.buf) < 2 + ln:
                return
            v = bytes(self.buf[2:2 + ln]); del self.buf[:2 + ln]
            if t == self.TLV_RNG and ln >= 1:
                # count u8, then 20 bytes per anchor: addr u16 | dist u32 mm |
                # dist qf u8 | x,y,z int32 mm | pos qf u8. Verified on UGV1
                # against `la`: 4 anchors, 1 + 4*20 = 81 bytes, addresses and
                # surveyed positions matching. dwm_loc_get returns this in the
                # SAME reply as the position, so n_anch costs nothing - the
                # shell path never had it and always reported anchors=0.
                self._n_anch = v[0]
            elif t == self.TLV_POS and ln >= 13:    # x,y,z int32 mm + qf u8
                self.n_lines += 1
                self._pub(int.from_bytes(v[0:4], "little", signed=True) / 1000,
                          int.from_bytes(v[4:8], "little", signed=True) / 1000,
                          int.from_bytes(v[8:12], "little", signed=True) / 1000,
                          v[12], self._n_anch, dedupe=True)
            elif t == self.TLV_RC and ln >= 1 and v[0]:
                self.n_bad += 1; self.err = f"TLV return code {v[0]}"

    def _pub(self, x, y, z, qf, na, dedupe=False):
        """dedupe belongs to the POLLED paths only.

        TLV and `apg` are requests: poll faster than the tag's own update rate
        and the same cached fix comes back again, and an EKF handed the same
        position twice believes it has twice the information it does. Those
        answer in MILLIMETRES, so an exact repeat of x, y, z and qf is that
        cached fix, not a coincidence.

        `lep` is the opposite case and must NOT be deduplicated: it prints two
        decimals, so a stationary tag really does emit the same line twice,
        and dropping those would throw away genuine measurements."""
        if dedupe:
            key = (x, y, z, qf)
            if key == self._last_key:
                self.n_dup += 1
                return
            self._last_key = key
        self.seq += 1
        f = Fix(MONO(), np.array([x, y]), z, int(qf), na, self.seq, True)
        with self.lock:
            self.fix = f

    def latest(self):
        with self.lock:
            return self.fix

    def close(self):
        self.stop.set()
        # The reader is inside a 0.2 s read(); let it come out before we write
        # over the top of it, then stop the stream and leave the shell. A
        # board left streaming is precisely what used to break the NEXT run.
        time.sleep(0.25)
        try:
            if self.mode == "shell":
                self.s.write(UWB_STREAM.encode() + b"\r"); time.sleep(0.15)
                try:
                    self.s.flush()      # tcdrain: the toggle must actually go
                except Exception:
                    pass
            self.s.close()
        except Exception:
            pass


class Uwb:
    """One or two tags, frame transform, body-offset removal, health."""

    def __init__(self):
        self.on = UWB_ENABLE
        self.t1 = self.t2 = None
        self._last = 0; self.n_rej = 0
        yaw = math.radians(UWB_FRAME_YAW_DEG); c, s = math.cos(yaw), math.sin(yaw)
        self.R = np.array([[c, -s], [s, c]]); self.T = np.asarray(UWB_FRAME_T, float)
        self.o1 = np.asarray(UWB_TAG1_OFFSET, float)
        self.o2 = np.asarray(UWB_TAG2_OFFSET, float)
        base = self.o2 - self.o1
        self.base_len = float(np.linalg.norm(base))
        self.mount = math.atan2(base[1], base[0])
        if not self.on:
            return
        p1 = resolve_port(UWB_PORT, UWB_HINT)
        self.t1 = _Tag(p1, "tag1")
        if UWB_TAG2_ENABLE:
            p2 = resolve_port(UWB_TAG2_PORT or "auto", UWB_HINT, exclude=[p1])
            if p2 == p1:
                raise RuntimeError("dual-tag mode needs two ports; set UWB_TAG2_PORT")
            self.t2 = _Tag(p2, "tag2")
            if self.base_len < 0.3:
                print(f"  [uwb] WARNING baseline only {self.base_len:.2f} m -> "
                      f"heading noise ~"
                      f"{math.degrees(math.sqrt(R_UWB_XY)*1.41/max(self.base_len,1e-3)):.0f}"
                      " deg. Use >= 0.5 m.")

    def _field(self, f):
        return self.R @ f.xy + self.T

    def position(self, theta_hint):
        """Newest unseen fix of P0 in the field frame, or None."""
        if not self.on or self.t1 is None:
            return None
        f = self.t1.latest()
        if not f.valid or f.seq == self._last:
            return None
        self._last = f.seq
        if f.age > UWB_TIMEOUT:
            return None
        if f.qf < QF_MIN:
            self.n_rej += 1; return None
        c, s = math.cos(theta_hint), math.sin(theta_hint)
        p = self._field(f) - np.array([[c, -s], [s, c]]) @ self.o1
        return Fix(f.t, p, f.z, f.qf, f.n_anch, f.seq, True)

    def peek(self):
        """The newest fix in the FIELD frame WITHOUT consuming it, or None.

        position() hands each fix out exactly once, to the EKF. A calibration
        routine that also wants to see the raw stream cannot call it without
        stealing measurements from the estimator, so it calls this instead.
        The seq is carried through so the caller can drop repeats.
        """
        if not self.on or self.t1 is None:
            return None
        f = self.t1.latest()
        if not f.valid or f.age > UWB_TIMEOUT or f.qf < QF_MIN:
            return None
        return Fix(f.t, self._field(f), f.z, f.qf, f.n_anch, f.seq, True)

    def heading(self):
        if self.t2 is None:
            return None
        f1, f2 = self.t1.latest(), self.t2.latest()
        if not (f1.valid and f2.valid) or max(f1.age, f2.age) > UWB_TIMEOUT:
            return None
        if min(f1.qf, f2.qf) < QF_MIN:
            return None
        v = self._field(f2) - self._field(f1)
        if np.linalg.norm(v) < 0.5 * self.base_len:
            return None
        return math.atan2(v[1], v[0]) - self.mount

    def fix_age(self):
        """Seconds since the primary tag last produced ANY fix, accepted or
        not. Returns inf before the first one, so a tag that never starts is
        caught by the same test."""
        if not self.on or self.t1 is None:
            return 0.0                       # UWB disabled: never "stale"
        f = self.t1.latest()
        return f.age if f.valid else float("inf")

    def health(self):
        if not self.on or self.t1 is None:
            return {"on": False}
        f = self.t1.latest()
        # bytes/last are the pair that tells the two silent failures apart:
        # bytes=0 is a port nobody is talking on (wrong device, another
        # process holding it, board asleep), bytes>0 with lines=0 is a board
        # that is talking but not streaming POS.
        return {"on": True, "port": os.path.basename(self.t1.port),
                "mode": self.t1.mode, "qf": f.qf,
                "age": round(f.age, 3), "anchors": f.n_anch,
                "lines": self.t1.n_lines, "bad": self.t1.n_bad,
                "dup": self.t1.n_dup, "bytes": self.t1.n_bytes,
                "rejected_qf": self.n_rej, "err": self.t1.err,
                "last": self.t1.last_raw}

    def close(self):
        for t in (self.t1, self.t2):
            if t:
                t.close()

    def __enter__(self):
        return self

    def __exit__(self, *e):
        self.close()


# =============================================================================
#  IMU (optional) and independent GROUND TRUTH (evaluation only)
# =============================================================================
def _yaw_state_path():
    return os.path.abspath(os.path.join(OUTPUT_DIR, "session_yaw.json"))


def _yaw_state_save(offset, source, extra=None):
    """Persist the yaw offset so it survives between processes.

    `calib heading` and `run` are separate invocations, so the offset the
    first one measures has to reach the second somehow. It is a fact about
    this session and this power-on of the module, not a config constant, so it
    lives in a file with a timestamp rather than in the CONFIG block.
    """
    try:
        os.makedirs(os.path.dirname(_yaw_state_path()), exist_ok=True)
        d = dict(offset_rad=float(offset), source=str(source),
                 saved=datetime.now().isoformat(timespec="seconds"),
                 saved_unix=time.time())
        if extra:
            d.update(extra)
        with open(_yaw_state_path(), "w") as f:
            json.dump(d, f, indent=1, default=str)
    except OSError as e:
        print(f"  [imu] could not save the yaw offset: {e}")


def _yaw_state_load():
    """(offset, age_seconds, source) or (None, None, None)."""
    try:
        with open(_yaw_state_path()) as f:
            d = json.load(f)
        off = float(d["offset_rad"])
        age = max(time.time() - float(d.get("saved_unix", 0)), 0.0)
        if not math.isfinite(off):
            return None, None, None
        return off, age, str(d.get("source", "?"))
    except (OSError, ValueError, KeyError, TypeError):
        return None, None, None


def track_yaw_error(t, ux, uy, th, v, v_min=None, win=None, d_min=None):
    """Median (course over ground - reported heading), in radians.

    This is the measurement that makes the heading self-correcting. For a
    non-holonomic robot with no lateral slip the body x axis IS the direction
    of travel - forwards, or backwards with a pi flip - so the direction
    between two UWB positions is a heading measurement. Crucially it is built
    from the UWB alone, so it is independent of the IMU yaw it is used to
    correct. An IMU that has drifted 20 deg shows up here as a 20 deg median.

    Returns (median_error, spread, n_samples). Spread is the median absolute
    deviation, which is what says whether the number means anything: a robot
    that was slipping, or standing still, or whose UWB was noisy, gives a wide
    one and the caller should ignore the median.

    Everything is gated so that only samples where course over ground is
    actually defined contribute:
      * |v| >= TRACK_V_MIN            - course is undefined at a standstill,
                                        and a reversal is exactly that
      * displacement >= TRACK_D_MIN   - over 0.15 m at sigma 0.013 m the
                                        direction is good to ~5 deg, and the
                                        median of hundreds of those is good to
                                        far better
      * the sign of v is constant across the window, so a reversal inside it
        cannot be read as a 180 deg heading error
    """
    v_min = TRACK_V_MIN if v_min is None else v_min
    win = TRACK_WIN_S if win is None else win
    d_min = TRACK_D_MIN if d_min is None else d_min
    t = np.asarray(t, float); ux = np.asarray(ux, float); uy = np.asarray(uy, float)
    th = np.asarray(th, float); v = np.asarray(v, float)
    ok = np.isfinite(ux) & np.isfinite(uy) & np.isfinite(th) & np.isfinite(v)
    if ok.sum() < 10:
        return float("nan"), float("nan"), 0
    t, ux, uy, th, v = t[ok], ux[ok], uy[ok], th[ok], v[ok]
    errs = []
    j = 0
    for i in range(len(t)):
        while j < len(t) and t[j] - t[i] < win:
            j += 1
        if j >= len(t):
            break
        seg = slice(i, j + 1)
        vs = v[seg]
        if np.min(np.abs(vs)) < v_min:
            continue
        if np.ptp(np.sign(vs)) != 0:        # a reversal inside the window
            continue
        dx, dy = ux[j] - ux[i], uy[j] - uy[i]
        if math.hypot(dx, dy) < d_min:
            continue
        course = math.atan2(dy, dx)
        if np.mean(vs) < 0:                 # driving backwards
            course = wrap(course + math.pi)
        errs.append(wrap(course - float(th[(i + j) // 2])))
    if len(errs) < 5:
        return float("nan"), float("nan"), len(errs)
    e = np.asarray(errs, float)
    # circular median: the errors are small by construction here, but a run
    # that straddles +/-pi would otherwise average to zero
    c = math.atan2(float(np.mean(np.sin(e))), float(np.mean(np.cos(e))))
    e = np.array([wrap(x - c) for x in e])
    med = wrap(c + float(np.median(e)))
    mad = float(np.median(np.abs(e - np.median(e))))
    return med, mad, len(errs)


class UwbSpeed:
    """Body speed from the UWB alone: displacement over time, no encoders.

    The independent witness for the |v| > V_MAX supervisor, and - because the
    ratio to the encoder speed is exactly distance-per-count over its assumed
    value - a continuous measurement of the wheelspin or gear-ratio error that
    would otherwise need a tape measure and a marked wheel.

    Only fresh fixes go in, and only a window that spans enough distance comes
    out: at sigma 0.013 m, differencing two fixes 0.02 m apart is differencing
    two noise samples.
    """

    def __init__(self, win=None, d_min=None):
        self.win = SPEED_WIN_S if win is None else win
        self.d_min = SPEED_D_MIN if d_min is None else d_min
        self.h = []                      # (t, x, y) of fresh fixes
        self.ratios = []                 # encoder speed / UWB speed, per tick

    def update(self, t, fix):
        if fix is not None:
            self.h.append((float(t), float(fix.xy[0]), float(fix.xy[1])))
        cut = t - 2.0 * self.win
        while len(self.h) > 2 and self.h[0][0] < cut:
            self.h.pop(0)

    def value(self, t):
        """Speed in m/s, or None when the radio cannot resolve one."""
        if len(self.h) < 2:
            return None
        t1, x1, y1 = self.h[-1]
        if t - t1 > UWB_TIMEOUT:            # newest fix is already stale
            return None
        older = [p for p in self.h if t1 - p[0] >= self.win]
        if not older:
            return None
        t0, x0, y0 = older[-1]
        dt = t1 - t0
        d = math.hypot(x1 - x0, y1 - y0)
        if dt <= 1e-6 or d < self.d_min:
            return None
        return d / dt

    def note(self, v_enc, v_uwb):
        if v_uwb is not None and v_uwb > 0.2 and math.isfinite(v_enc):
            self.ratios.append(abs(v_enc) / v_uwb)

    def scale(self):
        """(median encoder/UWB speed ratio, n). 1.0 means the encoders are
        telling the truth about distance travelled."""
        if len(self.ratios) < 10:
            return float("nan"), len(self.ratios)
        return float(np.median(self.ratios)), len(self.ratios)


class Imu:
    """WitMotion WT901C-TTL, or an I2C gyro as a fallback.

    The WT901C is an MPU-9250 behind its own MCU running a Kalman filter. It
    speaks the WitMotion 11-byte UART protocol and gives both the raw gyro rate
    AND a fused attitude angle, which is why it is worth more here than a bare
    gyro: an absolute yaw anchors the EKF heading through the standstill at
    every reversal, exactly where UWB leaves heading unobservable.

    Measured on this controller against the plant (E2, 60 kg, UWB 0.10 m),
    RMS heading error and the resulting error in the measured per-flip kick:

        gyro RATE only                       4.8 deg     47% kick error
        6-axis yaw, 1 deg/min drift          0.5 deg      1%
        6-axis yaw, 3 deg/min drift          1.1 deg     10%
        9-axis yaw, clean magnetics          0.4 deg     13%
        9-axis yaw, 5 deg magnetic bias      5.0 deg     41%
        9-axis yaw, 15 deg magnetic bias    15.0 deg     56%

    Read the 9-axis rows carefully. With a magnetic bias the yaw does not just
    mis-measure: the controller steers on a wrong heading, so the TRUE kick
    grew from 0.079 to 0.390 rad. Two 25 A motor loops and a steel crop bin
    produce that bias easily. Hence IMU_ALGO = 6 by default, with the yaw
    realigned at the start of every trial - over a 32 s run the drift is a
    fraction of a degree and the magnetometer is out of the loop entirely.

    Protocol: 11-byte packets, 0x55 <type> <8 data> <checksum>, checksum being
    the low byte of the sum of the first ten. Types used here:
        0x51 acceleration   0x52 angular velocity
        0x53 attitude angle 0x54 magnetic field
    Each carries four little-endian int16: three axes plus temperature.
    """

    # register writes: FF AA <reg> <lo> <hi>, after the unlock sequence
    UNLOCK = bytes([0xFF, 0xAA, 0x69, 0x88, 0xB5])
    SAVE   = bytes([0xFF, 0xAA, 0x00, 0x00, 0x00])
    REG_RSW, REG_RATE, REG_BAUD, REG_ALGO = 0x02, 0x03, 0x04, 0x24
    RSW_ACC_GYRO_ANGLE_MAG = 0x001E        # the module's own default
    BAUD_CODE = {4800: 1, 9600: 2, 19200: 3, 38400: 4, 57600: 5,
                 115200: 6, 230400: 7}
    RATE_CODE = {0.2: 1, 0.5: 2, 1: 3, 2: 4, 5: 5, 10: 6, 20: 7,
                 50: 8, 100: 9, 125: 10, 200: 11}
    SCAN_BAUDS = (9600, 115200, 230400, 57600, 38400, 19200, 460800, 4800)

    def __init__(self):
        self.on = IMU_ENABLE
        self.kind = IMU_TYPE
        self.bias = 0.0
        self.wz = 0.0
        self.yaw_raw = 0.0
        self.rpy = np.zeros(3)
        self.mag = np.zeros(3)
        self.mag_ref = 0.0
        self.t_gyro = self.t_yaw = 0.0
        self.offset = math.radians(IMU_YAW_OFFSET_DEG)
        self.aligned = (IMU_ALIGN in ("none", "manual"))
        self.n_align = 0        # successful alignments this session; "session"
                                # mode pins the yaw on the first and holds it
        self.track_hist = []    # every end-of-trial correction, radians
        self.n = self.err = self.n_resync = self.n_mag_rej = 0
        self.counts = {0x51: 0, 0x52: 0, 0x53: 0, 0x54: 0}
        self.port = ""
        self.buf = bytearray()
        if not self.on:
            return
        self.stop = threading.Event()
        self.lock = threading.Lock()
        if self.kind == "wt901":
            self._open_wt901()
        else:
            self._open_i2c()
        self._estimate_bias()
        threading.Thread(target=self._loop, daemon=True).start()

    # -- WT901C over UART ----------------------------------------------------
    @staticmethod
    def _find_port():
        if IMU_PORT and IMU_PORT != "auto":
            return IMU_PORT
        # A USB-TTL adapter is the usual way in; the Pi's own GPIO UART is the
        # alternative. Never pick an ACM port: those are the ST-LINK and the
        # DWM1001.
        for pat in ("/dev/ttyUSB*", "/dev/ttyAMA0", "/dev/serial0"):
            hits = sorted(glob.glob(pat))
            if hits:
                return hits[0]
        raise FileNotFoundError(
            "no serial port for the WT901C. Plug in the USB-TTL adapter, or "
            "set IMU_PORT (for the Pi's GPIO UART: enable_uart=1 in "
            "/boot/firmware/config.txt, then /dev/ttyAMA0).")

    def _open_wt901(self):
        ser = _serial()
        self.port = self._find_port()
        found = None
        for baud in ([IMU_BAUD] + [b for b in self.SCAN_BAUDS if b != IMU_BAUD]):
            try:
                self.s = ser.Serial(self.port, baud, timeout=0.2)
            except Exception as e:
                raise RuntimeError(f"cannot open {self.port}: {e}")
            self.s.reset_input_buffer()
            time.sleep(0.35)
            if self._sniff(self.s.read(2048)):
                found = baud
                break
            self.s.close()
        if found is None:
            raise RuntimeError(
                f"no WT901C packets on {self.port} at any of {self.SCAN_BAUDS}. "
                "Check TX/RX are CROSSED, that the module has power, and that "
                "nothing else holds the port.")
        print(f"  [imu] WT901C found on {self.port} at {found} baud")
        if IMU_AUTOCONF:
            self._configure(found)
        self.buf.clear()
        self.s.reset_input_buffer()

    @staticmethod
    def _sniff(data):
        """True if `data` contains at least two checksum-valid WT901 packets."""
        good = 0
        for i in range(len(data) - 10):
            if data[i] != 0x55:
                continue
            if (sum(data[i:i + 10]) & 0xFF) == data[i + 10]:
                good += 1
                if good >= 2:
                    return True
        return False

    def _wreg(self, reg, val):
        self.s.write(self.UNLOCK)
        time.sleep(0.02)
        self.s.write(bytes([0xFF, 0xAA, reg, val & 0xFF, (val >> 8) & 0xFF]))
        time.sleep(0.05)

    def _configure(self, current_baud):
        ser = _serial()
        rate = min(self.RATE_CODE, key=lambda r: abs(r - IMU_RATE_HZ))
        self._wreg(self.REG_RSW, self.RSW_ACC_GYRO_ANGLE_MAG)
        self._wreg(self.REG_RATE, self.RATE_CODE[rate])
        if rate != IMU_RATE_HZ:
            print(f"  [imu] rate {IMU_RATE_HZ} Hz not available, using {rate} Hz")
        # Bandwidth: four packet types x 11 bytes x rate. At 200 Hz that is
        # 8800 B/s, so anything below 115200 baud cannot keep up.
        need = 4 * 11 * rate * 10
        if IMU_BAUD < need:
            print(f"  [imu] WARNING IMU_BAUD={IMU_BAUD} is below the ~{need} "
                  f"baud that {rate} Hz needs; packets will be dropped")
        if IMU_BAUD != current_baud and IMU_BAUD in self.BAUD_CODE:
            self._wreg(self.REG_BAUD, self.BAUD_CODE[IMU_BAUD])
            self.s.close()
            time.sleep(0.2)
            self.s = ser.Serial(self.port, IMU_BAUD, timeout=0.2)
            time.sleep(0.35)
            if not self._sniff(self.s.read(4096)):
                raise RuntimeError(
                    f"the WT901C did not switch to {IMU_BAUD} baud. Set it with "
                    "the WitMotion PC software, or set IMU_AUTOCONF = False and "
                    f"IMU_BAUD = {current_baud}.")
            print(f"  [imu] switched to {IMU_BAUD} baud")
        if IMU_SAVE_CONF:
            self.s.write(self.SAVE)
            time.sleep(0.2)

    # -- I2C fallbacks -------------------------------------------------------
    def _open_i2c(self):
        from smbus2 import SMBus
        self.bus = SMBus(IMU_BUS)
        self.addr = IMU_ADDR
        if self.kind == "mpu6050":
            who = self.bus.read_byte_data(self.addr, 0x75)
            if who not in (0x68, 0x70, 0x71, 0x72):
                raise RuntimeError(f"MPU6050 WHO_AM_I=0x{who:02X}")
            self.bus.write_byte_data(self.addr, 0x6B, 0x80); time.sleep(0.1)
            for r, v in ((0x6B, 0x01), (0x1A, 0x03), (0x1B, 0x08)):
                self.bus.write_byte_data(self.addr, r, v); time.sleep(0.005)
            self.reg = 0x47
        elif self.kind == "icm20948":
            self._bank(0)
            who = self.bus.read_byte_data(self.addr, 0x00)
            if who != 0xEA:
                raise RuntimeError(f"ICM-20948 WHO_AM_I=0x{who:02X}, expected 0xEA")
            self.bus.write_byte_data(self.addr, 0x06, 0x80); time.sleep(0.1)
            self._bank(0)
            for r, v in ((0x06, 0x01), (0x07, 0x07)):
                self.bus.write_byte_data(self.addr, r, v); time.sleep(0.005)
            self._bank(2)
            for r, v in ((0x00, 4), (0x01, 0x2B)):     # 225 Hz, +/-500 dps
                self.bus.write_byte_data(self.addr, r, v); time.sleep(0.005)
            self._bank(0)
            self.reg = 0x37
        else:
            raise ValueError(f"unknown IMU_TYPE {self.kind!r}")
        self.scale = (500.0 / 32768.0) * math.pi / 180.0
        self.port = f"i2c-{IMU_BUS}@0x{self.addr:02X}"

    def _bank(self, n):
        self.bus.write_byte_data(self.addr, 0x7F, (n & 3) << 4); time.sleep(0.002)

    def _i2c_gyro(self):
        hi, lo = self.bus.read_i2c_block_data(self.addr, self.reg, 2)
        v = (hi << 8) | lo
        return ((v - 65536) if v > 32767 else v) * self.scale

    # -- packet handling -----------------------------------------------------
    def _pump(self):
        chunk = self.s.read(512)
        if chunk:
            self.buf.extend(chunk)
        while len(self.buf) >= 11:
            if self.buf[0] != 0x55:
                del self.buf[0]; self.n_resync += 1; continue
            pkt = bytes(self.buf[:11])
            if (sum(pkt[:10]) & 0xFF) != pkt[10]:
                del self.buf[0]; self.err += 1; continue
            del self.buf[:11]
            self._packet(pkt)
        if len(self.buf) > 4096:
            del self.buf[:-64]

    def _packet(self, p):
        t = p[1]
        if t in self.counts:
            self.counts[t] += 1
        d = struct.unpack("<4h", p[2:10])
        now = MONO()
        if t == 0x52:                                    # angular velocity
            wz = d[2] / 32768.0 * 2000.0 * math.pi / 180.0
            with self.lock:
                self.wz = IMU_GZ_SIGN * (wz - self.bias)
                self.t_gyro = now
            self.n += 1
        elif t == 0x53:                                  # attitude angle
            rpy = np.array(d[:3]) / 32768.0 * math.pi     # /32768*180 deg
            with self.lock:
                self.rpy = rpy
                self.yaw_raw = IMU_YAW_SIGN * float(rpy[2])
                self.t_yaw = now
        elif t == 0x54:                                  # magnetic field, raw
            with self.lock:
                self.mag = np.array(d[:3], float)

    def _loop(self):
        io_thread_setup("imu")
        if self.kind == "wt901":
            while not self.stop.is_set():
                try:
                    self._pump()
                except Exception:
                    self.err += 1; time.sleep(0.05)
        else:
            per = 1.0 / max(IMU_RATE_HZ, 1); nxt = MONO()
            while not self.stop.is_set():
                nxt += per
                try:
                    with self.lock:
                        self.wz = IMU_GZ_SIGN * (self._i2c_gyro() - self.bias)
                        self.t_gyro = MONO()
                    self.n += 1
                except OSError:
                    self.err += 1
                time.sleep(max(nxt - MONO(), 0.0))

    def _estimate_bias(self):
        print(f"  [imu] estimating gyro bias from {IMU_BIAS_N} samples "
              "- KEEP THE ROBOT STILL")
        acc = got = 0
        if self.kind == "wt901":
            end = MONO() + max(IMU_BIAS_N / max(IMU_RATE_HZ, 1) * 1.5, 3.0)
            got_list = []
            while MONO() < end and len(got_list) < IMU_BIAS_N:
                before = self.counts[0x52]
                self._pump()
                if self.counts[0x52] > before:
                    got_list.append(self.wz)      # bias is still 0 here
                time.sleep(0.001)
            if len(got_list) < 20:
                raise RuntimeError(
                    f"only {len(got_list)} gyro packets in the bias window. "
                    "Check IMU_RATE_HZ and IMU_BAUD, and that packet type 0x52 "
                    "is enabled (RSW).")
            self.bias = float(np.mean(got_list)) * IMU_GZ_SIGN
            got = len(got_list)
        else:
            for _ in range(IMU_BIAS_N):
                try:
                    acc += self._i2c_gyro(); got += 1
                except OSError:
                    self.err += 1
                time.sleep(1.0 / max(IMU_RATE_HZ, 1))
            if got < IMU_BIAS_N // 2:
                raise RuntimeError(f"IMU bias failed ({got}/{IMU_BIAS_N} reads)")
            self.bias = acc / got
        print(f"  [imu] bias = {self.bias:+.5f} rad/s "
              f"({math.degrees(self.bias):+.3f} deg/s) from {got} samples")

    # -- outputs -------------------------------------------------------------
    def omega_z(self):
        if not self.on:
            return None
        with self.lock:
            w, t = self.wz, self.t_gyro
        return None if (MONO() - t) > 0.1 else w

    def align(self, theta_field):
        """Tie the module's yaw zero to the field frame.

        In 6-axis mode the module's yaw is a free integration constant, so
        something has to pin it. IMU_ALIGN decides how often:

          "ref"      every trial, to that trial's reference start heading.
                     Keeps the drift budget to one run rather than one
                     session, and is correct as long as the reference heading
                     is a fact about the field and not about the robot.
          "session"  the FIRST trial only. Once the yaw is pinned it IS the
                     field frame, and AUTO_ORIGIN='pose' can then rotate each
                     reference onto the estimated heading without the two
                     definitions chasing each other. Costs a session's drift.
        """
        if not self.on or self.kind != "wt901" or IMU_ALIGN in ("none", "manual"):
            self.aligned = True
            return
        if IMU_ALIGN in ("track", "session") and self.n_align:
            # Already pinned. Saying so matters: a silent no-op here looks
            # exactly like an alignment that worked.
            print(f"  [imu] yaw offset held at "
                  f"{math.degrees(self.offset):+.2f} deg "
                  f"({IMU_ALIGN} alignment, trial {self.n_align + 1})")
            self.n_align += 1
            return
        with self.lock:
            raw, t = self.yaw_raw, self.t_yaw
        if (MONO() - t) > 0.5:
            print("  [imu] no attitude packets: cannot align, yaw unused")
            self.aligned = False
            return
        self.offset = wrap(theta_field - raw)
        self.mag_ref = float(np.linalg.norm(self.mag))
        self.aligned = True
        self.n_align += 1
        print(f"  [imu] yaw aligned: offset {math.degrees(self.offset):+.2f} deg"
              + (" (session frame, held from here on)"
                 if IMU_ALIGN in ("track", "session") else "")
              + (f", |B| reference {self.mag_ref:.0f}" if IMU_ALGO == 9 else ""))

    def restore_session_offset(self):
        """Pick up an offset a previous process measured, if it is still good.

        Called once, after the module is up. Without this, `calib heading`
        would measure the offset and then hand it to a process that is about
        to exit. With it, `calib heading` then `run` behaves as one session.
        """
        if IMU_ALIGN not in ("track", "session") or not self.on:
            return False
        if self.kind != "wt901":
            return False
        off, age, src = _yaw_state_load()
        if off is None:
            print("  [imu] no saved yaw offset. The first trial will fall back "
                  "to aiming the robot along TRAJ_YAW_DEG; run "
                  "`calib heading` first to measure it instead.")
            return False
        if age > YAW_STATE_TTL_S:
            print(f"  [imu] the saved yaw offset is {age/3600:.1f} h old "
                  f"(TTL {YAW_STATE_TTL_S/3600:.1f} h) and the 6-axis yaw is a "
                  "free integration constant, so it is not reused. Re-run "
                  "`calib heading`.")
            return False
        self.offset = wrap(off)
        self.aligned = True
        self.n_align += 1
        print(f"  [imu] yaw offset {math.degrees(self.offset):+.2f} deg "
              f"restored from {src}, measured {age/60:.1f} min ago. "
              "IF THE MODULE HAS BEEN POWER-CYCLED SINCE, this is meaningless "
              "- re-run `calib heading`.")
        return True

    def set_offset(self, offset, source="", drift_note=""):
        """Set the yaw offset from a MEASUREMENT rather than from an aim.

        align() computes the offset by assuming the robot is pointing along a
        heading someone asserted. This one is handed the offset directly, by
        something that measured it - `calib heading` from the UWB track, or
        the end-of-trial track correction. Marks the yaw field-referenced, so
        AUTO_ORIGIN='pose' unlocks from the first trial.
        """
        self.offset = wrap(float(offset))
        self.mag_ref = float(np.linalg.norm(self.mag))
        self.aligned = True
        self.n_align += 1
        print(f"  [imu] yaw offset set to {math.degrees(self.offset):+.2f} deg"
              + (f" from {source}" if source else "")
              + (f"  ({drift_note})" if drift_note else ""))

    def nudge(self, d_theta, source=""):
        """Correct the offset by a measured amount and report it as drift.

        Returns the correction actually applied. Called BETWEEN trials, never
        during one: moving the offset mid-run would walk the very heading
        signal E0 and E2 exist to measure.
        """
        if not self.aligned:
            return 0.0
        self.offset = wrap(self.offset + float(d_theta))
        return float(d_theta)

    def field_referenced(self):
        """True when yaw() is an ABSOLUTE FIELD heading rather than a free
        integration constant.

        AUTO_ORIGIN='pose' turns on this answer. Rotating a reference onto the
        estimated heading is only sound when that heading lives in the same
        frame as the UWB positions the controller is also using; before the
        yaw has been pinned once, the EKF heading is gyro integration from
        whatever direction the robot happened to face when the program
        started, and anchoring to it would draw the path in one frame while
        the position feedback ran in another.
        """
        if not (self.on and IMU_USE_YAW and self.kind == "wt901"):
            return False
        if IMU_ALIGN in ("none", "manual"):
            return True            # the caller asserts the offset is correct
        return bool(self.aligned and self.n_align > 0)

    def yaw(self):
        """Absolute heading in the FIELD frame, or None.

        Returns None when the yaw is not usable: not aligned, stale, disabled,
        or - in 9-axis mode - when the magnetic field has moved far enough from
        its value at alignment that the fused yaw cannot be trusted.
        """
        if not (self.on and IMU_USE_YAW and self.kind == "wt901" and self.aligned):
            return None
        with self.lock:
            raw, t, mag = self.yaw_raw, self.t_yaw, self.mag
        if (MONO() - t) > 0.1:
            return None
        if IMU_ALGO == 9 and self.mag_ref > 1.0:
            if abs(float(np.linalg.norm(mag)) - self.mag_ref) > \
                    IMU_MAG_TOL * self.mag_ref:
                self.n_mag_rej += 1
                return None
        return wrap(raw + self.offset)

    def health(self):
        if not self.on:
            return {"on": False}
        h = {"on": True, "type": self.kind, "port": self.port,
             "bias": round(self.bias, 5), "samples": self.n, "errors": self.err}
        if self.kind == "wt901":
            h.update(packets={hex(k): v for k, v in self.counts.items()},
                     resync=self.n_resync, aligned=self.aligned,
                     algo=f"{IMU_ALGO}-axis",
                     yaw_deg=round(math.degrees(self.yaw_raw + self.offset), 2),
                     mag=round(float(np.linalg.norm(self.mag)), 1),
                     mag_rejected=self.n_mag_rej)
        return h

    def close(self):
        if not self.on:
            return
        self.stop.set()
        try:
            if self.kind == "wt901":
                self.s.close()
            else:
                self.bus.close()
        except Exception:
            pass

    def __enter__(self):
        return self

    def __exit__(self, *e):
        self.close()


class GroundTruth:
    """UDP JSON listener: {"t":..,"x":..,"y":..,"th":..}, x/y metres, th radians.

    NEVER touches the control path. Point your mocap's own bridge at this port
    (OptiTrack NatNet, Vicon DataStream, a total station, an overhead AprilTag
    camera, dual-antenna RTK). Needed for E0/E2: the controller's own e_theta
    overstates the flip kick by 30-50%, because the estimator's heading error
    peaks at exactly the reversal where heading goes unobservable."""

    def __init__(self):
        self.on = GT_ENABLE
        self.x = self.y = self.th = 0.0
        self.t = 0.0; self.n = self.bad = 0
        if not self.on:
            return
        yaw = math.radians(GT_FRAME_YAW_DEG); c, s = math.cos(yaw), math.sin(yaw)
        self.R = np.array([[c, -s], [s, c]]); self.T = np.asarray(GT_FRAME_T, float)
        self.off = np.asarray(GT_OFFSET, float); self.yaw = yaw
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", GT_PORT)); self.sock.settimeout(0.2)
        self.stop = threading.Event(); self.lock = threading.Lock()
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        io_thread_setup("groundtruth")
        while not self.stop.is_set():
            try:
                data, _ = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                d = json.loads(data.decode())
                xy = self.R @ np.array([float(d["x"]), float(d["y"])]) + self.T
                th = float(d["th"]) + self.yaw
                c, s = math.cos(th), math.sin(th)
                xy = xy - np.array([[c, -s], [s, c]]) @ self.off
                with self.lock:
                    self.x, self.y, self.th, self.t = float(xy[0]), float(xy[1]), th, MONO()
                self.n += 1
            except (ValueError, KeyError, TypeError):
                self.bad += 1

    def latest(self):
        """(x, y, theta, valid)"""
        if not self.on:
            return 0.0, 0.0, 0.0, False
        with self.lock:
            return self.x, self.y, self.th, (MONO() - self.t) <= GT_TIMEOUT

    def health(self):
        return {"on": False} if not self.on else {"on": True, "packets": self.n,
                                                  "bad": self.bad}

    def close(self):
        if self.on:
            self.stop.set()
            try:
                self.sock.close()
            except Exception:
                pass


# =============================================================================
#  CASTER MODEL AND SENSORLESS OBSERVER  (paper eq. 3, 6-7, 10)
#  Verified bit-identical to code/model.py::caster_rates_and_wrench.
#      sigma_dot_i = (1/d) e_perp(sigma_i)' u_i - omega
#      u_i         = (v - omega p_iy, omega p_ix)          pivot velocity
#      M_b,i       = -mu_b N_i c_p tanh(psi_dot_i / eps)   bore torque
#      F_i         = (M_b,i/d) e_perp(sigma_i) + F_rr,i e(sigma_i)
# =============================================================================
class Caster:
    def __init__(self, mp=None):
        d = derive(mp)
        self.m, self.a, self.Ibar = d.m, d.a, d.Ibar
        self.N, self.p = d.N, d.p_piv
        self.Fbar, self.Mbar = d.Fbar, d.Mbar
        self.mu = np.array([MU_B_HAT, MU_B_HAT])

    def pivot_vel(self, v, w):
        return np.stack([v - w * self.p[:, 1], w * self.p[:, 0]], axis=1)

    def rates_wrench(self, v, w, sig):
        """(sigma_dot[2], F_cx, F_cy, M_c)"""
        u = self.pivot_vel(v, w)
        cs, sn = np.cos(sig), np.sin(sig)
        sdot = (-u[:, 0] * sn + u[:, 1] * cs) / D_TRAIL - w
        Mb = -self.mu * self.N * CP_PATCH * np.tanh((w + sdot) / EPS_PSI)
        Fl = Mb / D_TRAIL
        Frr = -C_RR_HAT * self.N * np.tanh((u[:, 0] * cs + u[:, 1] * sn) / EPS_S)
        Fx = Fl * (-sn) + Frr * cs
        Fy = Fl * cs + Frr * sn
        Mc = float(np.sum(self.p[:, 0] * Fy - self.p[:, 1] * Fx))
        return sdot, float(np.sum(Fx)), float(np.sum(Fy)), Mc

    def scrub_wrench(self, v, w):
        """Variant B: FIXED front wheels. No flips; a persistent lateral-scrub
        moment instead, worst during pure rotation. Thm 1 and Cor. 1 carry over
        with this wrench; Thm 2 is replaced (gap analysis section 5.7)."""
        Fl = -MU_B_HAT * self.N * np.tanh((w * self.p[:, 0]) / EPS_S)
        Fx = -C_RR_HAT * self.N * np.tanh(v / EPS_S)
        return float(np.sum(Fx)), float(np.sum(self.p[:, 0] * Fl - self.p[:, 1] * Fx))


class Observer:
    """Open-loop copy of eq. (3) driven by the measured (v, w). Lemma 2: it
    converges exponentially because the caster kinematics contract whenever
    |u_i| >= u_min - this is the whole 'sensorless' claim."""

    def __init__(self, model):
        self.M = model
        self.on = OBS_ENABLE and FRONT_WHEEL_TYPE == "caster"
        self.sig = np.zeros(2); self.frozen = 0; self._init = False

    def reset(self, v=0.0, w=0.0, measured=None):
        if OBS_INIT == "measured" and measured is not None:
            self.sig = np.asarray(measured, float).copy()
        elif OBS_INIT == "aligned":
            u = self.M.pivot_vel(v, w); n = np.linalg.norm(u, axis=1)
            self.sig = np.where(n > 1e-6, np.arctan2(u[:, 1], u[:, 0]), 0.0)
        else:
            self.sig = np.zeros(2)
        self._init = True

    def step(self, v, w, dt):
        if not self.on:
            return self.sig
        if not self._init:
            self.reset(v, w)
        if float(np.min(np.linalg.norm(self.M.pivot_vel(v, w), axis=1))) < OBS_U_MIN:
            self.frozen += 1               # not observable at rest: hold
            return self.sig
        sdot, *_ = self.M.rates_wrench(v, w, self.sig)
        self.sig = wrap(self.sig + dt * sdot)
        return self.sig

    def wrench(self, v, w):
        if FRONT_WHEEL_TYPE == "fixed":
            return self.M.scrub_wrench(v, w)
        if not self.on:
            return 0.0, 0.0
        _, Fx, _, Mc = self.M.rates_wrench(v, w, self.sig)
        return Fx, Mc


# =============================================================================
#  STATE ESTIMATION - EKF over [x, y, theta, gyro_bias]
#  Propagated by the unicycle model on encoder v and gyro/encoder omega;
#  corrected by UWB position and, with a second tag, direct heading.
# =============================================================================
@dataclass
class Pose:
    x: float = 0.0; y: float = 0.0; theta: float = 0.0
    v: float = 0.0; w: float = 0.0; b_gyro: float = 0.0
    sig_xy: float = 0.0; sig_th: float = 0.0
    n_uwb: int = 0; n_rej: int = 0; valid: bool = False


class Ekf:
    def __init__(self):
        self.x = np.zeros(4)
        self.P = np.diag([1.0, 1.0, (math.pi / 2) ** 2, 0.05 ** 2])
        self.Q = np.diag([Q_XY, Q_XY, Q_THETA, Q_BIAS])
        self.Ruwb = np.diag([R_UWB_XY, R_UWB_XY])
        self.v = self.w = 0.0
        self.n_uwb = self.n_rej = 0
        self.init = False

    def initialise(self, xy, th=0.0, sig_th=math.pi / 4):
        self.x = np.array([xy[0], xy[1], th, 0.0])
        self.P = np.diag([0.25, 0.25, sig_th ** 2, 0.05 ** 2])
        self.init = True

    def body_vel(self, wheel_w, gz):
        wR, wL = float(wheel_w[0]), float(wheel_w[1])
        v = R_WHEEL * (wR + wL) / 2.0
        w_enc = R_WHEEL * (wR - wL) / (2.0 * B_HALF)
        src = OMEGA_SOURCE
        if src == "auto":
            src = "gyro" if IMU_ENABLE else "encoder"
        w = (gz - self.x[3]) if (src == "gyro" and gz is not None) else w_enc
        return v, w, w_enc, (src == "gyro" and gz is not None)

    def step(self, dt, wheel_w, gz, fix, hdg, hdg_var=None):
        v, w, _, use_gyro = self.body_vel(wheel_w, gz)
        if EST_TYPE == "uwb_only":
            if fix is not None:
                self.x[0], self.x[1] = fix.xy; self.init = True
        else:
            if not self.init and fix is not None:
                self.initialise(fix.xy, self.x[2])
            # --- predict ---
            x, y, th, bg = self.x
            wu = (gz - bg) if use_gyro else w
            c, s = math.cos(th), math.sin(th)
            self.x = np.array([x + v * c * dt, y + v * s * dt, wrap(th + wu * dt), bg])
            F = np.eye(4); F[0, 2] = -v * s * dt; F[1, 2] = v * c * dt
            if use_gyro:
                F[2, 3] = -dt
            self.P = F @ self.P @ F.T + self.Q * dt
            self.v, self.w = v, wu
            # --- correct ---
            if EST_TYPE == "ekf" and self.init:
                if fix is not None:
                    self._pos(fix)
                if hdg is not None:
                    self._hdg(hdg, hdg_var)
        p = Pose(float(self.x[0]), float(self.x[1]), float(self.x[2]), v, w,
                 float(self.x[3]),
                 math.sqrt(max(self.P[0, 0] + self.P[1, 1], 0)),
                 math.sqrt(max(self.P[2, 2], 0)), self.n_uwb, self.n_rej, self.init)
        return p

    def _pos(self, fix):
        # Back-propagate to the fix instant: a 50 ms radio latency would
        # otherwise drag the estimate backwards along the path.
        pred = self.x[:2].copy()
        if UWB_LATENCY > 0:
            th = self.x[2] - self.w * UWB_LATENCY
            pred = pred - self.v * UWB_LATENCY * np.array([math.cos(th), math.sin(th)])
        H = np.zeros((2, 4)); H[0, 0] = H[1, 1] = 1.0
        # A low quality factor means worse anchor ranges: inflate R rather
        # than discarding. The old form divided by 4, so it only exceeded 1.0
        # below qf = 50 - which QF_MIN already rejects, making it dead code.
        # (100/qf)^2 is live across the whole accepted range: x1 at qf 100,
        # x2.0 at 70, x4 at 50.
        R = self.Ruwb * float(np.clip((100.0 / max(fix.qf, 1)) ** 2, 1.0, 16.0))
        y = np.asarray(fix.xy, float) - pred
        S = H @ self.P @ H.T + R
        try:
            Si = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return
        if float(y @ Si @ y) > OUTLIER_GATE:
            self.n_rej += 1; return
        K = self.P @ H.T @ Si
        self.x = self.x + K @ y; self.x[2] = wrap(self.x[2])
        I = np.eye(4) - K @ H
        self.P = I @ self.P @ I.T + K @ R @ K.T          # Joseph form
        self.n_uwb += 1

    def _hdg(self, z, var=None):
        H = np.zeros((1, 4)); H[0, 2] = 1.0
        Rh = np.array([[R_HEADING if var is None else var]])
        y = np.array([wrap(z - self.x[2])])
        K = self.P @ H.T @ np.linalg.inv(H @ self.P @ H.T + Rh)
        self.x = self.x + (K @ y).ravel(); self.x[2] = wrap(self.x[2])
        I = np.eye(4) - K @ H
        self.P = I @ self.P @ I.T + K @ Rh @ K.T


# =============================================================================
#  CONTROLLER  (paper Section III, term for term)
#     eq. (9)  v_c = v_r cos e_th + k_x e_x
#              w_c = w_r + k_y v_r e_y + k_th sin e_th
#     eq. (11) F_in = m(vc_dot - k_v vt) - m a w^2 - F_hat
#              M_in = Ibar(wc_dot - k_w wt) + m a w v - M_hat
#              tau  = sat( r/2 (F_in +/- M_in/b) )
#  MODE="baseline" forces F_hat = M_hat = 0 -> the caster-agnostic
#  Fierro-Lewis design the paper compares against. Everything else identical,
#  so an A/B trial isolates exactly the caster compensation.
# =============================================================================
@dataclass
class CtlLog:
    ex: float = 0; ey: float = 0; eth: float = 0; ep: float = 0
    vc: float = 0; wc: float = 0; vcd: float = 0; wcd: float = 0
    vt: float = 0; wt: float = 0; Fh: float = 0; Mh: float = 0
    tau: np.ndarray = field(default_factory=lambda: np.zeros(2))
    raw: np.ndarray = field(default_factory=lambda: np.zeros(2))
    sig: np.ndarray = field(default_factory=lambda: np.zeros(2))
    sat: bool = False; ramp: float = 0.0


class Controller:
    def __init__(self, mp=None):
        self.M = Caster(mp)
        self.obs = Observer(self.M)
        self.d = derive(mp)
        self.dt = 1.0 / CTRL_HZ
        self.comp = (MODE == "proposed")
        if not self.comp:
            self.obs.on = False

        self.reset()

    def reset(self, v=0.0, w=0.0):
        self._vc = self._wc = None
        self._vcd = self._wcd = 0.0
        self._t0 = None
        self.n_sat = self.n_tick = 0
        self.abort = ""
        self.obs.reset(v, w)

    def step(self, t, pose, ref):
        if self._t0 is None:
            self._t0 = t
        x, y, th, v, w = pose.x, pose.y, pose.theta, pose.v, pose.w
        xr, yr, thr, vr, wr = (float(q) for q in ref[:5])

        # kinematic layer, eq. (9)
        c, s = math.cos(th), math.sin(th)
        ex = c * (xr - x) + s * (yr - y)
        ey = -s * (xr - x) + c * (yr - y)
        eth = wrap(thr - th)
        vc = vr * math.cos(eth) + K_X * ex
        wc = wr + K_Y * vr * ey + K_TH * math.sin(eth)

        # causal filtered differentiation (Remark 1 absorbs the error into rho)
        if self._vc is None:
            self._vc, self._wc = vc, wc
        al = self.dt / (TAU_FILT_S + self.dt)
        self._vcd += al * ((vc - self._vc) / self.dt - self._vcd)
        self._wcd += al * ((wc - self._wc) / self.dt - self._wcd)
        self._vc, self._wc = vc, wc

        # caster observer + wrench compensation, eq. (10)
        self.obs.step(v, w, self.dt)
        Fh, Mh = self.obs.wrench(v, w) if self.comp else (0.0, 0.0)

        # torque-level backstepping, eq. (11)
        vt, wt = v - vc, w - wc
        Fin = self.d.m * (self._vcd - K_V * vt) - self.d.m * self.d.a * w * w - Fh
        Min = self.d.Ibar * (self._wcd - K_W * wt) + self.d.m * self.d.a * w * v - Mh
        raw = np.array([0.5 * R_WHEEL * (Fin + Min / B_HALF),
                        0.5 * R_WHEEL * (Fin - Min / B_HALF)])

        ramp = float(np.clip((t - self._t0) / RAMP_IN_S, 0, 1)) if RAMP_IN_S > 0 else 1.0
        # No sign here either: MOTOR_SIGN is pushed to the firmware.
        cmd = np.clip(raw * ramp, -TAU_MAX, TAU_MAX)
        sat = bool(np.any(np.abs(raw * ramp) > TAU_MAX))
        self.n_tick += 1; self.n_sat += int(sat)
        if abs(eth) > E_THETA_MAX:
            self.abort = (f"|e_theta|={abs(eth):.2f} rad exceeds {E_THETA_MAX:.2f}; "
                          "the Kanayama guarantee assumes |e_theta| <= pi/2")
        return cmd, CtlLog(ex, ey, eth, math.hypot(xr - x, yr - y), vc, wc,
                           self._vcd, self._wcd, vt, wt, Fh, Mh, cmd, raw,
                           self.obs.sig.copy(), sat, ramp)

    @property
    def sat_frac(self):
        return self.n_sat / max(self.n_tick, 1)


# =============================================================================
#  REFERENCE TRAJECTORIES  (mirror code/references_traj.py + pulse_shuttle.py)
#  All C^2; v_r zero crossings are transversal, as Assumption 3 requires.
# =============================================================================
class Ref:
    def __init__(self):
        self.p0 = np.asarray(TRAJ_ORIGIN, float)
        psi = math.radians(TRAJ_YAW_DEG); c, s = math.cos(psi), math.sin(psi)
        self.R = np.array([[c, -s], [s, c]]); self.psi = psi

    def local(self, t):
        raise NotImplementedError

    def __call__(self, t):
        x, y, th, v, w = self.local(t)
        p = self.R @ np.array([x, y]) + self.p0
        return np.array([p[0], p[1], th + self.psi, v, w])

    def anchor(self, x, y, theta=None):
        """Rigidly move this reference so ref(0) sits at (x, y[, theta]).

        Every reference in this file is a curve in a frame that the paper
        never fixes: Theorems 1-2 and Corollary 1 are statements about e_p,
        e_theta and tau, all of which are invariant under a rotation and a
        translation of the field frame. So re-anchoring is not an
        approximation or a convenience that costs accuracy - it is the same
        experiment, started somewhere else.

        Pass theta to rotate as well; leave it None to translate only and keep
        the configured TRAJ_YAW_DEG heading.
        """
        x0, y0, th0 = self.local(0.0)[:3]
        if theta is not None:
            self.psi = wrap(float(theta) - float(th0))
            c, s_ = math.cos(self.psi), math.sin(self.psi)
            self.R = np.array([[c, -s_], [s_, c]])
        self.p0 = np.array([x, y], float) - self.R @ np.array([x0, y0], float)
        return self

    def placement(self):
        """(origin_x, origin_y, yaw_deg) actually in force, for the log."""
        return (float(self.p0[0]), float(self.p0[1]), math.degrees(self.psi))

    def extent(self, T, dt=0.05):
        """(xmin, xmax, ymin, ymax) swept over [0, T], in the field frame."""
        tt = np.arange(0.0, float(T) + dt, dt)
        P = np.array([self(t)[:2] for t in tt])
        return (float(P[:, 0].min()), float(P[:, 0].max()),
                float(P[:, 1].min()), float(P[:, 1].max()))

    def reversals(self, T, dt=0.002):
        tt = np.arange(0.0, T, dt)
        v = np.array([self.local(x)[3] for x in tt])
        return tt[np.where(np.sign(v[:-1]) * np.sign(v[1:]) < 0)[0]]

    def tau_a(self, T):
        tk = self.reversals(T)
        return float(np.mean(np.diff(tk))) if len(tk) >= 2 else float("inf")


class Lemniscate(Ref):
    """E1/E4 figure-eight, v_r > 0 throughout."""

    def __init__(self, Ax=None, Ay=None, T=None):
        super().__init__()
        self.Ax = LEMNI_AX if Ax is None else Ax
        self.Ay = LEMNI_AY if Ay is None else Ay
        self.Om = 2 * math.pi / (LEMNI_T if T is None else T)

    def local(self, t):
        Ax, Ay, O = self.Ax, self.Ay, self.Om
        xd, yd = Ax * O * math.cos(O * t), 2 * Ay * O * math.cos(2 * O * t)
        xdd, ydd = -Ax * O**2 * math.sin(O * t), -4 * Ay * O**2 * math.sin(2 * O * t)
        vr = math.hypot(xd, yd)
        return np.array([Ax * math.sin(O * t), Ay * math.sin(2 * O * t),
                         math.atan2(yd, xd), vr,
                         (xd * ydd - yd * xdd) / max(vr ** 2, 1e-9)])


class Shuttle(Ref):
    """E2 straight shuttle: reversal every T_rev, |a_r| > 0 at each crossing."""

    def __init__(self, X0=None, T_rev=None):
        super().__init__()
        self.X0 = SHUTTLE_X0 if X0 is None else X0
        self.Om = math.pi / (SHUTTLE_TREV if T_rev is None else T_rev)

    def local(self, t):
        return np.array([0.5 * self.X0 * (1 - math.cos(self.Om * t)), 0, 0,
                         0.5 * self.X0 * self.Om * math.sin(self.Om * t), 0])


class StraightStart(Ref):
    """E0 rest-to-cruise: v_r = vmax (1 - exp(-t/ts))."""

    def local(self, t):
        v = START_VMAX * (1 - math.exp(-t / START_TS))
        return np.array([START_VMAX * (t - START_TS * (1 - math.exp(-t / START_TS))),
                         0, 0, v, 0])


class PulseShuttle(Ref):
    """E3: EVERY reversal event is identical - same cruise speed, same
    fixed-shape cosine transition - and only the spacing tau_a changes. That is
    what makes E3 a test of the dwell-time hypothesis rather than a test of
    'driving faster is harder'."""

    def __init__(self, tau_a=None, T_end=120.0, dtg=2e-3):
        super().__init__()
        ta = PULSE_TAU_A if tau_a is None else float(tau_a)
        if ta <= PULSE_TSW:
            raise ValueError(f"tau_a ({ta}) must exceed PULSE_TSW ({PULSE_TSW})")
        self._ta = ta
        n = int(round(T_end / dtg)) + 2
        t = np.arange(n) * dtg
        ph = np.mod(t, 2 * ta)
        sgn = np.where(ph < ta, 1.0, -1.0)
        u = np.where(ph < ta, ph, ph - ta)
        g = np.where(u < PULSE_TSW, -np.cos(np.pi * u / PULSE_TSW), 1.0)
        v = PULSE_VPK * sgn * g
        self.dtg, self.t, self.v = dtg, t, v
        self.x = np.concatenate([[0.0], np.cumsum(0.5 * (v[1:] + v[:-1]) * dtg)])

    def local(self, t):
        # INTERPOLATE, do not sample-and-hold. v is a table on a 2 ms grid and
        # the nearest-index lookup this used to do made it a staircase: v_r sat
        # still for 2 ms and then stepped. Two things went wrong with that.
        # The controller differentiates (v_c, w_c) to build the feedforward, so
        # every trial got a 2 ms square wave injected into the very term E3
        # exists to study. And feedforward_check, differencing the same
        # staircase off-grid, reported a peak acceleration of 2.09 m/s^2 for a
        # profile whose true peak is VPK*pi/TSW = 1.05 - so the Corollary 1
        # pre-flight came back with 14.6 N m against a tau_max of 11.0 and
        # called E3 impossible. It is not; the grid was.
        g = t / self.dtg
        i = int(g)
        if i < 0:
            i = 0
        if i > len(self.t) - 2:
            i = len(self.t) - 2
        f = g - i
        f = 0.0 if f < 0.0 else (1.0 if f > 1.0 else f)
        return np.array([self.x[i] + f * (self.x[i + 1] - self.x[i]), 0, 0,
                         self.v[i] + f * (self.v[i + 1] - self.v[i]), 0])


class Pivot(Ref):
    """Calibration only: spin in place at a constant yaw rate."""

    def __init__(self, w_pk=0.6, n_turns=3.0):
        super().__init__(); self.w = w_pk
        self.T_total = 2 * math.pi * n_turns / w_pk

    def local(self, t):
        return np.array([0, 0, self.w * t, 0, self.w])


# The five experiments live in exp_E0.py .. exp_E4.py. Each of those modules
# owns exactly three things - which reference it drives, how its --batch sweep
# is stepped through by the operator, and how its trials become a figure - and
# imports everything else from here. Nothing about the robot, the estimator or
# the controller is duplicated in them, and no constant is: they read config
# through this module (A.PAYLOAD_KG), so --set still reaches them.
EXPERIMENTS = ("E0", "E1", "E2", "E3", "E4")

# The order the report is written in, which is the order Section V reads in.
# It is NOT sorted: E1 establishes the tracking claim, E2 dissects one flip,
# and only then does E0 sweep the initial misalignment.
REPORT_ORDER = ("E1", "E2", "E0", "E3", "E4")

_EXP_MODS = {}


def exp_module(exp):
    """Import exp_E<n>.py on demand.

    Deferred rather than done at module scope because the dependency runs the
    other way: every experiment module imports this one. By the time anything
    calls this, acc_robot is fully initialised, so the cycle never closes.
    """
    exp = exp.upper()
    if exp not in EXPERIMENTS:
        raise ValueError(f"unknown experiment {exp!r}; expected one of "
                         + ", ".join(EXPERIMENTS))
    if exp not in _EXP_MODS:
        import importlib
        _EXP_MODS[exp] = importlib.import_module(f"exp_{exp}")
    return _EXP_MODS[exp]


def build_ref(exp, **kw):
    """The reference for one experiment. PIVOT is a calibration path, not an
    experiment, so it is the one case answered here rather than by a module."""
    if exp == "PIVOT":
        return Pivot(**kw)
    return exp_module(exp).ref(**kw)


def feedforward_check(ref, T, mp=None, dt=0.005, converge=True):
    """Corollary 1, eq. (15), evaluated BEFORE driving: propagate the observer
    along the reference, evaluate the torque law with e = 0, and compare
    sup|tau_ff| + residual margin against tau_max.

    THE STEP SIZE IS PART OF THE ANSWER, so it is checked rather than assumed.
    sup|.| is a peak; a grid that steps over the sharpest part of a reference
    under-reports it, and a grid that differences a piecewise-constant one
    OVER-reports it. Both happened here. E3 used to be a zero-order-hold table
    on a 2 ms grid (see PulseShuttle.local, now interpolated), and differencing
    that staircase returned 14.6 N m for a profile whose true peak demand is
    8.0 - enough to condemn a perfectly feasible experiment. Every answer is
    therefore recomputed at half the step: if the peak grows by more than 2%,
    the finer one is returned and dt_sensitive is set, which says the
    reference is not smooth on the scale being integrated. All five references
    are flat to 0.1% from 20 ms down to 1 ms as of 2026-09-08."""
    r = _ff_once(ref, T, mp, dt)
    if not converge:
        r["dt_sensitive"] = None
        return r
    fine = _ff_once(ref, T, mp, 0.5 * dt)
    if fine["sup"] > 1.02 * r["sup"]:
        fine["dt_sensitive"] = True
        fine["sup_coarse"] = r["sup"]
        fine["dt"] = 0.5 * dt
        return fine
    r["dt_sensitive"] = False
    return r


def _ff_once(ref, T, mp, dt):
    d = derive(mp)
    M = Caster(mp); obs = Observer(M)
    obs.reset(ref(0.0)[3], ref(0.0)[4])
    n = int(T / dt); tau = np.zeros((n, 2)); vp = wp = None
    for k in range(n):
        _, _, _, vr, wr = ref(k * dt)
        if vp is None:
            vp, wp = vr, wr
        ard, wrd = (vr - vp) / dt, (wr - wp) / dt
        vp, wp = vr, wr
        obs.step(vr, wr, dt)
        Fh, Mh = obs.wrench(vr, wr)
        Fin = d.m * ard - d.m * d.a * wr * wr - Fh
        Min = d.Ibar * wrd + d.m * d.a * wr * vr - Mh
        tau[k] = [0.5 * R_WHEEL * (Fin + Min / B_HALF),
                  0.5 * R_WHEEL * (Fin - Min / B_HALF)]
    sup = float(np.max(np.abs(tau)))
    return dict(sup=sup, margin=d.tau_margin, budget=sup + d.tau_margin,
                tau_max=TAU_MAX, ok=bool(sup + d.tau_margin <= TAU_MAX),
                dt=dt)


# =============================================================================
#  LOGGING - one row per control tick, pre-allocated so the loop never allocates
# =============================================================================
COLS = ["t", "x", "y", "th", "v", "w", "xr", "yr", "thr", "vr", "wr",
        "ex", "ey", "eth", "ep", "vc", "wc", "vt", "wt", "F_hat", "M_hat",
        "sh1", "sh2", "tauR", "tauL", "tauR_raw", "tauL_raw", "sat",
        "wR", "wL", "encR", "encL", "iR", "iL", "tauR_meas", "tauL_meas",
        "dutyR", "dutyL", "v_bus", "gyro_z", "b_gyro",
        "imu_yaw", "imu_mag",
        "uwb_x", "uwb_y", "uwb_qf", "uwb_fresh", "uwb_anch", "sig_xy", "sig_th",
        "v_uwb",
        "gt_x", "gt_y", "gt_th", "gt_fresh", "pot1", "pot2",
        "faults", "flags", "isr", "late_us", "ramp"]
IDX = {c: i for i, c in enumerate(COLS)}


class Log:
    def __init__(self, exp, tag="", duration=None):
        cap = int(CTRL_HZ * ((duration or DURATION_S) + 30)) + 64
        self.buf = np.full((cap, len(COLS)), np.nan)
        self.n = 0; self.cap = cap; self.events = []
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.name = f"{exp}_{stamp}" + (f"_{tag}" if tag else "")
        self.dir = os.path.abspath(os.path.join(OUTPUT_DIR, self.name))
        os.makedirs(self.dir, exist_ok=True)

    def row(self, **kw):
        if self.n >= self.cap:
            return
        r = self.buf[self.n]
        for k, v in kw.items():
            i = IDX.get(k)
            if i is None:
                raise KeyError(f"no log column {k!r}")
            r[i] = v
        self.n += 1

    def event(self, kind, t, **d):
        self.events.append(dict(kind=kind, t=round(float(t), 4), **d))
        print(f"  [event {t:7.3f}s] {kind}: " +
              " ".join(f"{k}={v}" for k, v in d.items()))

    def close(self, meta=None):
        np.savez_compressed(os.path.join(self.dir, "trial.npz"),
                            data=self.buf[:self.n],
                            columns=np.array(COLS, dtype=object))
        cfg = {k: v for k, v in globals().items()
               if k.isupper() and isinstance(v, (int, float, str, bool, tuple, list))}
        m = dict(name=self.name, rows=int(self.n), events=self.events,
                 payload_kg=float(PAYLOAD_KG), mode=str(MODE),
                 front_wheel_type=str(FRONT_WHEEL_TYPE),
                 started=datetime.now().isoformat(timespec="seconds"), config=cfg)
        if meta:
            m.update(meta)
        with open(os.path.join(self.dir, "meta.json"), "w") as f:
            json.dump(m, f, indent=1, default=str)
        print(f"  [log] {self.n} rows -> {self.dir}")
        return self.dir


def load_trial(d):
    z = np.load(os.path.join(d, "trial.npz"), allow_pickle=True)
    cols = [str(c) for c in z["columns"]]
    out = {c: z["data"][:, i] for i, c in enumerate(cols)}
    mp = os.path.join(d, "meta.json")
    if os.path.exists(mp):
        with open(mp) as f:
            out["_meta"] = json.load(f)
    return out


# =============================================================================
#  SAFETY - the Pi layer. The firmware has its own independent interlocks
#  (IWDG, command watchdog, current/voltage/overspeed/encoder plausibility)
#  that keep working when this program is killed.
#
#  The physical emergency stop is EXTERNAL to both: a separate whole-system
#  E-stop. Neither layer here replaces it. If that E-stop opens a contactor in
#  the motor supply, take the firmware's V_bus divider from downstream of the
#  contactor - the firmware then latches FAULT_UNDERVOLT when you hit it and
#  refuses to arm until CMD_ESTOP(0), so the motors cannot resume at the last
#  commanded duty when the contactor closes again. See WIRING section 5 in
#  acc_firmware.c.
#
#  Mcu.estop() is a SOFTWARE stop over the link, not the emergency stop. It is
#  also the only way to clear latched faults, which is why every arm sequence
#  is estop(False) then arm(True).
# =============================================================================
def inside_fence(x, y):
    if not GEOFENCE_ON:
        return True
    a, b, c, d = GEOFENCE
    return a <= x <= b and c <= y <= d


def fence_check(ref, T, margin=0.0):
    """Problems with where the whole reference LIES, before anything is armed.

    The old preflight tested one point - the robot's starting position - which
    said nothing about where the next 40 s of reference was going to lead it.
    With AUTO_ORIGIN that gap stops being theoretical: "drive 4.9 m straight
    ahead from wherever you are parked" is a different path every trial, and
    exactly one of those paths ends at a wall.

    `margin` shrinks the fence, so the reference has to stay that far inside
    it. The tracking error itself lives on top of this, which is what B_e
    bounds, so the caller passes B_e plus a little.
    """
    if not GEOFENCE_ON:
        return []
    a, b, c, d = GEOFENCE
    a, b, c, d = a + margin, b - margin, c + margin, d - margin
    if a >= b or c >= d:
        return [f"GEOFENCE is smaller than the {margin:.2f} m margin asked of it"]
    xlo, xhi, ylo, yhi = ref.extent(T)
    out = []
    if xlo < a or xhi > b or ylo < c or yhi > d:
        ox, oy, oyaw = ref.placement()
        out.append(
            f"the reference leaves the geofence: it sweeps "
            f"x [{xlo:+.2f}, {xhi:+.2f}] y [{ylo:+.2f}, {yhi:+.2f}] against "
            f"[{a:+.2f}, {b:+.2f}] x [{c:+.2f}, {d:+.2f}] "
            f"(margin {margin:.2f} m). It is anchored at "
            f"({ox:+.2f}, {oy:+.2f}) heading {oyaw:+.1f} deg - move the robot "
            f"or turn it around.")
    return out


def preflight(mcu_st, uwb_h, pose, ref0, dry):
    p = []
    if not mcu_st.valid:
        p.append("no telemetry from the STM32")
    else:
        if mcu_st.faults:
            p.append(f"MCU faults: {fault_str(mcu_st.faults)}")
        if mcu_st.v_bus < 0.8 * V_BUS:
            p.append(f"bus voltage {mcu_st.v_bus:.1f} V below "
                     f"{0.8 * V_BUS:.1f} V - charge the battery")
        if mcu_st.age > 0.2:
            p.append(f"telemetry {mcu_st.age * 1e3:.0f} ms stale")
        if mcu_st.tlm_drop:
            p.append("WARN: the MCU is dropping telemetry frames to keep the "
                     f"stream fresh ({mcu_st.tlm_drop} so far). The link is "
                     f"slower than MCU_TELEM_HZ={MCU_TELEM_HZ}; see linkcheck.")
    if UWB_ENABLE:
        if not uwb_h.get("on"):
            p.append("UWB configured but not running")
        elif uwb_h.get("age", 9e9) > UWB_STALE_ABORT:
            p.append(f"no UWB fix for {uwb_h.get('age')} s")
    if not pose.valid:
        p.append("pose estimator has not initialised")
    else:
        d0 = math.hypot(pose.x - ref0[0], pose.y - ref0[1])
        if d0 > START_TOL_M:
            p.append(f"robot is {d0:.2f} m from the reference start "
                     f"(tolerance {START_TOL_M}) - reposition it")
        if not inside_fence(pose.x, pose.y):
            p.append("robot is outside the geofence")
    return p


# =============================================================================
#  PLANT MODEL - used only by `selftest`, never on hardware.
#  Same equations as code/model.py, including the L/R friction asymmetry the
#  controller does NOT know about (that mismatch is the rho of Assumption 2).
# =============================================================================
class Plant:
    """State q = [x, y, th, v, w, sigma1, sigma2]."""
    XI, W1, W2 = 0.04, 2 * np.pi * 0.9, 2 * np.pi * 2.3
    PHI, PSI = np.array([0.3, 2.1]), np.array([1.7, 4.0])

    def __init__(self, mp=0.0, mu=(0.60, 0.50), crr=0.015):
        d = derive(mp)
        self.m, self.a, self.Ibar, self.N, self.p = d.m, d.a, d.Ibar, d.N, d.p_piv
        self.mu = np.asarray(mu, float); self.crr = crr

    def _rough(self, t):
        return self.XI * (np.sin(self.W1 * t + self.PHI)
                          + 0.6 * np.sin(self.W2 * t + self.PSI))

    def wrench(self, v, w, sig, xi):
        u = np.stack([v - w * self.p[:, 1], w * self.p[:, 0]], axis=1)
        cs, sn = np.cos(sig), np.sin(sig)
        sdot = (-u[:, 0] * sn + u[:, 1] * cs) / D_TRAIL - w + xi
        Mb = -self.mu * self.N * CP_PATCH * np.tanh((w + sdot) / EPS_PSI)
        Fl = Mb / D_TRAIL
        Frr = -self.crr * self.N * np.tanh((u[:, 0] * cs + u[:, 1] * sn) / EPS_S)
        Fx = Fl * (-sn) + Frr * cs
        Fy = Fl * cs + Frr * sn
        return sdot, float(np.sum(Fx)), float(np.sum(
            self.p[:, 0] * Fy - self.p[:, 1] * Fx))

    def f(self, q, tau, t):
        x, y, th, v, w, s1, s2 = q
        sdot, Fcx, Mc = self.wrench(v, w, np.array([s1, s2]), self._rough(t))
        Fin = (tau[0] + tau[1]) / R_WHEEL
        Min = B_HALF * (tau[0] - tau[1]) / R_WHEEL
        return np.array([v * math.cos(th), v * math.sin(th), w,
                         (Fin + Fcx) / self.m + self.a * w * w,
                         (Min + Mc - self.m * self.a * w * v) / self.Ibar,
                         sdot[0], sdot[1]])

    def rk4(self, q, tau, dt, t):
        k1 = self.f(q, tau, t)
        k2 = self.f(q + 0.5 * dt * k1, tau, t + 0.5 * dt)
        k3 = self.f(q + 0.5 * dt * k2, tau, t + 0.5 * dt)
        k4 = self.f(q + dt * k3, tau, t + dt)
        q = q + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)
        q[2], q[5], q[6] = wrap(q[2]), wrap(q[5]), wrap(q[6])
        return q


# =============================================================================
#  REAL-TIME EXPERIMENT RUNNER
# =============================================================================
def set_realtime():
    try:
        if CPU_AFFINITY:
            os.sched_setaffinity(0, set(int(c) for c in CPU_AFFINITY))
    except (AttributeError, OSError) as e:
        print(f"  [rt] affinity not set: {e}")
    if SCHED_FIFO:
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(RT_PRIORITY))
            print(f"  [rt] SCHED_FIFO priority {RT_PRIORITY}")
        except (AttributeError, PermissionError, OSError) as e:
            print(f"  [rt] SCHED_FIFO unavailable ({e}). Grant it once:\n"
                  "       sudo setcap cap_sys_nice,cap_ipc_lock+ep "
                  "$(readlink -f $(which python3))")
    if LOCK_MEMORY:
        try:
            import ctypes
            ctypes.CDLL("libc.so.6", use_errno=True).mlockall(3)
        except Exception:
            pass


class Robot:
    """Owns the hardware. One instance per session, many trials."""

    def __init__(self, dry=False):
        self.dry = dry
        set_realtime()
        self.mcu = Mcu()
        print(f"  [mcu] {self.mcu.port}")
        print(f"  [mcu] hello: {self.mcu.handshake()}")
        self.mcu.push_params()
        self.mcu.ensure_link()
        self.uwb = Uwb(); print(f"  [uwb] {self.uwb.health()}")
        self.imu = Imu(); print(f"  [imu] {self.imu.health()}")
        self.imu.restore_session_offset()
        self.gt = GroundTruth(); print(f"  [gt ] {self.gt.health()}")
        if not self.gt.on:
            print("  [gt ] no independent reference: e_p and e_theta come from "
                  "the same EKF that closes the loop, so E0/E2 kicks will be "
                  "overstated by 30-50%. See section F of the header.")
        self.ekf = Ekf()

    def heading_meas(self):
        """(measurement, variance) from the best available absolute-heading
        source, or (None, None). The IMU yaw wins when it is usable: it is
        roughly ten times tighter than a 0.6 m dual-tag UWB baseline."""
        y = self.imu.yaw()
        if y is not None:
            return y, R_IMU_YAW
        h = self.uwb.heading()
        return (h, R_HEADING) if h is not None else (None, None)

    def settle(self, seconds=2.0):
        dt = 1.0 / CTRL_HZ
        end = MONO() + seconds
        while MONO() < end and not _ABORT["flag"]:
            self.mcu.service()
            hd, hv = self.heading_meas()
            self.ekf.step(dt, self.mcu.latest().w, self.imu.omega_z(),
                          self.uwb.position(self.ekf.x[2]), hd, hv)
            time.sleep(dt)
        p = self.ekf.step(dt, self.mcu.latest().w, self.imu.omega_z(), None, None)
        print(f"  [settle] pose=({p.x:+.3f},{p.y:+.3f}) m  "
              f"theta={math.degrees(p.theta):+.1f} deg  "
              f"sigma_xy={p.sig_xy:.3f} m  fixes={p.n_uwb}")
        return p

    def _anchor(self, ref, pose, exp):
        """Move the reference onto the robot. Returns the mode actually used.

        See the AUTO_ORIGIN block in the configuration for why this is sound
        and what "pose" needs before it is allowed to rotate.
        """
        if AUTO_ORIGIN == "off":
            return "off"
        if not pose.valid:
            # Nothing to anchor to. Say so rather than anchoring to (0,0),
            # which is what an uninitialised EKF reports and is indis-
            # tinguishable from a robot genuinely parked at the origin.
            print("  [origin] pose not initialised: reference left at "
                  f"{TRAJ_ORIGIN}, {TRAJ_YAW_DEG:+.1f} deg")
            return "off"

        mode = AUTO_ORIGIN
        if mode == "pose" and not self.imu.field_referenced():
            mode = "position"
            print("  [origin] the yaw is not tied to the field frame yet "
                  f"(IMU_ALIGN={IMU_ALIGN!r}), so this trial translates only. "
                  f"AIM THE ROBOT ALONG {TRAJ_YAW_DEG:+.1f} deg for this one - "
                  "it is what pins the frame for every trial after it.")
        elif mode == "pose" and pose.sig_th > math.radians(10):
            mode = "position"
            print(f"  [origin] heading uncertainty {math.degrees(pose.sig_th):.1f}"
                  " deg is too large to rotate the reference onto; translating "
                  "only. Let it settle longer or check the IMU.")

        if pose.sig_xy > AUTO_ORIGIN_SIG_WARN:
            print(f"  [origin] WARNING anchoring to a pose with sigma_xy = "
                  f"{pose.sig_xy:.3f} m. The whole reference inherits that "
                  "offset; the tracking error does not (it is measured against "
                  "the same estimate), but the geofence check does.")

        ref.anchor(pose.x, pose.y, pose.theta if mode == "pose" else None)
        ox, oy, oyaw = ref.placement()
        print(f"  [origin] {exp} anchored {mode} at ({ox:+.3f}, {oy:+.3f}) m, "
              f"heading {oyaw:+.1f} deg"
              + ("" if mode == "pose" else
                 f"  (heading held at TRAJ_YAW_DEG = {TRAJ_YAW_DEG:+.1f})"))
        return mode

    def trial(self, exp, tag="", ref=None, duration=None):
        dt = 1.0 / CTRL_HZ
        T = float(duration if duration is not None else DURATION_S)
        ref = ref or build_ref(exp)
        ctl = Controller(PAYLOAD_KG)
        d = derive(PAYLOAD_KG)
        lg = Log(exp, tag, T)

        ff = feedforward_check(ref, T, PAYLOAD_KG)
        print(f"  [Cor.1] sup|tau_ff|={ff['sup']:.2f} + margin {ff['margin']:.2f} "
              f"= {ff['budget']:.2f} vs tau_max {ff['tau_max']:.1f} N m -> "
              f"{'SATISFIED' if ff['ok'] else 'VIOLATED'}")
        if ff.get("dt_sensitive"):
            print(f"  [Cor.1] this reference has a peak the integration grid "
                  f"nearly missed: {ff['sup_coarse']:.2f} N m at dt="
                  f"{2*ff['dt']*1e3:.0f} ms became {ff['sup']:.2f} at "
                  f"{ff['dt']*1e3:.0f} ms. The finer number is the one "
                  "reported. Smooth the reference or expect the torque clamp "
                  "to bite at that instant.")
        if not ff["ok"] and exp != "E4":
            print("  [Cor.1] this reference is NOT certified. E4 does this on "
                  "purpose; otherwise slow the reference down (raise LEMNI_T "
                  "for E1/E4, lower PULSE_VPK or raise PULSE_TSW for E3).")

        # Clear the previous trial's software stop FIRST. Every trial ends
        # with mcu.estop(True), which latches FAULT_SW_STOP; preflight reads
        # the fault word, so checking before clearing made a --batch run refuse
        # every trial after the first. Clearing first is also the stronger
        # test: any condition that is still physically present re-latches
        # within a tick or two and preflight then sees a REAL fault rather than
        # a stale one.
        if not self.dry:
            self.mcu.estop(False)
            time.sleep(0.05)
        pose = self.settle(2.0)
        anchor_mode = self._anchor(ref, pose, exp)
        st = self.mcu.latest()
        probs = preflight(st, self.uwb.health(), pose, ref(0.0), self.dry)
        if AUTO_ORIGIN_FENCE:
            # Margin: the reference is where the robot is ASKED to be, and it
            # sits inside B_e of where it actually will be. Half a metre of
            # slack on top covers the transient at a reversal, which is the
            # one place the error legitimately exceeds the steady-state bound.
            probs += fence_check(ref, T, margin=d.ep_ss + 0.5)
        for p in probs:
            print(f"  [PREFLIGHT] {p}")
        if probs and not self.dry:
            print("  [PREFLIGHT] refusing to arm. Fix the above and retry.")
            return None

        # Tie the IMU yaw to the field frame now: the preflight has just
        # confirmed the robot is at the reference start, so its heading is the
        # best-known absolute heading available.
        #
        # Under "session" this fires for real once and is a no-op afterwards,
        # which is the point - see Imu.align. Note the ORDER: the reference has
        # already been anchored above, so on the first trial (where anchoring
        # could only translate) ref(0)[2] is still TRAJ_YAW_DEG, a fact about
        # the field, and that is what gets pinned. On later trials the align
        # call returns without touching the offset, so the rotation the
        # anchoring just did cannot feed back into the yaw.
        if IMU_ALIGN in ("ref", "session", "track"):
            self.imu.align(float(ref(0.0)[2]))
        elif IMU_ALIGN == "ekf":
            self.imu.align(pose.theta)
            if pose.sig_th > math.radians(10):
                print(f"  [imu] WARNING aligning to an EKF heading with "
                      f"{math.degrees(pose.sig_th):.1f} deg of uncertainty")

        if not self.dry:
            for k in range(int(ARM_COUNTDOWN), 0, -1):
                print(f"  ARMING IN {k} ...  (Ctrl-C aborts)"); time.sleep(1.0)
                if _ABORT["flag"]:
                    return None
            self.mcu.arm(True)
            # Keepalives go out DURING the wait, not after it. The MCU
            # watchdog runs from the arming command, so any quiet gap here -
            # including one spent waiting to confirm the arm - trips it. The
            # original 50 ms wait plus the loop's first tick was ~62 ms
            # against a 50 ms watchdog, and FAULT_WATCHDOG latched on every
            # trial.
            armed = False
            t_wait = MONO()
            while MONO() - t_wait < 0.30:
                self.mcu.torque(np.zeros(2))
                time.sleep(1.0 / CTRL_HZ)
                if self.mcu.latest().flags & FLAG_ARMED:
                    armed = True
                    break
            self.mcu.drain_text()
            if not armed:
                # The board can refuse: a latched fault, a low bus, a wheel
                # still turning. Unnoticed, the trial used to run its full
                # duration with the bridges disabled, log zeros throughout and
                # report stop="completed".
                st = self.mcu.latest()
                self.mcu.estop(True); self.mcu.arm(False)
                raise RuntimeError(
                    "the MCU did not arm: faults="
                    f"{fault_str(st.faults)} mode={st.mode} "
                    f"v_bus={st.v_bus:.1f} V. See the [mcu] lines above.")
        ctl.reset(pose.v, pose.w)
        lg.event("armed", 0.0, mode=MODE, payload=PAYLOAD_KG, dry=self.dry)

        t0 = deadline = MONO()
        vx = UwbSpeed()
        n_speed_warn = 0
        n_late = 0; max_late = 0.0; prev_vr = None; k = 0
        flags_seen = 0                     # union of every flag word we saw
        stop = "completed"
        every = max(int(CTRL_HZ / max(CONSOLE_HZ, 0.1)), 1)
        kG = MOTOR_KT * GEAR_RATIO * GEAR_ETA

        while True:
            deadline += dt
            now = MONO(); late = now - deadline
            if late > 0:
                n_late += 1; max_late = max(max_late, late)
                if late * 1e6 > WARN_LATE_US:
                    lg.event("overrun", now - t0, late_us=round(late * 1e6))
            else:
                time.sleep(deadline - now)
            t = MONO() - t0
            if t >= T or _ABORT["flag"]:
                stop = "interrupted" if _ABORT["flag"] else "completed"; break

            self.mcu.service()
            st = self.mcu.latest()
            gz = self.imu.omega_z()
            fix = self.uwb.position(self.ekf.x[2])
            hdg, hvar = self.heading_meas()
            gx, gy, gth, gok = self.gt.latest()
            pose = self.ekf.step(dt, st.w, gz, fix, hdg, hvar)
            vx.update(t, fix)
            v_uwb = vx.value(t) if SPEED_XCHECK else None
            vx.note(pose.v, v_uwb)
            rr = ref(t)
            if prev_vr is not None and np.sign(prev_vr) * np.sign(rr[3]) < 0:
                lg.event("reversal", t, vr_before=round(float(prev_vr), 3))
            prev_vr = rr[3]
            tau, cl = ctl.step(t, pose, rr)

            bad = []
            # Finiteness first. Every check below is a ">" comparison and
            # NaN > x is False, so a NaN pose or torque would pass the entire
            # supervisor untouched and be sent to the motors.
            if not (math.isfinite(pose.x) and math.isfinite(pose.y)
                    and math.isfinite(pose.theta) and math.isfinite(pose.v)
                    and math.isfinite(pose.w)):
                bad.append(f"pose estimate is not finite: "
                           f"({pose.x}, {pose.y}, {pose.theta})")
            if not np.all(np.isfinite(tau)):
                bad.append(f"torque command is not finite: {tau}")
            if not math.isfinite(cl.ep):
                bad.append("tracking error is not finite")
            # Age of the last fix the driver produced, independent of whether
            # the EKF accepted it. Gating on pose.n_uwb meant that if every fix
            # was rejected by the quality gate the counter stayed at zero, the
            # staleness test could never fire, and the robot drove on dead
            # reckoning with nothing to stop it.
            if UWB_ENABLE:
                age = self.uwb.fix_age()
                if age > UWB_STALE_ABORT:
                    bad.append(f"no usable UWB fix for {age:.2f} s "
                               f"(accepted {pose.n_uwb}, rejected "
                               f"{self.uwb.n_rej})")
            if not inside_fence(pose.x, pose.y):
                bad.append(f"geofence breach at ({pose.x:.2f},{pose.y:.2f})")
            if abs(pose.v) > V_MAX:
                # pose.v is the ENCODERS and nothing else. Ask the radio
                # before stopping the trial on it - but believe the encoders
                # whenever the radio cannot answer, so this fails safe.
                if not SPEED_XCHECK or v_uwb is None:
                    bad.append(f"|v|={abs(pose.v):.2f} > {V_MAX}"
                               + ("" if not SPEED_XCHECK else
                                  " (no UWB speed to check it against)"))
                elif v_uwb > SPEED_CONFIRM * V_MAX:
                    bad.append(f"|v|={abs(pose.v):.2f} > {V_MAX}, confirmed by "
                               f"the UWB at {v_uwb:.2f} m/s")
                else:
                    n_speed_warn += 1
                    if n_speed_warn == 1:
                        print(f"\n  [speed] the encoders say {abs(pose.v):.2f} "
                              f"m/s (over V_MAX={V_MAX}) but the UWB says "
                              f"{v_uwb:.2f} m/s. Trusting the radio and "
                              "continuing; the ratio is reported at the end "
                              "of this trial.")
            # A PERSISTENT disagreement is a different failure from a single
            # over-speed and the branch above deliberately does not catch it:
            # it fires only while |v| > V_MAX, and it continues by design. But
            # if the running median ratio is stuck away from 1 there is no
            # speed to argue about - the encoder scale itself is wrong, so
            # every distance, every speed and the whole EKF prior are wrong
            # with it, and the trial is not measuring what it says it is.
            # The first E0 session finished 14 trials at a median of 2.17.
            # Evaluated at 4 Hz, not 100: scale() takes a median over every
            # ratio collected so far, and this is a SCHED_FIFO loop.
            if SPEED_XCHECK and k % 25 == 0:
                sc_now, n_sc_now = vx.scale()
                if (n_sc_now >= ENC_SCALE_MIN_N and math.isfinite(sc_now)
                        and not (1.0 / ENC_SCALE_ABORT <= sc_now <= ENC_SCALE_ABORT)):
                    bad.append(
                        f"encoder/UWB speed scale is {sc_now:.2f} over "
                        f"{n_sc_now} samples (allowed "
                        f"{1/ENC_SCALE_ABORT:.2f}-{ENC_SCALE_ABORT:.2f}): the "
                        "wheels and the radio disagree about how far this "
                        "robot went, so the trial's distances and speeds are "
                        "not physical either way. Ratio ABOVE 1 means the "
                        "wheels turned further than the robot moved, and on "
                        "this platform WHEEL SLIP is the first thing to "
                        "suspect, not a constant: the payload sits over the "
                        "caster pivots and leaves the drive wheels only 39% "
                        "of the weight, so a saturating controller spins "
                        "them. Check sat_frac and FLAG_ADC_CLIP in the last "
                        "trial before touching any calibration. Only if the "
                        "ratio is steady across gentle, unsaturated runs is "
                        "it GEAR_RATIO / ENC_PPR / R_WHEEL - and settle that "
                        "with `calib radius` and a TAPE MEASURE "
                        "(--set UWB_ENABLE=False), never against a radio "
                        "that is limping.")
            if abs(pose.w) > W_MAX:
                bad.append(f"|w|={abs(pose.w):.2f} > {W_MAX}")
            if cl.ep > EP_MAX:
                bad.append(f"|e_p|={cl.ep:.2f} > {EP_MAX}")
            if st.faults:
                bad.append(f"MCU fault {fault_str(st.faults)}")
            if not (st.flags & FLAG_ARMED) and not self.dry:
                bad.append("the MCU disarmed itself mid-trial")
            if st.age > 0.2:
                bad.append(f"telemetry {st.age*1e3:.0f} ms stale")
            # Link health. A trial that keeps running with a dead link is
            # driving open-loop on a pose that stopped updating, and st.age
            # alone will not catch a link that is up but refusing writes.
            if self.mcu.s is None:
                bad.append(f"the STM32 link went down ({self.mcu.stats()})")
            elif self.mcu.tx_err_run >= MCU_TX_ERR_ABORT:
                bad.append(f"{self.mcu.tx_err_run} consecutive failed writes to "
                           f"the STM32: the command stream is not getting "
                           f"through ({self.mcu.stats()})")
            if self.mcu.mcu_rebooted:
                bad.append("the STM32 restarted mid-trial: its parameters are "
                           "back at firmware defaults")
            if ctl.abort:
                bad.append(ctl.abort)
            if bad:
                stop = "; ".join(bad); lg.event("abort", t, reason=stop); break

            flags_seen |= int(st.flags)
            if not self.dry:
                self.mcu.torque(tau)

            lg.row(t=t, x=pose.x, y=pose.y, th=pose.theta, v=pose.v, w=pose.w,
                   xr=rr[0], yr=rr[1], thr=rr[2], vr=rr[3], wr=rr[4],
                   ex=cl.ex, ey=cl.ey, eth=cl.eth, ep=cl.ep, vc=cl.vc, wc=cl.wc,
                   vt=cl.vt, wt=cl.wt, F_hat=cl.Fh, M_hat=cl.Mh,
                   sh1=cl.sig[0], sh2=cl.sig[1],
                   tauR=cl.tau[0], tauL=cl.tau[1],
                   tauR_raw=cl.raw[0], tauL_raw=cl.raw[1], sat=float(cl.sat),
                   ramp=cl.ramp, wR=st.w[0], wL=st.w[1],
                   encR=st.enc[0], encL=st.enc[1], iR=st.cur[0], iL=st.cur[1],
                   tauR_meas=st.cur[0] * kG, tauL_meas=st.cur[1] * kG,
                   dutyR=st.duty[0], dutyL=st.duty[1], v_bus=st.v_bus,
                   gyro_z=(np.nan if gz is None else gz), b_gyro=pose.b_gyro,
                   imu_yaw=(np.nan if hdg is None else hdg),
                   imu_mag=float(np.linalg.norm(self.imu.mag)),
                   uwb_x=(np.nan if fix is None else fix.xy[0]),
                   uwb_y=(np.nan if fix is None else fix.xy[1]),
                   uwb_qf=(np.nan if fix is None else fix.qf),
                   uwb_fresh=float(fix is not None),
                   uwb_anch=(np.nan if fix is None else fix.n_anch),
                   sig_xy=pose.sig_xy, sig_th=pose.sig_th,
                   v_uwb=(np.nan if v_uwb is None else v_uwb),
                   gt_x=(gx if gok else np.nan), gt_y=(gy if gok else np.nan),
                   gt_th=(gth if gok else np.nan), gt_fresh=float(gok),
                   pot1=st.pot[0], pot2=st.pot[1],
                   faults=float(st.faults), flags=float(st.flags),
                   isr=float(st.isr), late_us=late * 1e6)

            if k % every == 0:
                print(f"\r  t={t:6.2f}/{T:.0f}s ep={cl.ep:5.3f}m "
                      f"eth={math.degrees(cl.eth):+6.1f}deg "
                      f"tau=({tau[0]:+6.2f},{tau[1]:+6.2f}) "
                      f"v={pose.v:+5.2f}/"
                      + ("  --  " if v_uwb is None else f"{v_uwb:5.2f}") + " "
                      f"qf={0 if fix is None else fix.qf:3d} "
                      f"sat={100*ctl.sat_frac:4.1f}% "
                      f"late={max_late*1e6:5.0f}us  ", end="", flush=True)
            k += 1

        print()
        if not self.dry:
            self.mcu.estop(True); self.mcu.arm(False)
        self.mcu.drain_text()
        st_end = self.mcu.latest()
        seen = int(flags_seen)
        if seen & FLAG_ADC_CLIP:
            print("  [!] the current sense clipped during this trial: readings "
                  "above the clip point are a floor, so tauR_meas/tauL_meas and "
                  "anything derived from them (calib bore's kappa) are biased "
                  "low. See CFG_ISENSE_DIV.")
        if seen & FLAG_OVERRUN:
            print("  [!] the MCU control ISR overran at least once")
        if seen & FLAG_CUR_LIM:
            print("  [i] the current clamp was binding: torque was limited by "
                  "I_MAX, not by the bridge running out of duty")
        if st_end.link_err:
            print(f"  [!] the MCU rejected {st_end.link_err} frames "
                  "(CRC/COBS/UART); check the cable and the baud rate")
        print(f"  [done] {stop}  late {n_late}/{k} (max {max_late*1e6:.0f} us)  "
              f"sat {100*ctl.sat_frac:.1f}%")
        # --- what the encoders claimed vs what the radio saw ---------------
        sc, n_sc = vx.scale()
        if np.isfinite(sc):
            verdict = ("  (encoders honest)" if abs(sc - 1) < 0.08 else
                       f"  <-- the encoders OVER-read distance by {sc:.2f}x"
                       if sc > 1 else
                       f"  <-- the encoders UNDER-read by {1/sc:.2f}x")
            print(f"  [speed] encoder / UWB speed = {sc:.2f} over {n_sc} "
                  f"samples{verdict}")
            if sc > 1.15:
                print("          Either the wheels are slipping that much, or "
                      "the counts-per-metre is\n"
                      "          wrong (GEAR_RATIO / R_WHEEL). Push the robot "
                      "2 m by hand and compare\n"
                      "          the encoder delta: hand-pushing cannot slip, "
                      "so that one measurement\n"
                      "          tells the two apart.")
        elif SPEED_XCHECK:
            print(f"  [speed] no UWB speed to compare against ({n_sc} usable "
                  "samples): the run was too short, too slow, or the radio was "
                  "not delivering fixes")

        # --- re-measure the heading from this trial's own UWB track --------
        # The yaw offset is corrected HERE, after the run, never during it:
        # moving it mid-trial would walk the very heading signal E0 and E2
        # exist to measure. The next trial inherits the corrected offset, so
        # drift is bounded by one run plus the gap to the next rather than by
        # the length of the session.
        track = dict(err=float("nan"), mad=float("nan"), n=0, applied=0.0)
        if lg.n > 20:
            b = lg.buf[:lg.n]
            hd = b[:, IDX["imu_yaw"]]
            if not np.isfinite(hd).any():
                hd = b[:, IDX["th"]]          # no module yaw: correct the EKF's
            err, mad, n = track_yaw_error(b[:, IDX["t"]], b[:, IDX["uwb_x"]],
                                          b[:, IDX["uwb_y"]], hd,
                                          b[:, IDX["v"]])
            track.update(err=err, mad=mad, n=n)
            if not np.isfinite(err) or n < TRACK_N_MIN:
                print(f"  [track] heading not measurable from this run "
                      f"({n} usable samples, need {TRACK_N_MIN}) - the yaw "
                      "offset is carried forward uncorrected")
            elif mad > TRACK_MAD_MAX:
                print(f"  [track] course over ground scatters "
                      f"{math.degrees(mad):.1f} deg (limit "
                      f"{math.degrees(TRACK_MAD_MAX):.1f}): slip, a noisy "
                      "radio or no straight sections. Not correcting the yaw.")
            else:
                print(f"  [track] heading from {n} UWB samples: the yaw was "
                      f"off by {math.degrees(err):+.2f} deg "
                      f"(spread {math.degrees(mad):.2f} deg)")
                if IMU_ALIGN == "track" and not self.dry:
                    track["applied"] = self.imu.nudge(err, "track")
                    self.imu.track_hist.append(float(err))
                    _yaw_state_save(self.imu.offset, f"{exp} track correction",
                                    dict(mad_rad=mad, n=n, trial=lg.name))
                    dt_min = max(T / 60.0, 1e-6)
                    print(f"  [track] yaw offset -> "
                          f"{math.degrees(self.imu.offset):+.2f} deg  "
                          f"(that is {math.degrees(err)/dt_min:+.1f} deg/min "
                          "of drift over this run)")
                    if abs(math.degrees(err)) > TRACK_WARN_DEG:
                        print(f"  [track] WARNING {math.degrees(err):+.1f} deg "
                              "in one run is more drift than a healthy WT901C "
                              "shows. Check it with `imu -t 60`; if the module "
                              "is in 9-axis mode a magnetic bias does exactly "
                              "this.")

        ox, oy, oyaw = ref.placement()
        return lg.close(dict(
            track_yaw_err=(None if not np.isfinite(track["err"])
                           else round(track["err"], 5)),
            track_yaw_mad=(None if not np.isfinite(track["mad"])
                           else round(track["mad"], 5)),
            track_yaw_n=int(track["n"]),
            track_yaw_applied=round(float(track["applied"]), 5),
            imu_yaw_offset=round(float(self.imu.offset), 5),
            stop=stop, ticks=k, late=n_late, max_late_us=round(max_late * 1e6, 1),
            auto_origin=anchor_mode,
            enc_uwb_speed_ratio=(None if not np.isfinite(sc) else round(sc, 4)),
            enc_uwb_speed_n=int(n_sc),
            speed_warnings=int(n_speed_warn),
            traj_origin=[round(ox, 4), round(oy, 4)],
            traj_yaw_deg=round(oyaw, 3),
            sat_frac=round(ctl.sat_frac, 4), obs_frozen=ctl.obs.frozen,
            flags_seen=int(flags_seen),
            flags_seen_names=[n for b, n in FLAG_NAMES.items() if flags_seen & b],
            mcu_link_errors=int(st_end.link_err),
            link=self.mcu.stats(), uwb=self.uwb.health(), imu=self.imu.health(),
            gt=self.gt.health(),
            heading_source=("imu_yaw" if self.imu.yaw() is not None
                            else ("uwb_dual_tag" if self.uwb.heading()
                                  is not None else "none")),
            tau_a=(None if not np.isfinite(ref.tau_a(T))
                                        else round(float(ref.tau_a(T)), 3)),
            cor1=dict(sup=round(ff["sup"], 3), margin=round(ff["margin"], 3),
                      budget=round(ff["budget"], 3), ok=ff["ok"]),
            certified=dict(B_e=round(d.ep_ss, 4), kick=round(d.dtheta_flip, 4),
                           T_f=round(d.Tf, 4), tau_star=round(d.tau_star, 3),
                           Fbar=round(d.Fbar, 2), Mbar=round(d.Mbar, 2))))

    def close(self):
        try:
            self.mcu.estop(True); self.mcu.arm(False)
        except Exception:
            pass
        self.mcu.close(); self.uwb.close(); self.imu.close(); self.gt.close()


# =============================================================================
#  BATCH SWEEPS - one trial per combination, with prompts between them
# =============================================================================
def _where(first=False):
    """What to tell the operator to do with the robot between trials."""
    if AUTO_ORIGIN == "off":
        return "reposition to the start"
    if first and AUTO_ORIGIN == "pose":
        return (f"park anywhere clear and AIM ALONG {TRAJ_YAW_DEG:+.0f} deg - "
                "this first trial pins the heading frame for the session")
    if AUTO_ORIGIN == "pose":
        return "park anywhere clear, any heading"
    return f"park anywhere clear, aimed along {TRAJ_YAW_DEG:+.0f} deg"


class Sweep:
    """The scaffolding a --batch run needs, shared by all five experiments.

    An experiment module gets one of these and does nothing but walk its own
    grid with it: `sw.ask(...)` between trials, `sw.go(...)` to drive one. The
    trial counter, the operator's parking instructions and the list of output
    directories are kept here so that no experiment file has to re-derive them
    and they cannot drift apart.
    """

    def __init__(self, rb, exp):
        self.rb = rb
        self.exp = exp
        self.grid = dict(SWEEP.get(exp) or {})
        self.reps = int(self.grid.get("repeats", 1))
        self.dirs = []
        self.n = 0

    def __getitem__(self, k):
        return self.grid[k]

    def get(self, k, default=None):
        return self.grid.get(k, default)

    def go(self, tag, ref=None, duration=None):
        """Drive one trial and remember where it landed."""
        d = self.rb.trial(self.exp, tag, ref, duration)
        self.n += 1
        self.dirs.append(d)
        return d

    @property
    def where(self):
        """What to tell the operator to do with the robot before this trial."""
        return _where(first=not self.n)

    def ask(self, msg):
        input(msg)


def batch(rb, exp):
    """Run the whole sweep for one experiment, one trial per combination."""
    sw = Sweep(rb, exp)
    if not sw.grid:
        print(f"  no sweep defined for {exp}")
        return []
    # E0 forces the observer to start from the wrong angle; leaving that set
    # would silently change every later experiment in the session. Saved and
    # restored here rather than in exp_E0 so that any experiment may touch it.
    _obs_init_saved = OBS_INIT
    try:
        exp_module(exp).batch(sw)
    finally:
        globals()["OBS_INIT"] = _obs_init_saved
    print("\n  batch complete:")
    for d in sw.dirs:
        print("   ", d)
    return sw.dirs


# =============================================================================
#  CALIBRATION - fills in every <<IDENTIFY>> above, i.e. Table I of the paper
# =============================================================================
def _stat(name, vals, unit):
    v = np.asarray([x for x in vals if np.isfinite(x)], float)
    if not v.size:
        # Returning nan here used to be printed under "paste these into the
        # CONFIG block". Pushed to the MCU it makes kG nan and every torque
        # after it nan. Say so loudly instead.
        print(f"  {name}: NO VALID MEASUREMENT - do not paste anything for this "
              "one; find out why the routine collected nothing first")
        return float("nan")
    mu = float(v.mean()); sd = float(v.std(ddof=1)) if v.size > 1 else 0.0
    print(f"  {name} = {mu:.5g} {unit}  (n={v.size}, sd={sd:.3g}, "
          f"spread {100*sd/max(abs(mu),1e-12):.1f}%)")
    return mu


def _arm(rb, on=True):
    """Arm or disarm, leaving the link fed either way.

    Arming stamps the MCU's command watchdog, so something must follow within
    MCU_WATCHDOG_MS or the board faults. A zero-duty command is that something:
    it is an explicit "hold still", not the absence of a command."""
    if on:
        rb.mcu.estop(False)
        time.sleep(0.05)
        rb.mcu.arm(True)
        rb.mcu.duty(np.zeros(4))
        time.sleep(0.02)
    else:
        rb.mcu.duty(np.zeros(4))
        rb.mcu.arm(False)


def _ask(rb, msg):
    """Prompt the operator with the motors DISARMED.

    input() blocks for as long as a person takes. The MCU watchdog is 50 ms,
    so prompting while armed guaranteed FAULT_WATCHDOG and every calibration
    routine did exactly that between its steps."""
    if rb is not None:
        _arm(rb, False)
    return input(msg)


def _hold(rb, seconds, send=None):
    """Run the estimator for `seconds`, calling send(t, st, pose) each tick.

    With no `send`, a zero-duty keepalive goes out instead of nothing at all:
    these settle windows are entered while armed, and silence trips the
    watchdog."""
    dt = 1.0 / CTRL_HZ; rows = []; t0 = deadline = MONO()
    zero = np.zeros(4)
    # The SIGINT handler only sets a flag, so KeyboardInterrupt is never
    # raised. Without checking it here, Ctrl-C did nothing at all while
    # calib crr drove at duty 0.44 or calib bore pivoted in a 2 m circle.
    while MONO() - t0 < seconds and not _ABORT["flag"]:
        deadline += dt; time.sleep(max(deadline - MONO(), 0.0))
        t = MONO() - t0
        rb.mcu.service()
        st = rb.mcu.latest()
        pose = rb.ekf.step(dt, st.w, rb.imu.omega_z(),
                           rb.uwb.position(rb.ekf.x[2]), rb.uwb.heading())
        if send:
            send(t, st, pose)
        elif st.flags & FLAG_ARMED:
            rb.mcu.duty(zero)
        rows.append(dict(t=t, st=st, pose=pose, gz=rb.imu.omega_z()))
    if _ABORT["flag"]:
        rb.mcu.duty(zero); rb.mcu.estop(True); rb.mcu.arm(False)
        raise KeyboardInterrupt("aborted during a calibration hold")
    return rows


def _param_get(mcu, pid, timeout=0.4):
    """Read one runtime parameter back out of the firmware."""
    mcu.params.pop(pid, None)
    mcu.send(CMD_PARAM_GET, struct.pack("<H", pid))
    end = MONO() + timeout
    while MONO() < end:
        if pid in mcu.params:
            return mcu.params[pid]
        time.sleep(0.002)
    return None


def _deadband_off(rb):
    """Zero the firmware's duty deadband for the duration of a calibration.

    IDENTIFICATION MUST SEE THE RAW PLANT. mot_update() applies the deadband
    AFTER the inner-mode switch, not inside it, so it is added to raw duty
    commands as well as to torque commands:

        u = demand[m];                      /* INNER_RAW_DUTY  */
        ...
        if (P.deadband > 0) u += P.deadband * b;

    With CFG_DEADBAND_DUTY at the measured 0.100, `calib crr --duties 0.18`
    would drive 0.28, every duty ladder in this file would silently shift by
    0.100, and deadband_id.py would measure a breakaway of zero and conclude
    the gearbox has none. Returns the old value for _deadband_restore()."""
    old = _param_get(rb.mcu, P_DEADBAND)
    if old is None:
        print("  [calib] PARAM_DEADBAND did not read back; assuming it is 0. "
              "If the firmware\n"
              "          has a nonzero CFG_DEADBAND_DUTY, every duty below is "
              "that much higher.")
        return None
    if old > 1e-4:
        rb.mcu.send(CMD_PARAM_SET, S_PARAM.pack(P_DEADBAND, 0.0))
        time.sleep(0.05)
        print(f"  [calib] firmware deadband {old:.3f} -> 0 for this routine. "
              "It is a controller\n"
              "          compensation, not part of the plant, and it is added "
              "to raw duty\n"
              "          commands too. Restored when the routine finishes.")
    return old


def _deadband_restore(rb, old):
    if old is None or old <= 1e-4:
        return
    try:
        rb.mcu.send(CMD_PARAM_SET, S_PARAM.pack(P_DEADBAND, float(old)))
        time.sleep(0.05)
        print(f"  [calib] firmware deadband restored to {old:.3f}")
    except Exception:                                       # noqa: BLE001
        print(f"  [calib] COULD NOT RESTORE the deadband to {old:.3f} - "
              "power-cycle the Nucleo\n"
              "          before the next `run`, or it drives with none.")


def calibrate(rb, what, repeats=3, duty=0.35, seconds=4.0, duties=None):
    """`duties` overrides the hard-coded ladder in the crr and bore stages.

    Both ladders were written before this robot existed and both turned out to
    be wrong for it. crr's 0.20 point had not reached steady state inside a 4 s
    run - its current sat 39% above what the electrical model says that speed
    needs - and its 0.44 point ran at 1.38 m/s, past V_MAX. bore's loaded
    points drove the current sensor into its +12.1 A positive-rail clip, where
    a reading is a floor rather than a measurement. Neither is fixable without
    changing the numbers, so they are arguments now.
    """
    res = {}
    if what == "mass":
        print("\n== mass properties (no motion) ==")
        print("  Weigh with the REAR wheels on the scale and the FRONT wheels on")
        print("  a block of EQUAL height, then swap. Moments about the front axle")
        print("  give a = L * W_front / (W_front + W_rear), from the rear axle.")
        try:
            Wr = float(_ask(rb, "  scale under the REAR axle  [kg]: "))
            Wf = float(_ask(rb, "  scale under the FRONT axle [kg]: "))
        except (ValueError, EOFError):
            return res
        m = Wr + Wf; a = L_PIVOT * Wf / max(m, 1e-9)
        print(f"  -> m = {m:.2f} kg, a = {a:.4f} m, N_i = {0.5*Wf*G:.1f} N each")
        print(f"\n  M0 = {m:.2f}\n  A0 = {a:.4f}")
        return {"M0": m, "A0": a}

    if rb is None:
        print("  this routine needs the hardware"); return res

    # Every routine below this line drives the motors, and every one of them
    # is identifying the plant rather than exercising the controller.
    _db_old = _deadband_off(rb)
    try:
        return _calibrate_driving(rb, what, repeats, duty, seconds, duties, res)
    finally:
        _deadband_restore(rb, _db_old)


def _calibrate_driving(rb, what, repeats, duty, seconds, duties, res):
    if what == "deadband":
        print("\n== deadband and direction ==")
        print("  !! Robot on blocks: the wheels must spin FREELY. !!")
        _ask(rb, "  Press Enter when the wheels are off the ground. ")
        _arm(rb, True)
        for idx, side in ((0, "RIGHT"), (1, "LEFT")):
            found, sign = float("nan"), 0
            for d in np.arange(0.02, 0.45, 0.01):
                v = np.zeros(2); v[idx] = d
                rows = _hold(rb, 0.45, lambda t, s, p: rb.mcu.duty(v))
                w = np.mean([r["st"].w[idx] for r in rows[-20:]])
                if abs(w) > 0.5:
                    found, sign = float(d), int(np.sign(w)); break
            rb.mcu.duty(np.zeros(2)); time.sleep(0.4)
            res[f"deadband_{side.lower()}"] = found
            print(f"  {side}: deadband duty = {found:.3f}, encoder sign for "
                  f"+duty = {sign:+d}" +
                  ("   <-- flip ENC_SIGN for this wheel" if sign < 0 else ""))
        _arm(rb, False)
        vals = [v for v in res.values() if np.isfinite(v)]
        print(f"\n  firmware:  #define CFG_DEADBAND_DUTY  "
              f"{max(vals or [0.0]):.3f}f")

    elif what == "motor":
        print("\n== motor electrical parameters ==")
        print("\n  (a) resistance: the wheel must be HELD STILL (clamp or brake).")
        _ask(rb, "  Press Enter with the wheel blocked. ")
        _arm(rb, True); Rs = []
        for d in (0.05, 0.08, 0.11):
            v = np.array([d, d])
            rows = _hold(rb, 1.2, lambda t, s, p: rb.mcu.duty(v))
            tail = rows[-40:]
            i = np.mean([np.abs(r["st"].cur[:2]).mean() for r in tail])
            vb = np.mean([r["st"].v_bus for r in tail])
            w = np.mean([np.abs(r["st"].w[:2]).mean() for r in tail])
            if w > 0.3:
                print(f"    duty {d}: wheel turned ({w:.2f} rad/s), skipped"); continue
            if i < 0.1:
                print(f"    duty {d}: current {i:.3f} A too small"); continue
            Rs.append(d * vb / i)
            print(f"    duty {d}: V={d*vb:.2f} V, I={i:.2f} A -> R={Rs[-1]:.3f} ohm")
        rb.mcu.duty(np.zeros(2))
        R = _stat("R", Rs, "ohm")
        print("\n  (b) back-EMF: wheels FREE again.")
        _ask(rb, "  Press Enter with the wheels off the ground and unblocked. ")
        Kes = []
        for d in (0.25, 0.4, 0.55, 0.7):
            v = np.array([d, d])
            rows = _hold(rb, 2.0, lambda t, s, p: rb.mcu.duty(v))
            tail = rows[-50:]
            i = np.mean([np.abs(r["st"].cur[:2]).mean() for r in tail])
            vb = np.mean([r["st"].v_bus for r in tail])
            wm = np.mean([np.abs(r["st"].w[:2]).mean() for r in tail]) * GEAR_RATIO
            if wm < 1.0:
                continue
            Kes.append((d * vb - i * (R if np.isfinite(R) else 0)) / wm)
            print(f"    duty {d}: w_motor={wm:6.1f} rad/s, I={i:5.2f} A "
                  f"-> k_e={Kes[-1]:.4f}")
        _arm(rb, False)
        ke = _stat("k_e", Kes, "V s/rad")
        res = {"MOTOR_R": R, "MOTOR_KE": ke, "MOTOR_KT": ke}
        print(f"\n  MOTOR_R = {R:.4f}\n  MOTOR_KE = {ke:.5f}\n  MOTOR_KT = {ke:.5f}"
              "\n  (k_t = k_e exactly in SI units for a DC machine.)")

    elif what == "heading":
        print("\n== yaw offset from the UWB track ==")
        print("  Measures which way the robot is actually pointing, instead of")
        print("  assuming it is pointing where you aimed it. The robot drives a")
        print("  short straight line; the direction between the UWB fixes IS the")
        print("  heading, because this machine cannot move sideways. That number")
        print("  is then compared with the module's raw yaw to get the offset.")
        print("  Independent of the gyro by construction, which is the point.")
        h = rb.uwb.health() if getattr(rb, "uwb", None) else {"on": False}
        if not (h.get("on") and rb.uwb.fix_age() < 1.0
                and (h.get("qf") or 0) >= QF_MIN):
            print("\n  !! NO LIVE UWB. This routine has nothing to measure "
                  "against.")
            print("     UWB: " + ("off" if not h.get("on") else
                                  f"qf {h.get('qf')} (needs >= {QF_MIN}), fix "
                                  f"age {h.get('age')} s (needs < 1 s)"))
            print("     Fix the radio first - `uwb -t 30` says which failure "
                  "it is.")
            return res
        if not (rb.imu.on and rb.imu.kind == "wt901"):
            print("  !! no WT901C yaw to offset; nothing to do.")
            return res

        need = max(TRACK_D_MIN * 4, 1.2)
        print(f"\n  Needs {need:.1f} m of clear straight floor AHEAD of the "
              "robot, and the same again behind\n  it: each repeat drives "
              "forward and then back over its own path.")
        _ask(rb, "  Press Enter when the path is clear. ")

        cpr = ENC_PPR * ENC_QUAD * (GEAR_RATIO if ENC_ON_MOTOR else 1.0)
        offs, courses, dists = [], [], []
        for i in range(repeats):
            for direction, word in ((+1.0, "FORWARD"), (-1.0, "BACK")):
                # Forward and back cancel any systematic veer: a caster that
                # pulls the robot 2 deg left going forward pulls it 2 deg the
                # other way relative to travel coming back, so the mean of the
                # two offsets is unbiased where a single run is not.
                samples = []
                _arm(rb, True)
                _hold(rb, 0.7)                       # let the fixes settle
                e0 = rb.mcu.latest().enc[:2].copy()
                seen = [-1]

                def grab(t, st, pose, _s=samples, _seen=seen):
                    rb.mcu.duty(np.array([direction * duty, direction * duty]))
                    f = rb.uwb.peek()
                    if f is not None and f.seq != _seen[0]:
                        _seen[0] = f.seq
                        _s.append((f.xy[0], f.xy[1], rb.imu.yaw_raw))

                _hold(rb, seconds, grab)
                rb.mcu.duty(np.zeros(2))
                _hold(rb, 1.2)
                e1 = rb.mcu.latest().enc[:2].copy()
                _arm(rb, False)

                if len(samples) < 6:
                    print(f"    rep {i+1} {word}: only {len(samples)} fixes; "
                          "raise -t or check the radio")
                    continue
                P = np.array([(a, b) for a, b, _ in samples], float)
                yraw = np.array([c for _, _, c in samples], float)
                # drop the first third: the casters are still swinging into
                # line there and the robot is genuinely not going straight yet
                k0 = len(P) // 3
                P, yraw = P[k0:], yraw[k0:]
                d = float(np.linalg.norm(P[-1] - P[0]))
                if d < need * 0.5:
                    print(f"    rep {i+1} {word}: only travelled {d:.2f} m "
                          f"(need {need*0.5:.2f}); raise --duty or -t")
                    continue
                # total least squares on the track, not just the endpoints:
                # every fix contributes, so the direction is far tighter than
                # sigma/baseline would suggest
                Q = P - P.mean(axis=0)
                u = np.linalg.svd(Q, full_matrices=False)[2][0]
                course = math.atan2(u[1], u[0])
                if float(np.dot(P[-1] - P[0], u)) < 0:      # point it along travel
                    course = wrap(course + math.pi)
                resid = float(np.sqrt(np.mean((Q @ np.array([-u[1], u[0]]))**2)))
                heading = wrap(course + (0.0 if direction > 0 else math.pi))
                ymean = math.atan2(float(np.mean(np.sin(yraw))),
                                   float(np.mean(np.cos(yraw))))
                off = wrap(heading - ymean)
                dphi = np.mean(np.abs(e1 - e0)) * 2 * math.pi / cpr
                offs.append(off); courses.append(heading); dists.append((d, dphi))
                print(f"    rep {i+1} {word}: {d:.2f} m, straightness "
                      f"{resid*100:.1f} cm rms, heading "
                      f"{math.degrees(heading):+7.2f} deg, module yaw "
                      f"{math.degrees(ymean):+7.2f} -> offset "
                      f"{math.degrees(off):+7.2f} deg")
                if resid > 0.05:
                    print("      (that track is not straight to 5 cm; the "
                          "offset from it is soft)")

        if len(offs) < 2:
            print("\n  not enough good runs to fix the offset. Nothing changed.")
            return res
        e = np.asarray(offs, float)
        c = math.atan2(float(np.mean(np.sin(e))), float(np.mean(np.cos(e))))
        spread = float(np.std([wrap(x - c) for x in e], ddof=1))
        print(f"\n  offset = {math.degrees(c):+.2f} deg  "
              f"(n={len(e)}, spread {math.degrees(spread):.2f} deg)")
        # cross-check the wheel radius while the data is here: an independent
        # distance over an encoder rotation is exactly what `calib radius`
        # needs and usually cannot get.
        rr = [d / dp for d, dp in dists if dp > 1.0]
        if rr:
            print(f"  cross-check: R_WHEEL from these runs = "
                  f"{np.mean(rr):.4f} m (config has {R_WHEEL:.4f})"
                  + ("   <-- 5%+ apart, run `calib radius`"
                     if abs(np.mean(rr) - R_WHEEL) > 0.05 * R_WHEEL else ""))
        if math.degrees(spread) > 5.0:
            print("  !! the repeats disagree by more than 5 deg. That is slip, "
                  "a soft tyre or a\n     bad radio - not an offset. NOT "
                  "applying it.")
            return res
        rb.imu.set_offset(c, f"UWB track, {len(e)} runs",
                          f"spread {math.degrees(spread):.2f} deg")
        _yaw_state_save(c, "calib heading",
                        dict(spread_rad=spread, n=len(e)))
        print(f"\n  saved to {_yaw_state_path()}")
        print("  `run` picks this up automatically for the next "
              f"{YAW_STATE_TTL_S/3600:.0f} h, as long as the IMU is not "
              "power-cycled.")
        res = {}

    elif what == "radius":
        print("\n== effective wheel radius ==")
        print("  Absorbs tyre deflection under load: REPEAT AT EACH PAYLOAD.")
        # WHERE THE DISTANCE COMES FROM DECIDES WHETHER THIS MEASURES
        # ANYTHING. r = distance / wheel_rotation is only a measurement while
        # the distance is independent of the encoders. The EKF's position is
        # not: with no UWB fix it dead-reckons v = R_WHEEL*(wR+wL)/2 from
        # those same encoders, so the routine divides R_WHEEL*dphi by dphi
        # and hands back the constant it was given, to three decimals, with a
        # convincing 0.1% spread across repeats. That happened on UGV1 on
        # 2026-09-08 (qf 0, 0 anchors, fix age over an hour) and the 0.1712 m
        # it printed was not evidence of anything.
        h = rb.uwb.health() if getattr(rb, "uwb", None) else {"on": False}
        gt_on = bool(getattr(getattr(rb, "gt", None), "on", False))
        indep = gt_on or bool(h.get("on") and rb.uwb.fix_age() < 1.0
                              and (h.get("qf") or 0) >= QF_MIN)
        tape = False
        if not indep:
            print("\n  !! NO INDEPENDENT POSITION SOURCE.")
            print(f"     ground truth: {'on' if gt_on else 'off'};  UWB: "
                  + ("off" if not h.get("on") else
                     f"qf {h.get('qf')}, {h.get('anchors')} anchors, fix age "
                     f"{h.get('age')} s (needs qf >= {QF_MIN} and age < 1 s)"))
            print("     The EKF is dead-reckoning through R_WHEEL, so this "
                  "routine would return\n"
                  "     R_WHEEL back to you. Measure the run with a tape "
                  "instead - that IS the\n"
                  "     independent source, and 4 m of tape beats a dead "
                  "radio for this one job.")
            ans = _ask(rb, "  Type the distance by tape after each run? [Y/n] ")
            if ans.strip().lower().startswith("n"):
                print("  skipped: r cannot be identified from the encoders "
                      "alone.")
                return res
            tape = True
        cpr = ENC_PPR * ENC_QUAD * (GEAR_RATIO if ENC_ON_MOTOR else 1.0)
        rs = []
        for i in range(repeats):
            _ask(rb, f"  rep {i+1}/{repeats}: position at the start"
                     + (", mark the wheel contact point" if tape else "")
                     + ", press Enter. ")
            _arm(rb, True); _hold(rb, 1.0)
            p0 = rb.ekf.x[:2].copy(); e0 = rb.mcu.latest().enc[:2].copy()
            v = np.array([duty, duty])
            _hold(rb, seconds, lambda t, s, p: rb.mcu.duty(v))
            rb.mcu.duty(np.zeros(2)); _hold(rb, 1.5)
            p1 = rb.ekf.x[:2].copy(); e1 = rb.mcu.latest().enc[:2].copy()
            _arm(rb, False)
            dphi = np.mean(np.abs(e1 - e0)) * 2 * math.pi / cpr
            if dphi < 1.0:
                print("    wheels barely turned; raise --duty"); continue
            if tape:
                try:
                    dist = float(_ask(rb, "    distance travelled by tape "
                                          "[m]: "))
                except (ValueError, EOFError):
                    print("    not a number; rep dropped"); continue
                if dist <= 0.05:
                    print("    that is not a travelled distance; rep dropped")
                    continue
            else:
                dist = float(np.linalg.norm(p1 - p0))
            rs.append(dist / dphi)
            print(f"    {dist:.3f} m over {dphi:.2f} rad -> r = {rs[-1]:.4f} m")
        res = {"R_WHEEL": _stat("r", rs, "m")}
        print(f"\n  R_WHEEL = {res['R_WHEEL']:.4f}"
              + ("   (tape-measured, independent)" if tape else ""))

    elif what == "track":
        print("\n== effective half-track ==")
        print("  b = r (dphi_R - dphi_L) / (2 dtheta). On a caster platform the")
        print("  effective track differs from the mechanical one because the")
        print("  casters scrub; that difference is real and belongs in b.")
        cpr = ENC_PPR * ENC_QUAD * (GEAR_RATIO if ENC_ON_MOTOR else 1.0)
        bs = []
        for i in range(repeats):
            _ask(rb, f"  rep {i+1}/{repeats}: mark the heading, press Enter. ")
            _arm(rb, True); _hold(rb, 0.8)
            e0 = rb.mcu.latest().enc[:2].copy()
            v = np.array([duty, -duty])
            rows = _hold(rb, seconds, lambda t, s, p: rb.mcu.duty(v))
            # The coast belongs to BOTH sides of the ratio or to neither.
            # This used to integrate the gyro over the drive window only and
            # then read the encoders after a further 1.5 s of coasting, so
            # every revolution the wheels turned while slowing down went into
            # dphi with no matching dtheta. On UGV1 that inflated b by about
            # 1.2x on its own, on top of the real scrub, and the routine
            # reported a half-track 2.4x the mechanical one with a 0.4%
            # spread - repeatable, and wrong.
            rb.mcu.duty(np.zeros(2))
            coast = _hold(rb, 1.5)
            _arm(rb, False)
            e1 = rb.mcu.latest().enc[:2].copy()
            th = 0.0
            if IMU_ENABLE:
                for seg in (rows, coast):
                    for k in range(1, len(seg)):
                        if seg[k]["gz"] is not None:
                            th += seg[k]["gz"] * (seg[k]["t"] - seg[k-1]["t"])
            else:
                try:
                    th = 2 * math.pi * float(_ask(rb, "    full turns made? ")) * np.sign(duty)
                except (ValueError, EOFError):
                    continue
            dphi = (e1 - e0) * 2 * math.pi / cpr
            if abs(th) < 1.0:
                print("    heading change too small"); continue
            bs.append(abs(R_WHEEL * (dphi[0] - dphi[1]) / (2 * th)))
            print(f"    swept {math.degrees(th):.1f} deg -> b = {bs[-1]:.4f} m")
        res = {"B_HALF": _stat("b", bs, "m")}
        print(f"\n  B_HALF = {res['B_HALF']:.4f}")
        if res["B_HALF"] > 1.3 * B_HALF:
            print(f"\n  !! that is {res['B_HALF']/B_HALF:.1f}x the "
                  f"{B_HALF:.4f} m in the CONFIG block. DO NOT PASTE IT "
                  "without reading this.\n"
                  "     A pivot in place is the worst case for scrub: both "
                  "drive wheels slide\n"
                  "     sideways for the whole manoeuvre and both casters "
                  "have to swing. Nothing\n"
                  "     in E1-E4 pivots in place, so a b fitted here does not "
                  "describe them.\n"
                  "     And B_HALF is a MOMENT ARM everywhere else in this "
                  "file - it turns a wheel\n"
                  "     force difference into a yaw moment, and those forces "
                  "act at the contact\n"
                  "     patches whatever the wheels do afterwards. A larger "
                  "value here tells the\n"
                  "     controller it has yaw authority it does not have.\n"
                  "     Re-measure on a gentle ARC at low duty for the "
                  "kinematic number; keep the\n"
                  "     mechanical half-track for the model.")

    elif what == "crr":
        print("\n== rolling resistance ==")
        print("  At constant speed F_drive = 2 k_t i G eta / r balances c_rr m g.")
        print("  Fit across speeds and take the intercept, so the speed-dependent")
        print("  losses do not contaminate c_rr.")
        m = derive().m; sp, fo = [], []
        for d in (duties or (0.20, 0.28, 0.36, 0.44)):
            _ask(rb, f"  duty {d}: clear the run, press Enter. ")
            _arm(rb, True)
            v = np.array([d, d])
            rows = _hold(rb, seconds, lambda t, s, p: rb.mcu.duty(v))
            rb.mcu.duty(np.zeros(2)); _hold(rb, 1.5); _arm(rb, False)
            tail = rows[-int(0.4 * len(rows)):]
            vv = np.mean([abs(r["pose"].v) for r in tail])
            ii = np.mean([np.abs(r["st"].cur[:2]).sum() for r in tail])
            F = MOTOR_KT * ii * GEAR_RATIO * GEAR_ETA / R_WHEEL
            sp.append(vv); fo.append(F)
            print(f"    v={vv:.3f} m/s, sum|I|={ii:.2f} A -> F={F:.1f} N")
        if len(sp) >= 2:
            A = np.stack([np.asarray(sp), np.ones(len(sp))], 1)
            sol = np.linalg.lstsq(A, np.asarray(fo), rcond=None)[0]
            slope, F0 = float(sol[0]), float(sol[1])
            res = {"C_RR_HAT": F0 / (m * G)}
            print(f"  intercept F(v->0) = {F0:.1f} N over m g = {m*G:.0f} N")
            print(f"\n  C_RR_HAT = {res['C_RR_HAT']:.5f}")
            # An intercept is only as good as the line it came from, and this
            # one is extrapolated BACKWARDS past every point that was measured.
            # Two things make it meaningless, and both happened on UGV1 on
            # 2026-09-08: a fit that explains nothing, and a slope with the
            # wrong sign.
            f = np.asarray(fo); pred = A @ sol
            sst = float(((f - f.mean()) ** 2).sum())
            r2 = 1.0 - float(((f - pred) ** 2).sum()) / sst if sst > 1e-9 else 0.0
            print(f"  fit: slope {slope:+.2f} N per m/s, R^2 {r2:.3f}, "
                  f"rms {math.sqrt(float(((f-pred)**2).mean())):.2f} N over "
                  f"{len(sp)} points, v = {min(sp):.2f}..{max(sp):.2f} m/s")
            if slope < 0:
                print("  !! THE SLOPE IS NEGATIVE - drive force FALLING with "
                      "speed. Rolling and\n"
                      "     bearing losses both rise with speed, so this is "
                      "not a friction curve.\n"
                      "     The usual cause is that the SLOW points had not "
                      "reached steady state\n"
                      "     inside the run window: a still-accelerating robot "
                      "draws m*a on top of\n"
                      "     friction, which lifts exactly the points the "
                      "intercept leans on. Raise\n"
                      "     -t until v has plateaued, and check that the "
                      "current at each duty is\n"
                      "     near (duty*v_bus - ke*G*v/r)/R.")
            if r2 < 0.7:
                print(f"  !! R^2 = {r2:.2f}: the line explains almost none of "
                      "the spread, so the\n"
                      "     intercept is being set by whichever point happens "
                      "to sit lowest in v.\n"
                      "     Add points, and keep them all inside V_MAX "
                      f"({V_MAX} m/s) and the geofence.")

    elif what == "bore":
        print("\n== bore torque -> kappa (the heart of Table I) ==")
        print("  Pivot in place. At steady yaw rate the drive differential")
        print("  balances the caster yaw moment:")
        print("      M_c = (b/r) k_t G eta (i_R - i_L)")
        print("  REPEAT AT EACH PAYLOAD: kappa ~ N_i is a headline claim")
        print("  (Remark 3), so this sweep is a paper figure by itself.")
        d = derive(); lever = float(np.mean(np.linalg.norm(d.p_piv, axis=1)))
        Ms = []
        for dy in (duties or (0.15, 0.22, 0.30, 0.38)):
            _ask(rb, f"  pivot at duty {dy}: clear a 2 m circle, press Enter. ")
            _arm(rb, True)
            v = np.array([dy, -dy])
            rows = _hold(rb, seconds, lambda t, s, p: rb.mcu.duty(v))
            rb.mcu.duty(np.zeros(2)); _hold(rb, 1.5); _arm(rb, False)
            tail = rows[-int(0.4 * len(rows)):]
            w = np.mean([abs(r["pose"].w) for r in tail])
            di = np.mean([abs(r["st"].cur[0] - r["st"].cur[1]) for r in tail])
            i_pk = max(float(np.max(np.abs(r["st"].cur[:2]))) for r in tail)
            clipped = any(r["st"].flags & FLAG_ADC_CLIP for r in tail)
            Mc = (B_HALF / R_WHEEL) * MOTOR_KT * GEAR_RATIO * GEAR_ETA * di
            print(f"    w={w:.3f} rad/s, |dI|={di:.2f} A -> M_c={Mc:.2f} N m")
            # A point where the robot never turned is not a sliding-friction
            # measurement, it is a stalled motor pushing against stiction.
            if w < 0.05:
                print("      DROPPED: the robot did not pivot. Raise the duty "
                      "- the ladder must\n"
                      "      start ABOVE the breakaway, or the plateau this "
                      "routine averages\n"
                      "      does not exist yet.")
                continue
            if clipped or i_pk > 0.95 * CFG_ISENSE_CLIP_A_HINT:
                print(f"      DROPPED: peak current {i_pk:.1f} A is at the "
                      f"sensor's +{CFG_ISENSE_CLIP_A_HINT:.1f} A rail"
                      + (" (the firmware raised ADC_CLIP)" if clipped else "")
                      + ".\n"
                      "      A clipped reading is a floor, so this point would "
                      "under-report kappa\n"
                      "      and make the loaded case look LESS bore-limited "
                      "than it is - which is\n"
                      "      the direction that quietly weakens Remark 3. "
                      "Lower the duty, or fit the\n"
                      "      20 kohm sense dividers and set CFG_ISENSE_DIV = "
                      "0.6667f.")
                continue
            Ms.append(Mc)
        if Ms:
            # Coulomb bore torque is rate-independent once fully sliding:
            # take the plateau, not the mean, to skip the low-rate stiction ramp
            Mbar = float(np.median(Ms[len(Ms)//2:]))
            per = Mbar / (2 * lever)
            kappa = per - C_RR_HAT * d.N[0]
            mu = kappa * D_TRAIL / max(d.N[0], 1e-9) / CP_PATCH
            print(f"\n  measured Mbar = {Mbar:.2f} N m  (model predicts "
                  f"{d.Mbar:.2f} with the current config)")
            print(f"  kappa per caster = {kappa:.2f} N")
            print(f"\n  MU_B_HAT = {mu:.3f}")
            res = {"MU_B_HAT": mu, "Mbar_meas": Mbar, "kappa": kappa}

    elif what == "inertia":
        print("\n== yaw inertia ==")
        if not IMU_ENABLE:
            print("  needs IMU_ENABLE=True. Alternative: a bifilar-pendulum swing.")
            return res
        d = derive(); Is = []
        for i in range(repeats):
            _ask(rb, f"  rep {i+1}/{repeats}: robot at rest, clear space, Enter. ")
            _arm(rb, True)
            step = np.array([duty, -duty])
            rows = _hold(rb, 1.2,
                         lambda t, s, p: rb.mcu.duty(step if t > 0.3 else np.zeros(2)))
            rb.mcu.duty(np.zeros(2)); _hold(rb, 1.0); _arm(rb, False)
            seg = [x for x in rows if 0.32 <= x["t"] <= 0.55 and x["gz"] is not None]
            if len(seg) < 8:
                continue
            slope = float(np.polyfit([x["t"] for x in seg], [x["gz"] for x in seg], 1)[0])
            di = np.mean([abs(x["st"].cur[0] - x["st"].cur[1]) for x in seg])
            Min = (B_HALF / R_WHEEL) * MOTOR_KT * GEAR_RATIO * GEAR_ETA * di
            if abs(slope) < 0.2:
                continue
            Is.append((Min - d.Mbar) / slope)
            print(f"    wdot={slope:.2f} rad/s^2, M_in={Min:.2f} -> Ibar={Is[-1]:.2f}")
        Ib = _stat("Ibar", Is, "kg m^2")
        i0 = Ib - M0 * A0**2 - PAYLOAD_I - PAYLOAD_KG * PAYLOAD_X**2
        res = {"I0": i0}
        print(f"\n  I0 = {i0:.3f}   (Ibar about P0 = {Ib:.2f} kg m^2)")
    return res


# =============================================================================
#  ANALYSIS - trials in, the paper's Section V figures and numbers out
# =============================================================================
C_PROP, C_BASE, C_BOUND = "#0072B2", "#D55E00", "#009E73"
C_REF, C_AUX, C_AUX2 = "#777777", "#E69F00", "#56B4E9"
W1 = 3.45          # IEEE single-column width, inches
SUMMARY = []


def _log(s):
    print(s); SUMMARY.append(s)


def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        "font.size": 8, "font.family": "serif", "mathtext.fontset": "stix",
        "font.serif": ["STIXGeneral", "Times New Roman", "DejaVu Serif"],
        "axes.linewidth": .6, "grid.linewidth": .4, "grid.alpha": .35,
        "lines.linewidth": 1.2, "legend.fontsize": 7, "legend.framealpha": .9,
        "axes.grid": True, "figure.constrained_layout.use": True, "savefig.dpi": 300})
    return plt


def _rms(x):
    x = np.asarray(x); x = x[np.isfinite(x)]
    return float(np.sqrt(np.mean(x ** 2))) if x.size else float("nan")


def _err(t):
    """(ep, eth, source). Prefers the independent ground truth: the controller's
    own e_theta overstates the flip kick by 30-50%."""
    g = t.get("gt_fresh")
    if g is not None and float(np.nanmean(np.nan_to_num(g))) >= 0.8:
        return (np.hypot(t["xr"] - t["gt_x"], t["yr"] - t["gt_y"]),
                np.arctan2(np.sin(t["thr"] - t["gt_th"]),
                           np.cos(t["thr"] - t["gt_th"])), "ground truth")
    return t["ep"], t["eth"], "EKF (UWB + odometry)"


def _bounds(t):
    """Recompute the certified constants from THIS trial's stored config."""
    c = (t.get("_meta") or {}).get("config") or {}
    saved = {k: globals()[k] for k in c if k in globals()}
    try:
        globals().update({k: v for k, v in c.items() if k in globals()})
        return derive(c.get("PAYLOAD_KG", PAYLOAD_KG))
    finally:
        globals().update(saved)


def _mc_residual(t, d):
    """M_c is not directly measurable. Recover it as the residual of eq. (2):
       M_c = Ibar wdot - (b/r)(tau_R - tau_L) + m a omega v
    with tau from the MEASURED currents, so driver saturation does not leak in.
    wdot by zero-phase low-pass differentiation - a raw difference of a 100 Hz
    yaw-rate signal is pure noise."""
    tt, w, v = t["t"], t["w"], t["v"]
    dt = float(np.median(np.diff(tt)))
    try:
        from scipy.signal import butter, filtfilt
        b, a = butter(2, min(6.0 / (0.5 / dt), 0.99), "low")
        wf = filtfilt(b, a, np.nan_to_num(w))
    except Exception:
        n = max(int(round(1.0 / (6.0 * dt))), 1)
        wf = np.convolve(np.nan_to_num(w), np.ones(n) / n, "same")
    tR = np.where(np.isfinite(t["tauR_meas"]), t["tauR_meas"], t["tauR"])
    tL = np.where(np.isfinite(t["tauL_meas"]), t["tauL_meas"], t["tauL"])
    return d.Ibar * np.gradient(wf, tt) - (B_HALF / R_WHEEL) * (tR - tL) \
        + d.m * d.a * w * v


def _revs(t):
    m = t.get("_meta") or {}
    ev = [e["t"] for e in m.get("events", []) if e.get("kind") == "reversal"]
    if ev:
        return np.asarray(ev, float)
    vr = t["vr"]
    return t["t"][np.where(np.sign(vr[:-1]) * np.sign(vr[1:]) < 0)[0]]


def _kicks(t, tk, win=2.5):
    _, eth, _ = _err(t)
    return np.asarray([float(np.nanmax(np.abs(eth[(t["t"] >= k) & (t["t"] <= k + win)])))
                       for k in tk
                       if ((t["t"] >= k) & (t["t"] <= k + win)).sum() > 3])


def _save(fig, out, name):
    os.makedirs(out, exist_ok=True)
    fig.savefig(os.path.join(out, name + ".pdf"))
    fig.savefig(os.path.join(out, name + ".png"), dpi=150)
    _plt().close(fig)
    print("  wrote", os.path.join(out, name + ".pdf"))


def analyze(data_dir, out=None, settle=15.0, only=None):
    plt = _plt()
    out = out or os.path.join(data_dir, "figures_hw")
    trials = {}
    for d in sorted(glob.glob(os.path.join(data_dir, "*"))):
        if os.path.isfile(os.path.join(d, "trial.npz")):
            exp = os.path.basename(d).split("_")[0]
            t = load_trial(d); t["_dir"] = d
            trials.setdefault(exp, []).append(t)

    # Each experiment renders its own figures and appends its own lines to
    # SUMMARY. REPORT_ORDER, not sorted order, is what Section V reads in.
    for exp in REPORT_ORDER:
        if only and exp not in only:
            continue
        exp_module(exp).analyze(trials, plt, out, settle)

    # ---- timing health --------------------------------------------------
    lat = [np.nanpercentile(t["late_us"][np.isfinite(t["late_us"])], 99)
           for v in trials.values() for t in v
           if np.isfinite(t.get("late_us", np.array([np.nan]))).any()]
    if lat:
        _log(f"TIMING: p99 tick lateness = {np.mean(lat):.0f} us over "
             f"{len(lat)} trials")

    if SUMMARY:
        os.makedirs(out, exist_ok=True)
        # A single-experiment rebuild gets its own file. Writing partial
        # results over results_summary_hw.txt would leave a file that looks
        # like the whole report and is missing four experiments.
        name = ("results_summary_hw.txt" if not only else
                "results_summary_" + "_".join(only).lower() + ".txt")
        p = os.path.join(out, name)
        with open(p, "w") as f:
            f.write("\n".join(SUMMARY) + "\n")
        print(f"\nwrote {p}")
        if not only:
            print("\nTo swap Section V over:")
            print(f"  1. copy {out}/*.pdf into paper/figures/  (same base names)")
            print("  2. replace the numbers in Sec. V from results_summary_hw.txt")
            print("  3. replace Table I with the identified values")
    else:
        print("  no trials found in", data_dir)


# =============================================================================
#  SELF-TEST - the whole stack against the plant model, no hardware needed.
#  Run it after any edit. It is the regression guard for the numbers the paper
#  quotes, and it also writes a full set of trials so `analyze` can be checked.
# =============================================================================
def sil_trial(exp, mp, mode, tag, T, sigma0=0.0, seed=0, ref=None,
              uwb_sigma=None, out_dir=None, write=True,
              want_heading=False):
    """Drive the plant with the real controller, estimator and logger."""
    global MODE, PAYLOAD_KG, OUTPUT_DIR
    MODE, PAYLOAD_KG = mode, mp
    if out_dir:
        OUTPUT_DIR = out_dir
    rng = np.random.default_rng(seed)
    sig = math.sqrt(R_UWB_XY) if uwb_sigma is None else uwb_sigma
    ctl = Controller(mp); ekf = Ekf(); d = derive(mp)
    ref = ref or build_ref(exp)
    plant = Plant(mp)                       # asymmetric friction, unknown to ctl
    r0 = ref(0.0)
    q = np.array([r0[0], r0[1], r0[2], r0[3], r0[4], sigma0, sigma0])
    ekf.initialise(q[:2], q[2], 0.05); ctl.reset(q[3], q[4])
    lg = Log(exp, tag, T) if write else None
    dtp, dtc = 2e-3, 1.0 / CTRL_HZ
    ev = int(round(dtc / dtp)); uev = max(int(round((1 / UWB_RATE_HZ) / dtp)), 1)
    cpr = d.cpr; quant = 2 * math.pi / cpr / dtc
    kG = MOTOR_KT * GEAR_RATIO * GEAR_ETA
    bias = rng.normal(0, .01) if IMU_ENABLE else 0.0
    # WT901C model: gyro rate plus, in 6-axis mode, a yaw that is aligned at
    # t = 0 and then drifts. IMU_SIL_DRIFT is degrees per minute.
    yaw_drift = math.radians(IMU_SIL_DRIFT) / 60.0
    yaw_noise = math.sqrt(R_IMU_YAW)
    tau = np.zeros(2); fix = None; prev_vr = None; ep_true = []; h_err = []
    for k in range(int(T / dtp)):
        t = k * dtp
        if k % uev == 0:
            fix = Fix(t, q[:2] + rng.normal(0, sig, 2), 0.0,
                      int(rng.integers(70, 100)), 4, k, True)
        if k % ev == 0:
            wR = round((q[3] + B_HALF * q[4]) / R_WHEEL / quant) * quant
            wL = round((q[3] - B_HALF * q[4]) / R_WHEEL / quant) * quant
            gz = (q[4] + bias + rng.normal(0, .004)) if IMU_ENABLE else None
            hdg = hvar = None
            if IMU_ENABLE and IMU_USE_YAW:
                hdg = q[2] + yaw_drift * t + rng.normal(0, yaw_noise)
                hvar = R_IMU_YAW
            pose = ekf.step(dtc, np.array([wR, wL, 0, 0]), gz, fix, hdg, hvar)
            rr = ref(t)
            if lg and prev_vr is not None and np.sign(prev_vr) * np.sign(rr[3]) < 0:
                lg.event("reversal", t, vr_before=round(float(prev_vr), 3))
            prev_vr = rr[3]
            tau, cl = ctl.step(t, pose, rr)
            if t > 0.4 * T:
                ep_true.append(math.hypot(rr[0] - q[0], rr[1] - q[1]))
                h_err.append(abs(wrap(pose.theta - q[2])))
            if lg:
                lg.row(t=t, x=pose.x, y=pose.y, th=pose.theta, v=pose.v, w=pose.w,
                       xr=rr[0], yr=rr[1], thr=rr[2], vr=rr[3], wr=rr[4],
                       ex=cl.ex, ey=cl.ey, eth=cl.eth, ep=cl.ep, vc=cl.vc, wc=cl.wc,
                       vt=cl.vt, wt=cl.wt, F_hat=cl.Fh, M_hat=cl.Mh,
                       sh1=cl.sig[0], sh2=cl.sig[1], tauR=cl.tau[0], tauL=cl.tau[1],
                       tauR_raw=cl.raw[0], tauL_raw=cl.raw[1], sat=float(cl.sat),
                       ramp=cl.ramp, wR=wR, wL=wL, encR=0, encL=0,
                       iR=tau[0]/kG, iL=tau[1]/kG,
                       tauR_meas=tau[0], tauL_meas=tau[1],
                       dutyR=0, dutyL=0, v_bus=V_BUS,
                       gyro_z=(np.nan if gz is None else gz), b_gyro=pose.b_gyro,
                       imu_yaw=(np.nan if hdg is None else hdg), imu_mag=0.0,
                       uwb_x=fix.xy[0], uwb_y=fix.xy[1], uwb_qf=fix.qf,
                       uwb_fresh=1.0, uwb_anch=4,
                       sig_xy=pose.sig_xy, sig_th=pose.sig_th,
                       # SIL stands in for a mocap: the plant's true pose, logged
                       # but never fed to the controller
                       gt_x=q[0], gt_y=q[1], gt_th=q[2], gt_fresh=1.0,
                       pot1=q[5], pot2=q[6], faults=0, flags=1, isr=120,
                       late_us=abs(rng.normal(0, 60)))
        q = plant.rk4(q, tau, dtp, t)
    rms = _rms(ep_true)
    hdg_rms = math.degrees(_rms(h_err)) if h_err else float("nan")
    if lg:
        ff = feedforward_check(ref, T, mp)
        lg.close(dict(sil=True, sat_frac=round(ctl.sat_frac, 4),
                      tau_a=(None if not np.isfinite(ref.tau_a(T))
                             else round(float(ref.tau_a(T)), 3)),
                      cor1=dict(sup=round(ff["sup"], 3), margin=round(ff["margin"], 3),
                                budget=round(ff["budget"], 3), ok=ff["ok"]),
                      certified=dict(B_e=round(d.ep_ss, 4),
                                     kick=round(d.dtheta_flip, 4))))
    return (rms, ctl.sat_frac, hdg_rms) if want_heading \
        else (rms, ctl.sat_frac)



# The platform of code/params.py, so the regression below keeps checking the
# CONTROLLER against the published simulation whatever robot is configured at
# the top of this file. Do not edit these to match your robot: that is what the
# CONFIG block is for, and changing them here would delete the regression.
_PAPER = dict(M0=90.0, I0=7.5, A0=0.18, L_PIVOT=0.45, B_HALF=0.25, WC_HALF=0.20,
              R_WHEEL=0.10, D_TRAIL=0.045, CP_PATCH=0.012, TAU_MAX=22.0,
              PAYLOAD_X=0.30, PAYLOAD_I=0.2, RHO_TOTAL=0.35, EPS_PSI=0.15,
              EPS_S=0.02, K_X=1.2, K_Y=4.0, K_TH=2.5, K_V=8.0, K_W=8.0,
              MU_B_HAT=0.55, C_RR_HAT=0.015, R_UWB_XY=1e-10, UWB_RATE_HZ=10.0,
              IMU_ENABLE=False, IMU_USE_YAW=False, OMEGA_SOURCE="encoder",
              CTRL_HZ=100.0, TAU_FILT_S=0.050, RAMP_IN_S=1.0,
              OBS_U_MIN=0.05, OBS_INIT="aligned", FRONT_WHEEL_TYPE="caster",
              OBS_ENABLE=True,
              # The TRAJECTORIES the regression drives. These were missing
              # until 2026-09-09, which left a hole: _PAPER pinned the
              # platform, the gains and the friction, so the regression
              # survived a robot change and a gain change - but it drove
              # whatever lemniscate the live config happened to hold against
              # a simulation computed on 2.5 x 1.2 at T = 40 s. Resizing
              # LEMNI_* for the real robot's turning radius therefore made
              # "max deviation from the published simulation" report 16.5 mm
              # and fail, with nothing wrong on either side. The values below
              # are the defaults in code/references_traj.py and
              # code/pulse_shuttle.py; they are the paper's, not this robot's,
              # and must not be edited to match acc_config.
              LEMNI_AX=2.5, LEMNI_AY=1.2, LEMNI_T=40.0,
              SHUTTLE_X0=2.0, SHUTTLE_TREV=8.0,
              START_VMAX=0.7, START_TS=1.0,
              PULSE_VPK=0.5, PULSE_TSW=1.5, PULSE_TAU_A=4.0,
              TRAJ_ORIGIN=(0.0, 0.0), TRAJ_YAW_DEG=0.0)


def _use_paper(**extra):
    """Apply _PAPER (plus overrides) and return the previous values."""
    g = globals()
    keys = dict(_PAPER); keys.update(extra)
    old = {k: g[k] for k in keys}
    g.update(keys)
    return old


def _restore(old):
    globals().update(old)


def selftest(full=False, out_dir=None):
    global MODE, PAYLOAD_KG, MU_B_HAT, C_RR_HAT, R_UWB_XY, OUTPUT_DIR
    saved = (MODE, PAYLOAD_KG, MU_B_HAT, C_RR_HAT, R_UWB_XY, OUTPUT_DIR)
    saved_imu_flags = (IMU_ENABLE, IMU_USE_YAW)
    fails = []

    def chk(name, ok, detail=""):
        print(f"  {'ok  ' if ok else 'FAIL'} : {name}{'  ' + detail if detail else ''}")
        if not ok:
            fails.append(name)

    print("\n=== protocol ===")
    chk("CRC-16/CCITT-FALSE check value", crc16(b"123456789") == 0x29B1,
        f"0x{crc16(b'123456789'):04X}")
    chk("TLM_STATE payload is 96 bytes", S_STATE.size == 96, f"{S_STATE.size}")
    dec = Decoder(); rng = np.random.default_rng(0); sent = []; stream = bytearray()
    for i in range(300):
        mid = int(rng.choice([CMD_TORQUE, TLM_STATE, CMD_PING]))
        pl = (S_STATE.pack(i, i, 1, 0, 0, 0, 0, 0, *([0.0] * 12),
                             12.0, 0.0, 0.0, 1, 2, 0, 0, 0)
              if mid == TLM_STATE else
              S_VEC4.pack(i, 0.0, 1.5, 0.0, 0.0) if mid == CMD_TORQUE else
              struct.pack("<I", i))
        sent.append((mid, i, pl)); stream += frame(mid, i, pl)
    got = [f for j in range(0, len(stream), 7)
           for f in dec.feed(bytes(stream[j:j + 7]))]
    chk("300 frames round-trip through awkward chunking",
        len(got) == len(sent) and all((a[0], a[1], a[2]) == b for a, b in zip(got, sent)),
        f"{len(got)}/{len(sent)}, crc_err={dec.crc_err}")

    print("\n=== link failure handling ===")
    # The reconnect and write-failure paths only ever run when the link is
    # already misbehaving, so on a healthy bench they are never exercised at
    # all - the first real run is a brown-out in a field at 6 am. Drive them
    # against a fake port instead.
    class _FakePort:
        def __init__(self):
            self.rx = bytearray(); self.tx = bytearray()
            self.dead = False; self.wfail = None; self.lk = threading.Lock()
        @property
        def in_waiting(self):
            if self.dead: raise OSError(5, "Input/output error")
            return len(self.rx)
        def read(self, n):
            for _ in range(60):
                if self.dead: raise OSError(5, "Input/output error")
                with self.lk:
                    if self.rx:
                        out = bytes(self.rx[:n]); del self.rx[:len(out)]; return out
                time.sleep(0.001)
            return b""
        def write(self, b):
            if self.wfail: raise self.wfail
            if self.dead: raise OSError(5, "Input/output error")
            self.tx.extend(b); return len(b)
        def close(self): self.dead = True
        def reset_input_buffer(self): self.rx.clear()
        def reset_output_buffer(self): self.tx.clear()
        def feed(self, d):
            with self.lk: self.rx.extend(d)

    _fakes = []
    def _fake_open(_self):
        f = _FakePort(); _fakes.append(f); return f"/dev/fake{len(_fakes)}", f

    def _state(seq, drop=0):
        v = [0] * len(STATE_KEYS)
        v[STATE_KEYS.index("tlm_drop")] = drop
        v[STATE_KEYS.index("v_bus")] = 24.0
        return frame(TLM_STATE, seq, S_STATE.pack(*v))

    _real_open, Mcu._open_port = Mcu._open_port, _fake_open
    try:
        mk = Mcu(); fk = _fakes[0]
        fk.feed(_state(1, drop=7)); time.sleep(0.2)
        chk("the firmware's telemetry-drop counter reaches the Pi",
            mk.latest().valid and mk.latest().tlm_drop == 7,
            f"tlm_drop={mk.latest().tlm_drop}")
        fk.feed(_state(2)); time.sleep(0.05)
        fk.feed(_state(6)); time.sleep(0.1)          # 3,4,5 never arrived
        chk("frames lost in flight are counted as sequence gaps",
            mk.n_miss == 3, f"n_miss={mk.n_miss}")

        # A full write buffer and a vanished device arrive as the same
        # exception type - SerialTimeoutException subclasses OSError - and
        # must not get the same treatment.
        class _WTimeout(OSError): pass
        _WTimeout.__name__ = "SerialTimeoutException"
        fk.wfail = _WTimeout("write timeout")
        for _ in range(MCU_TX_ERR_ABORT + 1):
            mk.send(CMD_PING, struct.pack("<I", 0))
        chk("a slow link is counted, not torn down, and a run of failed "
            "writes reaches the trial's abort threshold",
            mk.s is not None and mk.tx_err_run > MCU_TX_ERR_ABORT,
            f"run={mk.tx_err_run}, threshold={MCU_TX_ERR_ABORT}")

        fk.wfail = OSError(5, "Input/output error")
        mk.send(CMD_PING, struct.pack("<I", 0))
        chk("a vanished device drops the port instead of writing to a dead "
            "descriptor forever", mk.s is None)

        mk._mcu_up_us = 9_000_000                    # the board had been up 9 s
        _end = MONO() + 5.0
        while mk.s is None and MONO() < _end:
            time.sleep(0.02)
        chk("the link reopens by itself after a re-enumeration",
            mk.s is not None and mk.n_reopen >= 1, f"reopen={mk.n_reopen}")
        if mk.s is not None:
            _fakes[-1].feed(frame(TLM_HELLO, 0, S_HELLO.pack(PROTO_VER, 2, 120_000)))
            time.sleep(0.2)
            chk("an MCU uptime that went backwards is reported as a reboot, so "
                "the trial does not carry on with firmware-default parameters",
                mk.mcu_rebooted)
            chk("the error history survives the reopen and the sequence step "
                "across it is not charged as packet loss",
                mk.n_miss == 3, f"n_miss={mk.n_miss}")
        mk.stop.set()
    finally:
        Mcu._open_port = _real_open

    print("\n=== certified constants on the paper's platform (Table I) ===")
    _old = _use_paper()
    _restore_needed = True
    PAYLOAD_KG = 60.0
    d = derive(60.0)
    for nm, got_, want in (("Fbar", d.Fbar, 120.5), ("Mbar", d.Mbar, 59.4),
                           ("B_e", d.ep_ss, 0.270), ("T_f", d.Tf, 0.602),
                           ("kick", d.dtheta_flip, 0.337), ("tau_a*", d.tau_star, 1.76)):
        chk(f"{nm} = {got_:.3f} (paper {want})", abs(got_ - want) < 0.05 * abs(want))

    print("\n=== Corollary 1 pre-flight ===")
    f34 = feedforward_check(build_ref("E4", T=34.0), 34.0, 60.0)
    f13 = feedforward_check(build_ref("E4", T=13.0), 26.0, 60.0)
    chk(f"T=34 s lap certified (budget {f34['budget']:.1f} <= 22)", f34["ok"])
    chk(f"T=13 s lap flagged infeasible (budget {f13['budget']:.1f} > 22)", not f13["ok"])
    _restore(_old)

    print("\n=== experiment drivers ===")
    # Both of these were broken on the single-trial path while --batch looked
    # fine, which is the worst way for them to be wrong: E0 ran for 40 s
    # against a reference that leaves the geofence at 12.4 s, and it ran with
    # the observer seeded from the truth, so it returned a tidy number with
    # the transient it exists to measure already erased.
    _seen = {}
    _RealRobot = Robot

    class _StubRobot:
        def __init__(self, dry=False):
            pass

        def trial(self, exp, tag="", ref=None, duration=None):
            _seen[exp] = (duration, OBS_INIT)
            return ""

        def close(self):
            pass

    _obs_before = OBS_INIT
    globals()["Robot"] = _StubRobot
    try:
        # run_experiment prints a banner and the certified constants per
        # experiment; five of those buried the checks below in noise.
        import contextlib
        import io as _io
        with contextlib.redirect_stdout(_io.StringIO()):
            for _e in EXPERIMENTS:
                run_experiment(_e)
    finally:
        globals()["Robot"] = _RealRobot
    for _e in EXPERIMENTS:
        _mod = exp_module(_e)
        _want = getattr(_mod, "DURATION_S", None)
        if _want is not None:
            chk(f"{_e}: a single trial uses the module's {_want:g} s, not the "
                f"global {DURATION_S:g} s", _seen[_e][0] == _want)
        _ov = dict(getattr(_mod, "OVERRIDES", None) or {})
        if "OBS_INIT" in _ov:
            chk(f"{_e}: OBS_INIT is {_ov['OBS_INIT']!r} inside a single trial",
                _seen[_e][1] == _ov["OBS_INIT"])
    chk(f"OVERRIDES are restored afterwards (OBS_INIT back to "
        f"{_obs_before!r})", OBS_INIT == _obs_before)
    _e0 = exp_module("E0")
    chk(f"E0 fits the geofence: {_e0.run_length():.2f} m of straight line "
        f"inside a {GEOFENCE[1] - GEOFENCE[0]:.1f} m field",
        _e0.run_length() < (GEOFENCE[1] - GEOFENCE[0]) - 0.5)

    print("\n=== EKF ===")

    def _ekf_run(inject_sigma, assumed_var):
        global R_UWB_XY
        R_UWB_XY = assumed_var
        e = Ekf(); rg = np.random.default_rng(0)
        tr = np.zeros(3); er = []
        e.initialise(np.zeros(2), 0.6)              # start 34 deg wrong
        for k in range(3000):
            tr = np.array([tr[0] + 0.6 * math.cos(tr[2]) * .01,
                           tr[1] + 0.6 * math.sin(tr[2]) * .01,
                           wrap(tr[2] + 0.4 * .01)])
            wR = (0.6 + B_HALF * 0.4) / R_WHEEL
            wL = (0.6 - B_HALF * 0.4) / R_WHEEL
            fx = (Fix(0, tr[:2] + rg.normal(0, inject_sigma, 2), 0, 95, 4, k, True)
                  if k % 10 == 0 else None)
            p = e.step(.01, np.array([wR, wL, 0, 0]) + rg.normal(0, .002, 4),
                       None, fx, None)
            if k > 1000:
                er.append(abs(wrap(p.theta - tr[2])))
        return math.degrees(_rms(er))

    matched = _ekf_run(0.30, 0.09)          # R set to the true noise
    chk(f"heading converges from 34 deg to {matched:.1f} deg RMS "
        "with R_UWB_XY matched to a 0.30 m sensor", matched < 6.0)
    good = _ekf_run(0.05, 0.0025)           # a well-sited anchor set
    chk(f"heading {good:.1f} deg RMS at sigma 0.05 m", good < 4.0)
    bad = _ekf_run(0.30, 0.0025)            # R 144x too small in variance
    chk(f"a mis-set R_UWB_XY degrades heading to {bad:.1f} deg "
        "- this is why `uwbnoise` exists", bad > matched)
    R_UWB_XY = saved[4]

    print("\n=== WT901C packet decoding ===")
    def _wt(t, vals):
        p = bytearray([0x55, t])
        for v in list(vals) + [0] * (4 - len(vals)):
            p += struct.pack("<h", int(v))
        p.append(sum(p) & 0xFF)
        return bytes(p)
    im = Imu.__new__(Imu)                      # no hardware, just the parser
    im.on = True; im.kind = "wt901"; im.lock = threading.Lock()
    im.bias = 0.0; im.offset = 0.0; im.aligned = True; im.mag_ref = 0.0
    im.counts = {0x51: 0, 0x52: 0, 0x53: 0, 0x54: 0}
    im.n = im.err = im.n_resync = im.n_mag_rej = 0
    im.wz = im.yaw_raw = im.t_gyro = im.t_yaw = 0.0
    im.rpy = np.zeros(3); im.mag = np.zeros(3); im.buf = bytearray()
    # 1.0 rad/s about z = 57.296 deg/s -> 57.296/2000*32768 counts
    im._packet(_wt(0x52, [0, 0, round(57.29577951 / 2000.0 * 32768)]))
    chk(f"gyro z decodes to {im.wz:.4f} rad/s from a 1.000 rad/s packet",
        abs(im.wz - 1.0) < 1e-3)
    im._packet(_wt(0x53, [0, 0, round(90.0 / 180.0 * 32768)]))
    chk(f"attitude yaw decodes to {math.degrees(im.yaw_raw):.2f} deg "
        "from a 90 deg packet", abs(math.degrees(im.yaw_raw) - 90.0) < 0.02)
    bad = bytearray(_wt(0x52, [0, 0, 100])); bad[10] ^= 0xFF
    good = _wt(0x52, [0, 0, 0])
    im.buf = bytearray(b"\x12\x34" + bytes(bad) + good)
    class _S:
        def read(self, n): return b""
    im.s = _S(); before = im.counts[0x52]
    im._pump()
    chk("a corrupt packet is rejected and the stream resynchronises "
        f"({im.n_resync} resyncs, {im.err} checksum errors)",
        im.counts[0x52] == before + 1 and im.err >= 1)
    im.mag = np.array([100.0, 0.0, 0.0]); im.mag_ref = 100.0
    saved_algo = globals()["IMU_ALGO"]; globals()["IMU_ALGO"] = 9
    ok_clean = im.yaw() is not None
    im.mag = np.array([160.0, 0.0, 0.0])
    ok_dirty = im.yaw() is None
    globals()["IMU_ALGO"] = saved_algo
    chk("the 9-axis magnetic gate passes a clean field and rejects a "
        "60% disturbance", ok_clean and ok_dirty)

    print("\n=== heading source comparison (E2, 60 kg, UWB 0.10 m) ===")
    saved_imu = (globals()["IMU_ENABLE"], globals()["IMU_USE_YAW"],
                 globals()["OMEGA_SOURCE"], globals()["R_UWB_XY"],
                 globals()["IMU_SIL_DRIFT"])
    globals()["IMU_ENABLE"] = True; globals()["OMEGA_SOURCE"] = "gyro"
    globals()["R_UWB_XY"] = 0.01
    res = {}
    for label, use_yaw, drift in (("gyro rate only", False, 0.0),
                                  ("WT901C 6-axis yaw, 3 deg/min", True, 3.0)):
        globals()["IMU_USE_YAW"] = use_yaw; globals()["IMU_SIL_DRIFT"] = drift
        _, _, res[label] = sil_trial("E2", 60.0, "proposed", "", 32.0,
                                     write=False, want_heading=True)
        chk(f"{label:<30} heading RMS = {res[label]:.2f} deg", True)
    chk(f"the fused yaw improves heading by "
        f"{res['gyro rate only'] / max(res['WT901C 6-axis yaw, 3 deg/min'], 1e-9):.1f}x",
        res["WT901C 6-axis yaw, 3 deg/min"] < 0.5 * res["gyro rate only"])
    (globals()["IMU_ENABLE"], globals()["IMU_USE_YAW"], globals()["OMEGA_SOURCE"],
     globals()["R_UWB_XY"], globals()["IMU_SIL_DRIFT"]) = saved_imu

    print("\n=== closed loop vs code/run_all.py (E1, 40 s) ===")
    # simulate.py hands the controller a model degraded by mu_err=25%:
    #   mu_hat = 0.75*mean(0.60,0.50) = 0.4125,  c_rr_hat = 0.75*0.015 = 0.01125
    # code/simulate.py hands the controller a model degraded by mu_err = 25%.
    # The plant keeps the true asymmetric friction (0.60 / 0.50), which Plant
    # applies by default.
    _old = _use_paper(MU_B_HAT=0.4125, C_RR_HAT=0.01125)
    ref_vals = {(0.0, "proposed"): .026, (60.0, "proposed"): .036,
                (0.0, "baseline"): .108, (60.0, "baseline"): .154}
    worst = 0.0
    for (mp, mode), want in ref_vals.items():
        rms, _ = sil_trial("E1", mp, mode, "", 40.0, write=False)
        worst = max(worst, abs(rms - want))
        chk(f"mp={mp:4.0f} kg {mode:<9} RMS |e_p| = {rms:.3f} m (sim {want:.3f})",
            abs(rms - want) < 0.01, f"d={rms-want:+.4f}")
    chk(f"max deviation from the published simulation = {worst*1000:.1f} mm",
        worst < 0.005)
    _restore(_old)
    MODE, PAYLOAD_KG, MU_B_HAT, C_RR_HAT, R_UWB_XY, OUTPUT_DIR = saved
    globals()["IMU_ENABLE"], globals()["IMU_USE_YAW"] = saved_imu_flags

    if full:
        out = out_dir or "/tmp/acc_sil"
        print(f"\n=== full E0-E4 sweep -> {out} ===")
        OUTPUT_DIR = out
        for mp in (0.0, 60.0):
            for mode in ("proposed", "baseline"):
                sil_trial("E1", mp, mode, f"mp{mp:.0f}_{mode}_r0", 40.0, out_dir=out)
        for mode in ("proposed", "baseline"):
            sil_trial("E2", 60.0, mode, f"mp60_{mode}_r0", 32.0, out_dir=out)
        gi = globals()
        gi["OBS_INIT"] = "zero"
        for mp in (0.0, 30.0, 60.0):
            for s0 in (45, 90, 135, 180):
                sil_trial("E0", mp, "proposed", f"mp{mp:.0f}_s{s0}_r0", 8.0,
                          sigma0=math.radians(s0), out_dir=out)
        gi["OBS_INIT"] = "aligned"
        for ta in (1.55, 1.9, 2.3, 3.0, 4.0, 6.0, 8.0, 12.0):
            for mode in ("proposed", "baseline"):
                T = max(8 * ta, 30.0)
                sil_trial("E3", 60.0, mode, f"ta{ta}_{mode}_r0", T,
                          ref=build_ref("E3", tau_a=ta, T_end=T + 5), out_dir=out)
        for lap in (34.0, 13.0):
            sil_trial("E4", 60.0, "proposed", f"T{lap:.0f}_r0",
                      max(1.3 * lap, 26.0), ref=build_ref("E4", T=lap), out_dir=out)
        MODE, PAYLOAD_KG, MU_B_HAT, C_RR_HAT, R_UWB_XY, OUTPUT_DIR = saved
        print(f"\n  now run:  python3 acc_robot.py analyze --data {out}")

    print("\n=== AUTO_ORIGIN: re-anchoring is a rigid motion ===")
    # The whole justification for moving the reference onto the robot is that
    # every quantity E0-E4 measures is invariant under a rotation and a
    # translation of the field frame. Assert that, rather than believing it.
    for _exp, _kw, _T in (("E0", {}, 8.0), ("E1", {}, 40.0), ("E2", {}, 32.0),
                          ("E3", dict(tau_a=2.3, T_end=40.0), 30.0),
                          ("E4", dict(T=34.0), 44.0)):
        r0 = build_ref(_exp, **_kw)
        r1 = build_ref(_exp, **_kw).anchor(3.7, -1.9, math.radians(115.0))
        tt = np.linspace(0.0, _T, 400)
        # 1. the shape is untouched: every pairwise distance is preserved
        P0 = np.array([r0(t)[:2] for t in tt])
        P1 = np.array([r1(t)[:2] for t in tt])
        d0 = np.linalg.norm(P0[1:] - P0[:-1], axis=1)
        d1 = np.linalg.norm(P1[1:] - P1[:-1], axis=1)
        chk(f"{_exp}: anchoring preserves path length",
            float(np.max(np.abs(d0 - d1))) < 1e-9)
        # 2. the profiles the controller and the certificate see are identical
        V0 = np.array([r0(t)[3] for t in tt]); V1 = np.array([r1(t)[3] for t in tt])
        W0 = np.array([r0(t)[4] for t in tt]); W1 = np.array([r1(t)[4] for t in tt])
        chk(f"{_exp}: anchoring leaves v_r, w_r unchanged",
            float(np.max(np.abs(V0 - V1))) < 1e-9
            and float(np.max(np.abs(W0 - W1))) < 1e-9)
        # 3. heading is rotated by exactly the anchor angle, nothing else
        H0 = np.array([r0(t)[2] for t in tt]); H1 = np.array([r1(t)[2] for t in tt])
        chk(f"{_exp}: anchoring rotates the heading rigidly",
            float(np.max(np.abs([wrap(a - b - (H1[0] - H0[0]))
                                 for a, b in zip(H1, H0)]))) < 1e-9)
        # 4. ref(0) really lands where it was told to
        s0 = r1(0.0)
        chk(f"{_exp}: anchor puts ref(0) on the requested pose",
            abs(s0[0] - 3.7) < 1e-9 and abs(s0[1] + 1.9) < 1e-9
            and abs(wrap(s0[2] - math.radians(115.0))) < 1e-9)
        # 5. Corollary 1 does not move. This is the one that would end the
        #    paper if it were false: a certified reference must stay certified
        #    wherever it is put down.
        f0 = feedforward_check(r0, _T, 21.0)
        f1 = feedforward_check(r1, _T, 21.0)
        chk(f"{_exp}: sup|tau_ff| is frame-invariant",
            abs(f0["sup"] - f1["sup"]) < 1e-6,
            f"{f0['sup']:.4f} vs {f1['sup']:.4f}")
        # 6. and the dwell time, which E3 exists to measure
        chk(f"{_exp}: tau_a is frame-invariant",
            (not np.isfinite(r0.tau_a(_T)) and not np.isfinite(r1.tau_a(_T)))
            or abs(r0.tau_a(_T) - r1.tau_a(_T)) < 1e-9)

    # translate-only keeps the configured heading
    r2 = build_ref("E0").anchor(1.0, 2.0)
    chk("anchor(x, y) translates without rotating",
        abs(r2(0.0)[0] - 1.0) < 1e-9 and abs(r2(0.0)[1] - 2.0) < 1e-9
        and abs(wrap(r2(0.0)[2] - math.radians(TRAJ_YAW_DEG))) < 1e-9)

    # the fence gate actually bites, in both directions
    _fence_saved = (GEOFENCE, GEOFENCE_ON)
    try:
        globals()["GEOFENCE"] = (-4.0, 6.0, -3.0, 6.0)
        globals()["GEOFENCE_ON"] = True
        good = build_ref("E0").anchor(2.45, 1.48, math.pi)     # runs to -2.44
        bad = build_ref("E0").anchor(2.45, 1.48, 0.0)          # runs to +7.34
        chk("fence_check passes a reference that fits",
            fence_check(good, 8.0, margin=0.2) == [])
        chk("fence_check catches one that does not",
            len(fence_check(bad, 8.0, margin=0.2)) == 1)
        chk("fence_check is off when GEOFENCE_ON is False",
            (globals().__setitem__("GEOFENCE_ON", False),
             fence_check(bad, 8.0))[1] == [])
    finally:
        globals()["GEOFENCE"], globals()["GEOFENCE_ON"] = _fence_saved

    print("\n=== speed cross-check (UWB witness for the |v| abort) ===")
    class _F:                                   # minimal stand-in for Fix
        def __init__(self, x, y): self.xy = (x, y)
    def _drive(v_true, T=4.0, hz=10.0, sig=math.sqrt(R_UWB_XY), seed=1):
        r = np.random.default_rng(seed)
        u = UwbSpeed(); out = []
        dt = 1.0 / CTRL_HZ; nxt = 0.0
        for k in range(int(T / dt)):
            t = k * dt
            f = None
            if t >= nxt:
                nxt += 1.0 / hz
                f = _F(v_true * t + r.normal(0, sig), r.normal(0, sig))
            u.update(t, f)
            out.append((t, u.value(t)))
        return u, out
    u, out = _drive(0.70)
    got = [v for _, v in out if v is not None]
    chk("UWB speed recovers a 0.70 m/s drive",
        len(got) > 100 and abs(float(np.median(got)) - 0.70) < 0.05,
        f"median {np.median(got):.3f} m/s from {len(got)} samples")
    u, out = _drive(0.0)
    chk("a stationary robot yields no UWB speed rather than noise",
        all(v is None for _, v in out))
    # the scale factor: encoders over-reading by 1.43x must read as 1.43
    u, _ = _drive(0.70)
    u.ratios = []
    for _ in range(200):
        u.note(0.70 * 1.43, 0.70)
    sc, n = u.scale()
    chk("the encoder/UWB ratio reports a 1.43x over-read as 1.43",
        abs(sc - 1.43) < 1e-9, f"{sc:.3f} over n={n}")
    chk("the ratio needs samples before it reports anything",
        not np.isfinite(UwbSpeed().scale()[0]))
    # the supervisor logic itself, as a truth table
    def _abort(v_enc, v_uwb, xcheck=True):
        if not xcheck or v_uwb is None:
            return True
        return v_uwb > SPEED_CONFIRM * V_MAX
    chk("a real runaway still aborts (both sources agree)",
        _abort(1.6, 1.55) is True)
    chk("an over-reading encoder alone does NOT abort",
        _abort(1.6, 0.70) is False)
    chk("no UWB speed means the encoder is believed - fails safe, not open",
        _abort(1.6, None) is True)
    chk("SPEED_XCHECK=False restores the old encoder-only abort",
        _abort(1.6, 0.70, xcheck=False) is True)
    chk("v_uwb is a logged column so the ratio is auditable after the fact",
        "v_uwb" in COLS)

    print("\n=== heading from the UWB track ===")
    # The measurement that replaces "aim the robot and hope". Build a synthetic
    # straight run with a KNOWN heading error and check it is recovered.
    _rng = np.random.default_rng(7)
    def _track(true_th, yaw_err, v=0.7, T=8.0, sig=0.013, back=False):
        tt = np.arange(0.0, T, 0.01)
        sgn = -1.0 if back else 1.0
        d = sgn * v * tt
        ux = d * math.cos(true_th) + _rng.normal(0, sig, tt.size)
        uy = d * math.sin(true_th) + _rng.normal(0, sig, tt.size)
        th = np.full(tt.size, wrap(true_th - yaw_err))
        vv = np.full(tt.size, sgn * v)
        return tt, ux, uy, th, vv

    for _true, _err in ((0.0, math.radians(20)), (math.radians(93), math.radians(-35)),
                        (math.radians(-140), math.radians(5))):
        e, mad, n = track_yaw_error(*_track(_true, _err))
        chk(f"recovers a {math.degrees(_err):+.0f} deg yaw error at heading "
            f"{math.degrees(_true):+.0f} deg",
            n >= TRACK_N_MIN and abs(wrap(e - _err)) < math.radians(1.5),
            f"got {math.degrees(e):+.2f} deg, spread {math.degrees(mad):.2f}, n={n}")
    # driving BACKWARDS must not read as a 180 deg error
    e, mad, n = track_yaw_error(*_track(0.0, math.radians(12), back=True))
    chk("a reversing run is not read as a 180 deg heading error",
        n >= TRACK_N_MIN and abs(wrap(e - math.radians(12))) < math.radians(1.5),
        f"got {math.degrees(e):+.2f} deg")
    # a standstill contributes nothing rather than garbage
    tt, ux, uy, th, vv = _track(0.0, math.radians(20))
    chk("a standstill yields no samples instead of a bogus heading",
        track_yaw_error(tt, ux * 0, uy * 0, th, vv * 0)[2] == 0)
    # a window straddling a reversal is dropped, not averaged through
    tt, ux, uy, th, vv = _track(0.0, 0.0, T=6.0)
    half = tt.size // 2
    ux[half:] = ux[half] - (ux[half:] - ux[half]); vv[half:] *= -1
    e2, _, _ = track_yaw_error(tt, ux, uy, th, vv)
    chk("a reversal inside the window does not corrupt the estimate",
        (not np.isfinite(e2)) or abs(e2) < math.radians(5),
        f"{math.degrees(e2):+.2f} deg" if np.isfinite(e2) else "no samples")
    # noise floor: at the configured sigma the estimate must be usable
    e3, mad3, n3 = track_yaw_error(*_track(math.radians(30), 0.0,
                                           sig=math.sqrt(R_UWB_XY)))
    chk("at the configured UWB sigma the estimate is good to under 1 deg",
        abs(e3) < math.radians(1.0), f"{math.degrees(e3):+.3f} deg, n={n3}")
    # and it degrades LOUDLY, not silently, when the radio is bad
    e4, mad4, n4 = track_yaw_error(*_track(0.0, 0.0, sig=0.30))
    chk("a 0.30 m sigma radio is rejected by the spread gate, not trusted",
        (not np.isfinite(e4)) or mad4 > TRACK_MAD_MAX,
        f"spread {math.degrees(mad4):.1f} deg vs limit "
        f"{math.degrees(TRACK_MAD_MAX):.1f}")

    # the session yaw file round-trips
    _tmp = OUTPUT_DIR
    try:
        globals()["OUTPUT_DIR"] = out_dir or "./data"
        _yaw_state_save(0.4321, "selftest", dict(n=4))
        _o, _a, _src = _yaw_state_load()
        chk("the session yaw offset round-trips through the file",
            _o is not None and abs(_o - 0.4321) < 1e-9 and _a < 60
            and _src == "selftest")
    finally:
        try:
            os.remove(_yaw_state_path())
        except OSError:
            pass
        globals()["OUTPUT_DIR"] = _tmp

    print("\n=== safety invariants (both files) ===")
    # These encode audit findings that were real bugs. Each one is a sequence
    # or a cross-file relationship that no unit test can see, and each one
    # silently breaks the experiment if it regresses.
    import re as _re
    src = open(os.path.abspath(__file__)).read()
    tr = src[src.index("    def trial(self, exp"):src.index("\n    def close(self):",
                                                           src.index("    def trial(self, exp"))]
    cal = src[src.index("def calibrate(rb, what"):src.index("#  ANALYSIS")]

    def _at(pat, hay=tr):
        return hay.find(pat)

    chk("the stop is cleared BEFORE preflight reads the fault word "
        "(otherwise --batch refuses every trial after the first)",
        0 <= _at("self.mcu.estop(False)") < _at("probs = preflight("))
    chk("keepalives go out DURING the post-arm wait, not after it "
        "(any quiet gap after arming trips the MCU watchdog)",
        0 < _at("self.mcu.torque(np.zeros(2))") - _at("self.mcu.arm(True)") < 700
        and _at("while MONO() - t_wait") < _at("self.mcu.torque(np.zeros(2))"))
    chk("a refused arm raises instead of running a silent trial",
        "the MCU did not arm" in tr and "FLAG_ARMED" in tr)
    chk("push_params checks each acknowledgement and refuses non-finite values",
        "refusing to push non-finite parameters" in src
        and "the MCU rejected these parameters" in src)
    # built at runtime so this line does not match itself
    _local_sign = "self." + "sign"
    chk("the encoder and motor signs are pushed to the firmware, not applied "
        "on this side (the firmware's copy is what feeds the back-EMF "
        "feedforward)",
        "P_ENC_SIGN0 + i" in src and src.count(_local_sign) == 0)
    chk("_hold honours Ctrl-C",
        'not _ABORT["flag"]' in src[src.index("def _hold(rb"):][:900])
    chk("the supervisor tests finiteness before any '>' threshold "
        "(NaN > x is False, so a NaN would pass every check)",
        0 <= _at("is not finite") < _at("abs(pose.v) > V_MAX"))
    chk("UWB staleness uses fix_age(), not the EKF's accepted-fix counter",
        "self.uwb.fix_age()" in tr)
    chk("the reference is anchored BEFORE preflight reads it "
        "(otherwise preflight rejects a start the anchoring was about to fix)",
        0 <= _at("self._anchor(ref, pose, exp)") < _at("probs = preflight("))
    chk("the whole anchored path is fence-checked before the motors are armed",
        0 <= _at("fence_check(ref, T") < _at("self.mcu.arm(True)"))
    chk("the IMU is aligned AFTER anchoring, so a rotated reference cannot "
        "feed back into the yaw it was rotated onto",
        0 <= _at("self._anchor(ref, pose, exp)") < _at("self.imu.align("))
    chk("AUTO_ORIGIN='pose' is gated on the yaw being field-referenced",
        "self.imu.field_referenced()" in src
        and "n_align > 0" in src)
    chk("'session' alignment is a no-op after the first trial "
        "(re-pinning the yaw to a reference just rotated onto it pins nothing)",
        'IMU_ALIGN == "session" and self.n_align' in src)
    chk("validate() rejects the circular AUTO_ORIGIN/IMU_ALIGN pair",
        "is circular" in src)
    chk("the yaw offset is corrected AFTER the control loop ends, never "
        "inside it (moving it mid-trial walks the signal E0/E2 measure)",
        0 <= _at("stop = \"; \".join(bad)") < _at("self.imu.nudge("))
    chk("the track correction is gated on sample count AND spread",
        "n < TRACK_N_MIN" in tr and "mad > TRACK_MAD_MAX" in tr)
    chk("`calib heading` refuses to run without a live independent fix",
        "NO LIVE UWB. This routine has nothing to measure" in cal)
    chk("`calib heading` drives both ways so a caster veer cancels",
        '(+1.0, \"FORWARD\"), (-1.0, \"BACK\")' in cal)
    chk("a saved yaw offset past its TTL is refused rather than reused",
        "age > YAW_STATE_TTL_S" in src)
    chk("the |v| supervisor asks the UWB before aborting, and believes the "
        "encoder when the radio cannot answer",
        "SPEED_CONFIRM * V_MAX" in tr and "not SPEED_XCHECK or v_uwb is None" in tr)
    chk("the speed cross-check cannot suppress the geofence or e_p aborts",
        0 <= _at("cl.ep > EP_MAX") and 0 <= _at("geofence breach")
        and "v_uwb" not in tr[_at("geofence breach"):_at("geofence breach") + 200])
    chk("no calibration routine prompts while armed",
        len(_re.findall(r"(?<!_ask\(rb, )\binput\(", cal)) == 0)
    chk("_hold sends a keepalive when it has no command of its own",
        "rb.mcu.duty(zero)" in src)

    fw_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "acc_firmware.c")
    if os.path.exists(fw_path):
        fw = open(fw_path).read()
        chk("firmware: clearing faults also clears the sticky encoder flags "
            "(else the fault re-latches every tick and the board never arms)",
            "enc_clear_faults();" in
            fw[fw.index("static void ctl_estop(int engage)\n{"):][:900])
        chk("firmware: the ISR overrun is queued in sfy_pending, not written "
            "straight to CTL.faults where the next tick overwrites it",
            "sfy_pending |= FAULT_OVERRUN" in fw)
        chk("firmware: overcurrent is only evaluated with the bridges live",
            "m < CFG_NUM_MOTORS && mot_enabled" in fw)
        chk("firmware: arming checks the bus voltage instead of latching a "
            "tick later", "if (!bus_ok())" in fw)
        chk("firmware: non-finite commands are rejected at the link",
            "command rejected: value not finite" in fw)
        chk("firmware: mot_write guards the compare register against NaN",
            "if (!ACCEPT(duty, -1.5f, 1.5f)) duty = 0.0f;" in fw)
        chk("firmware: every PARAM_SET is range-checked",
            fw.count("ACCEPT(v,") >= 15)
        mo = _re.search(r"#define CFG_WHEEL_OMEGA_MAX\s+([0-9.]+)f", fw)
        if mo:
            fw_lim = float(mo.group(1))
            worst = (V_MAX + B_HALF * W_MAX) / R_WHEEL
            chk(f"the Pi's limits nest inside the firmware's overspeed trip: "
                f"worst case {worst:.1f} rad/s vs {fw_lim:.0f} "
                f"({fw_lim / worst:.2f}x margin)", fw_lim > 1.25 * worst)
            chk("CFG_WHEEL_OMEGA_MAX_HINT matches the firmware",
                abs(CFG_WHEEL_OMEGA_MAX_HINT - fw_lim) < 1e-6)

        # --- the link, both ends -------------------------------------------
        # These two files agree on a byte layout and a version number, and
        # nothing but agreement makes them work. A drift here is currently
        # caught by the handshake - on the robot, after a reflash, in a field.
        mo = _re.search(r"#define PROTOCOL_VERSION\s+(\d+)", fw)
        chk("the protocol version matches the firmware "
            f"(Pi v{PROTO_VER}, MCU v{mo.group(1) if mo else '?'})",
            bool(mo) and int(mo.group(1)) == PROTO_VER)
        st_decl = fw[fw.index("typedef struct {\n  uint32_t t_mcu_us"):]
        st_decl = st_decl[:st_decl.index("} msg_state_t;")]
        chk("msg_state_t ends with link_errors then telem_dropped, in the "
            "order STATE_KEYS unpacks them",
            st_decl.index("uint16_t link_errors") <
            st_decl.index("uint16_t telem_dropped")
            and STATE_KEYS[-2:] == ("link_err", "tlm_drop"))
        chk(f"the state frame is {S_STATE.size} bytes on both sides",
            f"sizeof(msg_state_t) == {S_STATE.size}" in fw)
        chk("firmware: overrun detection is OFF on the DMA'd RX (an overrun "
            "the DMA already won must not flush the telemetry ring)",
            "UART_ADVFEATURE_OVERRUN_DISABLE" in fw
            and "UART_ADVFEATURE_DMA_ENABLEONRXERROR" in fw)
        chk("firmware: the error path only rebuilds the link when the RX DMA "
            "actually stopped", "hdma_rx.State != HAL_DMA_STATE_BUSY" in fw)
        chk("firmware: telemetry is skipped rather than queued when the TX "
            "ring is deep, so the Pi's newest state stays newest",
            "tx_pending() > TX_HIGH_WATER" in fw
            and "st.telem_dropped = telem_dropped;" in fw)
    else:
        print("  --   : acc_firmware.c not alongside; firmware invariants skipped")

    # --- the Pi's side of the link ------------------------------------------
    rx = src[src.index("    def _rx(self):"):src.index("    def _dispatch(self")]
    chk("the RX loop wakes on the byte, not on a timer (read(4096) against a "
        "short timeout returns when the timer expires, and charges the wait "
        "to st.age)",
        "in_waiting" in rx and ".read(4096)" not in rx)
    chk("a dead port is handed to the reconnect path instead of being retried "
        "on the same descriptor forever",
        "_drop_link(" in rx and "_relink()" in rx)
    chk("every reader thread leaves the control loop's real-time class "
        "(threads inherit SCHED_FIFO and the isolated CPU from their creator)",
        src.count("io_thread_setup(") >= 5)   # the def plus four call sites
    chk("the port is opened exclusively, so a second reader cannot silently "
        "split the byte stream", "exclusive=bool(MCU_EXCLUSIVE)" in src)
    chk("a failed write is counted and can abort the trial, not swallowed",
        "self.n_tx_err += 1" in src
        and "MCU_TX_ERR_ABORT" in tr)
    chk("the write timeout is under one control tick",
        MCU_WRITE_TIMEOUT_S < 1.0 / CTRL_HZ,
        f"{MCU_WRITE_TIMEOUT_S * 1e3:.0f} ms vs a {1e3 / CTRL_HZ:.0f} ms tick")
    chk("a mid-trial MCU reset aborts the trial rather than driving on "
        "firmware-default parameters", "self.mcu.mcu_rebooted" in tr)

    print("\n=== this robot's certified constants (informational) ===")
    for mp in sorted({0.0, float(PAYLOAD_KG)} |
                     {float(v) for s in SWEEP.values()
                      for v in s.get("payload_kg", ())}):
        dd = derive(mp)
        print(f"  payload {mp:4.0f} kg: Fbar {dd.Fbar:6.2f} N  Mbar {dd.Mbar:6.2f} N m  "
              f"B_e {dd.ep_ss:.3f} m  T_f {dd.Tf:.3f} s  kick {dd.dtheta_flip:.3f} rad  "
              f"tau_a* {dd.tau_star:.2f} s")
    print("  (these come from the CONFIG block, not the paper; `check` validates them)")

    print("\n" + "=" * 62)
    print(f"  {'SELF-TEST FAILED: ' + ', '.join(fails) if fails else 'ALL SELF-TESTS PASSED'}")
    print("=" * 62)
    return 1 if fails else 0


# =============================================================================
#  SMOKE TESTS AND THE COMMAND LINE
# =============================================================================
def cmd_check():
    probs = validate()
    for p in probs:
        print(("  [config] " if p.startswith("WARN") else "  [config ERROR] ") + p)
    hard = [p for p in probs if not p.startswith("WARN")]
    if not probs:
        print("  configuration is clean")
    # The payloads the sweeps actually use, not a hard-coded 60 kg: the
    # certified constants are worth printing for the conditions that will be
    # run, and a stale number here is how a bound gets quoted for a payload
    # nobody ever put on the robot.
    sweep_pay = {float(v) for s in SWEEP.values()
                 for v in s.get("payload_kg", ())}
    for mp in sorted({0.0, float(PAYLOAD_KG)} | sweep_pay):
        print(f"\n  --- certified constants, payload {mp:g} kg, mode {MODE} ---")
        print(derive(mp).summary())

    d = derive()
    i_full = TAU_MAX / max(MOTOR_KT * GEAR_RATIO * GEAR_ETA, 1e-9)
    bemf = MOTOR_KE * V_MAX / max(R_WHEEL, 1e-9) * GEAR_RATIO
    print("\n  --- drivetrain and geometry ---")
    print(f"    encoder CPR    = {d.cpr:.0f} counts per WHEEL rev "
          f"({ENC_PPR} PPR x{ENC_QUAD} x gear {GEAR_RATIO:g})")
    print(f"    resolution     = {2 * math.pi / d.cpr * R_WHEEL * 1000:.3f} mm of "
          f"travel per count")
    print(f"    rear track     = {2 * B_HALF:.3f} m   caster spacing "
          f"{2 * WC_HALF:.3f} m   wheelbase {L_PIVOT:.3f} m")
    print(f"    torque ceiling = {I_MAX * MOTOR_KT * GEAR_RATIO * GEAR_ETA:.1f} N m "
          f"from I_MAX;  TAU_MAX is set to {TAU_MAX:.1f} N m")
    print(f"    voltage budget = {MOTOR_R * i_full:.1f} V resistive + {bemf:.1f} V "
          f"back-EMF = {MOTOR_R * i_full + bemf:.1f} V of "
          f"{0.95 * V_BUS:.1f} V usable")
    print(f"    spin in place  = {V_MAX / B_HALF:.2f} rad/s at V_MAX "
          f"(W_MAX is {W_MAX})")
    return 1 if hard else 0


def link_report():
    """Everything about the Pi's serial setup that can break the STM32 link.

    Returns (problems, warnings). This exists because every one of these
    failures presents identically at the application layer - a handshake that
    times out, or telemetry full of CRC errors - and none of them is visible
    from inside pyserial.
    """
    bad, warn = [], []

    model = ""
    for f in ("/proc/device-tree/model", "/sys/firmware/devicetree/base/model"):
        try:
            with open(f, "rb") as fh:
                model = fh.read().decode("ascii", "replace").strip("\0").strip()
            break
        except OSError:
            pass
    print(f"  host      : {model or 'unknown (not a Raspberry Pi?)'}")
    try:
        with open("/etc/os-release", encoding="utf-8") as fh:
            osr = dict(l.strip().split("=", 1) for l in fh if "=" in l)
        print(f"  os        : {osr.get('PRETTY_NAME', '?').strip(chr(34))}")
    except OSError:
        pass

    print("  ports     :")
    print(_port_inventory())

    # -- the port we would actually use --------------------------------------
    try:
        port = resolve_port(MCU_PORT, MCU_HINT, serial_no=MCU_SERIAL)
    except Exception as e:
        # We ARE the full picture; drop the pointer back to ourselves.
        bad.append(str(e).split("\nRun `python3")[0].rstrip())
        return bad, warn
    real = os.path.realpath(port)
    print(f"  selected  : {port}\n              -> {real}")

    # -- ownership and permissions -------------------------------------------
    try:
        import grp
        st = os.stat(real)
        grp_name = grp.getgrgid(st.st_gid).gr_name
        print(f"  perms     : mode {st.st_mode & 0o777:03o}  group {grp_name}")
        if not os.access(real, os.R_OK | os.W_OK):
            bad.append(f"no read/write access to {real}. Add yourself to the "
                       f"{grp_name!r} group and log out and back in:\n"
                       f"      sudo usermod -aG {grp_name} $USER")
        elif st.st_gid not in os.getgroups() and st.st_uid != os.getuid():
            warn.append(f"you are not in the {grp_name!r} group; access works "
                        "only because the mode bits are loose.")
    except Exception as e:
        warn.append(f"could not stat {real}: {e}")

    # -- somebody else holding it --------------------------------------------
    holder = _port_holder(real)
    if holder:
        bad.append(f"{holder} already has {real} open. Two readers split the "
                   "byte stream between them, which shows up as a flood of CRC "
                   "errors rather than as an error. Close it, or check for a "
                   "stale `screen`/`minicom`.")

    # -- ModemManager --------------------------------------------------------
    mm = _procs_named("ModemManager")
    if mm:
        installed = os.path.exists("/etc/udev/rules.d/99-acc-serial.rules")
        (warn if installed else bad).append(
            f"ModemManager is running (pid {mm[0][0]})"
            + (" and the udev rule is installed, so it should be ignoring the "
               "port - but confirm with:\n"
               "      udevadm info -q property -n " + real +
               " | grep ID_MM"
               if installed else
               ".\n    On Bookworm it probes every new CDC-ACM device with AT "
               "commands for several seconds after it enumerates, which is\n"
               "    exactly when this program handshakes. It runs as root, so "
               "exclusive=True does not stop it. Install the udev rule:\n"
               "      python3 acc_robot.py linkcheck --write-udev\n"
               "    or, if the Pi has no modem at all:\n"
               "      sudo systemctl disable --now ModemManager"))

    # -- brltty --------------------------------------------------------------
    if _procs_named("brltty"):
        warn.append("brltty is running. It claims CH340 and CP2102 adapters "
                    "for about five seconds after they appear, which is the "
                    "WT901C IMU, not this link:\n      sudo apt purge brltty")

    # -- USB autosuspend -----------------------------------------------------
    dev = os.path.basename(real)
    ctl = os.path.realpath(f"/sys/class/tty/{dev}/device/../power/control")
    try:
        with open(ctl, encoding="utf-8") as fh:
            v = fh.read().strip()
        print(f"  autosusp  : {v}")
        if v != "on":
            warn.append(f"USB autosuspend is enabled for {dev}. The first "
                        "transfer after an idle gap then costs tens of "
                        "milliseconds, which lands as a telemetry stall "
                        "between trials. The udev rule pins it to 'on'.")
    except OSError:
        pass                       # a GPIO UART has no USB power node

    # -- GPIO UART specifics (Pi 5 / RP1) ------------------------------------
    if dev.startswith("ttyAMA") or dev.startswith("ttyS"):
        print("  link type : GPIO UART (no ST-LINK in the path - good)")
        try:
            with open("/boot/firmware/cmdline.txt", encoding="utf-8") as fh:
                cl = fh.read()
            if "console=serial0" in cl or f"console={dev}" in cl:
                bad.append("the kernel console is on this UART: it will print "
                           "boot messages into your frame stream and a getty "
                           "will fight you for the port. Remove "
                           "`console=serial0,115200` from "
                           "/boot/firmware/cmdline.txt.")
        except OSError:
            pass
        try:
            with open("/boot/firmware/config.txt", encoding="utf-8") as fh:
                cfg = fh.read()
            if "dtparam=uart0" not in cfg and "enable_uart=1" not in cfg:
                warn.append("neither `dtparam=uart0=on` nor `enable_uart=1` is "
                            "in /boot/firmware/config.txt. On a Pi 5 the "
                            "GPIO14/15 UART is RP1 uart0 and needs "
                            "`dtparam=uart0=on`; /dev/ttyAMA10 is the debug "
                            "connector, not this one.")
        except OSError:
            pass
        if _procs_named("agetty", "getty"):
            warn.append("a getty is running; make sure it is not on this port "
                        "(`sudo systemctl disable --now serial-getty@"
                        f"{dev}.service`).")
    else:
        print("  link type : USB CDC-ACM via the ST-LINK bridge")
        est = (S_STATE.size + 10) * MCU_TELEM_HZ
        print(f"  budget    : {MCU_TELEM_HZ:.0f} Hz telemetry ~= {est/1000:.1f} "
              f"kB/s, {100.0*est/(MCU_BAUD/10.0):.0f}% of the {MCU_BAUD} baud "
              f"UART")
        if MCU_TELEM_HZ > 250:
            warn.append(f"MCU_TELEM_HZ={MCU_TELEM_HZ} over the ST-LINK/V2-1 "
                        "VCP. The UART carries it; the bridge is an STM32F103 "
                        "with a small ring and it is what drops bytes first. "
                        "If `mcu` shows miss/crc climbing, drop to 200 Hz or "
                        "move to the GPIO UART.")

    # -- scheduling ----------------------------------------------------------
    io_cpus = set(int(c) for c in IO_THREAD_CPUS) if IO_THREAD_CPUS else \
        (_ALL_CPUS - set(int(c) for c in (CPU_AFFINITY or [])))
    print(f"  cpus      : control {sorted(CPU_AFFINITY or [])}  "
          f"io {sorted(io_cpus) or sorted(_ALL_CPUS)}")
    if SCHED_FIFO and not io_cpus:
        warn.append(f"CPU_AFFINITY={CPU_AFFINITY} leaves no other core for the "
                    "reader threads, so they share the isolated one with the "
                    "control loop. Set IO_THREAD_CPUS explicitly.")
    return bad, warn


def probe_bytes(port, seconds=2.5):
    """Open the port and just look. Is ANYTHING coming out of the MCU?

    This separates the three failures that all present as "no TLM_HELLO":
    nothing arrives at all (the firmware is not transmitting - most often it
    never reached uart_init, because that call is sixth in main() and every
    init before it can die()); bytes arrive but never form a frame (baud or
    protocol mismatch); or frames arrive and the problem is elsewhere.
    """
    ser = _serial()
    try:
        try:
            sp = ser.Serial(port, MCU_BAUD, timeout=0.2,
                            exclusive=bool(MCU_EXCLUSIVE))
        except TypeError:
            sp = ser.Serial(port, MCU_BAUD, timeout=0.2)
    except Exception as e:
        return None, f"could not open it: {e}"
    dec = Decoder(); n = 0; ids = set()
    try:
        sp.reset_input_buffer()
        # Ask, in case the firmware is up but only answers when spoken to.
        try:
            sp.write(frame(CMD_HELLO, 0, S_HELLO.pack(PROTO_VER, 0, 0)))
            if MCU_WRITE_FLUSH:
                sp.flush()
        except Exception:
            pass
        end = MONO() + seconds
        while MONO() < end:
            k = sp.in_waiting
            chunk = sp.read(k if k else 1)
            n += len(chunk)
            for mid, _seq, _pl in dec.feed(chunk):
                ids.add(mid)
    finally:
        try:
            sp.close()
        except Exception:
            pass
    return (n, dec, ids), None


def _probe_verdict(n, dec, ids):
    """Turn the probe's counts into the one sentence worth reading."""
    if n == 0:
        return "FAIL", (
            "the port opens but the STM32 sent NOTHING in "
            f"{2.5:.1f} s.\n"
            "    The Pi side is fine - this is the board not transmitting. In "
            "order of likelihood:\n"
            "      1. The firmware died during init. uart_init() is the SIXTH "
            "call in main(), after\n"
            "         clock/gpio/timebase/encoder/pwm/adc, and every one of "
            "those can call die() -\n"
            "         which spins forever with interrupts off, so PD8/PD9 are "
            "never switched to\n"
            "         USART3 and the board is silent for good. LOOK AT LD3 "
            "(red, PB14): a fast\n"
            "         steady blink is exactly that. LD1 (green, PB0) at a "
            "clean 1 Hz means the main\n"
            "         loop is running and the fault is further down.\n"
            "      2. acc_firmware.c was never flashed, so the board is running "
            "whatever demo it\n"
            "         shipped with. Press the black RESET button while "
            "watching this port: the\n"
            "         firmware announces itself at boot, so zero bytes after a "
            "reset means it is\n"
            "         not the code running.\n"
            "      3. The ST-LINK's USART3 solder bridges to PD8/PD9 are open. "
            "Check UM1974 and\n"
            "         the MB1137 schematic for your board revision - the SB "
            "numbers differ between\n"
            "         revisions, so read them off your own schematic rather "
            "than a forum post.")
    if not dec.ok:
        return "FAIL", (
            f"{n} bytes arrived but not one valid frame "
            f"({dec.crc_err} CRC, {dec.cobs_err} COBS).\n"
            "    The board IS transmitting, so the wiring and the solder "
            "bridges are fine. That\n"
            f"    leaves the baud rate - confirm CFG_LINK_BAUD in "
            f"acc_firmware.c is {MCU_BAUD}, and\n"
            "    note that an ST-LINK/V2-1 with old firmware is unreliable "
            "this far above 115200.\n"
            "    Try both ends at 115200; if that fixes it, upgrade the "
            "ST-LINK with STSW-LINK007.")
    names = {TLM_STATE: "TLM_STATE", TLM_PARAM: "TLM_PARAM", TLM_PONG: "TLM_PONG",
             TLM_TEXT: "TLM_TEXT", TLM_HELLO: "TLM_HELLO"}
    seen = ", ".join(sorted(names.get(i, hex(i)) for i in ids))
    if TLM_HELLO not in ids:
        # We sent a CMD_HELLO at the top of the probe and the MCU is plainly
        # transmitting, so silence to a question it always answers means the
        # question never arrived.
        return "FAIL", (
            f"ONE-WAY LINK. {n} bytes and {dec.ok} good frames came back "
            f"({seen}), so MCU -> Pi is\n"
            "    healthy - but a CMD_HELLO went out and drew no TLM_HELLO, and "
            "the firmware answers that\n"
            "    one unconditionally, before it even checks the protocol "
            "version. So Pi -> MCU is dead.\n"
            "\n"
            "    The receive half of the link is PD9 (USART3_RX); PD8 (TX) is "
            "proven good by the frames\n"
            "    above. Check, in this order:\n"
            "      1. LD1 green (PB0) at a clean 1 Hz? Telemetry is queued by "
            "the 1 kHz control ISR, so\n"
            "         frames arriving prove only that the ISR runs. LD1 is "
            "toggled by the MAIN loop, and\n"
            "         so is link_poll(), which is what drains the RX DMA. No "
            "LD1 blink with telemetry\n"
            "         still flowing means the main loop is wedged, not that "
            "the wire is bad.\n"
            "      2. LD2 blue (PB7) should flicker while this program writes. "
            "It is driven from\n"
            "         rx_count, so a dark LD2 confirms nothing is reaching the "
            "MCU's decoder.\n"
            "      3. The ST-LINK's TX -> PD9 solder bridge. TX and RX go "
            "through SEPARATE bridges, so\n"
            "         one open bridge gives exactly this one-way behaviour. "
            "Read the SB numbers off the\n"
            "         MB1137 schematic for your board revision. To test them "
            "without a scope: HOLD THE\n"
            "         BLACK RESET BUTTON DOWN (this matters - it puts PD8 in "
            "high-Z so the MCU's driver\n"
            "         is not fighting the ST-LINK's), jumper PD8 to PD9 on the "
            "ST-morpho header, then\n"
            "         write to the port and read it back. Bytes returning "
            "means both bridges are good\n"
            "         and the fault is in the firmware; nothing returning "
            "means a bridge is open.")
    return "OK", f"{n} bytes, {dec.ok} good frames ({seen})"


def cmd_linkcheck(write_udev=False):
    print("\n  ---- serial link environment ----")
    try:
        bad, warn = link_report()
    except Exception as e:
        print(f"  linkcheck itself failed: {e}")
        return 1
    # Environment aside: is the board actually saying anything?
    try:
        port = resolve_port(MCU_PORT, MCU_HINT, serial_no=MCU_SERIAL)
    except Exception:
        port = None
    if port and not any("already has" in b for b in bad):
        print("\n  ---- is the STM32 transmitting? ----")
        res, err = probe_bytes(port)
        if err:
            bad.append(err)
        else:
            sev, msg = _probe_verdict(*res)
            if sev == "FAIL":
                bad.append(msg)
            else:
                print(f"  {msg}")
    for w in warn:
        print(f"\n  WARN  {w}")
    for b in bad:
        print(f"\n  FAIL  {b}")
    if write_udev:
        out = os.path.abspath("99-acc-serial.rules")
        with open(out, "w", encoding="utf-8") as fh:
            fh.write(UDEV_RULES)
        print(f"\n  wrote {out}\n"
              "  sudo cp 99-acc-serial.rules /etc/udev/rules.d/\n"
              "  sudo udevadm control --reload-rules && sudo udevadm trigger\n"
              "  then REPLUG the STM32.")
    elif any("udev" in x for x in bad + warn):
        print("\n  `python3 acc_robot.py linkcheck --write-udev` writes the "
              "rule file next to this script.")
    if not bad and not warn:
        print("\n  nothing wrong with the Pi's serial setup.")
    return 1 if bad else 0


def cmd_mcu(seconds):
    # The environment check first: every failure below this line has the same
    # symptom, and only this tells them apart.
    cmd_linkcheck()
    print()
    with Mcu() as m:
        print("  port:", m.port); print("  hello:", m.handshake()); m.push_params()
        m.drain_text()
        end = MONO() + seconds
        rx0, ok0 = m.n_rx, m.dec.ok
        while MONO() < end:
            m.service(); s = m.latest()
            print(f"\r  enc={s.enc[:2].astype(int)} w={np.round(s.w[:2],2)} "
                  f"v_bus={s.v_bus:5.2f} mode={s.mode} "
                  f"faults={fault_str(s.faults)} isr={s.isr/10:.1f}%  "
                  f"{m.stats()}   ", end="")
            time.sleep(0.05)
        print("\n ", m.stats())
        m.drain_text()

        # Loss accounting. Ask for MCU_TELEM_HZ, count what arrived, and say
        # which end lost the difference - the MCU declining to build frames
        # (backpressure), or the bridge/Pi dropping them (a link that cannot
        # carry the rate).
        st = m.latest()
        got = m.n_rx - rx0
        want = MCU_TELEM_HZ * seconds
        print(f"\n  telemetry : asked {MCU_TELEM_HZ:.0f} Hz, got "
              f"{got/max(seconds,1e-9):.0f} Hz  ({100.0*got/max(want,1):.0f}%)")
        if st.tlm_drop:
            print(f"  MCU-side  : {st.tlm_drop} frames never built - its TX "
                  "ring was deep, so the link is slower than MCU_TELEM_HZ")
        if m.n_miss:
            print(f"  in flight : {m.n_miss} frames left the MCU and did not "
                  "arrive - the ST-LINK bridge or the Pi lost them")
        if m.dec.crc_err or m.dec.cobs_err:
            print(f"  corrupted : {m.dec.crc_err} CRC + {m.dec.cobs_err} COBS "
                  "- electrical, a baud mismatch, or a second reader on the "
                  "port")
        if st.link_err:
            print(f"  MCU RX    : {st.link_err} frames the MCU itself rejected "
                  "- the Pi -> MCU direction is damaged too")
        if got < 0.9 * want:
            print("\n  Losing more than 10%. In order of likelihood: another "
                  "process on the port (linkcheck says), ModemManager, then\n"
                  "  the ST-LINK/V2-1 bridge simply not keeping up - lower "
                  "MCU_TELEM_HZ, or move to the GPIO UART (CFG_LINK_UART =\n"
                  "  LINK_USART6_HDR in acc_firmware.c, MCU_PORT=\"/dev/ttyAMA0\" "
                  "here).")
    return 0


def cmd_uwb(seconds):
    with Uwb() as u:
        print("  health:", u.health())
        end = MONO() + seconds; n = 0; first = None
        while MONO() < end:
            f = u.position(0.0)
            if f:
                n += 1; first = first or f.t
                h = u.heading()
                print(f"\r  n={n:4d} rate={n/max(f.t-first,1e-3):5.2f}Hz "
                      f"xy=({f.xy[0]:7.3f},{f.xy[1]:7.3f}) z={f.z:6.3f} "
                      f"qf={f.qf:3d} anch={f.n_anch} "
                      f"hdg={'--' if h is None else f'{math.degrees(h):6.1f}deg'}  ",
                      end="")
            time.sleep(0.005)
        hh = u.health()
        print("\n  health:", hh)
        if n == 0:
            _uwb_diagnose(hh)
    return 0


def _uwb_diagnose(h):
    """Say WHICH of the silent failures this is, instead of printing a row of
    zeroes and leaving it to the reader."""
    print("\n  no fixes. Reading the counters above:")
    if not h.get("on"):
        print("  * UWB_ENABLE is False, or the tag never opened.")
        return
    if h.get("err"):
        print(f"  * the reader thread is throwing: {h['err']}")
    if h.get("bytes", 0) == 0:
        print("  * bytes=0: the port never said one word. That is not the")
        print("    location engine, it is the link. Check you have the right")
        print("    device (linkcheck), that no screen/minicom still holds it,")
        print("    and that ModemManager is not probing it (linkcheck")
        print("    --write-udev writes the ignore rules).")
    elif h.get("lines", 0) == 0:
        print(f"  * bytes={h['bytes']} but lines=0: the board is talking and")
        print("    it is not streaming positions. Last line it sent:")
        print(f"      {h.get('last','')!r}")
        if "@\x01" in str(h.get("last", "")):
            print("    That is 40 01 xx, a TLV return code: the board is in")
            print("    the BINARY API, not the shell. Run dwm1001_test.py.")
        else:
            print("    In a terminal: two CRs for the prompt, then `lep`. If")
            print("    that streams, the tag is fine and the fault is here.")
    elif h.get("rejected_qf", 0) > 0 and h.get("bad", 0) == 0:
        print(f"  * every fix was rejected on quality (QF_MIN={QF_MIN}).")
        print("    `la` should list every anchor; check line of sight.")
    elif h.get("bad", 0) > 0:
        print(f"  * {h['bad']} lines arrived but would not parse. Last one:")
        print(f"      {h.get('last','')!r}")


def cmd_uwbnoise(seconds):
    print(f"  Logging {seconds:.0f} s. KEEP THE ROBOT COMPLETELY STILL.")
    rows = []
    with Uwb() as u:
        t0 = MONO()
        while MONO() - t0 < seconds:
            f = u.position(0.0)
            if f:
                rows.append((f.t - t0, f.xy[0], f.xy[1], f.z, f.qf, f.n_anch))
                if len(rows) % 25 == 0:
                    el = MONO() - t0
                    print(f"\r  {el:5.0f}/{seconds:.0f}s n={len(rows):5d} "
                          f"rate={len(rows)/max(el,1e-3):5.2f}Hz  ", end="")
            time.sleep(0.005)
    print()
    if len(rows) < 20:
        print("  too few fixes; check the anchors and that the board is a TAG")
        return 1
    d = np.asarray(rows); t, x, y, z, qf = d[:, 0], d[:, 1], d[:, 2], d[:, 3], d[:, 4]
    sx, sy = x.std(ddof=1), y.std(ddof=1)
    s = math.sqrt(0.5 * (sx**2 + sy**2))
    print("=" * 62)
    print(f"  fixes {len(t)} over {t[-1]-t[0]:.0f} s, rate {len(t)/(t[-1]-t[0]):.2f} Hz")
    print(f"  mean ({x.mean():+.4f}, {y.mean():+.4f}) m")
    print(f"  sigma  x {sx:.4f}  y {sy:.4f}  z {z.std(ddof=1):.4f}  -> sigma_xy {s:.4f} m")
    print(f"  95% radius {np.percentile(np.hypot(x-x.mean(), y-y.mean()), 95):.4f} m")
    print(f"  quality factor  min {qf.min():.0f}  median {np.median(qf):.0f}")
    h = len(t)//2
    print(f"  drift between record halves "
          f"{math.hypot(x[h:].mean()-x[:h].mean(), y[h:].mean()-y[:h].mean()):.4f} m")
    print(f"\n  R_UWB_XY = {s**2:.5f}       # ({s:.3f} m)^2")
    print(f"  QF_MIN   = {max(int(np.percentile(qf,5))-5,0)}")
    print("\n  verdict:")
    if s <= 0.05:
        print("    GOOD - E1 can show roughly the paper's 4x improvement.")
    elif s <= 0.10:
        print("    MARGINAL - expect ~2x on E1 and ~40% motor saturation.")
        print("    Improve the anchor geometry, or add an independent reference.")
    else:
        print("    NOT SUFFICIENT - E1 cannot distinguish proposed from baseline.")
        print("    Fix the anchors before running the campaign.")
    if s > 0.05:
        print("    E0/E2 need GT_ENABLE regardless (see section F of the header).")
    print("=" * 62)
    return 0


def cmd_imu(seconds):
    """Smoke test + the two sign checks that decide whether the data is usable."""
    with Imu() as g:
        print("  health:", g.health())
        if g.kind == "wt901":
            g.align(0.0)                      # zero the yaw where it stands now
            print("\n  ROTATE THE ROBOT COUNTER-CLOCKWISE (viewed from above).")
            print("  Both wz and yaw must go POSITIVE. If wz is wrong, flip")
            print("  IMU_GZ_SIGN; if only yaw is wrong, flip IMU_YAW_SIGN.\n")
        integ = 0.0; tp = MONO(); end = MONO() + seconds
        n0 = dict(g.counts); t0 = MONO()
        while MONO() < end:
            now = MONO(); w = g.omega_z()
            if w is not None:
                integ += w * (now - tp)
            tp = now
            y = g.yaw()
            print(f"\r  wz={0.0 if w is None else w:+7.4f} rad/s  "
                  f"integrated={math.degrees(integ):+8.2f} deg  "
                  f"yaw={'--' if y is None else f'{math.degrees(y):+8.2f} deg'}  "
                  f"|B|={np.linalg.norm(g.mag):6.0f}   ", end="")
            time.sleep(0.02)
        el = MONO() - t0
        print()
        if g.kind == "wt901":
            print("  packet rates over the window:")
            names = {0x51: "acceleration", 0x52: "angular velocity",
                     0x53: "attitude angle", 0x54: "magnetic field"}
            for k, nm in names.items():
                r = (g.counts[k] - n0.get(k, 0)) / max(el, 1e-3)
                flag = ""
                if k in (0x52, 0x53) and r < 0.7 * IMU_RATE_HZ:
                    flag = "   <-- BELOW TARGET: raise IMU_BAUD or lower IMU_RATE_HZ"
                print(f"    0x{k:02X} {nm:<18} {r:6.1f} Hz{flag}")
            print(f"    resyncs {g.n_resync}, checksum errors {g.err}")
        drift = math.degrees(integ)
        print(f"\n  gyro drift over {seconds:.0f} s while stationary: "
              f"{drift:+.2f} deg   (want < 1 deg; that is "
              f"{abs(drift) / max(seconds, 1e-3) * 60:.1f} deg/min)")
        if g.kind == "wt901" and IMU_ALGO == 6:
            print("  In 6-axis mode the yaw drifts at about that rate between")
            print("  alignments. Under ~3 deg/min the E0/E2 kick is measured to")
            print("  ~10%; over ~10 deg/min it is no better than not using yaw.")
    return 0


def _run_flags(ap):
    """The flags every entry point shares - acc_robot.py and all five
    exp_E*.py drivers - so that `--set` means the same thing everywhere."""
    ap.add_argument("--set", action="append", dest="over", default=[],
                    metavar="NAME=VALUE", help="override any CONFIG constant")
    ap.add_argument("--payload", type=float, help="shorthand for --set PAYLOAD_KG=")
    ap.add_argument("--mode", choices=["proposed", "baseline"])
    ap.add_argument("--duration", type=float)
    ap.add_argument("--batch", action="store_true", help="run the whole sweep")
    ap.add_argument("--dry-run", action="store_true",
                    help="sensors and controller run, motors never armed")
    ap.add_argument("--data", default=None, help="analyze: folder of trials")
    return ap


def _apply_overrides(ap, a):
    """Fold --set/--payload/--mode/--duration into THIS module's globals.

    This module's, deliberately: acc_config holds the file's values, these are
    the run's. Everything downstream - the engine here, the experiment modules,
    the config snapshot written into every meta.json - reads them from here.
    """
    g = globals()
    for item in a.over:
        if "=" not in item:
            ap.error(f"--set needs NAME=VALUE, got {item!r}")
        k, v = item.split("=", 1); k = k.strip()
        if k not in g or not k.isupper():
            ap.error(f"unknown config constant {k!r}")
        try:
            g[k] = ast.literal_eval(v)
        except (ValueError, SyntaxError):
            g[k] = v
    if a.payload is not None:
        g["PAYLOAD_KG"] = a.payload
    if a.mode:
        g["MODE"] = a.mode
    if a.duration is not None:
        g["DURATION_S"] = a.duration
    if g["FRONT_WHEEL_TYPE"] == "fixed":
        g["OBS_ENABLE"] = False


def run_experiment(exp, batch_all=False, dry=False, duration=None):
    """Drive one experiment. The single path behind both
    `acc_robot.py run E1` and `exp_E1.py`.

    Two things an experiment module may declare, both applied HERE so that the
    single-trial path and the --batch path cannot disagree:

      DURATION_S  how long one trial of this experiment runs. It used to be
                  read only inside a module's batch(), so `python3 exp_E0.py`
                  with no --batch fell back to the global 40 s - and E0's
                  rest-to-cruise reference travels 27 m in 40 s, four times
                  the geofence. fence_check() refused it, so a single E0
                  trial simply could not be driven.
      OVERRIDES   config constants this experiment REQUIRES, restored on the
                  way out. E0 needs OBS_INIT = "zero" or the observer starts
                  from the truth and erases the transient the experiment
                  exists to measure; setting that inside batch() left the
                  single-trial path quietly measuring nothing.
    """
    mod = exp_module(exp)
    over = dict(getattr(mod, "OVERRIDES", None) or {})
    unknown = [k for k in over if k not in globals()]
    if unknown:
        raise KeyError(f"exp_{exp}.OVERRIDES names constants that do not "
                       f"exist: {', '.join(sorted(unknown))}")
    saved = {k: globals()[k] for k in over}
    globals().update(over)
    if duration is None:
        duration = getattr(mod, "DURATION_S", None)
    try:
        for p in validate():
            print(("  [config] " if p.startswith("WARN")
                   else "  [config ERROR] ") + p)
        print("=" * 72)
        print(f"  {exp}  mode={MODE}  payload={PAYLOAD_KG} kg  "
              f"front={FRONT_WHEEL_TYPE}"
              + (f"  duration={duration:g} s" if duration else "")
              + ("  [DRY RUN]" if dry else ""))
        if over:
            print("  " + exp + " requires: "
                  + ", ".join(f"{k}={v!r}" for k, v in sorted(over.items()))
                  + "   (restored when this run ends)")
        print("=" * 72)
        rb = None
        try:
            rb = Robot(dry=dry)
            print("  [certified constants]"); print(derive().summary())
            if batch_all:
                batch(rb, exp)
            else:
                rb.trial(exp, duration=duration)
        except KeyboardInterrupt:
            print("\n  interrupted")
        finally:
            if rb:
                rb.close()
    finally:
        globals().update(saved)
    return 0


def experiment_main(exp, argv=None):
    """`python3 exp_E1.py ...`. Same flags as `acc_robot.py run E1 ...`, minus
    the ones that have nothing to do with driving an experiment."""
    mod = exp_module(exp)
    ap = argparse.ArgumentParser(
        prog=f"exp_{exp}.py",
        description=(mod.__doc__ or f"ACC 2027 experiment {exp}").strip()
                    .split("\n")[0]
                    + f"   Config: acc_config.py; sweep grid: SWEEP[{exp!r}].",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", nargs="?", default="run", choices=["run", "analyze",
                                                              "check"],
                    help="run (default) drives the robot; analyze re-reads "
                         f"the {exp} trials in --data and rebuilds only that "
                         "experiment's figures; check validates the config")
    _run_flags(ap)
    a = ap.parse_args(argv)
    _apply_overrides(ap, a)
    signal.signal(signal.SIGINT, lambda *_: _ABORT.__setitem__("flag", True))

    if a.cmd == "check":
        return cmd_check()
    if a.cmd == "analyze":
        analyze(a.data or OUTPUT_DIR, only=(exp,))
        return 0
    return run_experiment(exp, batch_all=a.batch, dry=a.dry_run,
                          duration=a.duration)


def main():
    ap = argparse.ArgumentParser(
        description="ACC 2027 robot: single-file Raspberry Pi program. "
                    "See the header comment for DWM1001 setup.",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["check", "selftest", "mcu", "linkcheck",
                                    "uwb", "uwbnoise",
                                    "imu", "calib", "run", "analyze"])
    ap.add_argument("arg", nargs="?", default=None,
                    help="calib: heading|mass|deadband|motor|radius|track|crr|bore|inertia"
                         "   run: E0..E4")
    _run_flags(ap)
    ap.add_argument("--full", action="store_true", help="selftest: write E0-E4 trials")
    ap.add_argument("--write-udev", action="store_true",
                    help="linkcheck: write 99-acc-serial.rules next to this file")
    ap.add_argument("-t", "--seconds", type=float, default=10.0)
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--duty", type=float, default=0.35)
    ap.add_argument("--duties", default=None, metavar="D,D,...",
                    help="calib crr|bore: replace the built-in duty ladder, "
                         "e.g. --duties 0.18,0.22,0.26,0.30. The defaults "
                         "(0.20/0.28/0.36/0.44 for crr, 0.15/0.22/0.30/0.38 "
                         "for bore) were chosen before this robot was "
                         "weighed; on UGV1 the low crr points never reached "
                         "steady state and the loaded bore points ran into "
                         "the current sensor's +12.1 A ceiling.")
    a = ap.parse_args()

    _apply_overrides(ap, a)

    signal.signal(signal.SIGINT, lambda *_: _ABORT.__setitem__("flag", True))

    if a.cmd == "check":
        return cmd_check()
    if a.cmd == "selftest":
        return selftest(full=a.full, out_dir=a.data)
    if a.cmd == "analyze":
        analyze(a.data or OUTPUT_DIR); return 0
    if a.cmd == "linkcheck":
        return cmd_linkcheck(a.write_udev)
    if a.cmd == "mcu":
        return cmd_mcu(a.seconds)
    if a.cmd == "uwb":
        return cmd_uwb(a.seconds)
    if a.cmd == "uwbnoise":
        return cmd_uwbnoise(a.seconds if a.seconds != 10.0 else 300.0)
    if a.cmd == "imu":
        return cmd_imu(a.seconds if a.seconds != 10.0 else 15.0)

    if a.cmd == "calib":
        # calib drives the robot, so it gets the same configuration check the
        # run path gets. It used to be the only motion path with none.
        for p in validate():
            print(("  [config] " if p.startswith("WARN")
                   else "  [config ERROR] ") + p)
        if any(not p.startswith("WARN") for p in validate()):
            print("  refusing to move with a broken configuration")
            return 1
        if not a.arg:
            ap.error("calib needs a routine: heading|mass|deadband|motor|"
                     "radius|track|crr|bore|inertia")
        rb = None
        try:
            if a.arg != "mass":
                rb = Robot(dry=False)
            duties = (tuple(float(x) for x in a.duties.split(","))
                      if a.duties else None)
            res = calibrate(rb, a.arg, a.repeats, a.duty,
                            a.seconds if a.seconds != 10 else 4.0, duties)
        finally:
            if rb:
                rb.close()
        if res:
            good = {k: v for k, v in res.items()
                    if isinstance(v, (int, float)) and math.isfinite(v)}
            bad = [k for k in res if k not in good]
            if good:
                print("\n  paste these into the CONFIG block at the top of "
                      "this file:")
                for k, v in good.items():
                    print(f"    {k} = {v:.5g}")
            if bad:
                print("\n  NOT MEASURED (do not paste, and do not leave a nan "
                      "in the config - push_params refuses to send one): "
                      + ", ".join(bad))
        return 0

    if a.cmd == "run":
        exp = (a.arg or "E1").upper()
        if exp not in EXPERIMENTS:
            ap.error("run needs " + ", ".join(EXPERIMENTS))
        return run_experiment(exp, batch_all=a.batch, dry=a.dry_run,
                              duration=a.duration)
    return 0


if __name__ == "__main__":
    # Running this file as a script names it __main__. An experiment module's
    # `import acc_robot` would then load a SECOND, independent copy of it,
    # with its own config globals and its own SUMMARY list: --set overrides
    # applied here would not reach the sweep, and the lines an experiment
    # logged would be printed but never written to results_summary_hw.txt.
    # Aliasing before anything imports us makes the two names one module.
    sys.modules.setdefault("acc_robot", sys.modules["__main__"])
    sys.exit(main())
