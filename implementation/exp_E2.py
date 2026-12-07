#!/usr/bin/env python3
# =============================================================================
#  E2 - ANATOMY OF ONE CASTER FLIP
#
#  The straight shuttle reverses every SHUTTLE_TREV seconds with |a_r| > 0 at
#  each crossing, so every reversal flips both casters through pi. E2 zooms in
#  on ONE such flip and shows the mechanism: the caster angle turning over
#  (observer against the pivot sensor), the yaw moment M_c that the flip
#  injects against the compensator's estimate of it, and the heading error
#  that survives - proposed against baseline, with the eq. (14) bound.
#
#  This is the experiment that needs the clock sync and the IMU to be right.
#  T_f is 0.6 s and the raw Pi/STM32 clock offset is tens of milliseconds, so
#  CLOCK_SYNC = True is not optional here. UWB alone cannot see a 0.05-0.35
#  rad transient; the WT901C is what makes the measurement exist.
#
#  Config: acc_config.py. Sweep grid: SWEEP["E2"] in that file.
#  Trajectory: SHUTTLE_X0, SHUTTLE_TREV there.
#
#      python3 exp_E2.py --batch          # proposed vs baseline at 21 kg
#      python3 exp_E2.py analyze          # rebuild e2_flip.pdf only
#
#  Straight-line reference, w_r = 0, so Ibar never enters its feedforward:
#  re-measuring I0 does not move this row of the certification table.
#  Certified up to 66 kg.
# =============================================================================
"""E2: per-flip caster transient, yaw moment and heading kick."""

import os
import sys

import numpy as np

import acc_robot as A
from acc_robot import (C_AUX, C_BASE, C_PROP, C_REF, W1, _bounds, _err, _kicks,
                       _log, _mc_residual, _revs, _save)

EXP = "E2"
DURATION_S = 32.0


def ref(**kw):
    """Straight shuttle: reversal every T_rev, |a_r| > 0 at each crossing."""
    return A.Shuttle()


def batch(sw):
    """One payload, both modes. Same shape as E1 so the two can be compared
    trial for trial."""
    for mp in sw["payload_kg"]:
        sw.ask(f"\n  >>> Load {mp} kg on the bin, press Enter. ")
        A.PAYLOAD_KG = float(mp)
        for mode in sw["modes"]:
            A.MODE = mode
            for i in range(sw.reps):
                sw.ask(f"  >>> {EXP} {mode} {mp} kg rep {i+1}/{sw.reps}: "
                       f"{sw.where}, press Enter. ")
                sw.go(f"mp{mp}_{mode}_r{i}", duration=DURATION_S)


def analyze(trials, plt, out, settle):
    """e2_flip: three stacked panels around the middle reversal - caster
    angle, yaw moment, heading error - plus the per-flip kick statistics."""
    if not trials.get(EXP):
        return
    ts = trials[EXP]
    tp = next((t for t in ts if "proposed" in os.path.basename(t["_dir"])), ts[0])
    tb = next((t for t in ts if "baseline" in os.path.basename(t["_dir"])), None)
    tk = _revs(tp)
    if not tk.size:
        return
    d = _bounds(tp); t0 = float(tk[len(tk)//2])
    win = (tp["t"] >= t0 - 2) & (tp["t"] <= t0 + 6)
    Mc = _mc_residual(tp, d)
    fig, axs = plt.subplots(3, 1, figsize=(W1, 4.0), sharex=True)
    tt = tp["t"][win]
    axs[0].plot(tt, np.unwrap(tp["sh1"][win]), color=C_AUX, ls="--",
                label=r"$\hat\sigma_1$ (observer)")
    if np.isfinite(tp["pot1"][win]).any():
        axs[0].plot(tt, np.unwrap(tp["pot1"][win]), color=C_PROP,
                    label=r"$\sigma_1$ (pivot sensor)")
    axs[0].plot(tt, tp["vr"][win], color=C_REF, ls=":", label="$v_r$ [m/s]")
    axs[0].set_ylabel(r"$\sigma_1,\ \hat\sigma_1$ [rad]")
    axs[0].legend(loc="upper left")
    axs[1].plot(tt, Mc[win], color=C_PROP, label="$M_c$ (eq. (2) residual)")
    axs[1].plot(tt, tp["M_hat"][win], color=C_AUX, ls="--",
                label=r"$\widehat{M}_c$ (compensator)")
    axs[1].set_ylabel("yaw moment [N m]"); axs[1].legend(loc="lower right")
    if tb is not None:
        tkb = _revs(tb)
        if tkb.size:
            t0b = float(tkb[len(tkb)//2])
            wb = (tb["t"] >= t0b - 2) & (tb["t"] <= t0b + 6)
            axs[2].plot(tb["t"][wb] - t0b + t0, _err(tb)[1][wb],
                        color=C_BASE, ls="--", label="baseline")
    ethp, src = _err(tp)[1], _err(tp)[2]
    axs[2].plot(tt, ethp[win], color=C_PROP, label="proposed")
    axs[2].set_ylabel(r"$e_\theta$ [rad]"); axs[2].set_xlabel("$t$ [s]")
    axs[2].legend(loc="lower left"); _save(fig, out, "e2_flip")
    kp = _kicks(tp, tk)
    msg = f"E2 per-flip kick: prop max = {np.max(kp) if kp.size else float('nan'):.3f}"
    if tb is not None:
        kb = _kicks(tb, _revs(tb))
        msg += f" base max = {np.max(kb) if kb.size else float('nan'):.3f}"
    msg += (f" bound = {d.dtheta_flip:.3f} rad  violations = "
            f"{int(np.sum(kp > d.dtheta_flip))}/{kp.size}  source = {src}")
    _log(msg)


if __name__ == "__main__":
    # Same reason as the alias at the bottom of acc_robot.py: run as a script
    # this file is __main__, and acc_robot.exp_module() would import a second
    # copy of it under its real name.
    sys.modules.setdefault(f"exp_{EXP}", sys.modules["__main__"])
    sys.exit(A.experiment_main(EXP))
