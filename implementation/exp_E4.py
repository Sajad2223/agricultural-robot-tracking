#!/usr/bin/env python3
# =============================================================================
#  E4 - TORQUE SATURATION, i.e. WHAT COROLLARY 1 BUYS
#
#  The same lemniscate as E1, run at two lap times: one that satisfies
#  Corollary 1 and one that does not. E4 is the only experiment that is
#  SUPPOSED to fail its feasibility check on some of its trials - that is the
#  comparison. Robot.trial() therefore skips the "this reference is NOT
#  certified" scolding for E4 and drives it anyway, and analyze() splits the
#  trials by the Cor. 1 verdict stored in each meta.json rather than by name.
#
#  The figure shows the wheel torques hitting +/- TAU_MAX on the infeasible
#  lap and the tracking error that follows, against the feasible lap staying
#  inside its certified bound.
#
#  Config: acc_config.py. Sweep grid: SWEEP["E4"] in that file.
#  Trajectory: LEMNI_AX, LEMNI_AY there - shared with E1.
#
#      python3 exp_E4.py --batch                  # both lap times
#      python3 exp_E4.py analyze                  # rebuild e4_sat.pdf only
#      python3 exp_E4.py --set LEMNI_T=24 --dry-run   # certify a lap time
#
#  T = 20 s is an UNLOADED lap only; the fastest certified loaded lap is
#  T = 24.8 s. The --dry-run above is how any new lap time gets checked
#  before a robot is put behind it.
# =============================================================================
"""E4: torque saturation on a lap the Corollary 1 budget does not cover."""

import os
import sys

import numpy as np

import acc_robot as A
from acc_robot import (C_AUX2, C_BASE, C_BOUND, C_PROP, W1, _bounds, _err,
                       _log, _rms, _save)

EXP = "E4"

#  1.3 laps so the figure has a full period plus the entry transient, floored
#  so a fast lap still gives the estimator time to settle.
LAPS_PER_TRIAL = 1.3
MIN_DURATION_S = 26.0


def ref(**kw):
    """The E1 lemniscate at an explicit lap time T, which is the only thing
    E4 varies."""
    return A.Lemniscate(T=kw.get("T"))


def duration_for(lap_T):
    return max(LAPS_PER_TRIAL * float(lap_T), MIN_DURATION_S)


def batch(sw):
    """Unloaded, one prompt per lap time. No payload loop: the infeasible lap
    is made infeasible by speed, not by mass."""
    for lap in sw["lap_T_s"]:
        for i in range(sw.reps):
            sw.ask(f"  >>> E4 lap T={lap}s rep {i+1}/{sw.reps}: "
                   f"{sw.where}, press Enter. ")
            r = ref(T=float(lap))
            sw.go(f"T{lap}_r{i}", r, duration_for(lap))


def analyze(trials, plt, out, settle):
    """e4_sat: wheel torques against +/- TAU_MAX on the infeasible lap, and
    ||e_p|| for both laps with the certified bound on the feasible one."""
    if not trials.get(EXP):
        return
    # split by the stored Corollary 1 verdict. Compare by directory, never
    # with `in`: these dicts hold numpy arrays and `==` broadcasts.
    feas, inf = [], []
    for t in trials[EXP]:
        ok = ((t.get("_meta") or {}).get("cor1") or {}).get("ok", True)
        (feas if ok else inf).append(t)
    fig, axs = plt.subplots(2, 1, figsize=(W1, 3.2))
    if inf:
        axs[0].plot(inf[0]["t"], inf[0]["tauR"], color=C_PROP, lw=.9,
                    label=r"$\tau_R$ (infeasible ref.)")
        axs[0].plot(inf[0]["t"], inf[0]["tauL"], color=C_AUX2, lw=.9,
                    label=r"$\tau_L$ (infeasible ref.)")
    for s in (1, -1):
        axs[0].axhline(s * A.TAU_MAX, color="k", ls=":", lw=.8)
    axs[0].set_ylabel("wheel torque [N m]"); axs[0].set_xlabel("$t$ [s]")
    axs[0].legend(loc="upper right", ncol=2)
    if inf:
        axs[1].plot(inf[0]["t"], _err(inf[0])[0], color=C_BASE, ls="--",
                    label="infeasible ref. (violates Cor. 1)")
    if feas:
        axs[1].plot(feas[0]["t"], _err(feas[0])[0], color=C_PROP,
                    label="feasible ref. (satisfies Cor. 1)")
        b = _bounds(feas[0])
        axs[1].axhline(b.ep_ss, color=C_BOUND, ls="-.", lw=1,
                       label="certified bound")
    axs[1].set_ylabel(r"$\|e_p\|$ [m]"); axs[1].set_xlabel("$t$ [s]")
    axs[1].legend(loc="upper left", fontsize=6.5); _save(fig, out, "e4_sat")
    for lab, gg in (("feasible", feas), ("infeasible", inf)):
        for t in gg:
            c1 = (t.get("_meta") or {}).get("cor1") or {}
            _log(f"E4 {lab} ({os.path.basename(t['_dir'])}): sat% = "
                 f"{100*np.nanmean(t['sat']):.1f} RMS ep = "
                 f"{_rms(_err(t)[0][t['t'] > settle]):.3f} m "
                 f"sup|tau_ff|={c1.get('sup')} budget={c1.get('budget')}")


if __name__ == "__main__":
    # Same reason as the alias at the bottom of acc_robot.py: run as a script
    # this file is __main__, and acc_robot.exp_module() would import a second
    # copy of it under its real name.
    sys.modules.setdefault(f"exp_{EXP}", sys.modules["__main__"])
    sys.exit(A.experiment_main(EXP))
