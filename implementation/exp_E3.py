#!/usr/bin/env python3
# =============================================================================
#  E3 - DWELL TIME
#
#  Theorem 2 says the hybrid loop is stable provided reversals are spaced by
#  at least tau_a*. E3 tests that by sweeping the spacing while holding the
#  reversal EVENT fixed: PulseShuttle uses the same cruise speed and the same
#  acceleration profile at every tau_a, and only the gap between pulses moves.
#  That is what makes this a test of the dwell-time hypothesis rather than a
#  test of how hard the robot was driven - if the certification column ever
#  stops being flat across tau_a, suspect the reference generator before the
#  robot. It was wrong once already; see PulseShuttle.local in acc_robot.py.
#
#  The grid crosses tau_a* deliberately: the point of the figure is that the
#  RMS error is flat above tau_a* and degrades below it.
#
#  Config: acc_config.py. Sweep grid: SWEEP["E3"] in that file.
#  Trajectory: PULSE_VPK, PULSE_TSW, PULSE_TAU_A there.
#
#      python3 exp_E3.py --batch          # the whole tau_a ladder, both modes
#      python3 exp_E3.py analyze          # rebuild e3_dwell.pdf only
#
#  If a tau_a fails Corollary 1, lower PULSE_VPK or raise PULSE_TSW.
# =============================================================================
"""E3: steady tracking error against reversal spacing, Theorem 2 dwell time."""

import os
import sys

import numpy as np

import acc_robot as A
from acc_robot import (C_BASE, C_BOUND, C_PROP, W1, _bounds, _err, _log, _rms,
                       _save)

EXP = "E3"

#  Long enough for the dwell-time effect to show at the slow end of the
#  ladder, floored so the fast end still has a steady segment to average.
MIN_DURATION_S = 30.0
PULSES_PER_TRIAL = 8


def ref(**kw):
    """Constant-event shuttle. Every reversal is identical; only the spacing
    tau_a changes across the sweep."""
    return A.PulseShuttle(tau_a=kw.get("tau_a"), T_end=kw.get("T_end", 130.0))


def duration_for(tau_a):
    """Trial length for one rung of the ladder: enough pulses to average."""
    return max(PULSES_PER_TRIAL * float(tau_a), MIN_DURATION_S)


def batch(sw):
    """One payload for the WHOLE sweep - the bin is loaded once and never
    touched again, so nothing but tau_a differs from rung to rung."""
    mp = sw.get("payload_kg", A.PAYLOAD_KG)
    A.PAYLOAD_KG = float(mp[0] if isinstance(mp, list) else mp)
    sw.ask(f"\n  >>> Load {A.PAYLOAD_KG} kg for the whole E3 sweep, press Enter. ")
    for ta in sw["tau_a_s"]:
        for mode in ("proposed", "baseline"):
            A.MODE = mode
            dur = duration_for(ta)
            for i in range(sw.reps):
                sw.ask(f"  >>> E3 tau_a={ta}s {mode} rep {i+1}/{sw.reps}: "
                       f"{sw.where}, press Enter. ")
                r = ref(tau_a=float(ta), T_end=dur + 5)
                sw.go(f"ta{ta}_{mode}_r{i}", r, dur)


def analyze(trials, plt, out, settle):
    """e3_dwell: steady RMS ||e_p|| vs tau_a on a log axis, both modes, with
    the certified tau_a* marked."""
    if not trials.get(EXP):
        return
    res = {}; bnd = None
    for t in trials[EXP]:
        m = t.get("_meta") or {}
        mode = str(m.get("mode", "proposed")); ta = m.get("tau_a")
        if ta is None:
            for tok in os.path.basename(t["_dir"]).split("_"):
                if tok.startswith("ta"):
                    try:
                        ta = float(tok[2:])
                    except ValueError:
                        pass
        if ta is None:
            continue
        res.setdefault(mode, {}).setdefault(float(ta), []).append(
            _rms(_err(t)[0][t["t"] > max(2 * float(ta), settle)]))
        bnd = bnd or _bounds(t)
    fig, ax = plt.subplots(figsize=(W1, 2.4))
    all_ta = sorted({x for v in res.values() for x in v})
    for mode, col, mk, ls in (("baseline", C_BASE, "s", "--"),
                              ("proposed", C_PROP, "o", "-")):
        if not res.get(mode):
            continue
        taus = sorted(res[mode])
        mus = [float(np.mean(res[mode][x])) for x in taus]
        ax.errorbar(taus, mus, yerr=[float(np.std(res[mode][x])) for x in taus],
                    fmt=mk + ls, color=col, ms=4, capsize=2, label=mode)
        _log(f"E3 {mode}: " + " ".join(f"tau_a={a:g}:{b:.4f}"
                                       for a, b in zip(taus, mus)))
    if bnd:
        ax.axvline(bnd.tau_star, color=C_BOUND, ls="-.", lw=1)
        ax.annotate(r"$\tau_a^{\ast}$ (Thm. 2)",
                    (bnd.tau_star * 1.08, .9 * ax.get_ylim()[1]),
                    color=C_BOUND, fontsize=7)
        _log(f"E3 certified tau_a* = {bnd.tau_star:.2f} s")
    ax.set_xscale("log"); ax.set_xticks(all_ta)
    ax.set_xticklabels([f"{v:g}" for v in all_ta], fontsize=7); ax.minorticks_off()
    ax.set_xlabel(r"average reversal spacing $\tau_a$ [s]")
    ax.set_ylabel(r"steady RMS $\|e_p\|$ [m]")
    ax.legend(loc="upper right"); _save(fig, out, "e3_dwell")


if __name__ == "__main__":
    # Same reason as the alias at the bottom of acc_robot.py: run as a script
    # this file is __main__, and acc_robot.exp_module() would import a second
    # copy of it under its real name.
    sys.modules.setdefault(f"exp_{EXP}", sys.modules["__main__"])
    sys.exit(A.experiment_main(EXP))
