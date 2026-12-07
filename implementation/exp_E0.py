#!/usr/bin/env python3
# =============================================================================
#  E0 - CASTER MISALIGNMENT TRANSIENT
#
#  Start the robot from rest with both casters deliberately rotated away from
#  straight ahead, drive the rest-to-cruise straight line, and measure the
#  heading transient the misalignment produces. That transient is what eq. (14)
#  bounds, so E0 is the direct test of the bound: measured max|theta| against
#  the certified dtheta_flip, swept over sigma(0) and over payload.
#
#  Two things make the measurement honest and both are enforced here:
#    * OBS_INIT = "zero" - the observer is forced to start from the WRONG
#      angle. Seeding it with the truth would erase the very transient being
#      measured. acc_robot.batch() saves and restores OBS_INIT around the
#      sweep so this cannot leak into a later experiment in the same session.
#    * AUTO_ORIGIN = "pose" (acc_config.py). A 5 deg hand-aiming error is
#      0.087 rad, half the 0.180 rad kick, so anchoring the reference to the
#      robot's own pose pollutes E0 far less than parking it on a tape cross.
#
#  Independent ground truth matters more here than anywhere else: the
#  controller's own e_theta overstates the kick by 30-50%, which _err() knows.
#
#  Config: acc_config.py. Sweep grid: SWEEP["E0"] in that file.
#
#      python3 exp_E0.py --batch          # the whole sigma(0) x payload sweep
#      python3 exp_E0.py                  # one trial at the current config
#      python3 exp_E0.py analyze          # rebuild e0_kick.pdf only
#      python3 exp_E0.py --batch --set PAYLOAD_KG=24
# =============================================================================
"""E0: heading transient from an initial caster misalignment, eq. (14)."""

import math
import os
import sys

import numpy as np

import acc_robot as A
from acc_robot import (C_AUX, C_AUX2, C_BASE, C_PROP, W1, _bounds, _err, _log,
                       _save)

EXP = "E0"

#  Corollary 1 for this experiment, 2026-09-09 (casters inflated):
#      0 kg   4.85 + 1.27 = 6.12 of 11.0 N m
#     21 kg   6.40 + 1.99 = 8.39 of 11.0 N m
#  Payload ceiling 45 kg. On FLAT caster tyres this was the binding row of the
#  whole table at 10.50 of 11.0 with a 24 kg ceiling; inflating them bought
#  2.1 N m back. START_VMAX may go to 1.0 m/s (10.84) but not 1.2 (12.47,
#  outside the certificate) - and 1.0 m/s already needs 7.0 m of clear run.
#
#  acc_robot.run_experiment() reads BOTH names below and restores OVERRIDES
#  when the run ends, so the single-trial path and --batch behave identically.
DURATION_S = 8.0

#  Without this the observer is seeded with the truth and there is no transient
#  left to measure - E0 would return a clean tracking run and a meaningless
#  number. It used to be set inside batch() only, which left
#  `python3 exp_E0.py` (no --batch) silently measuring nothing.
OVERRIDES = {"OBS_INIT": "zero"}


def ref(**kw):
    """Rest-to-cruise straight line. w_r = 0 throughout, so Ibar never enters
    the feedforward and this row of the certification table does not move when
    I0 is re-measured."""
    return A.StraightStart()


def run_length(T=None):
    """Metres the reference travels in one trial, from the reference itself.

    x(t) = vmax (t - ts (1 - exp(-t/ts))). Quoted to the operator rather than
    written down, because START_VMAX and DURATION_S both move and a hardcoded
    "leave 5 m" would go stale without anyone noticing until fence_check
    refused a trial in the field."""
    T = float(DURATION_S if T is None else T)
    return A.START_VMAX * (T - A.START_TS * (1.0 - math.exp(-T / A.START_TS)))


def _park(sw):
    """Where to put the robot. E0 drives a STRAIGHT LINE, so the generic
    'park anywhere clear, any heading' that Sweep.where offers is not enough:
    the requirement is a clear straight RUN, quoted from the reference itself.

    It used to say "park at ONE END of the field", which was written against
    an 8 x 6 m geofence where a 4.9 m run left a 1.9 m parking window and
    anywhere mid-field was refused. The field is 80 x 60 m now, so the fence
    constrains nothing here and marching to a far corner between reps is 40 m
    of walking for no reason: park wherever the run ahead is clear and level,
    and just alternate direction rep to rep."""
    need = run_length() + 0.5
    if not sw.n and A.AUTO_ORIGIN == "pose":
        return (f"park with at least {need:.1f} m clear straight ahead, AIMED "
                f"ALONG {A.TRAJ_YAW_DEG:+.0f} deg - this first trial pins the "
                "heading frame for the session, so aim it off a tape line, "
                "not by eye")
    return (f"park with at least {need:.1f} m clear straight ahead (turning "
            "in place and driving back is fine)")


def batch(sw):
    """Sweep initial caster angle and payload. One prompt per TRIAL, not per
    caster setting: the operator turns both casters by hand and holds the
    robot still before every single rep.

    That cadence is not cosmetic. The trial itself drives 4.9 m in a straight
    line, which is exactly what pulls the casters back to trailing, and
    _anchor() re-anchors the reference to the robot's CURRENT pose on every
    trial. Prompting once per caster setting and then firing three reps
    back-to-back therefore measured the misaligned start once and a
    fully-aligned robot twice, from 4.9 m further downrange each time. Inside
    the old 8 x 6 m geofence those two reps were at least refused by
    fence_check; on the real 80 x 60 m field nothing refuses them, so they
    logged clean tracking runs whose near-zero kick went straight into the
    mean and the error bar of e0_kick and made the eq. (14) bound look
    satisfied for the wrong reason.

    OBS_INIT is not touched here - run_experiment() applies OVERRIDES around
    the whole run, so it is already "zero" by the time this is called and it
    is restored afterwards whether the sweep finishes or not."""
    for mp in sw["payload_kg"]:
        sw.ask(f"\n  >>> Load {mp} kg on the bin, press Enter. ")
        A.PAYLOAD_KG = float(mp)
        for s0 in sw["sigma0_deg"]:
            for i in range(sw.reps):
                sw.ask(f"  >>> {_park(sw)}; rotate BOTH casters "
                       f"to {s0} deg from straight ahead, hold the robot "
                       f"still (rep {i+1}/{sw.reps}), press Enter. ")
                sw.go(f"mp{mp}_s{s0}_r{i}", duration=DURATION_S)


def analyze(trials, plt, out, settle):
    """e0_kick: measured max|theta| vs sigma(0), one series per payload, with
    the eq. (14) bound drawn as a horizontal line per payload."""
    if not trials.get(EXP):
        return
    pts, bnds = {}, {}
    for t in trials[EXP]:
        mp = float((t.get("_meta") or {}).get("payload_kg", 0))
        s0 = float("nan")
        for tok in os.path.basename(t["_dir"]).split("_"):
            if tok.startswith("s") and tok[1:].replace(".", "").isdigit():
                s0 = float(tok[1:])
        pts.setdefault(mp, {}).setdefault(s0, []).append(
            float(np.nanmax(np.abs(_err(t)[1]))))
        bnds.setdefault(mp, _bounds(t))
    fig, ax = plt.subplots(figsize=(W1, 2.4))
    for j, mp in enumerate(sorted(pts)):
        angs = sorted(a for a in pts[mp] if np.isfinite(a))
        mus = [float(np.mean(pts[mp][a])) for a in angs]
        sds = [float(np.std(pts[mp][a])) for a in angs]
        col = [C_PROP, C_AUX, C_BASE, C_AUX2][j % 4]
        ax.errorbar(angs, mus, yerr=sds, fmt=["o", "s", "^", "D"][j % 4] + "-",
                    color=col, ms=4, capsize=2, label=f"{mp:g} kg (measured)")
        b = bnds[mp]
        ax.axhline(b.dtheta_flip, color=col, ls="-.", lw=1)
        ax.annotate(f"bound {mp:g} kg", (min(angs) - 3, b.dtheta_flip + .006),
                    fontsize=6.5, color=col, va="bottom")
        _log(f"E0 mp={mp:g}: kicks={np.round(mus,3).tolist()} "
             f"bound={b.dtheta_flip:.3f} "
             f"violations={sum(1 for x in mus if x > b.dtheta_flip)}/{len(mus)}")
    ax.set_xlabel(r"initial caster misalignment $\sigma(0)$ [deg]")
    ax.set_ylabel(r"heading transient $\max|\theta|$ [rad]")
    ax.legend(loc="center right"); _save(fig, out, "e0_kick")


if __name__ == "__main__":
    # Same reason as the alias at the bottom of acc_robot.py: run as a script
    # this file is __main__, and acc_robot.exp_module() would import a second
    # copy of it under its real name.
    sys.modules.setdefault(f"exp_{EXP}", sys.modules["__main__"])
    sys.exit(A.experiment_main(EXP))
