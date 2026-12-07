#!/usr/bin/env python3
# =============================================================================
#  E1 - TRACKING ACCURACY ON THE FIGURE-EIGHT
#
#  The headline experiment. Drive the lemniscate at two payloads, proposed
#  against baseline, and compare steady RMS ||e_p|| to the Theorem 1 bound
#  B_e. The claim being tested is twofold: the proposed controller tracks
#  better than the baseline, and the certified bound actually holds.
#
#  What decides whether this experiment says anything: UWB noise. Above about
#  0.05 m of position noise the improvement collapses toward 1x, because the
#  error the compensator removes is smaller than the error the sensor adds.
#  `python3 acc_robot.py uwbnoise -t 300` measures yours; `check` refuses
#  quietly optimistic values.
#
#  Config: acc_config.py. Sweep grid: SWEEP["E1"] in that file.
#  Trajectory: LEMNI_AX, LEMNI_AY, LEMNI_T there too - shared with E4.
#
#      python3 exp_E1.py --batch                    # payload x mode sweep
#      python3 exp_E1.py --mode baseline            # one trial
#      python3 exp_E1.py analyze                    # rebuild e1_*.pdf only
#      python3 exp_E1.py --batch --set PAYLOAD_KG=43
#
#  Certified at T = 40 s up to 43 kg (Corollary 1 table in acc_config.py).
# =============================================================================
"""E1: figure-eight tracking accuracy against the Theorem 1 bound."""

import math
import sys

import numpy as np

import acc_robot as A
from acc_robot import (C_BASE, C_BOUND, C_PROP, C_REF, W1, _bounds, _err, _log,
                       _rms, _save)

EXP = "E1"

#  1.5 laps. The steady RMS below is averaged over the LAST WHOLE LAP, so the
#  trial has to contain one: a 40 s trial against a 40 s lap left analyze()
#  averaging t > settle = 15 s, i.e. 0.625 of a period of a reference whose
#  curvature and speed both vary around the loop. That number moved with where
#  the window happened to fall, which is not a property of the controller.
#  The first half-lap covers the entry transient with room to spare - the
#  closed loop settles in ln(2)/lambda plus T_f, under a second.
DURATION_S = 1.5 * A.LEMNI_T


def _steady(t, trial):
    """Mask selecting the LAST WHOLE LAP of a trial.

    Reads the lap time from the trial's own stored config, not from the live
    one, so re-analysing an old session after LEMNI_T changes still averages
    over that session's lap. Falls back to the caller's settle time when the
    trial is shorter than one lap."""
    T = ((trial.get("_meta") or {}).get("config") or {}).get("LEMNI_T")
    t_end = float(np.nanmax(t))
    if T and t_end >= float(T):
        return t >= t_end - float(T)
    return None


def _to_ref_frame(trial):
    """(x, y) of the run, rotated and translated into the frame the REFERENCE
    was anchored in for that trial.

    Without this the trajectory figure is wrong, and wrong in a way that looks
    like a tracking failure. AUTO_ORIGIN = 'pose' re-anchors the reference onto
    the robot's actual pose at the start of EVERY trial (Robot._anchor), so the
    baseline run and the proposed run of the same payload sit at different
    origins and different headings in the field frame - metres apart, rotated
    by whatever the operator happened to park at. Plotting their raw x, y on
    one axis with a single reference under them compares two different
    experiments. In the reference frame every trial shares one lemniscate,
    which is what the figure claims to show."""
    m = trial.get("_meta") or {}
    ox, oy = (m.get("traj_origin") or (0.0, 0.0))
    psi = math.radians(float(m.get("traj_yaw_deg", 0.0)))
    c, sn = math.cos(-psi), math.sin(-psi)
    dx, dy = trial["x"] - float(ox), trial["y"] - float(oy)
    return c * dx - sn * dy, sn * dx + c * dy


def ref(**kw):
    """The lemniscate, v_r > 0 throughout. T defaults to LEMNI_T."""
    return A.Lemniscate(T=kw.get("T"))


def _park(sw):
    """Where to put the robot. Unlike E0's straight run, the lemniscate is
    anchored at its CROSSING POINT, so the robot parks in the MIDDLE of the
    figure-eight and the path goes out around it in every direction - up to
    LEMNI_AX metres. `Sweep.where`'s generic "park anywhere clear" does not
    say that, and on a 5.0 x 2.0 m half-envelope it is the difference between
    a clear run and driving into something 5 m behind the start.

    The radius is quoted from the reference itself so it cannot go stale when
    LEMNI_AX / LEMNI_AY move."""
    r = ref()
    tt = np.linspace(0.0, A.LEMNI_T, 2001)
    P = np.array([r.local(x)[:2] for x in tt])
    rad = float(np.hypot(P[:, 0], P[:, 1]).max()) + A.B_HALF + 0.1
    if not sw.n and A.AUTO_ORIGIN == "pose":
        return (f"park in the MIDDLE of a clear circle of radius {rad:.1f} m, "
                f"AIMED ALONG {A.TRAJ_YAW_DEG:+.0f} deg - this first trial "
                "pins the heading frame for the session, so aim it off a tape "
                "line, not by eye")
    return (f"park in the MIDDLE of a clear circle of radius {rad:.1f} m, any "
            "heading (the reference rotates onto the robot)")


def lap_length():
    """Metres of path in one lap, from the reference itself - quoted to the
    operator rather than hardcoded, for the same reason as E0.run_length()."""
    r = ref()
    tt = np.linspace(0.0, A.LEMNI_T, 4001)
    P = np.array([r.local(x)[:2] for x in tt])
    return float(np.sum(np.hypot(*np.diff(P, axis=0).T)))


def batch(sw):
    """Payload outer, mode inner: the bin is loaded once per payload and both
    controllers are run against it, so a change in the load cannot be confused
    with the difference between the two controllers."""
    for mp in sw["payload_kg"]:
        sw.ask(f"\n  >>> Load {mp} kg on the bin, press Enter. ")
        A.PAYLOAD_KG = float(mp)
        for mode in sw["modes"]:
            A.MODE = mode
            for i in range(sw.reps):
                sw.ask(f"  >>> {EXP} {mode} {mp} kg rep {i+1}/{sw.reps}: "
                       f"{_park(sw)}, press Enter. ")
                sw.go(f"mp{mp}_{mode}_r{i}", duration=DURATION_S)


def analyze(trials, plt, out, settle):
    """e1_traj: the path at the heaviest payload, both modes over the
    reference. e1_err: ||e_p||(t) per payload with the certified bound."""
    g1 = {}
    for t in trials.get(EXP, []):
        m = t.get("_meta") or {}
        g1.setdefault((float(m.get("payload_kg", 0)), str(m.get("mode", "?"))), []).append(t)
    if not g1:
        return
    pays = sorted({k[0] for k in g1})
    fig, ax = plt.subplots(figsize=(W1, 2.6)); drew = False
    for mode, col, ls, lab in (("baseline", C_BASE, "--", "baseline"),
                               ("proposed", C_PROP, "-", "proposed")):
        gg = g1.get((pays[-1], mode))
        if not gg:
            continue
        if not drew:
            # The reference in ITS OWN frame: one canonical lemniscate that
            # every trial is compared against, rather than one trial's
            # anchored copy standing in for all of them.
            r0 = A.Lemniscate(T=(((gg[0].get("_meta") or {}).get("config")
                                  or {}).get("LEMNI_T")))
            tt = np.linspace(0.0, A.LEMNI_T, 2001)
            P = np.array([r0.local(x)[:2] for x in tt])
            ax.plot(P[:, 0], P[:, 1], color=C_REF, ls=":", lw=1,
                    label="reference"); drew = True
        xr_, yr_ = _to_ref_frame(gg[0])
        ax.plot(xr_, yr_, color=col, ls=ls, label=lab)
    ax.set_xlabel("$x$ [m]"); ax.set_ylabel("$y$ [m]"); ax.set_aspect("equal")
    fig.legend(loc="outside upper center", ncol=3); _save(fig, out, "e1_traj")

    fig, axs = plt.subplots(len(pays), 1, figsize=(W1, 1.6 * len(pays)),
                            sharex=True, squeeze=False)
    for ax, mp in zip(axs[:, 0], pays):
        bnd = None
        for mode, col, ls in (("baseline", C_BASE, "--"), ("proposed", C_PROP, "-")):
            gg = g1.get((mp, mode))
            if not gg:
                continue
            ep0, _, src = _err(gg[0])
            ax.plot(gg[0]["t"], ep0, color=col, ls=ls, label=mode)
            bnd = bnd or _bounds(gg[0])
            # Trials logged under different constants carry different
            # certificates, and only the FIRST one is drawn. Silently plotting
            # one session's bound over another session's data is how a
            # violation disappears; say so instead.
            for x in gg:
                b2 = _bounds(x)
                if abs(b2.ep_ss - bnd.ep_ss) > 1e-6:
                    _log(f"E1 WARNING payload={mp:g}kg {mode}: mixed "
                         f"certificates in one group (B_e {bnd.ep_ss:.3f} vs "
                         f"{b2.ep_ss:.3f}). These trials were flown under "
                         "different config; separate them before quoting a "
                         "bound.")
                    break
            vals = []
            for x in gg:
                m_ = _steady(x["t"], x)
                if m_ is None:
                    m_ = x["t"] > settle
                    _log(f"E1 NOTE {mode} {mp:g}kg: trial shorter than one "
                         "lap, falling back to a settle-time window")
                vals.append(_rms(_err(x)[0][m_]))
            _log(f"E1 payload={mp:g}kg {mode}: RMS ep = {np.mean(vals):.3f} m "
                 f"(n={len(vals)}, sd={np.std(vals):.3f}), sat% = "
                 f"{100*np.mean([np.nanmean(x['sat']) for x in gg]):.1f}, "
                 f"source = {src}")
        if bnd:
            ax.axhline(bnd.ep_ss, color=C_BOUND, ls="-.", lw=1,
                       label="certified bound (Thm. 1)")
            ax.set_ylim(0, max(0.35, 1.15 * bnd.ep_ss))
            _log(f"E1 payload={mp:g}kg certified B_e = {bnd.ep_ss:.3f} m")
        ax.set_ylabel(r"$\|e_p\|$ [m]")
        ax.text(.02, .85, f"payload {mp:g} kg", transform=ax.transAxes)
    h, l = axs[0, 0].get_legend_handles_labels()
    fig.legend(h, l, loc="outside upper center", ncol=3)
    axs[-1, 0].set_xlabel("$t$ [s]"); _save(fig, out, "e1_err")
    def _steady_rms(x):
        m_ = _steady(x["t"], x)
        return _rms(_err(x)[0][x["t"] > settle if m_ is None else m_])
    for mp in pays:
        gp, gb = g1.get((mp, "proposed")), g1.get((mp, "baseline"))
        if gp and gb:
            rp = np.mean([_steady_rms(x) for x in gp])
            rb_ = np.mean([_steady_rms(x) for x in gb])
            _log(f"E1 payload={mp:g}kg improvement = {rb_/max(rp,1e-9):.2f}x")


if __name__ == "__main__":
    # Same reason as the alias at the bottom of acc_robot.py: run as a script
    # this file is __main__, and acc_robot.exp_module() would import a second
    # copy of it under its real name.
    sys.modules.setdefault(f"exp_{EXP}", sys.modules["__main__"])
    sys.exit(A.experiment_main(EXP))
