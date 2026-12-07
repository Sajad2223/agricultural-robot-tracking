"""Generate all simulation figures for the paper (out: ../paper/figures/).

Scenarios
  E1  figure-eight tracking, payload {0, 60} kg, proposed vs baseline
  E2  shuttle (forward/reverse) with caster flips: time series + observer
  E0  straight start from misaligned casters: heading kick vs certified bound
  E3  reversal-period (dwell-time) sweep: steady RMS error vs T_rev
  E4  torque saturation: feasible vs infeasible reference (Corollary 1)

Colors: Okabe-Ito (colorblind-safe), fixed roles; linestyle is the secondary
encoding so identity never relies on color alone.
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from params import Params, Gains, theory_bounds
from simulate import run
from references_traj import Lemniscate, Shuttle, StraightStart

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   "..", "paper", "figures")
os.makedirs(OUT, exist_ok=True)

C = dict(prop="#0072B2", base="#D55E00", bound="#009E73", ref="#777777",
         aux="#E69F00", aux2="#56B4E9")
plt.rcParams.update({
    "font.size": 8, "font.family": "serif", "mathtext.fontset": "stix",
    "font.serif": ["STIXGeneral", "Times New Roman", "DejaVu Serif"],
    "axes.linewidth": 0.6, "grid.linewidth": 0.4, "grid.alpha": 0.35,
    "lines.linewidth": 1.2, "legend.fontsize": 7, "legend.framealpha": 0.9,
    "axes.grid": True, "figure.constrained_layout.use": True,
    "savefig.dpi": 300,
})
W1 = 3.45          # single-column width [in]
K = Gains()


def matched_q0(refgen):
    r0 = refgen(0.0)
    import numpy as _np
    return _np.array([r0[0], r0[1], r0[2], r0[3], r0[4], 0.0, 0.0])


def save(fig, name):
    fig.savefig(os.path.join(OUT, name + ".pdf"))
    fig.savefig(os.path.join(OUT, name + ".png"), dpi=150)
    plt.close(fig)
    print("wrote", name)


summary = []


def log(s):
    print(s)
    summary.append(s)


# ===================== E1: figure-eight tracking ==========================
P0, P60 = Params(mp=0.0), Params(mp=60.0)
lem = Lemniscate()
runs = {}
for tag, P in (("0", P0), ("60", P60)):
    for ctag, comp in (("prop", True), ("base", False)):
        runs[tag + ctag] = run(P, lem, 40.0, comp, q0=matched_q0(lem))

r = runs["60prop"]; rb = runs["60base"]
fig, ax = plt.subplots(figsize=(W1, 2.6))
ax.plot(r["xr"], r["yr"], color=C["ref"], ls=":", lw=1.0, label="reference")
ax.plot(rb["x"], rb["y"], color=C["base"], ls="--", label="baseline")
ax.plot(r["x"], r["y"], color=C["prop"], label="proposed")
ax.set_xlabel("$x$ [m]"); ax.set_ylabel("$y$ [m]")
ax.set_aspect("equal")
fig.legend(loc="outside upper center", ncol=3)
save(fig, "e1_traj")

fig, axs = plt.subplots(2, 1, figsize=(W1, 3.2), sharex=True)
for ax, tag, P in ((axs[0], "0", P0), (axs[1], "60", P60)):
    tb = theory_bounds(P, K)
    rp, rb = runs[tag + "prop"], runs[tag + "base"]
    ax.plot(rb["t"], rb["ep"], color=C["base"], ls="--", label="baseline")
    ax.plot(rp["t"], rp["ep"], color=C["prop"], label="proposed")
    ax.axhline(tb["ep_ss"], color=C["bound"], ls="-.", lw=1.0,
               label="certified bound (Thm. 1)")
    ax.set_ylabel(r"$\|e_p\|$ [m]")
    ax.text(0.02, 0.85, f"payload {tag} kg", transform=ax.transAxes)
    ax.set_ylim(0, max(0.35, 1.15 * tb["ep_ss"]))
h, l = axs[0].get_legend_handles_labels()
fig.legend(h, l, loc="outside upper center", ncol=3, columnspacing=1.0)
axs[1].set_xlabel("$t$ [s]")
save(fig, "e1_err")

for tag in ("0", "60"):
    tb = theory_bounds(Params(mp=float(tag)), K)
    i = runs[tag + "prop"]["t"] > 15
    log(f"E1 payload={tag}kg: RMS ep prop={np.sqrt((runs[tag+'prop']['ep'][i]**2).mean()):.3f} "
        f"base={np.sqrt((runs[tag+'base']['ep'][i]**2).mean()):.3f} bound={tb['ep_ss']:.3f} "
        f"sat% prop={100*runs[tag+'prop']['sat'].mean():.1f}")

# ===================== E2: shuttle / caster flip ==========================
sh = Shuttle(T_rev=8.0)
rp = run(P60, sh, 32.0, True)
rb = run(P60, sh, 32.0, False)
win = (rp["t"] >= 6.0) & (rp["t"] <= 14.0)
fig, axs = plt.subplots(3, 1, figsize=(W1, 4.0), sharex=True)
t = rp["t"][win]
axs[0].plot(t, np.unwrap(rp["s1"][win]), color=C["prop"],
            label=r"$\sigma_1$")
axs[0].plot(t, np.unwrap(rp["sh1"][win]), color=C["aux"], ls="--",
            label=r"$\hat\sigma_1$")
axs[0].plot(t, rp["vr"][win], color=C["ref"], ls=":", label="$v_r$ [m/s]")
axs[0].set_ylabel(r"$\sigma_1,\ \hat\sigma_1$ [rad]")
axs[0].legend(loc="upper left", ncol=1)
axs[1].plot(t, rp["Mc"][win], color=C["prop"], label="$M_c$ (plant)")
axs[1].plot(t, rp["Mh"][win], color=C["aux"], ls="--",
            label=r"$\widehat{M}_c$ (compensator)")
axs[1].set_ylabel("yaw moment [N m]"); axs[1].legend(loc="lower right")
axs[2].plot(rb["t"][win], rb["eth"][win], color=C["base"], ls="--",
            label="baseline")
axs[2].plot(t, rp["eth"][win], color=C["prop"], label="proposed")
axs[2].set_ylabel(r"$e_\theta$ [rad]"); axs[2].set_xlabel("$t$ [s]")
axs[2].legend(loc="lower left")
save(fig, "e2_flip")

def flip_kicks(rr, T_rev, T_end, dwell=2.5):
    ks = []
    for tr in np.arange(T_rev, T_end - 1e-6, T_rev):
        m = (rr["t"] >= tr) & (rr["t"] <= tr + dwell)
        ks.append(np.abs(rr["eth"][m]).max())
    return np.array(ks)

tb60 = theory_bounds(P60, K)
log(f"E2 per-flip kick: prop max={flip_kicks(rp,8,32).max():.3f} "
    f"base max={flip_kicks(rb,8,32).max():.3f} bound={tb60['dtheta_flip']:.3f} rad")

# ===================== E0: misaligned-start kicks =========================
sig0s = np.deg2rad([45, 90, 135, 180])
loads = [0, 30, 60]
mk = ["o", "s", "^"]
fig, ax = plt.subplots(figsize=(W1, 2.4))
for j, mp in enumerate(loads):
    P = Params(mp=float(mp))
    tb = theory_bounds(P, K, vbar=0.45)
    kicks = []
    for s0 in sig0s:
        q0 = np.zeros(7); q0[5] = q0[6] = s0
        rr = run(P, StraightStart(), 8.0, True, q0=q0)
        kicks.append(np.abs(rr["th"]).max())
    col = [C["prop"], C["aux"], C["base"]][j]
    ax.plot(np.rad2deg(sig0s), kicks, mk[j] + "-", color=col, ms=4,
            label=f"{mp} kg (measured)")
    ax.axhline(tb["dtheta_flip"], color=col, ls="-.", lw=1.0)
    ax.annotate(f"bound {mp} kg", (40, tb["dtheta_flip"] + 0.006),
                fontsize=6.5, color=col, va="bottom")
    log(f"E0 mp={mp}: kicks={np.round(kicks,3)} bound={tb['dtheta_flip']:.3f}")
ax.set_xlabel(r"initial caster misalignment $\sigma(0)$ [deg]")
ax.set_ylabel(r"heading transient $\max|\theta|$ [rad]")
ax.set_xlim(35, 195); ax.legend(loc="center right")
save(fig, "e0_kick")

# ===================== E3: dwell-time (reversal spacing) sweep ============
from pulse_shuttle import PulseShuttle
T_SW, VPK = 1.5, 0.5
taus = np.array([1.55, 1.9, 2.3, 3.0, 4.0, 6.0, 8.0, 12.0])
rms_p, rms_b = [], []
for ta in taus:
    T_end = 8 * ta
    res = {}
    for ctag, comp in (("p", True), ("b", False)):
        ref = PulseShuttle(v_pk=VPK, T_sw=T_SW, T_cruise=ta - T_SW,
                           T_end=T_end + 1)
        rr = run(P60, ref, T_end, comp)
        i = rr["t"] > 2 * ta
        res[ctag] = np.sqrt((rr["ep"][i] ** 2).mean())
    rms_p.append(res["p"]); rms_b.append(res["b"])
    log(f"E3 tau_a={ta}: RMS prop={res['p']:.4f} base={res['b']:.4f}")
fig, ax = plt.subplots(figsize=(W1, 2.4))
ax.plot(taus, rms_b, "s--", color=C["base"], ms=4, label="baseline")
ax.plot(taus, rms_p, "o-", color=C["prop"], ms=4, label="proposed")
ax.axvline(tb60["tau_star"], color=C["bound"], ls="-.", lw=1.0)
ax.annotate(r"$\tau_a^{\ast}$ (Thm. 2)",
            (tb60["tau_star"] * 1.08, 0.9 * max(rms_b)),
            color=C["bound"], fontsize=7)
ax.set_xscale("log")
ax.set_xticks(taus)
ax.set_xticklabels([f"{v:g}" for v in taus], fontsize=7)
ax.minorticks_off()
ax.set_xlabel(r"average reversal spacing $\tau_a$ [s]")
ax.set_ylabel(r"steady RMS $\|e_p\|$ [m]")
ax.legend(loc="upper right")
save(fig, "e3_dwell")

# ===================== E4: torque saturation ==============================
fast = Lemniscate(T=34.0)
too_fast = Lemniscate(T=13.0)
rf = run(P60, fast, 51.0, True, q0=matched_q0(fast))
ri = run(P60, too_fast, 26.0, True, q0=matched_q0(too_fast))
log(f"E4 feasible T=34: sat%={100*rf['sat'].mean():.1f} RMS ep={np.sqrt((rf['ep'][rf['t']>15]**2).mean()):.3f}")
log(f"E4 infeasible T=13: sat%={100*ri['sat'].mean():.1f} RMS ep={np.sqrt((ri['ep'][ri['t']>15]**2).mean()):.3f}")
fig, axs = plt.subplots(2, 1, figsize=(W1, 3.2))
m = (ri["t"] >= 3) & (ri["t"] <= 26)
axs[0].plot(ri["t"][m], ri["tauR"][m], color=C["prop"], lw=0.9,
            label=r"$\tau_R$ (infeasible ref.)")
axs[0].plot(ri["t"][m], ri["tauL"][m], color=C["aux2"], lw=0.9,
            label=r"$\tau_L$ (infeasible ref.)")
for s_ in (+1, -1):
    axs[0].axhline(s_ * P60.tau_max, color="k", ls=":", lw=0.8)
axs[0].set_ylabel(r"wheel torque [N m]"); axs[0].set_xlabel("$t$ [s]")
axs[0].legend(loc="upper right", ncol=2)
axs[1].plot(ri["t"], ri["ep"], color=C["base"], ls="--",
            label="infeasible ref. (violates Cor. 1)")
axs[1].plot(rf["t"], rf["ep"], color=C["prop"],
            label="feasible ref. (satisfies Cor. 1)")
axs[1].axhline(theory_bounds(P60, K)["ep_ss"], color=C["bound"], ls="-.",
               lw=1.0, label="certified bound")
axs[1].set_ylabel(r"$\|e_p\|$ [m]"); axs[1].set_xlabel("$t$ [s]")
axs[1].legend(loc="upper left", fontsize=6.5)
save(fig, "e4_sat")

with open(os.path.join(OUT, "..", "results_summary.txt"), "w") as fp:
    fp.write("\n".join(summary) + "\n")
print("ALL DONE")
