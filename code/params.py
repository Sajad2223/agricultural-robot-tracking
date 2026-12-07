"""Physical parameters of the heavy rear-driven robot with passive front casters,
and the derived constants used by the certified bounds (mirrors the paper's
Section II and the constants in Theorems 1-2).

Geometry convention: body frame origin at the rear-axle midpoint P0, x forward.
Caster pivots at p_i = (L, +/- w_c). Caster angle sigma_i is the wheel-plane
heading relative to the body x-axis; trailing contact point sits a trail d
behind the pivot along the wheel plane.
"""
import numpy as np
from dataclasses import dataclass, field

G = 9.81


@dataclass
class Params:
    # --- chassis (plant truth) ---
    m0: float = 90.0          # robot mass [kg]
    I0: float = 7.5           # yaw inertia about robot CoM [kg m^2]
    a0: float = 0.18          # robot CoM distance ahead of rear axle [m]
    L: float = 0.45           # rear axle -> caster pivot longitudinal offset [m]
    b: float = 0.25           # rear half-track [m]
    wc: float = 0.20          # caster pivot half-spacing [m]
    r: float = 0.10           # rear wheel radius [m]
    tau_max: float = 22.0     # per-motor torque limit [N m]
    # --- casters (plant truth; slight left/right asymmetry, unknown to ctrl) ---
    d: float = 0.045          # caster trail [m]
    cp: float = 0.012         # contact-patch effective bore radius [m]
    mu_b: tuple = (0.60, 0.50)  # bore (pivot-scrub) friction coefficient L/R
    crr: float = 0.015        # rolling-resistance coefficient
    # --- payload ---
    mp: float = 0.0           # payload mass [kg]
    xp: float = 0.30          # payload CoM ahead of rear axle [m]
    Ip: float = 0.2           # payload own yaw inertia [kg m^2]
    # --- friction smoothing (plant regularization of signum) ---
    eps_psi: float = 0.15     # [rad/s] bore-torque smoothing
    eps_s: float = 0.02       # [m/s] rolling-resistance smoothing

    # ---------- derived (computed once) ----------
    def __post_init__(self):
        self.m = self.m0 + self.mp                            # total mass
        self.a = (self.m0 * self.a0 + self.mp * self.xp) / self.m  # CoM offset
        # yaw inertia about P0 (parallel axis, each body to P0 directly)
        self.Ibar = (self.I0 + self.m0 * self.a0 ** 2
                     + self.Ip + self.mp * self.xp ** 2)
        # static normal loads: moments about the rear axle
        Nf_total = self.m * G * self.a / self.L
        self.N = np.array([Nf_total / 2.0, Nf_total / 2.0])   # per caster
        self.p_piv = np.array([[self.L, +self.wc],
                               [self.L, -self.wc]])           # pivot positions


def controller_model(P: Params, mu_err: float = 0.25) -> Params:
    """Nominal model available to the controller/observer: geometry and masses
    are known (measured / weighed), caster friction is known only to within
    a multiplicative error and assumed symmetric."""
    mu_nom = (1.0 - mu_err) * float(np.mean(P.mu_b))
    return Params(m0=P.m0, I0=P.I0, a0=P.a0, L=P.L, b=P.b, wc=P.wc, r=P.r,
                  tau_max=P.tau_max, d=P.d, cp=P.cp,
                  mu_b=(mu_nom, mu_nom), crr=P.crr * (1.0 - mu_err),
                  mp=P.mp, xp=P.xp, Ip=P.Ip,
                  eps_psi=P.eps_psi, eps_s=P.eps_s)


# ---------------------------------------------------------------------------
# Certified constants (Section IV of the paper). All conservative by design.
# ---------------------------------------------------------------------------
@dataclass
class Gains:
    kx: float = 1.2
    ky: float = 4.0
    kth: float = 2.5
    kv: float = 8.0
    kw: float = 8.0


def theory_bounds(P: Params, K: Gains, rho: float = 0.35,
                  vbar: float = 0.5, eps0: float = 0.05, delta: float = 0.10):
    """Constants used for the certified-bound overlays in the figures.

    rho   : residual fraction of the caster wrench left after observer-based
            compensation in smooth motion (friction-parameter error + L/R
            asymmetry), Assumption 4.
    vbar  : mean speed during a caster realignment transient [m/s].
    eps0  : pre-reversal caster misalignment floor [rad] (Lemma 1 bound).
    delta : realignment completion threshold [rad].
    """
    kappa = np.array([P.mu_b[i] * P.N[i] * P.cp / P.d for i in (0, 1)])
    per = kappa + P.crr * P.N                       # per-caster force cap [N]
    Fbar = float(np.sum(per))                       # |F_cx| <= Fbar
    lever = np.linalg.norm(P.p_piv, axis=1)
    Mbar = float(np.sum(per * lever))               # |M_c| <= Mbar

    # velocity-loop ultimate bounds (Thm 1, smooth motion, compensated)
    vt_ss = rho * Fbar / (P.m * K.kv)
    wt_ss = rho * Mbar / (P.Ibar * K.kw)

    # kinematic-layer ISS gain (Thm 1): ||e_p||_ss <= gam_e * max(|vt|,|wt|)
    gam_e = 2.0 / min(K.kx, K.kth)
    ep_ss = gam_e * max(vt_ss, wt_ss)

    # caster realignment (flip) transient duration (Lemma 2)
    Tf = (P.d / vbar) * (np.log(1.0 / np.tan(eps0 / 2.0))
                         + np.log(1.0 / np.tan(delta / 2.0)))

    # per-flip heading-kick bound (Thm 2): uncompensated wrench during flip
    wt_flip = Mbar / (P.Ibar * K.kw)
    dtheta = wt_flip * (Tf + 1.0 / K.kw)

    # slowest closed-loop rate + ADT threshold (Thm 2)
    lam = min(K.kx, K.kth, K.kv, K.kw) / 2.0
    tau_star = Tf + np.log(2.0) / lam

    return dict(kappa=kappa, Fbar=Fbar, Mbar=Mbar, vt_ss=vt_ss, wt_ss=wt_ss,
                ep_ss=ep_ss, Tf=Tf, dtheta_flip=dtheta, lam=lam,
                tau_star=tau_star, rho=rho)
