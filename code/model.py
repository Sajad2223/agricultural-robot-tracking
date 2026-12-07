"""Plant model: torque-level differential drive (reduced to the constraint
distribution at the rear-axle midpoint) + two passive swivel casters with
trailing-contact kinematics, bore (pivot-scrub) torque, and rolling resistance.

State q = [x, y, th, v, w, s1, s2]
  (x, y, th): planar pose of the rear-axle midpoint P0
  (v, w)    : body forward speed and yaw rate
  (s1, s2)  : caster wheel-plane angles relative to the body x-axis
Inputs: tau = (tau_R, tau_L) rear wheel torques (saturated by the caller).
"""
import numpy as np
from params import Params

# Ground-roughness perturbation of the caster headings (plant only; the
# observer does not know it). Deterministic multi-sine for reproducibility;
# physically: floor unevenness randomly perturbs the caster wheel plane. Its
# only qualitative role is to break the measure-zero anti-aligned equilibrium
# after reversals, as any real floor does.
XI_AMP = 0.04                      # [rad/s]
_W1, _W2 = 2 * np.pi * 0.9, 2 * np.pi * 2.3
_PHI = np.array([0.3, 2.1])
_PSI = np.array([1.7, 4.0])


def ground_roughness(t):
    return XI_AMP * (np.sin(_W1 * t + _PHI) + 0.6 * np.sin(_W2 * t + _PSI))


def caster_rates_and_wrench(P: Params, v, w, s, xi=None):
    """Caster angle rates and the reaction wrench (F_cx, F_cy, M_c) exerted by
    the two casters on the body, in the body frame about P0.

    Rolling constraint at the trailing contact gives
        sdot_i = ( -u_ix sin s_i + u_iy cos s_i ) / d  -  w
    Force balance on the massless fork (frictionless pivot):
        F_lat = M_b / d,  M_b = -mu_b N c_p sgn(w + sdot)   (smoothed)
    """
    sdot = np.zeros(2)
    F = np.zeros((2, 2))
    if xi is None:
        xi = np.zeros(2)
    for i in range(2):
        px, py = P.p_piv[i]
        ux, uy = v - w * py, w * px               # pivot velocity, body frame
        cs, sn = np.cos(s[i]), np.sin(s[i])
        sdot[i] = (-ux * sn + uy * cs) / P.d - w + xi[i]
        psidot = w + sdot[i]                      # absolute caster yaw rate
        s_roll = ux * cs + uy * sn                # contact rolling speed
        Mb = -P.mu_b[i] * P.N[i] * P.cp * np.tanh(psidot / P.eps_psi)
        Flat = Mb / P.d                           # along e_perp = (-sn, cs)
        Frr = -P.crr * P.N[i] * np.tanh(s_roll / P.eps_s)   # along e = (cs, sn)
        F[i, 0] = Flat * (-sn) + Frr * cs
        F[i, 1] = Flat * cs + Frr * sn
    Fcx = F[0, 0] + F[1, 0]
    Fcy = F[0, 1] + F[1, 1]
    Mc = 0.0
    for i in range(2):
        Mc += P.p_piv[i, 0] * F[i, 1] - P.p_piv[i, 1] * F[i, 0]
    return sdot, Fcx, Fcy, Mc


def f(P: Params, q, tau, t):
    """Full plant vector field (tau assumed already saturated)."""
    x, y, th, v, w, s1, s2 = q
    tauR, tauL = tau
    sdot, Fcx, _, Mc = caster_rates_and_wrench(P, v, w, np.array([s1, s2]),
                                               xi=ground_roughness(t))
    Fin = (tauR + tauL) / P.r
    Min = P.b * (tauR - tauL) / P.r
    vdot = (Fin + Fcx) / P.m + P.a * w * w
    wdot = (Min + Mc - P.m * P.a * w * v) / P.Ibar
    return np.array([v * np.cos(th), v * np.sin(th), w,
                     vdot, wdot, sdot[0], sdot[1]])


def rk4_step(P: Params, q, tau, dt, t):
    k1 = f(P, q, tau, t)
    k2 = f(P, q + 0.5 * dt * k1, tau, t + 0.5 * dt)
    k3 = f(P, q + 0.5 * dt * k2, tau, t + 0.5 * dt)
    k4 = f(P, q + dt * k3, tau, t + dt)
    return q + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)
