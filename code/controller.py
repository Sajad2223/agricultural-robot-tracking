"""Controllers (Section III of the paper).

Both controllers share the same kinematic tracking layer (Kanayama-type) and
the same torque-level backstepping loop. They differ only in the caster term:

  * baseline  : caster-agnostic  (F_hat = M_hat = 0)  -- the standard design
  * proposed  : caster observer (open-loop copy of the contracting caster
                kinematics driven by measured (v, w)) + wrench compensation
                computed from the NOMINAL friction model (Section III-C)

The controller runs at 1/dt_c Hz with zero-order hold; feedforward
accelerations are obtained by causal filtered differentiation of the virtual
velocities (implementation-realistic; the paper treats the resulting error as
part of the residual).
"""
import numpy as np
from params import Params, Gains
from model import caster_rates_and_wrench


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class Controller:
    def __init__(self, Pn: Params, K: Gains, dt_c: float, compensate: bool,
                 tau_filt: float = 0.05):
        self.P = Pn                    # nominal model (see controller_model)
        self.K = K
        self.dt = dt_c
        self.comp = compensate
        self.tf = tau_filt
        self.s_hat = np.zeros(2)       # caster observer state
        self._vc_prev = None
        self._wc_prev = None
        self._vcd_f = 0.0              # filtered derivative states
        self._wcd_f = 0.0

    def step(self, meas, ref):
        """meas = (x, y, th, v, w); ref = (xr, yr, thr, vr, wr, ard, wrd)
        where ard = d(vr)/dt, wrd = d(wr)/dt (used only through the virtual
        velocities). Returns saturated (tau_R, tau_L) and a log dict."""
        P, K = self.P, self.K
        x, y, th, v, w = meas
        xr, yr, thr, vr, wr = ref[:5]

        # --- kinematic layer (Kanayama) ---
        c, s = np.cos(th), np.sin(th)
        ex = c * (xr - x) + s * (yr - y)
        ey = -s * (xr - x) + c * (yr - y)
        eth = wrap(thr - th)
        vc = vr * np.cos(eth) + K.kx * ex
        wc = wr + K.ky * vr * ey + K.kth * np.sin(eth)

        # --- filtered derivatives of the virtual velocities ---
        if self._vc_prev is None:
            self._vc_prev, self._wc_prev = vc, wc
        al = self.dt / (self.tf + self.dt)
        self._vcd_f += al * ((vc - self._vc_prev) / self.dt - self._vcd_f)
        self._wcd_f += al * ((wc - self._wc_prev) / self.dt - self._wcd_f)
        self._vc_prev, self._wc_prev = vc, wc

        # --- caster observer + compensation (proposed only) ---
        Fh = Mh = 0.0
        sdot_h = np.zeros(2)
        if self.comp:
            sdot_h, Fh, _, Mh = caster_rates_and_wrench(P, v, w, self.s_hat)
        # observer propagation (Euler at controller rate; contracting flow)
        so, _, _, _ = caster_rates_and_wrench(P, v, w, self.s_hat)
        self.s_hat = self.s_hat + self.dt * so

        # --- torque-level backstepping ---
        vt, wt = v - vc, w - wc
        Fin = P.m * (self._vcd_f - K.kv * vt) - P.m * P.a * w * w - Fh
        Min = (P.Ibar * (self._wcd_f - K.kw * wt)
               + P.m * P.a * w * v - Mh)
        tauR = 0.5 * P.r * (Fin + Min / P.b)
        tauL = 0.5 * P.r * (Fin - Min / P.b)
        tauR_s = np.clip(tauR, -P.tau_max, P.tau_max)
        tauL_s = np.clip(tauL, -P.tau_max, P.tau_max)
        sat = (abs(tauR) > P.tau_max) or (abs(tauL) > P.tau_max)
        log = dict(ex=ex, ey=ey, eth=eth, vt=vt, wt=wt, Fh=Fh, Mh=Mh,
                   s_hat=self.s_hat.copy(), tauR=tauR_s, tauL=tauL_s,
                   tauR_u=tauR, tauL_u=tauL, sat=sat)
        return (tauR_s, tauL_s), log
