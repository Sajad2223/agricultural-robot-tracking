"""Reference trajectories (flat outputs -> (xr, yr, thr, vr, wr)).

All references are C^2; reversals (v_r zero crossings) are transversal, as
required by Assumption 3 in the paper.
"""
import numpy as np


class Lemniscate:
    """Figure-eight x = Ax sin(Om t), y = Ay sin(2 Om t); v_r > 0 throughout."""

    def __init__(self, Ax=2.5, Ay=1.2, T=40.0):
        self.Ax, self.Ay, self.Om = Ax, Ay, 2 * np.pi / T

    def __call__(self, t):
        Ax, Ay, Om = self.Ax, self.Ay, self.Om
        x = Ax * np.sin(Om * t)
        y = Ay * np.sin(2 * Om * t)
        xd = Ax * Om * np.cos(Om * t)
        yd = 2 * Ay * Om * np.cos(2 * Om * t)
        xdd = -Ax * Om ** 2 * np.sin(Om * t)
        ydd = -4 * Ay * Om ** 2 * np.sin(2 * Om * t)
        vr = np.hypot(xd, yd)
        thr = np.arctan2(yd, xd)
        wr = (xd * ydd - yd * xdd) / max(vr ** 2, 1e-9)
        return np.array([x, y, thr, vr, wr])


class Shuttle:
    """Straight-line shuttle x_r = X0 (1 - cos(Om t))/2, th_r = 0.
    v_r = (X0 Om / 2) sin(Om t): reversal every T_rev = pi/Om seconds, with
    |a_r| = X0 Om^2 / 2 > 0 at each reversal (transversal)."""

    def __init__(self, X0=2.0, T_rev=8.0):
        self.X0, self.Om = X0, np.pi / T_rev

    def __call__(self, t):
        X0, Om = self.X0, self.Om
        x = 0.5 * X0 * (1 - np.cos(Om * t))
        vr = 0.5 * X0 * Om * np.sin(Om * t)
        return np.array([x, 0.0, 0.0, vr, 0.0])


class StraightStart:
    """Rest-to-cruise straight line: v_r = vmax (1 - exp(-t/ts)), th_r = 0."""

    def __init__(self, vmax=0.7, ts=1.0):
        self.vmax, self.ts = vmax, ts

    def __call__(self, t):
        v = self.vmax * (1 - np.exp(-t / self.ts))
        x = self.vmax * (t - self.ts * (1 - np.exp(-t / self.ts)))
        return np.array([x, 0.0, 0.0, v, 0.0])
