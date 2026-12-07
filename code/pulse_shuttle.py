"""Constant-event shuttle for the dwell-time sweep (E3).

The reference velocity is a smooth square wave: cruise segments at +/- v_pk
of duration T_cruise, joined by fixed-shape cosine speed reversals of
duration T_sw. Every reversal event is therefore IDENTICAL (same speed, same
peak acceleration v_pk*pi/T_sw, transversal zero crossing); only the event
spacing tau_a = T_cruise + T_sw varies across the sweep, exactly matching the
average-dwell-time hypothesis of Theorem 2.
"""
import numpy as np


class PulseShuttle:
    def __init__(self, v_pk=0.5, T_sw=1.5, T_cruise=4.0, T_end=60.0,
                 dtg=2e-3):
        self.tau_a = T_cruise + T_sw
        n = int(round(T_end / dtg)) + 2
        t = np.arange(n) * dtg
        half = self.tau_a                      # one half-cycle per sign
        ph = np.mod(t, 2 * half)
        sgn = np.where(ph < half, 1.0, -1.0)
        # distance into the current half-cycle
        u = np.where(ph < half, ph, ph - half)
        # cosine crossfade during the first T_sw of each half-cycle
        g = np.where(u < T_sw, -np.cos(np.pi * u / T_sw), 1.0)
        v = v_pk * sgn * g
        x = np.concatenate([[0.0], np.cumsum(0.5 * (v[1:] + v[:-1]) * dtg)])
        self.dtg, self.t, self.v, self.x = dtg, t, v, x

    def __call__(self, t):
        i = min(int(t / self.dtg), len(self.t) - 1)
        return np.array([self.x[i], 0.0, 0.0, self.v[i], 0.0])
