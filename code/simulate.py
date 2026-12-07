"""Scenario runner: RK4 plant at dt, zero-order-hold control at dt_c."""
import numpy as np
from params import Params, Gains, controller_model
from model import rk4_step, caster_rates_and_wrench
from controller import Controller


def run(P: Params, refgen, T, compensate, q0=None, K=None,
        dt=2e-3, dt_c=1e-2, mu_err=0.25):
    K = K or Gains()
    Pn = controller_model(P, mu_err=mu_err)
    ctrl = Controller(Pn, K, dt_c, compensate)
    q = np.zeros(7) if q0 is None else q0.copy()
    n = int(round(T / dt))
    every = int(round(dt_c / dt))
    tau = (0.0, 0.0)
    rows = []
    log_c = None
    for k in range(n):
        t = k * dt
        if k % every == 0:
            ref = refgen(t)
            tau, log_c = ctrl.step((q[0], q[1], q[2], q[3], q[4]), ref)
        ref = refgen(t)
        _, Fcx, _, Mc = caster_rates_and_wrench(P, q[3], q[4], q[5:7])
        ep = np.hypot(ref[0] - q[0], ref[1] - q[1])
        rows.append((t, q[0], q[1], q[2], q[3], q[4], q[5], q[6],
                     ref[0], ref[1], ref[2], ref[3], ep,
                     log_c['s_hat'][0], log_c['s_hat'][1],
                     log_c['tauR'], log_c['tauL'], float(log_c['sat']),
                     Fcx, Mc, log_c['Mh'], log_c['eth']))
        q = rk4_step(P, q, tau, dt, t)
        q[2] = (q[2] + np.pi) % (2 * np.pi) - np.pi
        q[5] = (q[5] + np.pi) % (2 * np.pi) - np.pi
        q[6] = (q[6] + np.pi) % (2 * np.pi) - np.pi
    out = np.array(rows)
    keys = ['t', 'x', 'y', 'th', 'v', 'w', 's1', 's2', 'xr', 'yr', 'thr',
            'vr', 'ep', 'sh1', 'sh2', 'tauR', 'tauL', 'sat', 'Fcx', 'Mc',
            'Mh', 'eth']
    return {k: out[:, i] for i, k in enumerate(keys)}
