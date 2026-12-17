"""Platoon time loop: equilibrium start, one integrator step after another, stopping rule, counters.

Initial state: every follower drives at the leader's initial speed v(0) and sits at the IDM
equilibrium gap s_e(v(0)) behind the vehicle in front, so nothing happens until the leader
changes speed. ``init=(x, v)`` overrides this (Exp 3a starts one follower slightly too close).

Stopping treatment (after every FULL step, never at internal stages; same for every method):
if a follower's new speed is negative, it stopped during the step. Its speed is set to 0 and
its position to the stopping point under the step's effective constant deceleration
a_eff = (v_new - v_old)/h < 0:
    x_new = x_old - v_old^2 / (2*a_eff),   v_new = 0.
For Euler and ballistic a_eff is exactly the acceleration at the old state, which is the
rule of [1] Sec. 2.4 (Eq. 15) for the ballistic update -- to verify against [1].
Each correction is counted.

Checks after every full step:
- every follower gap <= 0 adds one gap violation; the run continues (the IDM term is guarded);
- each follower's minimum gap and top speed are updated at EVERY step (not only at observation times);
- any non-finite value stops the run, marks it failed, and leaves the remaining outputs NaN.

Dependencies: idm, integrators, leaders (leader functions are passed in).
"""
import numpy as np

from src import idm
from src.integrators import STEPS


def initial_state(p, leader, n_followers):
    """Return (x, v) at t = 0: all vehicles at the leader's speed, followers at the equilibrium gap."""
    x0, v0 = leader(0.0)
    spacing = idm.equilibrium_gap(v0, p) + p["L"]
    x = x0 - spacing * np.arange(n_followers + 1)
    v = np.full(n_followers + 1, float(v0))
    return x, v


def apply_stopping(x_old, v_old, x_new, v_new, h):
    """Set negative follower speeds to 0 at their stopping point; return (x_new, v_new, number of corrections)."""
    neg = v_new < 0.0
    neg[0] = False  # the leader is exact
    a_eff = (v_new[neg] - v_old[neg]) / h  # negative, since v_old >= 0 > v_new
    x_new[neg] = x_old[neg] - v_old[neg] ** 2 / (2.0 * a_eff)
    v_new[neg] = 0.0
    return x_new, v_new, int(neg.sum())


def simulate(method, h, p, leader, n_followers, t_end, dt_obs, newton=None, init=None):
    """Run one platoon simulation; return observation times, x and v there, per-follower min gap and top speed, and counters."""
    k = round(dt_obs / h)
    n_steps = round(t_end / h)
    if abs(k * h - dt_obs) > 1e-12 or abs(n_steps * h - t_end) > 1e-9:
        raise ValueError(f"step h={h} must divide dt_obs={dt_obs} and t_end={t_end} exactly")
    step = STEPS[method]
    kwargs = newton if method == "backward_euler" else {}

    x, v = (np.array(init[0], float), np.array(init[1], float)) if init else initial_state(p, leader, n_followers)
    n_obs = n_steps // k + 1
    X = np.full((n_obs, n_followers + 1), np.nan)
    V = np.full((n_obs, n_followers + 1), np.nan)
    X[0], V[0] = x, v
    c = dict(acc_evals=0, deriv_evals=0, newton_iters=0, newton_failures=0, newton_fallbacks=0,
             stopping_corrections=0, gap_violations=0, failed=False)
    min_gap = x[:-1] - x[1:] - p["L"]  # per follower, updated after every full step
    max_v = v[1:].copy()               # per follower, updated after every full step

    for n in range(n_steps):
        x_new, v_new, step_counts = step(n * h, x, v, h, p, leader, **kwargs)
        for key, val in step_counts.items():
            c[key] += val
        if not (np.all(np.isfinite(x_new)) and np.all(np.isfinite(v_new))):
            c["failed"] = True
            break
        x_new, v_new, n_stop = apply_stopping(x, v, x_new, v_new, h)
        c["stopping_corrections"] += n_stop
        gap = x_new[:-1] - x_new[1:] - p["L"]
        c["gap_violations"] += int(np.sum(gap <= 0.0))
        min_gap = np.minimum(min_gap, gap)
        max_v = np.maximum(max_v, v_new[1:])
        x, v = x_new, v_new
        if (n + 1) % k == 0:
            X[(n + 1) // k], V[(n + 1) // k] = x, v

    if c["failed"]:
        min_gap[:] = max_v[:] = np.nan  # extremes over part of the run are not comparable; failed runs show as gaps
    return dict(t_obs=dt_obs * np.arange(n_obs), x=X, v=V, min_gap=min_gap, max_v=max_v, **c)
