"""One-step time integrators for the platoon ODE  x_i' = v_i,  v_i' = acc(s_i, v_i, dv_i).

State: arrays ``x`` [m] and ``v`` [m/s] of length N+1 (index 0 = leader, front to back).
Gap s_i = x[i-1] - x[i] - L, speed difference dv_i = v[i] - v[i-1].

Explicit methods (new state computed directly from the old state, all followers at once):
    euler:      x+ = x + h*v,                 v+ = v + h*acc
    ballistic:  x+ = x + h*v + h^2/2 * acc,   v+ = v + h*acc
    heun:       k1 = f(t, y), k2 = f(t+h, y + h*k1),          y+ = y + h/2*(k1 + k2)
    rk4:        classical 4-stage Runge-Kutta, stages at t, t+h/2, t+h/2, t+h
    (y = (x, v) of the followers; the leader is queried exactly at each stage time.)

Implicit method (new state appears on both sides, so an equation is solved):
    backward_euler: v_i+ = v_i + h*acc(s_i+, v_i+, dv_i+),  x_i+ = x_i + h*v_i+
    Solved front to back. For follower i the new state of vehicle i-1 is already known,
    so it is one scalar equation for w = v_i+:
        g(w)  = w - v_i - h*acc(x_{i-1}+ - x_i - h*w - L,  w,  w - v_{i-1}+) = 0
        g'(w) = 1 - h*(-h*da/ds + da/dv + da/d(dv))
    Safeguarded Newton, starting from the explicit Euler prediction:
      - every evaluated point narrows the bracket [lo, hi] that holds the root
        (g(lo) < 0 < g(hi); both start infinite and are set from the sign of g);
      - the step is Newton's, w <- w - g(w)/g'(w), unless it lands outside (lo, hi)
        (or is not finite): then it falls back to bisection, w <- (lo + hi)/2, or, while
        one bracket end is still infinite, to a step of size max(1, |g|) towards that end;
      - stop when |delta w| < tol. Each fallback is counted. Where plain Newton stays
        inside the bracket the iterates are exactly those of plain Newton.
    No convergence in maxit iterations, or a non-finite value, counts as a Newton failure.

Every step returns (x_new, v_new, counters) with counters
    acc_evals        IDM acceleration evaluations (one per follower per evaluation)
    deriv_evals      IDM derivative evaluations (backward Euler only)
    newton_iters     Newton iterations summed over followers (backward Euler only)
    newton_failures  followers whose Newton solve failed (backward Euler only)
    newton_fallbacks iterations that used the bisection / expansion fallback (backward Euler only)
The stopping treatment is NOT applied here; ``simulate`` applies it after every full step.

``model`` is any object with ``acceleration(s, v, dv, p)`` and
``acceleration_and_partials(s, v, dv, p)``; it defaults to the IDM (tests swap in simple
models with known answers).

Dependencies: idm.
"""
import numpy as np

from src import idm


def _counters(acc_evals, deriv_evals=0, newton_iters=0, newton_failures=0, newton_fallbacks=0):
    """Return the per-step counter dictionary."""
    return dict(acc_evals=acc_evals, deriv_evals=deriv_evals, newton_iters=newton_iters,
                newton_failures=newton_failures, newton_fallbacks=newton_fallbacks)


def _rhs(t, xf, vf, p, leader, model):
    """Return (dx/dt, dv/dt) of the followers at time t, with the exact leader state in front."""
    xl, vl = leader(t)
    x_front = np.concatenate(([xl], xf[:-1]))
    v_front = np.concatenate(([vl], vf[:-1]))
    return vf, model.acceleration(x_front - xf - p["L"], vf, vf - v_front, p)


def _full(t, xf, vf, leader):
    """Return full state arrays: the exact leader state at time t followed by the followers."""
    xl, vl = leader(t)
    return np.concatenate(([xl], xf)), np.concatenate(([vl], vf))


def euler_step(t, x, v, h, p, leader, model=idm):
    """Advance the platoon one forward Euler step."""
    xf, vf = x[1:], v[1:]
    dx, dv = _rhs(t, xf, vf, p, leader, model)
    return (*_full(t + h, xf + h * dx, vf + h * dv, leader), _counters(len(xf)))


def ballistic_step(t, x, v, h, p, leader, model=idm):
    """Advance the platoon one ballistic step (constant acceleration over the step)."""
    xf, vf = x[1:], v[1:]
    _, acc = _rhs(t, xf, vf, p, leader, model)
    return (*_full(t + h, xf + h * vf + 0.5 * h**2 * acc, vf + h * acc, leader), _counters(len(xf)))


def heun_step(t, x, v, h, p, leader, model=idm):
    """Advance the platoon one Heun (explicit trapezoidal) step."""
    xf, vf = x[1:], v[1:]
    k1x, k1v = _rhs(t, xf, vf, p, leader, model)
    k2x, k2v = _rhs(t + h, xf + h * k1x, vf + h * k1v, p, leader, model)
    x_new = xf + 0.5 * h * (k1x + k2x)
    v_new = vf + 0.5 * h * (k1v + k2v)
    return (*_full(t + h, x_new, v_new, leader), _counters(2 * len(xf)))


def rk4_step(t, x, v, h, p, leader, model=idm):
    """Advance the platoon one classical fourth-order Runge-Kutta step."""
    xf, vf = x[1:], v[1:]
    k1x, k1v = _rhs(t, xf, vf, p, leader, model)
    k2x, k2v = _rhs(t + h / 2, xf + h / 2 * k1x, vf + h / 2 * k1v, p, leader, model)
    k3x, k3v = _rhs(t + h / 2, xf + h / 2 * k2x, vf + h / 2 * k2v, p, leader, model)
    k4x, k4v = _rhs(t + h, xf + h * k3x, vf + h * k3v, p, leader, model)
    x_new = xf + h / 6 * (k1x + 2 * k2x + 2 * k3x + k4x)
    v_new = vf + h / 6 * (k1v + 2 * k2v + 2 * k3v + k4v)
    return (*_full(t + h, x_new, v_new, leader), _counters(4 * len(xf)))


def backward_euler_step(t, x, v, h, p, leader, tol, maxit, model=idm):
    """Advance the platoon one backward Euler step, front to back, with one safeguarded scalar Newton solve per follower."""
    n = len(x) - 1
    L = p["L"]
    x_new, v_new = np.empty_like(x), np.empty_like(v)
    x_new[0], v_new[0] = leader(t + h)

    # explicit Euler prediction = Newton starting guess (one evaluation per follower)
    _, acc_old = _rhs(t, x[1:], v[1:], p, leader, model)
    acc_evals, iters, failures, fallbacks = n, 0, 0, 0

    for i in range(1, n + 1):
        w = v[i] + h * acc_old[i - 1]
        lo, hi = -np.inf, np.inf
        converged = False
        for _ in range(maxit):
            s = x_new[i - 1] - (x[i] + h * w) - L
            acc, da_ds, da_dv, da_ddv = model.acceleration_and_partials(s, w, w - v_new[i - 1], p)
            acc_evals += 1
            iters += 1
            g = w - v[i] - h * acc
            if g < 0.0:
                lo = w
            elif g > 0.0:
                hi = w
            dw = -g / (1.0 - h * (-h * da_ds + da_dv + da_ddv))
            if not (abs(dw) < tol or lo < w + dw < hi):  # a big step left the bracket (or is NaN): fall back
                fallbacks += 1
                if np.isfinite(lo) and np.isfinite(hi):
                    dw = 0.5 * (lo + hi) - w
                else:
                    dw = max(1.0, abs(g)) * (1.0 if np.isinf(hi) else -1.0)
            w = float(w + dw)
            if not np.isfinite(w):
                break
            if abs(dw) < tol:
                converged = True
                break
        failures += not converged
        v_new[i] = w  # a failed solve keeps its last iterate; it is counted, and non-finite values stop the run in simulate
        x_new[i] = x[i] + h * w

    return x_new, v_new, _counters(acc_evals, deriv_evals=acc_evals - n, newton_iters=iters,
                                   newton_failures=failures, newton_fallbacks=fallbacks)


STEPS = {
    "euler": euler_step,
    "ballistic": ballistic_step,
    "heun": heun_step,
    "rk4": rk4_step,
    "backward_euler": backward_euler_step,
}
