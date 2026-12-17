"""Intelligent Driver Model (IDM): acceleration, equilibrium gap and partial derivatives.

Equations (``p`` is one parameter set from ``config``):

    s*(v, dv) = s0 + max(0, v*T + v*dv / (2*sqrt(a*b)))           desired gap [m]
    acc(s, v, dv) = a * (1 - (v/v0)^delta - (s*/s)^2)               acceleration [m/s^2]
    s_e(v) = (s0 + v*T) / sqrt(1 - (v/v0)^delta)                    equilibrium gap [m]

``s`` is the gap to the vehicle in front [m], ``v`` the own speed [m/s] and
``dv = v_i - v_{i-1}`` the speed difference [m/s] (positive when closing in).
All functions work element-wise on NumPy arrays and on scalars.

Non-positive gaps: inside the interaction term the gap is clipped to ``p["s_floor"]``
so the value stays finite (a very strong braking). This is only a numerical guard;
``simulate`` counts every gap <= 0 as a gap violation, so nothing is hidden.

Dependencies: none.
"""
import numpy as np


def desired_gap(v, dv, p):
    """Return the IDM desired gap s*(v, dv) [m]."""
    return p["s0"] + np.maximum(0.0, v * p["T"] + v * dv / (2.0 * np.sqrt(p["a"] * p["b"])))


def acceleration(s, v, dv, p):
    """Return the IDM acceleration [m/s^2] for gap s, speed v and speed difference dv."""
    s = np.maximum(s, p["s_floor"])
    return p["a"] * (1.0 - (v / p["v0"]) ** p["delta"] - (desired_gap(v, dv, p) / s) ** 2)


def equilibrium_gap(v, p):
    """Return the equilibrium gap s_e(v) [m] at which a vehicle driving at constant speed v has zero acceleration."""
    return (p["s0"] + v * p["T"]) / np.sqrt(1.0 - (v / p["v0"]) ** p["delta"])


def acceleration_and_partials(s, v, dv, p):
    """Return the IDM acceleration and its partial derivatives d/ds [1/s^2], d/dv [1/s], d/d(dv) [1/s]."""
    a, T, v0, delta = p["a"], p["T"], p["v0"], p["delta"]
    two_sqrt_ab = 2.0 * np.sqrt(a * p["b"])
    z = v * T + v * dv / two_sqrt_ab
    active = z > 0.0  # max(0, z): its derivative is taken as 0 when z <= 0, the same branch acceleration() uses
    s_star = p["s0"] + np.where(active, z, 0.0)
    dsstar_dv = np.where(active, T + dv / two_sqrt_ab, 0.0)
    dsstar_ddv = np.where(active, v / two_sqrt_ab, 0.0)

    clipped = s < p["s_floor"]
    s_c = np.maximum(s, p["s_floor"])
    acc = a * (1.0 - (v / v0) ** delta - (s_star / s_c) ** 2)
    da_ds = np.where(clipped, 0.0, 2.0 * a * s_star**2 / s_c**3)
    da_dv = -a * delta * v ** (delta - 1.0) / v0**delta - 2.0 * a * s_star * dsstar_dv / s_c**2
    da_ddv = -2.0 * a * s_star * dsstar_ddv / s_c**2
    return acc, da_ds, da_dv, da_ddv
