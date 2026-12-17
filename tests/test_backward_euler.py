"""Checks for backward Euler + Newton on the linear relaxation v' = (v_target - v)/tau.

Closed-form backward Euler step:  v+ = (v + h*v_target/tau) / (1 + h/tau).
Forward Euler multiplies the deviation by (1 - h/tau), so it grows when h > 2*tau;
backward Euler divides it by (1 + h/tau), so it always shrinks.
"""
from types import SimpleNamespace

import numpy as np
import pytest

from src.config import BASELINE as P, NEWTON
from src.integrators import backward_euler_step, euler_step

V_TARGET, TAU = 10.0, 2.0

# acceleration model that ignores the gap: acc = (v_target - v) / tau
RELAX = SimpleNamespace(
    acceleration=lambda s, v, dv, p: (V_TARGET - v) / TAU,
    acceleration_and_partials=lambda s, v, dv, p: ((V_TARGET - v) / TAU, 0.0, -1.0 / TAU, 0.0),
)
FAR_LEADER = lambda t: (1e6, 0.0)  # leader far away; irrelevant for this model


def test_linear_relaxation_closed_form():
    """One backward Euler step equals the closed-form update; Newton needs at most 2 iterations (linear g)."""
    h, v_old = 0.7, 25.0
    x, v = np.array([1e6, 0.0]), np.array([0.0, v_old])
    x_new, v_new, c = backward_euler_step(0.0, x, v, h, P, FAR_LEADER, model=RELAX, **NEWTON)
    v_exact = (v_old + h * V_TARGET / TAU) / (1 + h / TAU)
    assert v_new[1] == pytest.approx(v_exact, abs=1e-12)
    assert x_new[1] == pytest.approx(h * v_exact)
    assert c["newton_failures"] == 0 and c["newton_iters"] <= 2


def test_stable_where_forward_euler_grows():
    """With h = 3*tau (> 2*tau) forward Euler's deviation grows; backward Euler's shrinks."""
    h = 3 * TAU
    xe = xb = np.array([1e6, 0.0])
    ve = vb = np.array([0.0, 25.0])
    dev0 = abs(25.0 - V_TARGET)
    for n in range(10):
        xe, ve, _ = euler_step(n * h, xe, ve, h, P, FAR_LEADER, model=RELAX)
        xb, vb, _ = backward_euler_step(n * h, xb, vb, h, P, FAR_LEADER, model=RELAX, **NEWTON)
    assert abs(ve[1] - V_TARGET) > 100 * dev0
    assert abs(vb[1] - V_TARGET) < 1e-3 * dev0
