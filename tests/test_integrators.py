"""Checks for the integrators (and the stopping rule) against known answers.

1. Constant deceleration b from speed v: the exact stopping distance is v^2/(2b).
   The ballistic update is exact for constant acceleration, and the stopping rule places the
   vehicle exactly at the stopping point, for any step size.
2. Smooth single-follower case (Gaussian leader dip): halving h divides the error by 2^order,
   with order 1 (Euler, ballistic, backward Euler), 2 (Heun), 4 (RK4).
"""
from types import SimpleNamespace

import numpy as np
import pytest

from src.config import BASELINE as P, LEADERS, NEWTON
from src.integrators import ballistic_step
from src.leaders import make_leader
from src.simulate import apply_stopping, simulate

B, V_START = 1.5, 15.0
CONST_BRAKE = SimpleNamespace(acceleration=lambda s, v, dv, p: np.full_like(v, -B))
FAR_LEADER = lambda t: (1e6, 0.0)


@pytest.mark.parametrize("h", [0.5, 0.3, 0.7])  # 0.5 lands on the stop time (10 s); 0.3 and 0.7 do not
def test_ballistic_constant_braking_stopping_distance(h):
    """Ballistic + stopping rule stops exactly at v^2/(2b) and stays there."""
    x, v = np.array([1e6, 0.0]), np.array([0.0, V_START])
    for n in range(int(20 / h)):
        x_new, v_new, _ = ballistic_step(n * h, x, v, h, P, FAR_LEADER, model=CONST_BRAKE)
        x, v, _ = apply_stopping(x, v, x_new, v_new, h)
    assert v[1] == 0.0
    assert x[1] == pytest.approx(V_START**2 / (2 * B), abs=1e-10)


EXPECTED_ORDER = {"euler": 1, "ballistic": 1, "backward_euler": 1, "heun": 2, "rk4": 4}


@pytest.fixture(scope="module")
def smooth_reference():
    """Fine-step RK4 run of one follower behind the smooth leader (the 'exact' answer)."""
    leader = make_leader("smooth", LEADERS["smooth"])
    return leader, simulate("rk4", 0.8 / 512, P, leader, 1, 60.0, 0.8)["v"]


@pytest.mark.parametrize("method", list(EXPECTED_ORDER))
def test_observed_order(method, smooth_reference):
    """Observed order log2(E(h)/E(h/2)) matches the theoretical order within 0.3."""
    leader, v_ref = smooth_reference
    errors = [np.max(np.abs(simulate(method, h, P, leader, 1, 60.0, 0.8, newton=NEWTON)["v"] - v_ref))
              for h in (0.1, 0.05)]
    order = np.log2(errors[0] / errors[1])
    assert order == pytest.approx(EXPECTED_ORDER[method], abs=0.3), f"{method}: order {order:.2f}"


def test_min_gap_tracked_every_step():
    """The per-step minimum gap is never above the minimum over observation times, and equals it when every step is observed."""
    leader = make_leader("smooth", LEADERS["smooth"])  # brake-stop's minimum is at standstill, where both agree
    gaps_at_obs = lambda out: np.min(out["x"][:, :-1] - out["x"][:, 1:] - P["L"], axis=0)
    fine = simulate("ballistic", 0.2, P, leader, 3, 60.0, 0.8)
    assert np.all(fine["min_gap"] <= gaps_at_obs(fine))
    assert np.any(fine["min_gap"] < gaps_at_obs(fine))  # some minimum falls between observation times
    every = simulate("ballistic", 0.8, P, leader, 3, 60.0, 0.8)
    assert np.array_equal(every["min_gap"], gaps_at_obs(every))
