"""Checks for src/leaders.py: position is the integral of speed, and the profiles have the intended shape."""
import numpy as np
import pytest
from scipy.integrate import cumulative_trapezoid

from src.config import LEADERS
from src.leaders import make_leader


@pytest.mark.parametrize("name", ["smooth", "brake_stop"])
def test_position_is_integral_of_speed(name):
    """x_L(t) - x_L(0) equals the numerical integral of v_L over [0, t]."""
    leader = make_leader(name, LEADERS[name])
    t = np.linspace(0.0, 120.0, 240001)
    x, v = leader(t)
    assert np.max(np.abs(cumulative_trapezoid(v, t, initial=0.0) - (x - x[0]))) < 1e-5


def test_smooth_speed_stays_positive():
    """The Gaussian dip goes down to v_c - A and never below zero."""
    p = LEADERS["smooth"]
    _, v = make_leader("smooth", p)(np.linspace(0.0, 120.0, 10001))
    assert v.min() == pytest.approx(p["v_c"] - p["A"]) and v.min() > 0


def test_brake_stop_phases():
    """Cruise before braking, standstill in the middle, cruise again at the end."""
    p = LEADERS["brake_stop"]
    leader = make_leader("brake_stop", p)
    t_stop = p["t_brake"] + p["v_c"] / p["b_L"]
    assert leader(0.0)[1] == p["v_c"]
    assert leader(t_stop + 0.5 * p["t_stand"])[1] == 0.0
    assert leader(119.0)[1] == pytest.approx(p["v_c"])
    # distance travelled while braking is v_c^2 / (2 b_L)
    assert leader(t_stop)[0] - leader(p["t_brake"])[0] == pytest.approx(p["v_c"] ** 2 / (2 * p["b_L"]))
