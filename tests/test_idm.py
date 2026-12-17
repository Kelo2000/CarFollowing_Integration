"""Checks for src/idm.py against answers known from the IDM formula."""
import numpy as np
import pytest

from src import idm
from src.config import BASELINE as P


def test_zero_acceleration_at_equilibrium_gap():
    """At the equilibrium gap with dv = 0 the acceleration is zero (to rounding)."""
    v = np.array([1.0, 5.0, 15.0, 25.0])
    acc = idm.acceleration(idm.equilibrium_gap(v, P), v, 0.0, P)
    assert np.allclose(acc, 0.0, atol=1e-12)


def test_free_road_behaviour():
    """With a huge gap only the free-road term a*(1 - (v/v0)^delta) remains."""
    v = np.array([0.0, 15.0, P["v0"]])
    acc = idm.acceleration(1e9, v, 0.0, P)
    assert np.allclose(acc, P["a"] * (1 - (v / P["v0"]) ** P["delta"]), atol=1e-9)
    assert acc[0] == pytest.approx(P["a"]) and acc[-1] == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize("s, v, dv", [(20.0, 12.0, 1.5),    # max(0, .) active
                                      (8.0, 3.0, -10.0),     # max(0, .) inactive
                                      (30.0, -0.5, 0.3)])    # small negative speed (RK4 stage)
def test_partials_match_finite_differences(s, v, dv):
    """Analytic partial derivatives agree with central finite differences."""
    acc, da_ds, da_dv, da_ddv = idm.acceleration_and_partials(s, v, dv, P)
    e = 1e-6
    f = lambda s_, v_, dv_: idm.acceleration(s_, v_, dv_, P)
    assert acc == pytest.approx(f(s, v, dv))
    assert da_ds == pytest.approx((f(s + e, v, dv) - f(s - e, v, dv)) / (2 * e), rel=1e-6)
    assert da_dv == pytest.approx((f(s, v + e, dv) - f(s, v - e, dv)) / (2 * e), rel=1e-6, abs=1e-8)
    assert da_ddv == pytest.approx((f(s, v, dv + e) - f(s, v, dv - e)) / (2 * e), rel=1e-6, abs=1e-8)


def test_nonpositive_gap_stays_finite():
    """A gap <= 0 gives a finite, strongly negative acceleration instead of a crash."""
    acc = idm.acceleration(np.array([0.0, -3.0]), 10.0, 0.0, P)
    assert np.all(np.isfinite(acc)) and np.all(acc < -100.0)
