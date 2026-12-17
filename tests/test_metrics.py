"""Checks for src/metrics.py on small hand-made inputs."""
import numpy as np
import pytest

from src import metrics


def test_reference_against_itself_is_zero():
    """Comparing a trajectory with itself gives zero speed error."""
    rng = np.random.default_rng(0)  # fixed seed
    v = rng.random((10, 4)) * 15
    per_vehicle, e_v = metrics.speed_error(v, v)
    assert np.all(per_vehicle == 0) and e_v == 0


def test_small_worked_example():
    """Hand-computed values for 2 followers and 2 observation times."""
    v = np.array([[15.0, 15.0, 15.0],
                  [10.0, 12.0, 14.0]])
    v_ref = np.array([[15.0, 15.0, 15.0],
                      [10.0, 11.0, 14.5]])
    per_vehicle, e_v = metrics.speed_error(v, v_ref)
    assert per_vehicle == pytest.approx([0.5, 0.25]) and e_v == pytest.approx(0.5)
    assert metrics.observed_order([0.2, 0.1], [4e-2, 1e-2]) == pytest.approx([2.0])
    assert metrics.cost(4000, 50, 20.0) == pytest.approx(4.0)
