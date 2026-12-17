"""Checks for experiments/exp3a_cutin.py (cut-in test): observed vs predicted limit, backward Euler at large h."""
from experiments import exp3a_cutin as e
from src.config import EXP3A, BASELINE


def test_euler_observed_limit_matches_prediction():
    """BASELINE, v_eq = 5 m/s: forward Euler's observed limit is within 2% of the predicted h_max."""
    h_pred = e.predicted("euler", 5.0, BASELINE)
    h_obs = e.observed_limit("euler", BASELINE, 5.0, h_pred, EXP3A["delta"])
    assert abs(h_obs - h_pred) / h_pred < 0.02


def test_backward_euler_fades_at_ten_times_euler_limit():
    """BASELINE, v_eq = 5 m/s: backward Euler damps the nudge at 10x forward Euler's predicted limit."""
    h = 10.0 * e.predicted("euler", 5.0, BASELINE)
    _, D, v, _ = e.nudge_run("backward_euler", h, BASELINE, 5.0, EXP3A["delta"])
    assert not e.grows(D, v, EXP3A["delta"])


def test_settle_time_and_sign_changes():
    """settle_time is the first time after which D stays below the level (NaN if never); sign_changes counts y crossings."""
    import numpy as np
    t, D = np.arange(5.0), np.array([1.0, 0.001, 0.5, 0.001, 0.0])
    assert e.settle_time(t, D, 0.01) == 3.0
    assert np.isnan(e.settle_time(t, D[::-1], 0.01))
    assert e.sign_changes(np.array([1.0, -1.0, -2.0, 3.0]), np.ones(4), 1.0) == 2
