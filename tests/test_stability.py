"""Checks for src/stability.py: scan vs closed form, A-stability, Jacobian, and a nonlinear check."""
import numpy as np
import pytest

from src import idm, stability
from src.config import BASELINE, EXP3_V_GRID, STABILITY_SCAN as S
from src.integrators import euler_step

SCAN = (S["h_lo"], S["h_hi"], S["n_scan"], S["tol"])


@pytest.mark.parametrize("p", [BASELINE])
def test_euler_scan_matches_closed_form(p):
    """The scanned+bisected forward Euler limit equals -2*Re(lam)/|lam|^2 within 1e-3 s."""
    for v in EXP3_V_GRID[::6]:
        assert stability.h_max("euler", v, p, *SCAN) == pytest.approx(
            stability.euler_h_max_closed_form(v, p), abs=1e-3)


@pytest.mark.parametrize("p", [BASELINE])
def test_backward_euler_has_no_limit(p):
    """Backward Euler is stable for every scanned step on the whole speed grid (A-stability)."""
    assert all(stability.h_max("backward_euler", v, p, *SCAN) == np.inf for v in EXP3_V_GRID)


@pytest.mark.parametrize("v", [0.5, 5.0, 15.0])
def test_jacobian_matches_finite_differences(v):
    """J built from idm.py derivatives equals a finite-difference Jacobian of (y' = -u, u' = acc - 0)."""
    p = BASELINE
    s_e = idm.equilibrium_gap(v, p)
    rhs = lambda y, u: np.array([-u, idm.acceleration(s_e + y, v + u, u, p)])
    e = 1e-6
    J_fd = np.column_stack([(rhs(e, 0) - rhs(-e, 0)) / (2 * e), (rhs(0, e) - rhs(0, -e)) / (2 * e)])
    J, _ = stability.jacobian(v, p)
    assert J == pytest.approx(J_fd, rel=1e-6, abs=1e-9)


@pytest.mark.parametrize("factor, grows", [(0.9, False), (1.1, True)])
def test_nonlinear_nudge_decays_or_grows(factor, grows):
    """One follower at 5 m/s (BASELINE), gap nudged by 0.1 m: forward Euler damps it below h_max and amplifies it above."""
    p, v = BASELINE, 5.0
    h = factor * stability.h_max("euler", v, p, *SCAN)
    s_e = idm.equilibrium_gap(v, p)
    leader = lambda t: (v * t, v)
    x, vel = np.array([0.0, -s_e - p["L"] + 0.1]), np.array([v, v])  # gap nudged by -0.1 m
    for n in range(60):
        x, vel, _ = euler_step(n * h, x, vel, h, p, leader)
        final = abs(x[0] - x[1] - p["L"] - s_e)
        if final > 1.0:  # clearly growing; stop before it overflows
            break
    assert (final > 0.1) if grows else (final < 0.01)


@pytest.mark.parametrize("p", [BASELINE])
@pytest.mark.parametrize("v", [1.0, 5.0, 15.0])
def test_two_follower_platoon_has_single_follower_eigenvalues_twice(p, v):
    """The linearized 2-follower matrix (state y1, u1, y2, u2) is block lower-triangular, so its eigenvalues are J's, each twice."""
    _, f_s, f_v, f_dv = idm.acceleration_and_partials(idm.equilibrium_gap(v, p), v, 0.0, p)
    g = f_v + f_dv
    A4 = np.array([[0.0, -1.0, 0.0, 0.0],      # y1' = -u1
                   [f_s, g, 0.0, 0.0],         # u1' = f_s*y1 + g*u1
                   [0.0, 1.0, 0.0, -1.0],      # y2' = u1 - u2
                   [0.0, -f_dv, f_s, g]])      # u2' = f_s*y2 + g*u2 - f_dv*u1
    _, lam = stability.jacobian(v, p)
    key = lambda z: (round(z.real, 6), round(z.imag, 6))
    got = sorted(np.linalg.eigvals(A4), key=key)
    want = sorted(np.concatenate([lam, lam]), key=key)
    assert np.allclose(got, want, atol=1e-6)  # repeated eigenvalues are only accurate to about sqrt(machine eps)


def test_forward_euler_hmax_approx_close_at_low_speed():
    """At 1 m/s (complex eigenvalues, v << v0) the approximation T + v/(2*sqrt(ab)) is within 5% of the exact limit."""
    for p in (BASELINE,):
        assert stability.forward_euler_hmax_approx(1.0, p) == pytest.approx(
            stability.euler_h_max_closed_form(1.0, p), rel=0.05)
