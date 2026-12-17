"""Linear stability prediction: the largest stable step h_max of each method.

Setup: one follower behind a leader driving at constant speed v_eq, at the equilibrium gap
s_e(v_eq). Small errors: y = gap error [m], u = speed error [m/s]. Since s' = v_L - v and
v' = acc(s, v, v - v_L), linearizing at (s_e, v_eq, dv = 0) gives

    y' = -u
    u' = f_s*y + g*u,        g = f_v + f_dv,        J = [[0, -1], [f_s, g]]

with f_s, f_v, f_dv the IDM partial derivatives (from idm.acceleration_and_partials).

One step maps the error e = (y, u) to M(h) @ e, read off from each method's update rule
(the leader moves exactly, so only the follower's update enters the error):
    forward Euler:  y+ = y - h*u,  u+ = u + h*(f_s*y + g*u)                 ->  M = I + h*J
    ballistic:      y+ = y - h*u - h^2/2*(f_s*y + g*u),  u+ = as Euler
                    ->  M = [[1 - h^2/2*f_s, -h - h^2/2*g], [h*f_s, 1 + h*g]]
    backward Euler: e+ = e + h*J @ e+                                       ->  M = inv(I - h*J)
The error dies out if the spectral radius rho(M(h)) = max |eigenvalue| < 1.
Forward Euler closed form: |1 + h*lam| < 1  <=>  h < -2*Re(lam)/|lam|^2 (for each eigenvalue).
Backward Euler: its eigenvalues are 1/(1 - h*lam), of size < 1 for every h > 0 when
Re(lam) < 0, so it has no step limit (A-stability, [2]).

Dependencies: idm.
"""
import numpy as np

from src import idm


def jacobian(v_eq, p):
    """Return the 2x2 Jacobian J of the linearized (gap error, speed error) system at speed v_eq, and its eigenvalues."""
    _, f_s, f_v, f_dv = idm.acceleration_and_partials(idm.equilibrium_gap(v_eq, p), v_eq, 0.0, p)
    J = np.array([[0.0, -1.0], [float(f_s), float(f_v + f_dv)]])
    return J, np.linalg.eigvals(J)


def step_matrix(method, h, J):
    """Return the one-step error matrix M(h) of 'euler', 'ballistic' or 'backward_euler' for Jacobian J."""
    I = np.eye(2)
    if method == "euler":
        return I + h * J
    if method == "ballistic":
        f_s, g = J[1, 0], J[1, 1]
        return np.array([[1 - 0.5 * h**2 * f_s, -h - 0.5 * h**2 * g], [h * f_s, 1 + h * g]])
    if method == "backward_euler":
        return np.linalg.inv(I - h * J)
    raise ValueError(method)


def spectral_radius(method, h, J):
    """Return the largest eigenvalue size of M(h)."""
    return float(np.max(np.abs(np.linalg.eigvals(step_matrix(method, h, J)))))


def h_max(method, v_eq, p, h_lo, h_hi, n_scan, tol):
    """Return the first step size where rho(M(h)) >= 1 (scan h_lo..h_hi, then bisect to tol), or inf if none."""
    J, _ = jacobian(v_eq, p)
    grid = np.geomspace(h_lo, h_hi, n_scan)  # shortcut: a stable window narrower than the grid spacing would be missed
    unstable = [spectral_radius(method, h, J) >= 1.0 for h in grid]
    if not any(unstable):
        return np.inf
    k = unstable.index(True)
    if k == 0:
        return h_lo
    a, b = grid[k - 1], grid[k]
    while b - a > tol:
        mid = 0.5 * (a + b)
        a, b = (a, mid) if spectral_radius(method, mid, J) >= 1.0 else (mid, b)
    return 0.5 * (a + b)


def euler_h_max_closed_form(v_eq, p):
    """Return forward Euler's limit min over eigenvalues of -2*Re(lam)/|lam|^2."""
    _, lam = jacobian(v_eq, p)
    return float(np.min(-2.0 * lam.real / np.abs(lam) ** 2))


def forward_euler_hmax_approx(v_eq, p):
    """Return the approximate forward Euler limit T + v_eq/(2*sqrt(a*b)) (complex eigenvalues, v_eq << v0)."""
    # derivation to be verified by Kelo: complex eigenvalues give h_max = -2*Re(lam)/|lam|^2 = -g/f_s (|lam|^2 = det J = f_s);
    # with s ~ s* (v_eq << v0) and the free-road term in f_v dropped, -g/f_s -> T + v_eq/(2*sqrt(a*b)).
    return p["T"] + v_eq / (2.0 * np.sqrt(p["a"] * p["b"]))
