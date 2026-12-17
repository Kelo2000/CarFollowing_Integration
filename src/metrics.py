"""Error and cost metrics computed from saved trajectories.

Inputs are arrays of shape (n_obs, N+1) at the common observation times (column 0 = leader).

    speed error      e_i = mean_t |v_i(t) - v_i^ref(t)|,  E_v = max_i e_i                 [m/s]
    cost             acc_evals / (N * t_end)  = evaluations per follower per second    [1/s]
                     (explicit methods: 1/h, 1/h, 2/h, 4/h for euler, ballistic, heun, rk4)
    observed order   p_k = log(E_v(h_k) / E_v(h_{k+1})) / log(h_k / h_{k+1})           [-]
(The minimum gap per follower is tracked at every time step inside ``simulate``.)

A failed run has NaN rows after the failure, so its errors are NaN (shown as gaps in plots).

Dependencies: none.
"""
import numpy as np


def speed_error(v, v_ref):
    """Return the per-follower mean absolute speed error [m/s] and E_v, its maximum over followers."""
    per_vehicle = np.mean(np.abs(v[:, 1:] - v_ref[:, 1:]), axis=0)
    return per_vehicle, float(np.max(per_vehicle))


def cost(acc_evals, n_followers, t_end):
    """Return IDM acceleration evaluations per follower per simulated second [1/s]."""
    return acc_evals / (n_followers * t_end)


def observed_order(h, err):
    """Return the observed orders between successive step sizes (slopes of log err vs log h)."""
    h, err = np.asarray(h, float), np.asarray(err, float)
    return np.diff(np.log(err)) / np.diff(np.log(h))

