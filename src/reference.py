"""Reference ("exact") solution: RK4 with a very small step, checked by step halving.

The reference is the RK4 run with step h_ref. A second RK4 run with h_ref/2 estimates its
error:  ref_diff = max over observation times and followers of |v(h_ref) - v(h_ref/2)| [m/s].
Experiment 1 checks that ref_diff is at least 100x smaller than the smallest measured error.

Saved file  <results_dir>/exp1/reference_<profile>.npz  with fields
    t_obs [s] (n_obs,), x [m] (n_obs, N+1), v [m/s] (n_obs, N+1), min_gap [m] and max_v [m/s] (N,) over every step,
    h_ref [s], ref_diff [m/s],
    key (text describing every setting used; a saved file is reused only if its key matches).

Dependencies: simulate.
"""
import os

import numpy as np

from src.simulate import simulate


def compute_reference(p, leader, n_followers, t_end, dt_obs, h_ref):
    """Run RK4 at h_ref and h_ref/2; return the h_ref run and the max speed difference between the two."""
    ref = simulate("rk4", h_ref, p, leader, n_followers, t_end, dt_obs)
    half = simulate("rk4", h_ref / 2, p, leader, n_followers, t_end, dt_obs)
    ref_diff = float(np.max(np.abs(ref["v"][:, 1:] - half["v"][:, 1:])))
    return dict(t_obs=ref["t_obs"], x=ref["x"], v=ref["v"], min_gap=ref["min_gap"], max_v=ref["max_v"], h_ref=h_ref,
                ref_diff=ref_diff)


def get_reference(profile, p, leader, leader_params, n_followers, t_end, dt_obs, h_ref, results_dir, path=None):
    """Load the saved reference if its settings match, otherwise compute and save it (default path: results/exp1/)."""
    path = path or os.path.join(results_dir, "exp1", f"reference_{profile}.npz")
    key = repr((profile, sorted(p.items()), sorted(leader_params.items()), n_followers, t_end, dt_obs, h_ref))
    if os.path.exists(path):
        with np.load(path) as d:
            if str(d["key"]) == key and "max_v" in d.files:  # files saved before max_v existed are recomputed
                return {k: d[k] for k in ("t_obs", "x", "v", "min_gap", "max_v", "h_ref", "ref_diff")}
    ref = compute_reference(p, leader, n_followers, t_end, dt_obs, h_ref)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    np.savez(path, key=key, **ref)
    return ref
