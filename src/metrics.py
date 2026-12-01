"""Error and traffic metrics (placeholder, M0).

Purpose
-------
Turn trajectories into the numbers shown in the report: accuracy (error vs
reference) and traffic behaviour (disturbance amplitude, minimum gaps, gap
violations).

What it will contain
--------------------
- Speed error vs the reference at the common observation times. Exact
  definition (which norm, which vehicles, which times) fixed in M4.
- Disturbance amplitude per vehicle: ``A_i = max_t |v_i(t) - v_eq|``,
  where ``v_eq`` is the initial equilibrium speed.
- Minimum gap per vehicle over the run, and its error vs the reference.
- Count of gap violations (gap <= 0).

Inputs / outputs (SI units)
---------------------------
- inputs: arrays ``x`` [m] and ``v`` [m/s] of shape (n_obs, N+1) for a
  run and for the reference; vehicle length ``L`` [m]; ``v_eq`` [m/s].
- outputs: speed error [m/s], amplitudes ``A_i`` [m/s] (length N),
  minimum gaps [m] (length N), minimum-gap errors [m] (length N),
  number of gap violations [-].

Dependencies
------------
Uses nothing (CLAUDE.md, section 5). Works on plain NumPy arrays only.
"""

# TODO: speed_error(v, v_ref)
#         takes: speeds of a run and of the reference at the same observation times [m/s]
#         returns: one error number [m/s]; exact definition fixed in M4
#
# TODO: disturbance_amplitude(v, v_eq)
#         takes: speeds [m/s], equilibrium speed v_eq [m/s]
#         returns: A_i = max over t of |v_i(t) - v_eq| for each follower [m/s]
#
# TODO: gaps(x, L)
#         takes: positions [m], vehicle length [m]
#         returns: gaps s_i = x[i-1] - x[i] - L for each follower at each time [m]
#
# TODO: min_gap(x, L)
#         takes: positions [m], vehicle length [m]
#         returns: minimum gap over time for each follower [m]
#
# TODO: min_gap_error(x, x_ref, L)
#         takes: positions of a run and of the reference [m], vehicle length [m]
#         returns: min-gap difference vs reference for each follower [m]
#
# TODO: count_gap_violations(x, L)
#         takes: positions [m], vehicle length [m]
#         returns: number of (vehicle, time) entries with gap <= 0 [-]
