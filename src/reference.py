"""Reference ("exact") solution (placeholder, M0).

Purpose
-------
No closed-form solution exists for the platoon, so errors are measured
against RK4 run with a very small step. The reference error is checked by
halving that step: the reference must be much more accurate than the
smallest error measured in the experiments.

What it will contain
--------------------
- Run ``simulate`` with RK4 and the reference step ``H_REF`` from ``config``.
- Step-halving check: run again with ``H_REF / 2``, compare at the common
  observation times, and report the difference as the estimated reference
  error.
- Save the reference trajectories and the error estimate to ``results/``.

Inputs / outputs (SI units)
---------------------------
- inputs: IDM params, leader callable, reference step [s], observation
  times [s].
- outputs: reference ``x`` [m], ``v`` [m/s] at observation times, and the
  estimated reference error [m/s]; saved as ``.npz`` in ``results/``
  (exact file name and fields fixed in M3).

Dependencies
------------
Uses ``simulate`` (CLAUDE.md, section 5).
"""

# TODO: compute_reference(params, leader, h_ref, t_obs)
#         takes: IDM params, leader callable, reference step [s], observation times [s]
#         returns: t_obs, x_ref [m], v_ref [m/s]
#
# TODO: estimate_reference_error(params, leader, h_ref, t_obs)
#         takes: same as compute_reference
#         returns: estimated reference error [m/s] from comparing h_ref and h_ref/2
#
# TODO: save_reference(path, t_obs, x_ref, v_ref, ref_error)
#         takes: output path in results/, reference arrays and error estimate
#         returns: nothing; writes one .npz file
#
# TODO: load_reference(path)
#         takes: path to a saved reference .npz
#         returns: t_obs, x_ref, v_ref, ref_error
