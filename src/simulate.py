"""Platoon time loop (placeholder, M0).

Purpose
-------
Run one full simulation: build the equilibrium initial state, call one
integrator step after another, apply the single stopping treatment, and
collect trajectories and counters.

What it will contain
--------------------
- ``simulate(method, h, params, leader, ...)``:
    1. Initial state: all vehicles at the leader's initial speed, spaced at
       the IDM equilibrium gap ``s_e(v)`` (from ``idm``).
    2. Time loop with step ``h`` using the chosen method from
       ``integrators``.
    3. After each step, apply the stopping treatment (one function, used
       identically by every method). Follows [1], Sec. 2.4 — to verify
       against the paper; exact rule fixed in M2.
    4. Store states at common observation times, so runs with different
       ``h`` can be compared point by point.
    5. Count events instead of hiding them.
- ``apply_stopping`` (helper): the stopping treatment itself.

Inputs / outputs (SI units)
---------------------------
- inputs: method name (str), step ``h`` [s], IDM params, leader callable
  ``t -> (x0, v0)``, duration [s], observation times [s].
- outputs:
    * ``t_obs`` observation times                   [s]
    * ``x``     positions at ``t_obs``, shape (n_obs, N+1) [m]
    * ``v``     speeds at ``t_obs``, shape (n_obs, N+1)    [m/s]
    * counters [-]: acceleration evaluations, stopping corrections,
      gap violations (gap <= 0), Newton iterations, Newton failures.

Dependencies
------------
Uses ``idm``, ``integrators``, ``leaders`` (CLAUDE.md, section 5).
"""

# TODO: simulate(method, h, params, leader, t_end, t_obs, ...)
#         takes: method name, step h [s], IDM params, leader callable,
#                duration [s], observation times [s]
#         returns: t_obs, x_obs, v_obs, and a counters record
#                  {acc_evals, stop_corrections, gap_violations,
#                   newton_iters, newton_failures}
#         note: equilibrium initial state from idm.equilibrium_gap;
#               decide in M2 how observation times line up with the step grid
#
# TODO: apply_stopping(x_old, v_old, x_new, v_new, h)
#         takes: state before and after one step
#         returns: corrected (x_new, v_new) and number of corrections made
#         note: single rule for every method; follow [1], Sec. 2.4 (to verify);
#               document the exact rule in report.md and the final report
#
# TODO (helper, optional): initial_state(params, leader, N)
#         takes: IDM params, leader callable, platoon size
#         returns: (x, v) at t = 0 in equilibrium behind the leader
