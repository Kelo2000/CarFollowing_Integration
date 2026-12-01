"""One-step time integrators for the platoon (placeholder, M0).

Purpose
-------
Advance the follower states by one step of size ``h``. Five methods:

- Explicit (new state computed directly from the old state, all followers
  at once): forward Euler, ballistic update, Heun, RK4.
- Implicit (new state appears on both sides of the update, so an equation
  must be solved): backward Euler with Newton's method.

What it will contain
--------------------
- ``euler_step``, ``ballistic_step``, ``heun_step``, ``rk4_step``: explicit;
  every follower is updated from the old state in one vectorised step.
  Heun and RK4 need the leader state at intermediate stage times, so they
  receive the leader as a callable ``t -> (x0, v0)``.
- ``backward_euler_step``: implicit; solved front to back. For follower
  ``i`` the new state of vehicle ``i-1`` is already known, so each follower
  needs one scalar Newton solve for its own new speed.
- Every step function also returns how many IDM acceleration evaluations it
  used (the cost measure; CLAUDE.md, section 4).

Inputs / outputs (SI units)
---------------------------
- inputs: time ``t`` [s], step ``h`` [s], positions ``x`` [m] and speeds
  ``v`` [m/s] (length N+1, index 0 = leader), IDM params, leader callable.
- outputs: new ``x`` [m], new ``v`` [m/s], number of acceleration
  evaluations [-]; backward Euler additionally returns Newton iteration
  counts per follower [-] and failure flags per follower [bool].

Stopping treatment is NOT applied here; it is applied once, identically for
every method, in ``simulate``.

Dependencies
------------
Uses ``idm`` only (CLAUDE.md, section 5). The leader arrives as an argument,
so this module does not import ``leaders``.
"""

# TODO: euler_step(t, x, v, h, params, leader)
#         takes: time, state (x, v), step h, IDM params, leader callable
#         returns: (x_new, v_new, n_acc_evals)
#
# TODO: ballistic_step(t, x, v, h, params, leader)
#         takes: same as euler_step
#         returns: (x_new, v_new, n_acc_evals)
#         note: position uses the constant-acceleration update over the step
#
# TODO: heun_step(t, x, v, h, params, leader)
#         takes: same as euler_step; queries leader at t and t + h
#         returns: (x_new, v_new, n_acc_evals)
#
# TODO: rk4_step(t, x, v, h, params, leader)
#         takes: same as euler_step; queries leader at t, t + h/2, t + h
#         returns: (x_new, v_new, n_acc_evals)
#
# TODO: backward_euler_step(t, x, v, h, params, leader, newton_tol, newton_maxit)
#         takes: same as euler_step plus Newton tolerance and max iterations
#         returns: (x_new, v_new, n_acc_evals, newton_iters, newton_failed)
#         note: loop followers front to back; one scalar Newton solve per follower
#               for its new speed; uses idm.dacc_dv for the Newton derivative;
#               a failed solve is flagged, not hidden
#
# TODO (helper, optional): _rhs(t, x, v, params, leader)
#         takes: time and full state
#         returns: (dx/dt, dv/dt) for all followers, plus 1 evaluation counted per follower
