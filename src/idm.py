"""Intelligent Driver Model (IDM) acceleration (placeholder, M0).

Purpose
-------
The right-hand side of the car-following ODE: the IDM acceleration of a
follower given its gap, its speed and its speed difference to the vehicle
in front. Also the equilibrium gap (for the initial condition) and the
derivative needed by Newton's method in backward Euler.

What it will contain
--------------------
- Desired gap ``s*(v, dv)``.
- Acceleration ``a(s, v, dv, params)``.
- Equilibrium gap ``s_e(v)`` (gap at which acceleration is zero for a
  constant speed ``v``), used to build the initial platoon state.
- Derivative of the acceleration with respect to the follower's own speed,
  as needed by the scalar Newton solve in backward Euler (M6).

All functions work element-wise on NumPy arrays (one entry per follower)
as well as on scalars.

Inputs / outputs (SI units)
---------------------------
- ``s``  gap to the vehicle in front                  [m]
- ``v``  follower speed                               [m/s]
- ``dv`` speed difference ``v_i - v_{i-1}`` (positive when closing in) [m/s]
- ``params`` one IDM parameter set from ``config`` (v0, T, a, b, s0, delta, L)
- returns: desired gap [m], acceleration [m/s^2], equilibrium gap [m],
  or derivative of acceleration w.r.t. speed [1/s].

Handling of s <= 0
------------------
A non-positive gap makes the interaction term blow up or become undefined.
The function must not silently repair this. Planned treatment (to fix in
M1/M2): detect ``s <= 0`` and handle it in one documented way (e.g. flag it
so ``simulate`` counts it as a gap violation). Invalid runs are reported,
not hidden (CLAUDE.md, section 4).

Dependencies
------------
Uses nothing (CLAUDE.md, section 5).
"""

# TODO: desired_gap(v, dv, params)
#         takes: speed v [m/s], speed difference dv [m/s], IDM params
#         returns: desired gap s* [m] (array or scalar)
#
# TODO: acceleration(s, v, dv, params)
#         takes: gap s [m], speed v [m/s], speed difference dv [m/s], IDM params
#         returns: IDM acceleration [m/s^2] (array or scalar)
#         note: decide and document how s <= 0 is handled (see docstring)
#
# TODO: equilibrium_gap(v, params)
#         takes: constant speed v [m/s], IDM params
#         returns: gap s_e [m] at which acceleration is zero (for the initial state)
#
# TODO: dacc_dv(s, v, dv, params)
#         takes: gap s [m], speed v [m/s], speed difference dv [m/s], IDM params
#         returns: derivative of acceleration w.r.t. the follower's own speed [1/s],
#                  including the effect of v on s* and on dv; used by Newton (M6)
#         note: in backward Euler the gap also depends on the new speed through
#               the position update; the total derivative is assembled in
#               integrators.backward_euler_step
