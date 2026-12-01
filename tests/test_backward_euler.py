"""Checks for backward Euler with Newton (placeholder, M0).

Purpose
-------
Verify the implicit solver in ``src.integrators`` (added in M6).

What it will contain
--------------------
- Linear relaxation ``v' = (v_target - v) / tau`` has a closed-form backward
  Euler step ``v_new = (v + h v_target / tau) / (1 + h / tau)``. The Newton
  solve must reproduce it (and converge in very few iterations, since the
  problem is linear).
- At small step sizes, backward Euler agrees with the explicit methods on
  the platoon problem.

Inputs / outputs
----------------
pytest test functions; no files written.

Run from the repo root:  python -m pytest tests/test_backward_euler.py

Dependencies
------------
``src.integrators`` (and ``src.simulate`` for the platoon comparison).
"""

# TODO: test_linear_relaxation_closed_form()
#         checks: one backward Euler step matches the closed-form update above
#
# TODO: test_agrees_with_explicit_at_small_steps()
#         checks: backward Euler and RK4 trajectories are close for a small h
