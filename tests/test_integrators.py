"""Checks for the explicit integrators (placeholder, M0).

Purpose
-------
Verify ``src.integrators`` against problems with known answers.

What it will contain
--------------------
- Constant braking: with a constant deceleration the ballistic update is
  exact, so it must reproduce the exact stopping distance ``v^2 / (2 b)``.
- Observed order on a smooth test case: halving the step size should give
  an observed order close to 1 for forward Euler and close to 4 for RK4.

Inputs / outputs
----------------
pytest test functions; no files written.

Run from the repo root:  python -m pytest tests/test_integrators.py

Dependencies
------------
``src.integrators`` (and ``src.idm`` / ``src.simulate`` if needed).
"""

# TODO: test_ballistic_constant_braking_stopping_distance()
#         checks: ballistic stopping distance equals the exact value v^2 / (2 b)
#
# TODO: test_observed_order_euler()
#         checks: error ratio under step halving gives observed order close to 1
#
# TODO: test_observed_order_rk4()
#         checks: error ratio under step halving gives observed order close to 4
