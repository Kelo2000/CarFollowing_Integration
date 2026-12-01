"""Checks for the IDM acceleration (placeholder, M0).

Purpose
-------
Verify ``src.idm`` against answers known from the IDM formula.

What it will contain
--------------------
- At the equilibrium gap ``s_e(v)`` with ``dv = 0``, the acceleration is
  (numerically) zero.
- Free-road behaviour: with a very large gap, the acceleration approaches
  the free-road IDM term (positive below the desired speed, zero at it).

Inputs / outputs
----------------
pytest test functions; no files written. Parameters from ``src.config``.

Run from the repo root:  python -m pytest tests/test_idm.py

Dependencies
------------
``src.idm``, ``src.config``.
"""

# TODO: test_zero_acceleration_at_equilibrium_gap()
#         checks: acceleration(s_e(v), v, 0) is close to zero for several speeds v
#
# TODO: test_free_road_behaviour()
#         checks: for a very large gap, acceleration matches the free-road term;
#                 positive below v0, close to zero at v0
