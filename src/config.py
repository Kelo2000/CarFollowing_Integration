"""All project parameters in one place (placeholder, M0).

Purpose
-------
Single source of every number used by the code. Experiment scripts and
``src`` modules read their settings from here; no numbers are hard-coded
elsewhere (CLAUDE.md, section 4).

What it will contain
--------------------
- Two IDM parameter sets, ``BASELINE`` and ``SHORT_GAP``. Both have the same
  values except ``SHORT_GAP`` uses a smaller desired time gap ``T``.
  Fields (SI units):
    * ``v0``    desired speed                      [m/s]
    * ``T``     desired time gap                   [s]
    * ``a``     maximum acceleration               [m/s^2]
    * ``b``     comfortable deceleration           [m/s^2]
    * ``s0``    minimum standstill gap             [m]
    * ``delta`` acceleration exponent              [-]
    * ``L``     vehicle length (same for all cars) [m]
- Platoon size ``N`` (number of followers; the leader is vehicle 0).
- Simulated duration                                [s]
- Leader-profile parameters for the smooth and brake-stop profiles
  (speeds in m/s, times in s, decelerations in m/s^2).
- Step-size list for Experiment 1                   [s]
- Step-size list for Experiment 3                   [s]
- Reference step size (fine-step RK4)               [s]
- Output paths: ``results/``, ``figures/``, ``tables/``.

Inputs / outputs
----------------
No inputs. Exposes constants only; no functions.

Dependencies
------------
Uses nothing (CLAUDE.md, section 5).
"""

# TODO (Kelo): every value below is "TBD by Kelo".
# TODO: BASELINE    = IDM parameter set {v0, T, a, b, s0, delta, L}        -> TBD by Kelo
# TODO: SHORT_GAP   = same as BASELINE except smaller T                     -> TBD by Kelo
# TODO: N           = number of followers in the platoon                    -> TBD by Kelo
# TODO: T_END       = simulated duration [s]                                -> TBD by Kelo
# TODO: SMOOTH_LEADER     = parameters of the smooth speed-drop profile     -> TBD by Kelo
# TODO: BRAKE_STOP_LEADER = parameters of the brake / stand / restart profile -> TBD by Kelo
# TODO: EXP1_STEPS  = list of step sizes h for Experiment 1 [s]             -> TBD by Kelo
# TODO: EXP3_STEPS  = list of (increasing) step sizes h for Experiment 3 [s] -> TBD by Kelo
# TODO: H_REF       = reference RK4 step size [s]                           -> TBD by Kelo
# TODO: RESULTS_DIR, FIGURES_DIR, TABLES_DIR = output folder paths          -> TBD by Kelo
