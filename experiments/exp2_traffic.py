"""Experiment 2 — traffic behaviour (placeholder, M0).

Purpose
-------
Check whether numerical error changes the traffic picture: how a speed
disturbance grows or shrinks along the platoon, and how close vehicles get.

What it will contain
--------------------
1. Read the saved Experiment 1 results from ``results/`` (NO rerun of the
   simulations).
2. Disturbance amplitude ``A_i = max_t |v_i(t) - v_eq|`` vs vehicle index
   ``i`` for selected step sizes and methods, compared with the reference.
3. Minimum-gap comparison table: minimum gap per method / step size and its
   error vs the reference.

Figure names: descriptive names for now (e.g. ``exp2_amplitude_vs_vehicle.pdf``).
Final ``figN_...`` names are set in M8 once the report order is known.

Inputs / outputs (SI units)
---------------------------
- inputs: Experiment 1 results in ``results/``; selected step sizes from
  ``src.config``.
- outputs:
    * ``figures/``: amplitude ``A_i`` [m/s] vs vehicle index [-].
    * ``tables/``: minimum gaps [m] and their errors [m].

Run from the repo root:  python -m experiments.exp2_traffic

Dependencies
------------
Imports only from ``src`` (config, metrics). Requires Experiment 1 to have
been run first.
"""

# TODO: load_exp1_results()
#         takes: nothing (path from src.config)
#         returns: the saved Exp 1 trajectories / numbers needed here
#         note: fail with a clear message if Exp 1 results are missing
#
# TODO: make_amplitude_figure()
#         takes: loaded results
#         returns: nothing; writes A_i vs vehicle index PDF to figures/
#
# TODO: make_min_gap_table()
#         takes: loaded results
#         returns: nothing; writes minimum-gap comparison table to tables/
#
# TODO: main()
#         takes: nothing
#         returns: nothing; load, then figure, then table
