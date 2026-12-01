"""Experiment 3 — robustness at large steps (placeholder, M0).

Purpose
-------
See what happens when the step size gets large: which methods keep valid
trajectories (no negative gaps or speeds) and which break down. Reminder:
implicit methods buy stability, not accuracy.

What it will contain
--------------------
1. Brake-stop leader profile only.
2. Methods: forward Euler, ballistic, backward Euler.
3. IDM parameter sets: ``BASELINE`` and ``SHORT_GAP``.
4. Increasing step sizes (``EXP3_STEPS``).
5. For each run record: trajectory error vs reference, minimum gap, gap
   violations, stopping corrections, Newton iterations, solver failures.
6. Save results to ``results/`` FIRST, then build a figure and a table from
   the saved results.

Figure names: descriptive names for now (e.g. ``exp3_robustness.pdf``).
Final ``figN_...`` names are set in M8 once the report order is known.

Inputs / outputs (SI units)
---------------------------
- inputs: all settings from ``src.config``; references for both parameter
  sets from ``src.reference``.
- outputs:
    * ``results/``: per (param set, method, h): error [m/s], minimum gap [m],
      counts [-]; exact format fixed in M7.
    * ``figures/``: robustness figure (PDF).
    * ``tables/``: robustness table.

Run from the repo root:  python -m experiments.exp3_robustness

Dependencies
------------
Imports only from ``src`` (config, leaders, simulate, reference, metrics).
"""

# TODO: run()
#         takes: nothing (reads src.config)
#         returns: nothing; runs every (param set, method, h) and saves to results/
#
# TODO: make_figure()
#         takes: nothing; loads saved results
#         returns: nothing; writes the robustness PDF to figures/
#
# TODO: make_table()
#         takes: nothing; loads saved results
#         returns: nothing; writes error, min gap, violations, stopping corrections,
#                  Newton iterations and failures to tables/
#
# TODO: main()
#         takes: nothing
#         returns: nothing; run(), then make_figure(), then make_table()
