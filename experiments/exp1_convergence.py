"""Experiment 1 — convergence and cost (placeholder, M0).

Purpose
-------
Measure how the error of each method shrinks as the step size shrinks, and
what that accuracy costs in IDM acceleration evaluations.

What it will contain
--------------------
1. Loop over leader profile (smooth, brake-stop) x method (Euler, ballistic,
   Heun, RK4; backward Euler added after M6) x step size (``EXP1_STEPS``).
2. For each run: speed error vs the reference (``metrics``) and the number of
   acceleration evaluations per follower per simulated second.
3. Save all results to ``results/`` FIRST.
4. Then, in a separate function, load the saved results and plot:
     - error vs step size (log-log);
     - error vs acceleration evaluations (log-log);
   and write a table of observed convergence orders to ``tables/``.

Figure names: descriptive names for now (e.g. ``exp1_error_vs_step.pdf``,
``exp1_error_vs_evals.pdf``). Final ``figN_...`` names are set in M8 once the
report order is known.

Inputs / outputs (SI units)
---------------------------
- inputs: all settings from ``src.config``; reference from ``src.reference``.
- outputs:
    * ``results/``: errors [m/s], step sizes [s], evaluation counts [-] per
      (profile, method, h); exact format fixed in M4.
    * ``figures/``: vector PDFs listed above.
    * ``tables/``: observed convergence orders [-].

Run from the repo root:  python -m experiments.exp1_convergence

Dependencies
------------
Imports only from ``src`` (config, leaders, simulate, reference, metrics).
"""

# TODO: run()
#         takes: nothing (reads src.config)
#         returns: nothing; runs every (profile, method, h) and saves to results/
#
# TODO: make_figures()
#         takes: nothing; loads saved results from results/
#         returns: nothing; writes error-vs-step and error-vs-evals log-log PDFs to figures/
#
# TODO: make_table()
#         takes: nothing; loads saved results from results/
#         returns: nothing; writes observed convergence orders to tables/
#         note: order estimated from the slope between successive step sizes
#
# TODO: main()
#         takes: nothing
#         returns: nothing; calls run(), make_figures(), make_table() in that order
