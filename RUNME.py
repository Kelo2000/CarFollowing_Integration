"""Regenerate every figure and table in the report (placeholder, M0).

Purpose
-------
The single entry point the instructor runs on a clean install.

What it will do
---------------
1. Run Experiment 1 (``experiments.exp1_convergence``).
2. Run Experiment 2 (``experiments.exp2_traffic``), which reads Experiment 1
   results.
3. Run Experiment 3 (``experiments.exp3_robustness``).
4. Print the total runtime.

Every figure in ``figures/`` and every table in ``tables/`` is regenerated.
This file only calls the experiment scripts; it contains no numerics.

Run from the repo root:  python RUNME.py

Dependencies
------------
The three experiment modules only.
"""

# TODO: main()
#         takes: nothing
#         returns: nothing; runs Exp 1, Exp 2, Exp 3 in order and prints total runtime
