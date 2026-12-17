Code and Results for Numerical Experiments in "Comparing Explicit and Implicit Numerical Time Integration Methods for Car-Following Simulation"
===========================================================================

This repository contains the code and computed results for the course project:

L. Luoga; "Comparing Explicit and Implicit Numerical Time Integration
Methods for Car-Following Simulation", Scientific Computing
(MATH-GA.2043 / CSCI-GA.2112), New York University, Fall 2026.

It simulates a single-lane platoon of cars that follow a prescribed leader,
using the Intelligent Driver Model (IDM). Five time-integration methods are
compared: forward Euler, the ballistic update, Heun's method and RK4
(explicit), and backward Euler solved with Newton's method (implicit). A
fine-step RK4 solution is the reference.

* **Experiment 1 — convergence and cost:** error vs step size and vs number
  of acceleration evaluations, for a smooth leader and a brake-stop leader.
* **Experiment 3 — stability at large steps (cut-in test, `exp3a`):** the
  predicted largest stable step of each method vs the observed one, and how
  accurate the stable runs are.

(There is no Experiment 2; it was removed during the project.)


## Dependencies and Installation

The code was tested on a laptop with a 13th Gen Intel Core i5-13420H
(12 threads) and 15 GB of RAM, running Ubuntu 22.04.5 LTS under WSL2
(Windows), with Python 3.13.18. No GPU is needed.

Dependencies (pinned in `requirements.txt`): numpy 2.5.5, scipy 1.18.1,
matplotlib 3.11.2, pytest 9.2.0.

```bash
conda create -n carfollowing python=3.13     # fresh environment
conda activate carfollowing
pip install -r requirements.txt              # pinned dependencies
python -m pytest tests/ -q                   # check the install (~15 s)
```


## Getting Started

Run every command from the repository root. The scripts run as modules
(`python -m ...`), not as file paths.

Each experiment has two steps: `run` simulates and saves raw results to
`results/`; `plot` makes the figures (`figures/`, vector PDF) and tables
(`tables/`) **from the saved results only**, so figures can be remade
without simulating again. Existing results, figures and tables are
overwritten.

```bash
# Experiment 1: convergence and cost
python -m experiments.exp1_convergence run      # simulate, save results/exp1/            (~12 min)
python -m experiments.exp1_convergence plot     # figures exp1_*, leader_profiles + tables/exp1_orders.csv

# Experiment 3: cut-in test
python -m experiments.exp3a_cutin run           # simulate, save results/exp3a/           (~35 s)
python -m experiments.exp3a_cutin plot          # figures exp3a_* + tables exp3a_limits.csv, exp3a_accuracy.csv
```

`python RUNME.py` will run all of the above in one go (not written yet).

The scripts correspond to the following figures and tables:

* `experiments/exp1_convergence.py`:
  `figures/exp1_error_vs_step.pdf`, `figures/exp1_error_vs_cost.pdf`,
  `figures/leader_profiles.pdf`, `tables/exp1_orders.csv`
* `experiments/exp3a_cutin.py`:
  `figures/exp3a_predicted_vs_observed.pdf`, `figures/exp3a_gap_traces.pdf`,
  `figures/exp3a_accuracy_speed.pdf`, `tables/exp3a_limits.csv`,
  `tables/exp3a_accuracy.csv`

**Optional extras** (not needed for the report figures):

```bash
python -m experiments.exp1_convergence run --quick    # smoke test, small settings -> results/quick/, figures/quick/
python -m experiments.exp1_convergence plot --quick
python -m experiments.exp3a_cutin run --quick         # smoke test of Exp 3 (~30 s)
python -m experiments.exp3a_cutin plot --quick
python -m experiments.exp1_convergence diag           # RK4 brake-stop error vs time -> figures/exp1_rk4_error_vs_time.pdf
python -m experiments.exp1_convergence diag1          # follower-1 diagnostic -> figures/exp1_follower1_events.pdf (~2 min)
python -m experiments.exp3a_cutin run --delta 0.1     # larger 0.1 m nudge -> results/exp3a_delta0.1/
python -m experiments.exp3a_cutin plot --delta 0.1    # -> figures/exp3a_delta0.1/, tables/exp3a_delta0.1/
```

Talk slides (Beamer): `cd slides && conda run -n tex tectonic -X compile main.tex`
(env `tex`: `conda create -n tex -c conda-forge tectonic poppler`); on
Overleaf, upload `slides/` as a zip and compile `main.tex` with pdflatex.


## Repository Layout

```
RUNME.py          regenerates every figure and table (to be written)
requirements.txt  pinned dependencies
src/              numerical core: config (all parameters), IDM, leaders, integrators,
                  simulate, reference, metrics, plotting, stability
experiments/      one script per experiment (exp1_convergence.py, exp3a_cutin.py)
tests/            checks against known answers (pytest)
results/          generated data (.npz files and quick/ are git-ignored)
figures/          generated vector figures (.pdf)
tables/           generated tables (.csv)
slides/           talk slides (Beamer)
docs/report.md    project notebook: methods, decisions and all results
docs/proposal/    submitted project proposal
docs/final/       final report (LaTeX)
```


## Author

Lukelo Luoga
* affiliation: New York University (USA)
