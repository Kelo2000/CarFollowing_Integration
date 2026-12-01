# Comparing Explicit and Implicit Numerical Time Integration Methods for Car-Following Simulation

**Author:** Lukelo Luoga
Course project for Scientific Computing (MATH-GA.2043 / CSCI-GA.2112), NYU, Fall 2026.

## Description

This project compares explicit and implicit numerical integration methods for simulating
car-following dynamics in a vehicle platoon, using the Intelligent Driver Model (IDM). The
explicit methods are forward Euler, the ballistic update, Heun's method, and fourth-order
Runge–Kutta (RK4). Backward Euler, solved with Newton's method, is the implicit comparison. A
single-lane platoon with fixed vehicle order starts from equilibrium and follows a prescribed
leader under two profiles: a smooth speed reduction and recovery, and braking to a stop followed
by restarting. A fine-step RK4 solution is the numerical reference. Three experiments look at how
the method and the step size affect (1) trajectory accuracy and computational cost, (2) traffic
behaviour (disturbance propagation and minimum gaps), and (3) robustness at large time steps,
using a baseline IDM parameter set and a second set with a shorter desired time gap.

## Project status

- **M0 — project setup: done.** The folder structure and placeholder modules exist.
- M1–M9: not started. See `docs/report.md` for the live milestone table.

## Setup

The project uses its own conda environment, `carfollowing`:

```bash
conda create -n carfollowing python=3.13     # create a fresh environment
conda activate carfollowing                  # activate it
pip install -r requirements.txt              # install pinned dependencies
```

Pinned dependencies (`requirements.txt`): numpy 2.5.5, scipy 1.18.1, matplotlib 3.11.2,
pytest 9.2.0.

## Commands

Run every command from the repository root. Experiments import from `src/`, so they run as
modules (`python -m ...`), not as file paths.

```bash
pip install -r requirements.txt              # install pinned dependencies
python -m pytest tests/                      # run the checks (from M2)
python -m experiments.exp1_convergence       # Experiment 1: convergence and cost (from M4)
python -m experiments.exp2_traffic           # Experiment 2: traffic behaviour, reads Exp 1 results (from M5)
python -m experiments.exp3_robustness        # Experiment 3: robustness at large steps (from M7)
python RUNME.py                              # regenerate every figure and table (from M8)
```

## Repository layout

```
README.md         this file
requirements.txt  pinned dependencies
RUNME.py          regenerates every figure and table
src/              numerical core (config, IDM, leaders, integrators, simulate, reference, metrics)
experiments/      one script per experiment
tests/            checks against known answers (pytest)
results/          generated data (.npz files are git-ignored)
figures/          generated vector figures (.pdf)
tables/           generated tables
docs/report.md    project notebook
docs/proposal/    submitted project proposal (PDF)
docs/final/       final LaTeX report
```

## Full reproduction steps

*To be completed in M8.*

## Computing environment

*To be completed in M8.*

## RUNME runtime

*To be completed in M8.*
