# CLAUDE.md — Car-following time integration project

Course project for **Scientific Computing** (MATH-GA.2043 / CSCI-GA.2112, NYU, Prof. Sean Reiter, Fall 2026).
Student: **Kelo** (Lukelo Luoga, PhD student). Project folder: `/home/lukelo/SchoolWork/Scientific_computing/CarFollowing_Integration`.
Conda environment: `carfollowing` (Python 3.13).
Proposal: `docs/proposal/ProjectProposal_LukeloLuoga.pdf`.

---

## 1. Project summary

- Compare **explicit** and **implicit** time-integration methods for a **car-following** model.
  - Model: **Intelligent Driver Model (IDM)**, single lane, fixed vehicle order.
  - A **platoon** of followers behind a **prescribed leader** (the leader's motion is given, not simulated).
- Five methods:
  - **Explicit:** forward Euler, ballistic update, Heun, RK4.
  - **Implicit:** backward Euler, solved with **Newton's method**.
- Two leader profiles:
  - **Smooth:** speed reduction and recovery, speed stays positive.
  - **Brake-stop:** braking to a stop, then restarting.
- Two experiments (numbered 1 and 3; Experiment 2 was removed on 2026-12-16):
  - **Exp 1 — convergence and cost:** error vs step size and vs number of acceleration evaluations.
  - **Exp 3 — stability at large steps:** forward Euler, ballistic, backward Euler in the cut-in test (3a, `exp3a_cutin.py`), baseline IDM parameters (T = 1.5 s) only. The red-light queue (3b) was removed on 2026-12-17.
- Main source: **[1] Treiber & Kanagaraj (2015)**, *Physica A* 419, 183–195. Background: **[2] Hairer & Wanner**, *Solving ODEs II*.
- Individual project, 20% of the grade.

## 2. Course rules that matter

- **All text, code, and figures must be Kelo's original work.**
- Report: **4–6 pages**, single PDF `project_lukeloluoga.pdf`, due on Gradescope **Dec 22, 2026, 11:59 pm**. No late submissions.
- Code in a **public GitHub repository**, linked in the report.
- The repository must contain:
  - `README.md`: title, author, what the code does, step-by-step reproduction, dependencies with versions, computing environment, and how long `RUNME.py` takes.
  - `requirements.txt`: **every** package, with version numbers.
  - **One `RUNME.py`** at the top level that regenerates **every** figure and tabulated number in the report.
  - Figures saved as **vector files** (`.pdf`) named by where they appear, e.g. `fig2_convergence.pdf`.
- Any random seed is fixed.
- The instructor will clone the repo, follow the README, and run `RUNME.py` on a clean install. Figures must match the report.
- **Oral presentation:** about 30 minutes, **on a whiteboard**, during the final exam period.
- Grade weights: experiments 25, reproducibility 20, oral 20, background 15, literature 10, intro 5, writing 5.

## 3. Key dates

| Date | Milestone |
|---|---|
| Dec 4 | M0–M2 done: setup, IDM, explicit integrators, tests |
| Dec 8 | M3–M4 done: reference solution, Experiment 1 |
| Dec 15 | M6–M7 done: backward Euler, Experiment 3 |
| Dec 17 | M8 done: `RUNME.py`, README, fresh-clone test |
| Finals period | Presentation (date TBD) |
| Dec 22 | Final report submitted |

## 4. Conventions (fixed decisions)

- **Units:** SI everywhere: m, s, m/s, m/s². No km/h inside the code.
- **Vehicle index:** `0` = leader, `1 … N` = followers, ordered **front to back**. Follower `i` follows vehicle `i−1`.
- **State:** two NumPy arrays, `x` (positions) and `v` (speeds), each of length `N+1`. Position is the **front bumper**.
- **Gap:** `s_i = x[i-1] - x[i] - L`, with one fixed vehicle length `L` for all vehicles.
- **Speed difference:** `dv_i = v[i] - v[i-1]` (positive when closing in), matching the IDM convention.
- **Leader:** given as a function of time `t` (position and speed), so Heun and RK4 can get the leader state at intermediate stage times.
- **All parameters live in `src/config.py`:** IDM parameter sets, platoon size, simulated duration, step sizes, leader profiles, reference step size. No hard-coded numbers in experiment scripts.
- **Cost measure:** number of IDM acceleration evaluations **per follower per simulated second**. Newton iterations are counted and reported separately.
- **Reference solution:** RK4 with a very small step, checked by halving that step. Its error must be much smaller than the smallest error being measured.
- **Stopping treatment:** one function, following [1], used identically by every method. The exact rule is fixed in M2 and written in the report.
- **Invalid runs are reported, not hidden:** negative gaps, negative speeds, and Newton failures are counted and shown, never silently repaired beyond the documented stopping treatment.
- **Backward Euler:** solved **front to back**. For each follower, the leader's new state is already known, so each step is a **scalar Newton solve** for the follower's new speed.

## 5. Code layout and dependency rule

```
src/
  config.py       all parameters                           — uses nothing
  idm.py          IDM acceleration                          — uses nothing
  leaders.py      leader profiles x0(t), v0(t)              — uses nothing
  integrators.py  Euler, ballistic, Heun, RK4, backward Euler + Newton — uses idm
  simulate.py     platoon time loop, stopping treatment,
                  evaluation counter                        — uses idm, integrators, leaders
  reference.py    fine-step RK4 + step-halving check        — uses simulate
  metrics.py      speed error, cost, observed order    — uses nothing
  plotting.py     shared figure style                       — uses nothing
  stability.py    linear stability limit h_max (Exp 3)      — uses idm
experiments/
  exp1_convergence.py   runs and saves results/, makes figures/
  exp3a_cutin.py        Exp 3a cut-in test (one follower, constant-speed leader)
tests/            checks against known answers (pytest)
results/          saved trajectories and numbers (.npz / .csv), generated
figures/          vector figures, generated
tables/           tables for the report, generated
docs/report.md    the living project notebook
docs/proposal/    the submitted proposal
docs/final/       LaTeX final report
RUNME.py          runs every experiment and regenerates every figure and table
```

- `src/` never imports from `experiments/`.
- Experiments import only from `src/`.
- `RUNME.py` only calls the experiment scripts.
- Every experiment **saves results first, then plots from saved results**.

## 6. Milestones

| # | Milestone | Main files | Done when |
|---|---|---|---|
| M0 | Project setup | folders, CLAUDE.md, report.md, README, requirements.txt, .gitignore | structure exists |
| M1 | IDM and leaders | `config.py`, `idm.py`, `leaders.py` | IDM equilibrium gap matches the formula; both leader profiles plotted and checked |
| M2 | Explicit integrators | `integrators.py`, `simulate.py`, `tests/` | constant-braking test matches the exact answer; stopping treatment fixed and documented |
| M3 | Reference solution | `reference.py` | step-halving shows reference error ≪ smallest measured error |
| M4 | Experiment 1 | `exp1_convergence.py` | convergence and cost plots for both profiles; observed orders in a table |
| M5 | (Experiment 2, removed 2026-12-16) | — | — |
| M6 | Backward Euler | `integrators.py`, `tests/` | matches explicit methods at small steps; Newton converges and iterations are counted |
| M7 | Experiment 3 | `exp3a_cutin.py` | predicted vs observed limits; accuracy of the stable runs |
| M8 | Reproducibility | `RUNME.py`, `README.md`, `requirements.txt` | fresh clone + clean install regenerates every figure |
| M9 | Final report and talk | `docs/final/` | submitted by Dec 22; whiteboard talk ready |
| Stretch | Stability-limit analysis; parallel timing | — | only if time allows and Kelo approves |

## 7. Working rules for the agent

1. **Never commit or push.** Never run `git commit`, `git push`, or anything else that creates commits or changes the remote. Kelo manages all commits and pushes. Instead:
   - When a piece of work is finished, remind Kelo to commit and push it.
   - At the start of a session, and before reporting work as done, run `git fetch`, `git status` and `git log origin/main..HEAD`. Warn about uncommitted changes or local commits not yet on GitHub.
2. **Work one milestone at a time.** Only implement what was asked for in the current step. Wait for instructions before starting the next part.
3. **Respect the course's own-work rule.** Do not write code in `src/`, `experiments/`, `tests/` or `RUNME.py`, and do not write text for `docs/final/`, unless Kelo explicitly asks for that specific piece. Explaining, planning, reviewing and debugging help are fine.
   For M1-M7 and Experiments 1-3, Kelo asked Claude to write src/, experiments/ and tests/, one file at a time, with a walkthrough of each file.
4. **Keep the project notebook up to date.** `docs/report.md` is updated at the end of **every** stage. A milestone is not done until its section is written. Each finished milestone's section gives:
   - **what the code does**, step by step, and why it was designed that way;
   - the **math** it implements (equations for the method, the update rule, the error metric);
   - the **exact structure of every output file** it writes (format, fields, units, a small example);
   - the **commands** to run it;
   - the **actual results** (numbers, tables, figure names, checks passed), plus anything surprising.
   Also update the status column of the milestones table and the decision log. Only edit the sections of the part being worked on.
5. **What goes in the notebook: final results and final decisions.** Write final design choices, how things work, and results. Record each fixed decision as one dated line in the decision log. Do not write the back-and-forth of discussions or abandoned ideas.
6. **How the notebook is written.**
   - Simple, student-friendly wording. Short sentences. Explain jargon the first time it appears.
   - Still include the key technical details: how each part works and why.
   - Include the actual commands to run each part.
7. **Keep the repository map in the notebook current.** When new folders or important files are added, update its "Repository layout" section.
8. **Do not change scope or decisions silently.** Do not add new methods, models, scenarios, metrics or libraries, or change the conventions above, without flagging it and getting Kelo's OK.
9. **Never hand-edit generated files.** Regenerate `results/`, `figures/` and `tables/` by running the code.
10. **Every number in the report must come from code.** If a figure or table value is not produced by `RUNME.py`, flag it.
11. **Never invent citations, equations from papers, or benchmark numbers.** If a source detail is unverified, mark it "to verify".
12. **Ask before running long jobs or installing anything.**
13. **Explain simply.** Use headings, bullets, bold for key terms, and small worked examples. Avoid long unbroken paragraphs. Be explicit about **explicit vs implicit** and **accuracy vs stability** (implicit methods buy stability, not accuracy).
14. **Keep the README commands current.** Whenever a new script, option or workflow is added, add its command to the README's "Commands" section in the same step, with a one-line comment.

## 8. Quick commands

```bash
conda activate carfollowing              # project environment
pip install -r requirements.txt          # install pinned dependencies
python -m pytest tests/ -q                       # run the checks
python -m experiments.exp1_convergence run       # simulate + save (add --quick for a smoke test)
python -m experiments.exp1_convergence plot      # figures/tables from saved results only
python -m experiments.exp1_convergence diag      # RK4 brake-stop error vs time (reruns 2 cheap RK4 runs)
python -m experiments.exp1_convergence diag1     # follower-1 diagnostic, fine reference at every step (~2 min)
python -m experiments.exp3a_cutin run|plot       # Exp 3a, cut-in test: predicted vs observed step limit
python RUNME.py                          # regenerate every figure and table (from M8)
```
