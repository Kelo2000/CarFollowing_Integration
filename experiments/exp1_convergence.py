"""Experiment 1 - convergence and cost.

For each leader profile x method x step size, simulate the platoon, compare with the RK4
reference, and record the speed error E_v and the cost (IDM acceleration evaluations per
follower per simulated second). "run" computes and saves; "plot" only reads saved results.

    python -m experiments.exp1_convergence run  [--quick]   # simulate and save results/
    python -m experiments.exp1_convergence plot [--quick]   # figures/ and tables/ from saved results
    python -m experiments.exp1_convergence diag [--quick]   # rerun RK4 brake-stop with output every step (diagnostic)
    python -m experiments.exp1_convergence diag1 [--quick]  # follower-1 diagnostic with a reference at every step

Outputs (full mode; QUICK mode uses results/quick, figures/quick, tables/quick):
    results/exp1/reference_<profile>.npz       RK4 reference (see src/reference.py)
    results/exp1/<profile>_<method>_h<h>.npz   t_obs [s], x [m], v [m/s] (n_obs, N+1), h [s], counters
    results/exp1/summary.csv                   one row per run (columns in SUMMARY_FIELDS)
    results/exp1/reference_check.csv           ref_diff vs smallest E_v per profile (pass if ratio >= 100)
    tables/exp1_orders.csv                     observed order between successive step sizes
    figures/exp1_error_vs_step.pdf             E_v vs h, log-log, one panel per profile
    figures/exp1_error_vs_cost.pdf             E_v vs evaluations per follower per second, log-log
    figures/leader_profiles.pdf                leader speed vs time, both profiles (closed form, no simulation)
    results/exp1/diag_<method>_<profile>_h<h>.npz   "diag": same fields as a run, but output at every step
    figures/exp1_rk4_error_vs_time.pdf         |v_i - v_i^ref| vs time for the worst follower (by "diag", and by "plot" if diag files exist)
    results/exp1/diag1_follower1.npz           "diag1": t_ref, v_ref (every 0.025 s), h_ref, steps, t_<k>, v_<k> per step k
    figures/exp1_follower1_events.pdf          |v_1 - v_1^ref| vs time, both steps (by "diag1", and by "plot" if the file exists)
Final figN_ names are set in M8 once the report order is known.

Dependencies: src only.
"""
import argparse
import csv
import os
import time

import numpy as np

from src import config, metrics, plotting
from src.leaders import make_leader
from src.reference import get_reference
from src.simulate import simulate

SUMMARY_FIELDS = ["profile", "method", "h", "E_v", "acc_evals_per_follower_per_s", "deriv_evals",
                  "newton_iters", "newton_fallbacks", "newton_failures", "stopping_corrections", "gap_violations", "failed"]
EVALS_PER_STEP = {"euler": 1, "ballistic": 1, "heun": 2, "rk4": 4}  # explicit methods: cost must be this / h
PROFILE_TITLE = {"smooth": "Smooth leader", "brake_stop": "Brake-stop leader"}


def run_path(results_dir, profile, method, h):
    """Return the .npz path of one Exp 1 run."""
    return os.path.join(results_dir, "exp1", f"{profile}_{method}_h{h:g}.npz")


def write_csv(path, rows, fields):
    """Write a list of dicts to a CSV file, creating the folder."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)


def read_summary(results_dir):
    """Read results/exp1/summary.csv with numbers converted to floats."""
    with open(os.path.join(results_dir, "exp1", "summary.csv")) as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        for k in SUMMARY_FIELDS[2:-1]:
            r[k] = float(r[k])
        r["failed"] = r["failed"] == "True"
    return rows


def run(quick):
    """Simulate every (profile, method, step size), save each run, the summary and the reference check."""
    cfg = config.settings(quick)
    p, n, t_end = config.BASELINE, cfg["n_followers"], cfg["t_end"]
    os.makedirs(os.path.join(cfg["results_dir"], "exp1"), exist_ok=True)
    rows, checks = [], []
    start = time.time()
    for profile in config.PROFILES:
        leader = make_leader(profile, config.LEADERS[profile])
        print(f"[{profile}] reference (RK4, h_ref={cfg['h_ref'][profile]:g} s, checked with h_ref/2) ...", flush=True)
        tic = time.time()
        ref = get_reference(profile, p, leader, config.LEADERS[profile], n, t_end, config.DT_OBS,
                            cfg["h_ref"][profile], cfg["results_dir"])
        print(f"[{profile}] reference ready in {time.time() - tic:.1f} s (about 0 s if loaded from cache)", flush=True)
        for method in config.METHODS:
            for h in cfg["exp1_steps"]:
                tic = time.time()
                out = simulate(method, h, p, leader, n, t_end, config.DT_OBS, newton=config.NEWTON)
                np.savez(run_path(cfg["results_dir"], profile, method, h), h=h, **out)
                _, e_v = metrics.speed_error(out["v"], ref["v"])
                c = metrics.cost(out["acc_evals"], n, t_end)
                if method in EVALS_PER_STEP and not out["failed"]:
                    assert np.isclose(c, EVALS_PER_STEP[method] / h), f"{method} h={h}: cost {c} != {EVALS_PER_STEP[method]}/h"
                rows.append(dict(profile=profile, method=method, h=h, E_v=e_v, acc_evals_per_follower_per_s=c,
                                 **{k: out[k] for k in SUMMARY_FIELDS[5:]}))
                print(f"  {method:15s} h={h:<7g} E_v={e_v:.3e}  cost={c:8.1f}/s  "
                      f"stops={out['stopping_corrections']} gapviol={out['gap_violations']} "
                      f"newton_fail={out['newton_failures']} failed={out['failed']}  ({time.time() - tic:.1f} s)",
                      flush=True)
        min_e = np.nanmin([r["E_v"] for r in rows if r["profile"] == profile])
        ratio = min_e / ref["ref_diff"] if ref["ref_diff"] > 0 else np.inf
        checks.append(dict(profile=profile, ref_diff=float(ref["ref_diff"]), min_E_v=min_e, ratio=ratio,
                           passed=bool(ratio >= 100)))
        print(f"[{profile}] reference check: ref_diff={ref['ref_diff']:.2e}, smallest E_v={min_e:.2e}, "
              f"ratio={ratio:.1e} -> {'PASS' if ratio >= 100 else 'FAIL'}", flush=True)

    write_csv(os.path.join(cfg["results_dir"], "exp1", "summary.csv"), rows, SUMMARY_FIELDS)
    write_csv(os.path.join(cfg["results_dir"], "exp1", "reference_check.csv"), checks, list(checks[0]))
    print(f"Exp 1 run done in {time.time() - start:.1f} s")


def _series(rows, profile, method, xkey):
    """Return (x values, E_v values, number of failed runs) for one profile and method, largest h first."""
    sel = sorted((r for r in rows if r["profile"] == profile and r["method"] == method), key=lambda r: -r["h"])
    return (np.array([r[xkey] for r in sel]), np.array([r["E_v"] for r in sel]),
            sum(r["failed"] for r in sel))


def _error_figure(rows, xkey, xlabel, path, guides, ref_diff):
    """Draw E_v against xkey on log-log axes, one panel per profile, with the reference error line, and save it."""
    fig, axes = plotting.two_panels(sharey=True)
    for ax, profile in zip(axes, config.PROFILES):
        ax.axhline(ref_diff[profile], color="black", linestyle=":", linewidth=1.2, label="Reference halving diff.")
        for method in config.METHODS:
            xs, es, n_failed = _series(rows, profile, method, xkey)
            style = dict(plotting.METHOD_STYLE[method])
            if n_failed:
                style["label"] += f" ({n_failed} failed)"
            ax.loglog(xs, es, **style)  # failed runs have E_v = NaN and leave a gap in the line
        if guides:
            ylim = ax.get_ylim()
            for order, anchor in ((1, "euler"), (2, "heun"), (4, "rk4")):
                hs, es, _ = _series(rows, profile, anchor, "h")
                m = len(hs) // 2  # anchor mid-range, just below the method's own line, so the label stays inside
                if not np.isfinite(es[m]):
                    continue
                ax.loglog(hs, 0.4 * es[m] * (hs / hs[m]) ** order, **plotting.GUIDE_STYLE)
                ax.text(hs[m], 0.4 * es[m], f" order {order}", color="0.4", fontsize=10, ha="left", va="top")
            ax.set_ylim(ylim)
            ticks = sorted(set(xs))[::-2][::-1] if len(xs) > 4 else xs  # every other step size, incl. the largest
            ax.set_xticks(ticks, [f"{t:g}" for t in ticks])
        ax.xaxis.set_minor_formatter(plotting.NullFormatter())
        ax.set_title(PROFILE_TITLE[profile])
        ax.set_xlabel(xlabel)
    axes[0].set_ylabel("Speed error $E_v$ [m/s]")
    plotting.legend_above(fig, axes)
    plotting.save(fig, path)
    print(f"wrote {path}")


def leader_figure(t_end, path):
    """Plot leader speed against time for both profiles from their closed forms and save it."""
    t = np.linspace(0.0, t_end, 1201)
    fig, axes = plotting.two_panels(sharey=True)
    for ax, profile in zip(axes, config.PROFILES):
        ax.plot(t, make_leader(profile, config.LEADERS[profile])(t)[1], color="black")
        ax.set_title(PROFILE_TITLE[profile])
        ax.set_xlabel("Time $t$ [s]")
    axes[0].set_ylabel("Leader speed $v_L$ [m/s]")
    axes[0].set_ylim(bottom=0.0)
    plotting.save(fig, path)
    print(f"wrote {path}")


def diag_path(results_dir, h):
    """Return the .npz path of one diagnostic run (output at every step)."""
    d = config.EXP1_DIAG
    return os.path.join(results_dir, "exp1", f"diag_{d['method']}_{d['profile']}_h{h:g}.npz")


def run_diag(quick):
    """Rerun the diagnostic method/profile at each EXP1_DIAG step with output at every step, save it, then plot it."""
    cfg, d = config.settings(quick), config.EXP1_DIAG
    leader = make_leader(d["profile"], config.LEADERS[d["profile"]])
    for h in d["steps"]:
        out = simulate(d["method"], h, config.BASELINE, leader, cfg["n_followers"], cfg["t_end"], h)
        path = diag_path(cfg["results_dir"], h)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        np.savez(path, h=h, **out)
        print(f"wrote {path}")
    _error_time_figure(cfg, os.path.join(cfg["figures_dir"], "exp1_rk4_error_vs_time.pdf"))


def phase_times(lp):
    """Return the brake-stop leader's phase-change times: brake start, stop, restart, back at cruise speed [s]."""
    t_stop = lp["t_brake"] + lp["v_c"] / lp["b_L"]
    t_go = t_stop + lp["t_stand"]
    return [lp["t_brake"], t_stop, t_go, t_go + lp["v_c"] / lp["a_L"]]


def stop_events(t, v):
    """Return (times, is_clamp) of every step where a speed series becomes exactly 0 (clamp) or leaves 0."""
    z = v == 0.0
    k = np.flatnonzero(np.diff(z.astype(int))) + 1
    return t[k], z[k]


def _error_time_figure(cfg, path):
    """Plot |v_i - v_i^ref| vs time for the follower with the largest E_v, mark phase changes and stops, print the checks."""
    d = config.EXP1_DIAG
    with np.load(os.path.join(cfg["results_dir"], "exp1", f"reference_{d['profile']}.npz")) as f:
        ref = {k: f[k] for k in ("t_obs", "v", "ref_diff")}
    runs = []
    for h in d["steps"]:
        with np.load(diag_path(cfg["results_dir"], h)) as f:
            k = round(config.DT_OBS / h)
            assert np.allclose(f["t_obs"][::k], ref["t_obs"]), "diag run and reference have different times"
            runs.append(dict(h=h, t=f["t_obs"], v=f["v"], v_obs=f["v"][::k]))
    e_i, e_v = metrics.speed_error(runs[0]["v_obs"], ref["v"])
    i = int(np.argmax(e_i)) + 1
    phases = phase_times(config.LEADERS[d["profile"]])
    ev_t, ev_clamp = stop_events(runs[0]["t"], runs[0]["v"][:, i])

    fig, ax = plotting.plt.subplots(figsize=(6.5, 3.2), layout="constrained")
    style = plotting.METHOD_STYLE[d["method"]]
    for run, ls in zip(runs, ("-", "--")):
        err = np.abs(run["v_obs"][:, i] - ref["v"][:, i])
        ax.semilogy(ref["t_obs"], np.where(err > 0, err, np.nan), color=style["color"], linestyle=ls,
                    marker=style["marker"] if ls == "-" else None, markersize=2.5, linewidth=1.2, label=f"{style['label']}, h = {run['h']:g} s")
    ax.axhline(ref["ref_diff"], color="black", linestyle=":", linewidth=1.2, label="reference halving diff. (max)")
    for j, tp in enumerate(phases):
        ax.axvline(tp, color="0.5", linestyle="--", linewidth=1.0, label="leader phase change" if j == 0 else None)
    for j, (te, c) in enumerate(zip(ev_t, ev_clamp)):
        ax.axvline(te, color="#D55E00" if c else "#009E73", linestyle=":", linewidth=1.5,
                   label=(f"follower {i} " + ("clamped to 0" if c else "leaves 0")) if j < 2 else None)
    ax.set_xlabel("Time $t$ [s]")
    ax.set_ylabel(f"$|v_{{{i}}} - v_{{{i}}}^{{ref}}|$ [m/s]")
    plotting.legend_above(fig, [ax], ncol=2)
    plotting.save(fig, path)
    print(f"wrote {path}")

    print(f"[diag] {d['method']} {d['profile']} h={runs[0]['h']:g}: worst follower {i} (E_v = {e_v:.3e}); "
          f"leader phase changes {phases} s; follower {i} " +
          ", ".join(f"{'clamped' if c else 'leaves 0'} at {te:g} s" for te, c in zip(ev_t, ev_clamp)))
    print("[diag] error at the observation just before / after each marked time (h = "
          + ", ".join(f"{r['h']:g}" for r in runs) + " s):")
    for tm in sorted(list(phases) + list(ev_t)):
        kb = np.searchsorted(ref["t_obs"], tm) - 1
        vals = "   ".join(f"{abs(r['v_obs'][kb, i] - ref['v'][kb, i]):.2e} -> {abs(r['v_obs'][kb + 1, i] - ref['v'][kb + 1, i]):.2e}"
                           for r in runs)
        print(f"  t = {tm:6.2f} s  (obs {ref['t_obs'][kb]:5.1f} -> {ref['t_obs'][kb + 1]:5.1f} s):  {vals}")
    with open(os.path.join(cfg["results_dir"], "exp1", "summary.csv")) as f:  # only the columns this check needs
        best = min(((float(r["E_v"]), float(r["h"])) for r in csv.DictReader(f)
                    if r["profile"] == d["profile"] and r["method"] == d["method"]))
    best = dict(E_v=best[0], h=best[1])
    print(f"[diag] {d['profile']} reference step-halving difference ref_diff = {ref['ref_diff']:.2e} m/s (max over times "
          f"and followers) vs smallest {d['method']} E_v = {best['E_v']:.2e} m/s at h = {best['h']:g} s "
          f"(mean over time, max over followers): ratio {best['E_v'] / ref['ref_diff']:.1f}")


def diag1_path(results_dir):
    """Return the .npz path of the follower-1 diagnostic."""
    return os.path.join(results_dir, "exp1", "diag1_follower1.npz")


def run_diag1(quick):
    """Run a short platoon with RK4 at each EXP1_DIAG step and a fine reference saved on the finest step grid, save, plot."""
    cfg, d, d1 = config.settings(quick), config.EXP1_DIAG, config.EXP1_DIAG1
    leader = make_leader(d["profile"], config.LEADERS[d["profile"]])
    h_ref, dt = cfg["h_ref"][d["profile"]], min(d["steps"])
    tic = time.time()
    ref = simulate("rk4", h_ref, config.BASELINE, leader, d1["n_followers"], d1["t_end"], dt)
    print(f"[diag1] reference RK4 h_ref={h_ref:g} s, output every {dt:g} s: {time.time() - tic:.1f} s", flush=True)
    runs = {}
    for k, h in enumerate(d["steps"]):
        out = simulate(d["method"], h, config.BASELINE, leader, d1["n_followers"], d1["t_end"], h)
        runs[f"t_{k}"], runs[f"v_{k}"] = out["t_obs"], out["v"]
    path = diag1_path(cfg["results_dir"])
    os.makedirs(os.path.dirname(path), exist_ok=True)
    np.savez(path, t_ref=ref["t_obs"], v_ref=ref["v"], h_ref=h_ref, steps=d["steps"], **runs)
    print(f"wrote {path}")
    _follower1_figure(cfg, os.path.join(cfg["figures_dir"], "exp1_follower1_events.pdf"))


def _follower1_figure(cfg, path):
    """Plot |v_1 - v_1^ref| at every step for both step sizes, mark events, and print error ratios per window."""
    with np.load(diag1_path(cfg["results_dir"])) as f:
        t_ref, v_ref, steps = f["t_ref"], f["v_ref"][:, 1], [float(h) for h in f["steps"]]
        runs = [dict(h=h, t=f[f"t_{k}"], v=f[f"v_{k}"][:, 1]) for k, h in enumerate(steps)]
    dt = t_ref[1] - t_ref[0]
    for r in runs:
        k = round(r["h"] / dt)
        assert np.allclose(r["t"], t_ref[::k]), "run and reference times differ"
        r["err"] = np.abs(r["v"] - v_ref[::k])
        r["events"] = stop_events(r["t"], r["v"])
    ev_t, ev_clamp = stop_events(t_ref, v_ref)
    assert list(ev_clamp) == [True, False], f"expected one stop then one release, got {list(zip(ev_t, ev_clamp))}"
    t_stop, t_go = ev_t
    phases = phase_times(config.LEADERS[config.EXP1_DIAG["profile"]])

    fig, ax = plotting.plt.subplots(figsize=(6.5, 3.2), layout="constrained")
    color = plotting.METHOD_STYLE[config.EXP1_DIAG["method"]]["color"]
    for r, ls in zip(runs, ("-", "--")):
        ax.semilogy(r["t"], np.where(r["err"] > 0, r["err"], np.nan), color=color, linestyle=ls, linewidth=1.2,
                    label=f"RK4, h = {r['h']:g} s")
    for j, tp in enumerate(phases):
        ax.axvline(tp, color="0.5", linestyle="--", linewidth=1.0, label="leader phase change" if j == 0 else None)
    ax.axvline(t_stop, color="#D55E00", linestyle=":", linewidth=1.5, label="follower 1 clamped to 0 (ref.)")
    ax.axvline(t_go, color="#009E73", linestyle=":", linewidth=1.5, label="follower 1 leaves 0 (ref.)")
    ax.set_xlabel("Time $t$ [s]")
    ax.set_ylabel("$|v_1 - v_1^{ref}|$ [m/s]")
    plotting.legend_above(fig, [ax], ncol=2)
    plotting.save(fig, path)
    print(f"wrote {path}")

    print(f"[diag1] reference: follower 1 clamped at {t_stop:g} s, leaves 0 at {t_go:g} s; leader phases {phases} s")
    for r in runs:
        print(f"[diag1] h={r['h']:g}: follower 1 " + ", ".join(f"{'clamped' if c else 'leaves 0'} at {te:g} s"
                                                         for te, c in zip(*r["events"])))
    k = round(runs[0]["h"] / runs[1]["h"])  # compare on the coarser step's grid
    t, e0, e1 = runs[0]["t"], runs[0]["err"], runs[1]["err"][::k]
    print(f"[diag1] max error per window (reference event times) and ratio h={runs[0]['h']:g} / h={runs[1]['h']:g}:")
    for name, m in (("before stop", t < t_stop), ("while stopped", (t >= t_stop) & (t < t_go)), ("after restart", t >= t_go)):
        a, b = e0[m].max(), e1[m].max()
        print(f"  {name:14s} [{t[m][0]:6.2f}, {t[m][-1]:6.2f}] s: {a:.2e} vs {b:.2e}  ratio {a / b if b > 0 else np.nan:.2f}")
    j = np.searchsorted(t, t_go)
    print(f"[diag1] error around the release (h={runs[0]['h']:g} grid): " +
          ", ".join(f"t={t[i]:g}: {e0[i]:.2e} / {e1[i]:.2e}" for i in range(max(j - 2, 0), min(j + 4, len(t)))))


def plot(quick):
    """Make the leader figure, the Exp 1 figures and the observed-order table (from saved results only)."""
    cfg = config.settings(quick)
    leader_figure(cfg["t_end"], os.path.join(cfg["figures_dir"], "leader_profiles.pdf"))
    rows = read_summary(cfg["results_dir"])
    with open(os.path.join(cfg["results_dir"], "exp1", "reference_check.csv")) as f:
        ref_diff = {r["profile"]: float(r["ref_diff"]) for r in csv.DictReader(f)}
    _error_figure(rows, "h", "Step size $h$ [s]",
                  os.path.join(cfg["figures_dir"], "exp1_error_vs_step.pdf"), guides=True, ref_diff=ref_diff)
    _error_figure(rows, "acc_evals_per_follower_per_s", "Acceleration evaluations\nper follower per second [1/s]",
                  os.path.join(cfg["figures_dir"], "exp1_error_vs_cost.pdf"), guides=False, ref_diff=ref_diff)

    steps = sorted({r["h"] for r in rows}, reverse=True)
    cols = [f"{a:g}->{b:g}" for a, b in zip(steps, steps[1:])]
    table = []
    for profile in config.PROFILES:
        for method in config.METHODS:
            hs, es, _ = _series(rows, profile, method, "h")
            table.append(dict(profile=profile, method=method,
                              **{c: f"{o:.2f}" for c, o in zip(cols, metrics.observed_order(hs, es))}))
    path = os.path.join(cfg["tables_dir"], "exp1_orders.csv")
    write_csv(path, table, ["profile", "method"] + cols)
    print(f"wrote {path}")

    if all(os.path.exists(diag_path(cfg["results_dir"], h)) for h in config.EXP1_DIAG["steps"]):
        _error_time_figure(cfg, os.path.join(cfg["figures_dir"], "exp1_rk4_error_vs_time.pdf"))
    else:
        print("skipped exp1_rk4_error_vs_time.pdf: run 'python -m experiments.exp1_convergence diag' first")
    if os.path.exists(diag1_path(cfg["results_dir"])):
        _follower1_figure(cfg, os.path.join(cfg["figures_dir"], "exp1_follower1_events.pdf"))
    else:
        print("skipped exp1_follower1_events.pdf: run 'python -m experiments.exp1_convergence diag1' first")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("command", choices=["run", "plot", "diag", "diag1"])
    ap.add_argument("--quick", action="store_true", help="small smoke-test settings (config.QUICK)")
    args = ap.parse_args()
    {"run": run, "plot": plot, "diag": run_diag, "diag1": run_diag1}[args.command](args.quick)
