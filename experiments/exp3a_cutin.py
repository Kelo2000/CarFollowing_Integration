"""Experiment 3a - cut-in test: does the predicted step limit hold where the theory's assumptions hold exactly?

Physical picture. A follower cruises at equilibrium behind a car at constant speed v_eq. A car cuts in
at the same speed but slightly too close, so the follower's gap is suddenly delta too short. The
leader's motion never changes; only the follower is disturbed. This recreates the linearization's
exact assumptions (src/stability.py): constant-speed leader, small deviation from equilibrium, and a
speed far from 0 (so the stopping rule never acts).

Theory variables: y = s - s_eq (gap error) and u = v - v_eq (speed error), with y(0) = -delta, u(0) = 0.
Default delta = 0.01 m (config.EXP3A). The optional "larger nudge" run uses --delta 0.1: at low speed that
nudge briefly grows ~12x before decaying, reaches standstill and leaves the linear regime.
Disturbance size D(t) = sqrt(y^2 + (1 s * u)^2)  [m].
A run of EXP3A n_steps steps "grows" if D ever exceeds grow_factor * delta, the speed reaches 0, the run
fails, or D at the end is larger than D(0); otherwise the nudge "fades". (The verdict is taken after the
run; it is the same as stopping early at the first sign of growth.)

Measured:
- euler, ballistic: observed limit = bisection on h for the boundary between "fades" and "grows",
  bracket [0.5, 2] x predicted h_max, tolerance 0.005 s; compared with the predicted h_max.
- backward_euler: does the nudge fade at 0.5, 1, 2, 5, 10 x Euler's predicted limit? Also its observed
  per-step decay factor (D ratio per step, geometric mean over the second half of the steps where D is
  above the rounding floor) vs the exact linear factor max_i |exp(h*lambda_i)| and backward Euler's
  predicted factor rho(M(h)). "Stable but inaccurate" = it fades, but far more slowly than the exact solution.

    python -m experiments.exp3a_cutin run  [--quick] [--delta D]   # simulate, save results/exp3a/
    python -m experiments.exp3a_cutin plot [--quick] [--delta D]   # tables/ and figures/ from saved results

Outputs (full mode; QUICK mode uses results/quick, figures/quick, tables/quick; --delta D saves to folders
named exp3a_delta<D> instead, e.g. results/exp3a_delta0.1/, figures/exp3a_delta0.1/):
    results/exp3a/limits.csv      param_set, method, v_eq [m/s], h_pred [s], h_obs [s], rel_diff [-]
    results/exp3a/be_decay.csv    v_eq [m/s], param_set, h [s], h_over_euler_limit [-], fades, newton_iters,
                                  newton_fallbacks, newton_failures,
                                  observed_factor, exact_factor, predicted_factor [-]
    results/exp3a/gap_traces.npz  per set in EXP3A trace_case and run: <set>_<method>_<factor>_t [s],
                                  _gap_err (gap - s_e) [m], _h [s], _grows (bool)
    tables/exp3a_limits.csv       limits.csv rounded
    figures/exp3a_predicted_vs_observed.pdf   observed vs predicted limit, all cases (diagonal = match)
    figures/exp3a_gap_traces.pdf  gap - s_e [cm] vs time, T = 1.5 s; columns forward Euler and ballistic
                                  at 0.9 and 1.1 x their own predicted h_max (ballistic only if trace_case ballistic
                                  is set), backward Euler at 2 x forward Euler's h_max
    results/exp3a/accuracy.npz    accuracy runs (EXP3A accuracy, BASELINE, 5 m/s) + RK4 reference: run<i>_t [s], _D [m],
                                  _y (gap error) [m], _u (speed error) [m/s]; ref_t, ref_D, ref_y, ref_u;
                                  method, h [s], h_max_of, h_max [s], unstable, delta [m]
    tables/exp3a_accuracy.csv     per run: h, h/h_max, time D stays below 1% of delta (run, reference), max |D - D_ref|/delta
                                  in the first 30 s, observed vs exact per-step factor, gap-error sign changes in 30 s,
                                  largest speed dip and overshoot [mm/s] (reference, and the run at its step times)
    figures/exp3a_accuracy_speed.pdf  v - v_eq [mm/s] vs time, 0-60 s, same panels, stable runs only

Dependencies: src only.
"""
import argparse
import csv
import os
import time

import numpy as np

from src import config, idm, plotting, stability
from src.leaders import make_leader
from src.simulate import simulate

A = config.EXP3A
S = config.STABILITY_SCAN
SET_TITLE = {"baseline": "$T$ = 1.5 s"}
EXPLICIT = ["euler", "ballistic"]


def write_csv(path, rows, fields):
    """Write a list of dicts to a CSV file, creating the folder."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)


def read_csv(path):
    """Read a CSV file into dicts; numbers become floats, True/False become bools, other text stays text."""
    with open(path) as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        for k, val in r.items():
            if val in ("True", "False"):
                r[k] = val == "True"
            else:
                try:
                    r[k] = float(val)
                except ValueError:
                    pass
    return rows


def predicted(method, v_eq, p):
    """Return the predicted largest stable step h_max [s] of a method at equilibrium speed v_eq."""
    return stability.h_max(method, v_eq, p, S["h_lo"], S["h_hi"], S["n_scan"], S["tol"])


def nudge_run(method, h, p, v_eq, delta, n_steps=A["n_steps"]):
    """Run the cut-in test once; return times [s], disturbance size D [m], follower speed [m/s] at every step, and the run's counters."""
    s_eq = idm.equilibrium_gap(v_eq, p)
    init = ([0.0, -(s_eq - delta) - p["L"]], [v_eq, v_eq])  # leader at x = 0; follower's gap is s_eq - delta
    with np.errstate(over="ignore", invalid="ignore"):  # growing runs may overflow; simulate then marks them failed
        out = simulate(method, h, p, make_leader("constant", {"v_c": v_eq}), 1, n_steps * h, h,
                       newton=config.NEWTON, init=init)
    y = out["x"][:, 0] - out["x"][:, 1] - p["L"] - s_eq
    u = out["v"][:, 1] - v_eq
    return out["t_obs"], np.sqrt(y**2 + (1.0 * u) ** 2), out["v"][:, 1], out


def grows(D, v, delta):
    """Return True if the nudge grows: D above grow_factor*delta, speed at 0, a failed step, or D(end) > D(0)."""
    bad = ~np.isfinite(D) | (D > A["grow_factor"] * delta) | (v <= 0.0)
    return bool(bad.any() or D[-1] > D[0])


def observed_limit(method, p, v_eq, h_pred, delta):
    """Return the step where the nudge switches from fading to growing (bisection), or NaN if the bracket is invalid."""
    test = lambda h: grows(*nudge_run(method, h, p, v_eq, delta)[1:3], delta)
    lo, hi = A["bracket"][0] * h_pred, A["bracket"][1] * h_pred
    if test(lo) or not test(hi):
        print(f"  WARNING {method} v_eq={v_eq:g}: bracket [{lo:.3f}, {hi:.3f}] s does not contain the boundary")
        return np.nan
    while hi - lo > A["tol"]:
        mid = 0.5 * (lo + hi)
        lo, hi = (lo, mid) if test(mid) else (mid, hi)
    return 0.5 * (lo + hi)


def decay_factor(D, delta):
    """Return the observed per-step factor of D: geometric mean over the second half of the steps with D above the floor."""
    below = np.flatnonzero(~(D > A["decay_floor"] * delta))  # NaN counts as below
    n2 = below[0] - 1 if below.size else len(D) - 1
    n1 = n2 // 2
    return float((D[n2] / D[n1]) ** (1.0 / (n2 - n1))) if n2 > n1 else np.nan


def trace_runs(tc):
    """Return (method, step multiple, method whose predicted h_max it multiplies) for each gap-figure column, in order."""
    runs = [("euler", f, "euler") for f in tc["euler"]]
    if tc["ballistic"] is not None:  # ballistic is shown relative to its own limit
        runs += [("ballistic", f, "ballistic") for f in tc["ballistic"]]
    return runs + [("backward_euler", tc["backward_euler"], "euler")]


def accuracy_runs(p):
    """Return (method, h [s], method whose h_max scales h, that h_max [s], unstable run) for each accuracy run."""
    ac = A["accuracy"]
    hm = {m: predicted(m, ac["v_eq"], p) for m in EXPLICIT}
    runs = []
    for m, own in [("euler", "euler"), ("ballistic", "ballistic"), ("backward_euler", "euler")]:
        runs.append((m, ac["h_fixed"], own, hm[own], False))
        runs += [(m, f * hm[own], own, hm[own], False) for f in ac[m]]
        if m in EXPLICIT and ac["unstable"] is not None:
            runs.append((m, ac["unstable"] * hm[own], own, hm[own], True))
    return runs


def accuracy_run(delta, out_dir):
    """Run every accuracy run and the RK4 reference of the same nudge (BASELINE); save t, D and gap error y to accuracy.npz."""
    ac, p = A["accuracy"], config.BASELINE
    s_eq = idm.equilibrium_gap(ac["v_eq"], p)
    runs = accuracy_runs(p)
    data, t_last = {}, 0.0
    for i, (m, h, *_rest) in enumerate(runs + [("rk4", ac["h_ref"])]):
        n = int(np.ceil(ac["t_end"] / h)) if m != "rk4" else int(np.ceil(t_last / h))  # reference covers every run
        t, D, _, out = nudge_run(m, h, p, ac["v_eq"], delta, n_steps=n)
        key = f"run{i}" if m != "rk4" else "ref"
        data.update({f"{key}_t": t, f"{key}_D": D, f"{key}_y": out["x"][:, 0] - out["x"][:, 1] - p["L"] - s_eq,
                     f"{key}_u": out["v"][:, 1] - ac["v_eq"]})
        t_last = max(t_last, t[-1])
        print(f"  accuracy run {key}: {m} h = {h:.4f} s, {n} steps", flush=True)
    np.savez(os.path.join(out_dir, "accuracy.npz"), delta=delta, method=[r[0] for r in runs],
             h=[r[1] for r in runs], h_max_of=[r[2] for r in runs], h_max=[r[3] for r in runs],
             unstable=[r[4] for r in runs], **data)


def run(quick, delta, tag):
    """Find observed limits (explicit methods) and backward Euler decay factors; save everything."""
    cfg = config.settings(quick)
    out_dir = os.path.join(cfg["results_dir"], tag)
    start = time.time()

    limits, be_rows = [], []
    for name, p in config.PARAM_SETS.items():
        for v in cfg["exp3a_v_eq"]:
            for method in EXPLICIT:
                h_pred = predicted(method, v, p)
                h_obs = observed_limit(method, p, v, h_pred, delta) if np.isfinite(h_pred) else np.nan
                rel = (h_obs - h_pred) / h_pred
                limits.append(dict(param_set=name, method=method, v_eq=v, h_pred=h_pred, h_obs=h_obs, rel_diff=rel))
                flag = "" if abs(rel) <= A["max_rel_diff"] else f"   <-- differs by more than {A['max_rel_diff']:.0%}"
                print(f"[{name}] {method:9s} v_eq={v:4g}: predicted {h_pred:.4f} s, observed {h_obs:.4f} s, "
                      f"rel. diff {rel:+.2%}{flag}", flush=True)
            J, lam = stability.jacobian(v, p)
            h_euler = predicted("euler", v, p)
            for f in A["be_factors"]:
                h = f * h_euler
                _, D, vf, c = nudge_run("backward_euler", h, p, v, delta)
                be_rows.append(dict(v_eq=v, param_set=name, h=h, h_over_euler_limit=f, fades=not grows(D, vf, delta),
                                    newton_iters=c["newton_iters"], newton_fallbacks=c["newton_fallbacks"],
                                    newton_failures=c["newton_failures"],
                                    observed_factor=decay_factor(D, delta),
                                    exact_factor=float(np.exp(h * np.max(lam.real))),
                                    predicted_factor=stability.spectral_radius("backward_euler", h, J)))
            print(f"[{name}] backward Euler v_eq={v:4g}: fades at every factor: "
                  f"{all(r['fades'] for r in be_rows if r['param_set'] == name and r['v_eq'] == v)}", flush=True)

    tc = A["trace_case"]
    v = tc["v_eq"]
    traces = {}
    for name in tc["param_sets"]:
        p = config.PARAM_SETS[name]
        s_eq = idm.equilibrium_gap(v, p)
        for method, f, limit_of in trace_runs(tc):
            h = f * predicted(limit_of, v, p)
            t, D, vf, out = nudge_run(method, h, p, v, delta)
            key = f"{name}_{method}_{f:g}"
            traces.update({f"{key}_t": t, f"{key}_gap_err": out["x"][:, 0] - out["x"][:, 1] - p["L"] - s_eq,
                           f"{key}_h": h, f"{key}_grows": grows(D, vf, delta)})

    write_csv(os.path.join(out_dir, "limits.csv"), limits, list(limits[0]))
    write_csv(os.path.join(out_dir, "be_decay.csv"), be_rows, list(be_rows[0]))
    np.savez(os.path.join(out_dir, "gap_traces.npz"), delta=delta, **traces)
    accuracy_run(delta, out_dir)
    print(f"Exp 3a run done in {time.time() - start:.1f} s (results in {out_dir}/)")


def _parity_figure(limits, be_rows, path):
    """Plot each observed limit against its predicted h_max (diagonal = perfect match), with a note on backward Euler."""
    fig, ax = plotting.plt.subplots(figsize=(4.0, 3.9), layout="constrained")
    for m in EXPLICIT:
        style = plotting.METHOD_STYLE[m]
        for name in config.PARAM_SETS:
            sel = [r for r in limits if r["param_set"] == name and r["method"] == m]
            ax.plot([r["h_pred"] for r in sel], [r["h_obs"] for r in sel], linestyle="none", marker=style["marker"],
                    color=style["color"], markersize=7, label=f"{style['label']}, {SET_TITLE[name]}")
    top = 1.1 * max(max(r["h_pred"], r["h_obs"]) for r in limits)
    ax.plot([0, top], [0, top], **plotting.GUIDE_STYLE, label="Observed = predicted")
    ax.set_xlim(0, top)
    ax.set_ylim(0, top)
    ax.set_aspect("equal")
    worst = max(abs(r["rel_diff"]) for r in limits)
    ax.set_title(f"All {len(limits)} cases agree within {worst:.2%}")
    ax.set_xlabel("Predicted largest stable step [s]")
    ax.set_ylabel("Observed largest stable step [s]")
    ax.legend(loc="upper left", fontsize=9)
    n_fade = sum(bool(r["fades"]) for r in be_rows)
    top_f = max(r["h_over_euler_limit"] for r in be_rows)
    ax.text(0.97, 0.03, f"Backward Euler: no limit predicted;\nfaded in {n_fade} of {len(be_rows)} runs "
            f"(up to {top_f:g}x\nforward Euler's limit)", transform=ax.transAxes, ha="right", va="bottom",
            fontsize=9, color=plotting.METHOD_STYLE["backward_euler"]["color"])
    plotting.save(fig, path)
    print(f"wrote {path}")


def _gap_figure(traces, path):
    """Plot the follower's gap minus the equilibrium gap [cm] over time: one row per T, one column per run."""
    tc = A["trace_case"]
    runs = trace_runs(tc)
    delta = float(traces["delta"])
    y_lim = 1.2 * A["grow_factor"] * delta * 100  # just above the growth threshold [cm]
    fig, axes = plotting.plt.subplots(len(tc["param_sets"]), len(runs), figsize=(6.5, 1.0 + 1.9 * len(tc["param_sets"])),
                                      layout="constrained",
                                      sharex=True, sharey=True, squeeze=False)
    for row, name in zip(axes, tc["param_sets"]):
        for ax, (m, f, _) in zip(row, runs):
            key = f"{name}_{m}_{f:g}"
            t, gap_cm = traces[f"{key}_t"], 100 * traces[f"{key}_gap_err"]
            keep = t <= tc["t_max"]
            ax.plot(t[keep], gap_cm[keep], color=plotting.METHOD_STYLE[m]["color"], marker="o", markersize=2.5,
                    linewidth=1.5)
            ax.axhline(0.0, color="black", linestyle="--", linewidth=1.0)
            ax.text(0.95, 0.95, f"$h$ = {float(traces[f'{key}_h']):.2f} s", transform=ax.transAxes, ha="right",
                    va="top", fontsize=8.5, bbox=dict(facecolor="white", edgecolor="none", alpha=0.8))
            ax.set_ylim(-y_lim, y_lim)
            ax.tick_params(labelsize=8.5)
        row[0].set_ylabel(f"{SET_TITLE[name]}\ngap $-$ $s_e$ [cm]", fontsize=9.5)
    for ax, (m, f, limit_of) in zip(axes[0], runs):
        note = "\n(forward Euler's)" if m != limit_of else ""  # backward Euler has no limit of its own
        ax.set_title(f"{plotting.METHOD_STYLE[m]['label']}\n$h$ = {f:g} $h_{{max}}${note}", fontsize=9)
    for ax in axes[-1]:
        ax.set_xlabel("Time $t$ [s]", fontsize=9.5)
    fig.suptitle(f"Cut-in: follower starts {delta * 100:g} cm too close, $v_{{eq}}$ = {tc['v_eq']:g} m/s; "
                 f"$h_{{max}}$ = predicted limit", fontsize=10)
    plotting.save(fig, path)
    print(f"wrote {path}")


def settle_time(t, D, level):
    """Return the first time after which D stays below level, or NaN if it is still above at the end."""
    above = np.flatnonzero(~(D < level))  # NaN counts as above
    k = above[-1] + 1 if above.size else 0
    return float(t[k]) if k < len(t) else np.nan


def sign_changes(y, D, delta):
    """Return how often the gap error y changes sign, counting only steps with D above the rounding floor."""
    s = np.sign(y[D > A["decay_floor"] * delta])
    return int(np.count_nonzero(s[1:] != s[:-1]))


def accuracy_table(acc):
    """Return one row per accuracy run: step, settle times, max error vs the reference in the window, per-step factors."""
    ac, delta = A["accuracy"], float(acc["delta"])
    _, lam = stability.jacobian(ac["v_eq"], config.BASELINE)
    t_ref, D_ref, y_ref = acc["ref_t"], acc["ref_D"], acc["ref_y"]
    w_ref = t_ref <= ac["window"]
    rows = []
    for i, m in enumerate(acc["method"]):
        t, D, y, h = acc[f"run{i}_t"], acc[f"run{i}_D"], acc[f"run{i}_y"], float(acc["h"][i])
        w = t <= ac["window"]
        rows.append(dict(method=str(m), h=h, h_max_of=str(acc["h_max_of"][i]), h_over_h_max=h / float(acc["h_max"][i]),
                         unstable=bool(acc["unstable"][i]),
                         t_settle=settle_time(t, D, ac["settle"] * delta),
                         t_settle_ref=settle_time(t_ref, D_ref, ac["settle"] * delta),
                         max_err_window=float(np.max(np.abs(D[w] - np.interp(t[w], t_ref, D_ref)))) / delta,
                         observed_factor=decay_factor(D, delta), exact_factor=float(np.exp(np.max(lam.real) * h)),
                         sign_changes_window=sign_changes(y[w], D[w], delta),
                         sign_changes_ref_window=sign_changes(y_ref[w_ref], D_ref[w_ref], delta),
                         u_dip_ref=1e3 * float(np.min(acc["ref_u"])), u_overshoot_ref=1e3 * float(np.max(acc["ref_u"])),
                         u_dip=1e3 * float(np.nanmin(acc[f"run{i}_u"])),
                         u_overshoot=1e3 * float(np.nanmax(acc[f"run{i}_u"]))))
    return rows


def plot(quick, tag):
    """Make the Exp 3a table and figures from saved results only."""
    cfg = config.settings(quick)
    rd = os.path.join(cfg["results_dir"], tag)
    fd, td = cfg["figures_dir"], cfg["tables_dir"]
    if tag != "exp3a":  # --delta runs get their own folders
        fd, td = os.path.join(fd, tag), os.path.join(td, tag)
    limits = read_csv(os.path.join(rd, "limits.csv"))
    be_rows = read_csv(os.path.join(rd, "be_decay.csv"))

    table = [dict(r, h_pred=f"{r['h_pred']:.4f}", h_obs=f"{r['h_obs']:.4f}", rel_diff=f"{r['rel_diff']:+.4f}")
             for r in limits]
    write_csv(os.path.join(td, "exp3a_limits.csv"), table, list(table[0]))
    print(f"wrote {td}/exp3a_limits.csv")
    _parity_figure(limits, be_rows, os.path.join(fd, "exp3a_predicted_vs_observed.pdf"))
    with np.load(os.path.join(rd, "gap_traces.npz")) as traces:
        _gap_figure(dict(traces), os.path.join(fd, "exp3a_gap_traces.pdf"))
    plot_accuracy(rd, fd, td)


def _accuracy_speed_figure(acc, path):
    """Plot the follower's speed deviation v - v_eq [mm/s] vs time, one panel per method; stable runs only."""
    ac = A["accuracy"]
    colors, markers = ["#0072B2", "#D55E00", "#009E73", "#CC79A7"], ["o", "s", "^", "D"]
    panels = ["euler", "ballistic", "backward_euler"]
    fig, axes = plotting.plt.subplots(1, 3, figsize=(6.5, 3.9), layout="constrained", sharex=True, sharey=True)
    for ax, pm in zip(axes, panels):
        ref, = ax.plot(acc["ref_t"], 1e3 * acc["ref_u"], **dict(plotting.REFERENCE_STYLE, label="_ref"), zorder=5)
        j = 0
        for i, m in enumerate(acc["method"]):
            if m != pm or acc["unstable"][i]:
                continue
            h, f = float(acc["h"][i]), float(acc["h"][i] / acc["h_max"][i])
            ax.plot(acc[f"run{i}_t"], 1e3 * acc[f"run{i}_u"], color=colors[j], marker=markers[j], markersize=3.5,
                    linewidth=1.2, label=f"$h$ = {h:.2f} s ({f:.2g}" + r"$h_{max}$)")
            j += 1
        note = "\n($h_{max}$: forward Euler's)" if pm == "backward_euler" else "\n"
        ax.set_title(plotting.METHOD_STYLE[pm]["label"] + note, fontsize=11)
        ax.set_xlabel("Time after cut-in [s]", fontsize=11)
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.22), fontsize=10, frameon=False, handlelength=1.0,
                  handletextpad=0.4, borderaxespad=0.0)
    axes[0].set_xlim(0, 60)
    axes[0].set_xticks([0, 20, 40, 60])
    axes[0].set_ylabel("$v - v_{eq}$ [mm/s]", fontsize=11)
    fig.legend([ref], [f"RK4 reference, $h$ = {ac['h_ref'] * 1024:g}/1024 s"], loc="outside upper center", frameon=False)
    plotting.save(fig, path)
    print(f"wrote {path}")


def plot_accuracy(rd, fd, td):
    """Write tables/exp3a_accuracy.csv and figures/exp3a_accuracy_speed.pdf from saved accuracy.npz (skip if it is missing)."""
    path = os.path.join(rd, "accuracy.npz")
    if not os.path.exists(path):  # e.g. --delta folders made before the accuracy runs existed
        print(f"no {path}; skipping the accuracy table and figure")
        return
    with np.load(path) as f:
        acc = dict(f)
    rows = accuracy_table(acc)
    fmt = {k: "{:.4g}" for k in ["h", "h_over_h_max", "t_settle", "t_settle_ref", "max_err_window",
                                  "observed_factor", "exact_factor",
                                  "u_dip_ref", "u_overshoot_ref", "u_dip", "u_overshoot"]}
    write_csv(os.path.join(td, "exp3a_accuracy.csv"),
              [{k: fmt[k].format(v) if k in fmt else v for k, v in r.items()} for r in rows], list(rows[0]))
    print(f"wrote {td}/exp3a_accuracy.csv")
    _accuracy_speed_figure(acc, os.path.join(fd, "exp3a_accuracy_speed.pdf"))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("command", choices=["run", "plot"])
    ap.add_argument("--quick", action="store_true", help="small smoke-test settings (config.QUICK)")
    ap.add_argument("--delta", type=float, default=None,
                    help=f"nudge size [m] (default {A['delta']}); a non-default value saves to separate folders")
    args = ap.parse_args()
    tag = "exp3a" if args.delta is None else f"exp3a_delta{args.delta:g}"
    if args.command == "run":
        run(args.quick, A["delta"] if args.delta is None else args.delta, tag)
    else:
        plot(args.quick, tag)
