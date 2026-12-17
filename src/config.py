"""All project parameters in one place.

Every number used by ``src/`` and ``experiments/`` lives here (CLAUDE.md, section 4).
Units are SI: m, s, m/s, m/s^2.

Dependencies: none.
"""

# ---------------------------------------------------------------- IDM parameter sets
BASELINE = dict(
    v0=30.0,        # desired (free-road) speed [m/s]
    T=1.5,          # desired time gap [s]
    a=1.0,          # maximum acceleration [m/s^2]
    b=1.5,          # comfortable deceleration [m/s^2]
    s0=2.0,         # minimum standstill gap [m]
    delta=4.0,      # acceleration exponent [-]
    L=5.0,          # vehicle length, same for all vehicles [m]
    s_floor=0.01,   # numerical guard: gaps below this are clipped inside the IDM term only [m]
)

# ---------------------------------------------------------------- platoon and time
N = 50                  # number of followers (vehicle 0 is the leader) [-]
CRUISE_SPEED = 15.0     # initial speed of every vehicle [m/s]
T_END = 120.0           # simulated duration [s]
DT_OBS = 0.8            # observation interval: outputs saved at t = 0, 0.8, 1.6, ... [s]

# ---------------------------------------------------------------- step sizes
# Every step divides DT_OBS exactly (DT_OBS / 2^k), so runs land on every observation time.
EXP1_STEPS = [DT_OBS / 2**k for k in range(6)]  # Exp 1 steps: 0.8 ... 0.025 [s]
# Reference RK4 step per leader profile, each checked against half of it [s]. Brake-stop needs a finer step:
# RK4's observed order there is only about 1, so the reference error also shrinks only about like h_ref.
H_REF = {"smooth": DT_OBS / 1024, "brake_stop": DT_OBS / 8192}
EXP1_DIAG = dict(profile="brake_stop", method="rk4",  # Exp 1 error-vs-time diagnostic, rerun with output every step
                 steps=[DT_OBS / 16, DT_OBS / 32])  # 0.05 s (plotted, stop/restart marked), 0.025 s (comparison line) [s]
EXP1_DIAG1 = dict(n_followers=3, t_end=70.0)  # follower-1 diagnostic (brake-stop, RK4 at EXP1_DIAG steps, reference
                                              # saved at every 0.025 s step); 70 s covers follower 1's stop and restart

# ---------------------------------------------------------------- Experiment 3 (stability at large steps)
PARAM_SETS = {"baseline": BASELINE}                           # IDM parameter set of Exp 3a (T = 1.5 s only)
EXP3_V_GRID = [0.25 + k * (15.0 - 0.25) / 59 for k in range(60)]  # equilibrium speeds checked in tests/test_stability.py [m/s]
STABILITY_SCAN = dict(
    h_lo=0.001,     # smallest scanned step [s]
    h_hi=10.0,      # largest scanned step [s]
    n_scan=400,     # geometric scan points between h_lo and h_hi [-]
    tol=1e-4,       # bisection tolerance on h_max [s]
)

# ---------------------------------------------------------------- Experiment 3a (cut-in test, one follower)
EXP3A = dict(
    v_eq=[1.0, 2.0, 5.0, 10.0, 15.0],  # equilibrium speeds; not 0, where the stopping rule interferes [m/s]
    delta=0.01,             # cut-in nudge: follower starts delta closer than s_e [m]; small enough to stay linear
                            # at 1 m/s (0.1 m grows ~12x first there and leaves the linear regime; run it via --delta 0.1)
    n_steps=400,            # steps per nudge run [-]
    grow_factor=10.0,       # "grows" at once if the disturbance size D exceeds grow_factor * delta [-]
    bracket=(0.5, 2.0),     # bisection bracket for the observed limit, as multiples of the predicted h_max [-]
    tol=0.005,              # bisection tolerance on the observed limit [s]
    be_factors=[0.5, 1.0, 2.0, 5.0, 10.0],  # backward Euler steps, as multiples of Euler's predicted h_max [-]
    decay_floor=1e-6,       # decay factor uses only D > decay_floor * delta (below that, rounding in x dominates) [-]
    max_rel_diff=0.05,      # observed vs predicted limits differing by more than this are reported as a problem [-]
    # exp3a_gap_traces.pdf: one row (BASELINE) at v_eq; steps as multiples of forward Euler's predicted h_max
    # (ballistic: of its own h_max; set ballistic=None to drop those columns); shown up to t_max [s]
    trace_case=dict(param_sets=["baseline"], v_eq=5.0, euler=(0.9, 1.1), ballistic=(0.9, 1.1), backward_euler=2.0, t_max=80.0),
    # exp3a_accuracy.csv + exp3a_accuracy_speed.pdf: BASELINE at v_eq; each run is h_fixed or a multiple of a predicted h_max (backward
    # Euler: of forward Euler's); "unstable" runs are table-only; reference = RK4 at h_ref; runs last >= t_end [s]
    accuracy=dict(v_eq=5.0, h_fixed=0.2, euler=(0.9,), ballistic=(0.9,), backward_euler=(0.9, 2.0, 5.0),
                  unstable=1.1, h_ref=0.8 / 1024, t_end=150.0, settle=0.01, window=30.0),
)

METHODS = ["euler", "ballistic", "heun", "rk4", "backward_euler"]  # method names, plot order
PROFILES = ["smooth", "brake_stop"]                                 # leader profile names

# ---------------------------------------------------------------- leader profiles
LEADERS = {
    "smooth": dict(
        v_c=CRUISE_SPEED,   # cruise speed [m/s]
        A=5.0,              # depth of the Gaussian speed dip [m/s]
        t_c=30.0,           # time of the dip minimum [s]
        w=5.0,              # width of the dip [s]
    ),
    "brake_stop": dict(
        v_c=CRUISE_SPEED,   # cruise speed [m/s]
        t_brake=20.0,       # time braking starts [s]
        b_L=2.0,            # leader braking deceleration [m/s^2]
        t_stand=20.0,       # time spent standing still [s]
        a_L=1.5,            # leader restart acceleration [m/s^2]
    ),
}

# ---------------------------------------------------------------- Newton (backward Euler)
NEWTON = dict(
    tol=1e-10,      # stop when the Newton update |delta v| is below this [m/s]
    maxit=20,       # maximum Newton iterations per follower per step [-]
)

# ---------------------------------------------------------------- output folders
RESULTS_DIR = "results"   # saved runs and summaries
FIGURES_DIR = "figures"   # vector PDF figures
TABLES_DIR = "tables"     # CSV tables for the report

# ---------------------------------------------------------------- QUICK mode (smoke tests only)
QUICK = dict(
    n_followers=5,                                  # followers [-]
    t_end=62.4,                                     # duration = 13 x DT_OBS_EXP3; covers the smooth dip and the brake-stop restart [s]
    exp1_steps=[DT_OBS / 2**k for k in range(3)],   # 0.8, 0.4, 0.2 [s]
    h_ref={"smooth": DT_OBS / 64, "brake_stop": DT_OBS / 512},  # reference RK4 step per profile [s]
    results_dir=RESULTS_DIR + "/quick",
    figures_dir=FIGURES_DIR + "/quick",
    tables_dir=TABLES_DIR + "/quick",
    exp3a_v_eq=[1.0, 5.0, 15.0],                    # Exp 3a speeds [m/s]
)


def settings(quick=False):
    """Return the run settings (platoon size, duration, steps, reference step, folders, Exp 3a speeds) for full or QUICK mode."""
    s = dict(
        n_followers=N,
        t_end=T_END,
        exp1_steps=EXP1_STEPS,
        h_ref=H_REF,
        results_dir=RESULTS_DIR,
        figures_dir=FIGURES_DIR,
        tables_dir=TABLES_DIR,
        exp3a_v_eq=EXP3A["v_eq"],
    )
    if quick:
        s.update(QUICK)
    return s
