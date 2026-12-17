"""Prescribed leader profiles: exact leader position x_L(t) [m] and speed v_L(t) [m/s].

The leader (vehicle 0) is not simulated. Its state is a closed-form function of time,
so Heun and RK4 can query it exactly at their stage times. The leader starts at x = 0.

Smooth (Gaussian speed dip, speed stays positive):
    v_L(t) = v_c - A * exp(-((t - t_c)/w)^2)
    x_L(t) = v_c*t - A*w*sqrt(pi)/2 * (erf((t - t_c)/w) - erf(-t_c/w))

Brake-stop (cruise, brake at b_L to a stop, stand for t_stand, accelerate at a_L, cruise):
    with tau1 = clip(t - t1, 0, t2 - t1), tau3 = clip(t - t3, 0, t4 - t3),
    t1 = t_brake, t2 = t1 + v_c/b_L, t3 = t2 + t_stand, t4 = t3 + v_c/a_L:
    v_L(t) = v_c - b_L*tau1 + a_L*tau3
    x_L(t) = v_c*t - b_L*(tau1^2/2 + (t2 - t1)*max(0, t - t2))
                   + a_L*(tau3^2/2 + (t4 - t3)*max(0, t - t4))
    (x_L is the exact time integral of v_L, so it is continuous at every phase change.)

Constant (Exp 3a cut-in test): v_L(t) = v_c,  x_L(t) = v_c*t.

Dependencies: none (parameters are passed in from ``config``).
"""
import numpy as np
from scipy.special import erf


def smooth_leader(t, p):
    """Return leader position [m] and speed [m/s] at time t for the Gaussian speed dip."""
    vc, A, tc, w = p["v_c"], p["A"], p["t_c"], p["w"]
    v = vc - A * np.exp(-(((t - tc) / w) ** 2))
    x = vc * t - A * w * np.sqrt(np.pi) / 2.0 * (erf((t - tc) / w) - erf(-tc / w))
    return x, v


def brake_stop_leader(t, p):
    """Return leader position [m] and speed [m/s] at time t for the brake / stand / restart profile."""
    vc, bL, aL = p["v_c"], p["b_L"], p["a_L"]
    t1 = p["t_brake"]
    t2 = t1 + vc / bL
    t3 = t2 + p["t_stand"]
    t4 = t3 + vc / aL
    tau1 = np.clip(t - t1, 0.0, t2 - t1)
    tau3 = np.clip(t - t3, 0.0, t4 - t3)
    v = vc - bL * tau1 + aL * tau3
    x = (vc * t
         - bL * (0.5 * tau1**2 + (t2 - t1) * np.maximum(0.0, t - t2))
         + aL * (0.5 * tau3**2 + (t4 - t3) * np.maximum(0.0, t - t4)))
    return x, v


def constant_leader(t, p):
    """Return leader position [m] and speed [m/s] at time t for a leader at constant speed v_c."""
    return p["v_c"] * t, p["v_c"] + 0.0 * t


def make_leader(name, p):
    """Return a function t -> (x_L, v_L) for the named profile ('smooth', 'brake_stop' or 'constant')."""
    f = {"smooth": smooth_leader, "brake_stop": brake_stop_leader, "constant": constant_leader}[name]
    return lambda t: f(t, p)
