"""Prescribed leader profiles (placeholder, M0).

Purpose
-------
The leader (vehicle 0) is not simulated: its motion is a given function of
time. Returning it as a function of ``t`` lets Heun and RK4 query the
leader state at their intermediate stage times.

What it will contain
--------------------
- Smooth profile: the leader reduces its speed and then recovers; the speed
  stays strictly positive throughout.
- Brake-stop profile: the leader brakes to a stop, stands still for a while,
  then restarts.

For each profile, position and speed are consistent (position is the time
integral of speed), so the leader state is exact at any ``t``.

Inputs / outputs (SI units)
---------------------------
- input: time ``t`` [s] (scalar), profile parameters from ``config``
- output: leader front-bumper position ``x0(t)`` [m] and speed ``v0(t)`` [m/s]

Dependencies
------------
Uses nothing (CLAUDE.md, section 5). Profile parameters are passed in from
``config`` by the caller.
"""

# TODO: smooth_leader(t, profile_params)
#         takes: time t [s], smooth-profile parameters
#         returns: (x0, v0) leader position [m] and speed [m/s] at time t
#         note: speed must stay > 0 for all t
#
# TODO: brake_stop_leader(t, profile_params)
#         takes: time t [s], brake-stop parameters
#         returns: (x0, v0) leader position [m] and speed [m/s] at time t
#         note: phases = brake, stand still (v0 = 0), restart; position must be
#               continuous across phase boundaries
#
# TODO (optional, decide in M1): a small helper that builds a leader callable
#         t -> (x0, v0) from a profile name and its parameters, so simulate()
#         can receive the leader as a single object
