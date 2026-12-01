#!/usr/bin/env python3
"""TEMPLATE: the starting point for any experiment. Copy it: cp template.py my_experiment.py

Fill in the parts marked YOUR; leave the bottom part (main) as it is.
After takeoff two things run at the same time; use one or both:
  mission(swarm, args, n)  steps for drone n, one after another, with waypoints (go_to).
                           Runs for every drone in parallel. Works in sim and on AERPAW.
  control_step(...)        called --rate times a second; reads the drones and sends velocity
                           commands (formation, consensus, coverage, avoidance...). Sim only for
                           now: our platform's AERPAW mode has no speed control yet.
                           Do not send velocity to a drone that is in a go_to.
The run ends when every mission() has returned and the loop has run --duration s (if set),
plus --after s. Then all drones land.

Run (same command in the simulator and on AERPAW; on AERPAW the pilot arms: OEO "1 arm"):
    python3 my_experiment.py --drones drone0 drone1 drone2
Common options: --drones, --dmin, --dsafe, --vmax, --rate, --duration, --after (see -h)

Output: results/<NAME>_<date>/  positions.csv (all drones, whole run), log.csv (what
control_step returns), args.json, summary.json
"""

import math
import threading

from as2kit import Recorder, Swarm, common_args, every

NAME = 'template'                       # YOUR experiment name (results folder)


# ---- YOUR settings: every number you might change, with units --------------------------------
def settings(ap):
    ap.add_argument('--speed', type=float, default=2.0, help='waypoint speed (m/s)')
    ap.add_argument('--hop', type=float, default=5.0, help='example: distance to fly north (m)')


# ---- YOUR mission: waypoint steps for drone n -----------------------------------------------
def mission(swarm, args, n):
    """Return True if all went well. To skip: return True."""
    x, y, z = swarm.home[n]                                  # where n is after takeoff
    ok = swarm.go_to(n, [x, y + args.hop, z], args.speed)    # example: north ...
    ok = ok and swarm.go_to(n, [x, y, z], args.speed)        # ... and back
    return ok


# ---- YOUR control loop ----------------------------------------------------------------------
def setup(swarm, args):
    """State the loop keeps between steps (any dict). Called once after takeoff."""
    return {}


def control_step(swarm, args, state, t, dt):
    """One step for all drones. Return a dict of values to log (log.csv), or {}.

    Example (hold the start point with P control; remove the mission first):
        for n in swarm.names:
            p, g = swarm.pos(n), swarm.home[n]
            swarm.send_velocity(n, [0.5 * (g[j] - p[j]) for j in range(3)])
        return {'drone0_dist': math.dist(swarm.pos('drone0'), swarm.home['drone0'])}
    """
    return {}


# ---- YOUR summary: numbers that describe the run (summary.json) ----------------------------
def summarize(swarm, args, state):
    return {}


# ==== Same in every experiment: start -> mission + control loop -> land ====================
def main():
    ap = common_args(__doc__.splitlines()[0])
    ap.add_argument('--rate', type=float, default=10.0, help='control loop rate (Hz)')
    ap.add_argument('--duration', type=float, default=0.0, help='run the loop at least this long (s)')
    ap.add_argument('--after', type=float, default=0.0, help='keep the loop running after the mission (s)')
    settings(ap)
    args = ap.parse_args()

    swarm = Swarm(args)
    rec = Recorder(args, NAME)
    result, state = {}, {}
    try:
        if not swarm.start():
            return
        rec.track(swarm)
        state = setup(swarm, args)
        done = threading.Event()
        threading.Thread(target=lambda: (result.__setitem__(
            'mission_ok', swarm.all_do('mission', lambda n: mission(swarm, args, n))),
            done.set())).start()
        end = [None]

        def step(t, dt):
            values = control_step(swarm, args, state, t, dt) or {}
            if values:
                rec.record(t=t, **values)
            if done.is_set() and end[0] is None:
                end[0] = max(t, args.duration) + args.after
            return end[0] is None or t < end[0]
        every(args.rate, step)
        result.update(summarize(swarm, args, state))
    finally:
        swarm.land()
        result['min_separation_m'] = rec.min_sep()
        rec.summary(**result)
        swarm.close()


if __name__ == '__main__':
    main()
