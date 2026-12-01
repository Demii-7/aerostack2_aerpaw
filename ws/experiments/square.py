#!/usr/bin/env python3
"""SQUARE: each drone flies a square from its own takeoff point, then lands.

Made from template.py. Mission only (no control loop): four corners with go_to (Aerostack2's
position controller), back to the start, land. Several drones fly their squares at the same time.
This is the mission that flew on real AERPAW on Nov 23, 2026 (there via mission_aerpaw.py).

Run:
    sim:    python3 square.py --drones drone0
    aerpaw: python3 square.py --target aerpaw --drones drone0          (pilot arms: OEO "1 arm")
            default there: 20 m square going west and north at 25 m (the AERPAW start point is
            < 20 m from the geofence's east edge).

Output: results/square_<date>/  positions.csv, args.json, summary.json
"""

import math
import threading

from as2kit import Recorder, Swarm, common_args, every

NAME = 'square'


# ---- YOUR settings ------------------------------------------------------------------------
def settings(ap):
    ap.add_argument('--side', type=float, default=None, help='side (m); default sim 10, aerpaw 20')
    ap.add_argument('--speed', type=float, default=2.0, help='m/s')
    ap.add_argument('--east', type=int, default=None, choices=[-1, 1],
                    help='+1 east, -1 west (default sim +1, aerpaw -1)')
    ap.add_argument('--north', type=int, default=1, choices=[-1, 1], help='+1 north, -1 south')


# ---- YOUR mission -------------------------------------------------------------------------
def mission(swarm, args, n):
    aerpaw = args.target == 'aerpaw'
    side = args.side or (20.0 if aerpaw else 10.0)
    east = args.east or (-1 if aerpaw else 1)
    x0, y0, z = swarm.home[n]
    sx, sy = side * east, side * args.north
    for c in [[x0 + sx, y0, z], [x0 + sx, y0 + sy, z], [x0, y0 + sy, z], [x0, y0, z]]:
        ok = swarm.go_to(n, c, args.speed)
        print(f'{n} corner {[round(v, 1) for v in c]}: {"OK" if ok else "FAILED"}', flush=True)
        if not ok:
            return False
    return True


# ---- YOUR control loop (none) -------------------------------------------------------------
def setup(swarm, args):
    return {}


def control_step(swarm, args, state, t, dt):
    return {}


# ---- YOUR summary -------------------------------------------------------------------------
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
