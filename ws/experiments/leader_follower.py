#!/usr/bin/env python3
"""LEADER-FOLLOWER: a chain of drones follows a leader flying a square.

Made from template.py. Mission: the leader (first drone) waits --settle s for the followers to
form up, then flies a square with go_to (Aerostack2's PID position controller), facing along the
path. Control loop: each follower k tracks a point in the frame of the drone directly ahead of it:

    target_k = p_pred + R(h_pred) * offset            offset in FLU (x forward, y left, z up)
    v_k      = kff * |v_leader| * [cos h_pred, sin h_pred] + kp * (target_k - p_k)

- h_pred, the predecessor's chain heading: the leader's yaw for the first follower, then passed
  down the chain one drone at a time, turning at most --yaw-rate. At a corner the target swings
  round on an arc instead of jumping sideways.
- Feedforward: the main leader's speed (low-pass filtered), so followers do not lag and speed
  ripples do not grow down the chain; along the predecessor's heading, so at a corner a follower
  is not pushed onto the leader's next leg.
- Separation: as2kit pushes apart inside --dsafe and never closes in inside --dmin.
Sim (Dec 1, 2026, 3 drones, 20 m square, 4 m spacing): formation error RMS 0.38 / 0.85 m,
min separation 3.34 m (ws/coordination/leader_follower/README.md).

Run:
    python3 leader_follower.py --drones drone0 drone1 drone2
    Simulator only for now: the followers need velocity commands, which our platform's AERPAW
    mode does not offer yet.

Output: results/leader_follower_<date>/  positions.csv, log.csv (follower errors), summary.json
"""

import math
import threading
import time

from as2kit import Recorder, Swarm, common_args, every

NAME = 'leader_follower'


# ---- YOUR settings ------------------------------------------------------------------------
def settings(ap):
    ap.set_defaults(drones=['drone0', 'drone1', 'drone2'], after=6.0)
    ap.add_argument('--offset', default='-4,0,0', help='follower target in predecessor frame (m)')
    ap.add_argument('--kp', type=float, default=0.8, help='follower P gain (1/s)')
    ap.add_argument('--kff', type=float, default=1.0, help='leader-speed feedforward gain')
    ap.add_argument('--alpha', type=float, default=0.3, help='leader velocity low-pass (0-1)')
    ap.add_argument('--yaw-rate', type=float, default=0.35, help='chain heading turn rate (rad/s)')
    ap.add_argument('--side', type=float, default=20.0, help='leader square side (m)')
    ap.add_argument('--leader-speed', type=float, default=1.0, help='m/s')
    ap.add_argument('--settle', type=float, default=8.0, help='s to form up before the leader moves')


# ---- YOUR mission: the leader's square (followers have no mission) -----------------------
def mission(swarm, args, n):
    if n != swarm.names[0]:
        return True
    time.sleep(args.settle)
    print('leader starts the square', flush=True)
    x0, y0, z = swarm.home[n]
    s = args.side
    for c in [[x0 + s, y0, z], [x0 + s, y0 + s, z], [x0, y0 + s, z], [x0, y0, z]]:
        ok = swarm.go_to(n, c, args.leader_speed, face_path=True)
        print(f'leader corner {[round(v, 1) for v in c]}: {"OK" if ok else "FAILED"}', flush=True)
        if not ok:
            return False
    return True


# ---- YOUR control loop: the followers -----------------------------------------------------
def setup(swarm, args):
    leader = swarm.names[0]
    return {'offset': [float(v) for v in args.offset.split(',')],
            'v_leader': [0.0, 0.0, 0.0], 'last': swarm.pos(leader),
            'h': [swarm.yaw(leader)] * len(swarm.names),      # chain headings
            'errors': {n: [] for n in swarm.names[1:]}}


def control_step(swarm, args, state, t, dt):
    names, s = swarm.names, state
    # Leader velocity (finite difference, low-pass): the feedforward term.
    p = swarm.pos(names[0])
    raw = [(p[j] - s['last'][j]) / dt for j in range(3)]
    s['last'] = p
    s['v_leader'] = [args.alpha * raw[j] + (1 - args.alpha) * s['v_leader'][j] for j in range(3)]
    # Chain headings: h_0 follows the leader's yaw, h_i follows h_(i-1), rate-limited.
    step = args.yaw_rate * dt
    for i in range(len(names)):
        goal = swarm.yaw(names[0]) if i == 0 else s['h'][i - 1]
        d = math.atan2(math.sin(goal - s['h'][i]), math.cos(goal - s['h'][i]))
        s['h'][i] += max(-step, min(step, d))
    # Followers: P control to the moving target + feedforward.
    ox, oy, oz = s['offset']
    speed = math.hypot(s['v_leader'][0], s['v_leader'][1])
    values = {}
    for k in range(1, len(names)):
        h, pp, pk = s['h'][k - 1], swarm.pos(names[k - 1]), swarm.pos(names[k])
        target = [pp[0] + math.cos(h) * ox - math.sin(h) * oy,
                  pp[1] + math.sin(h) * ox + math.cos(h) * oy, pp[2] + oz]
        ff = [speed * math.cos(h), speed * math.sin(h), s['v_leader'][2]]
        v = [args.kff * ff[j] + args.kp * (target[j] - pk[j]) for j in range(3)]
        swarm.send_velocity(names[k], v, yaw=s['h'][k])
        err = math.dist(target, pk)
        values[f'{names[k]}_err'] = err
        if t > args.settle:
            s['errors'][names[k]].append(err)
    return values


# ---- YOUR summary -------------------------------------------------------------------------
def summarize(swarm, args, state):
    out = {}
    for n, e in state['errors'].items():
        out[f'{n}_error_rms_m'] = round(math.sqrt(sum(x * x for x in e) / len(e)), 2) if e else None
        out[f'{n}_error_max_m'] = round(max(e), 2) if e else None
    return out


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
