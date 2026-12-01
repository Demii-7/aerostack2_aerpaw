#!/usr/bin/env python3
"""Leader-follower formation (chain) on Aerostack2.

Leader (first drone): flies a waypoint path with Aerostack2's go_to behavior; Aerostack2's
motion controller (PID) does the tracking. It faces along the path (path-facing yaw).

Followers (the rest, in chain order): follower k tracks a moving target point defined in the
body frame of the drone directly ahead of it (its predecessor), not as a fixed global offset:

    target_k = p_pred + R(yaw_pred) * offset_k          offset in FLU: x forward, y left, z up
    e_k      = target_k - p_k
    u_k      = kff * |v_leader| * heading(yaw_pred) + kp * e_k (+ ki * integral of e_k)
    |u_k|   <= vmax                                       sent as a speed reference, earth frame
    yaw_k    = yaw_pred                                   followers face the same way
    yaw_pred is the predecessor's chain heading: the leader's yaw for the first follower, then
    passed down the chain, rate-limited (--yaw-rate), so at a corner the target swings round the
    predecessor on an arc instead of jumping sideways.

The feedforward uses the main leader's speed (low-pass filtered): without it each follower lags
behind its predecessor and small speed ripples grow down the chain. Its direction is the
predecessor's heading, so at a corner a follower is not pushed along the leader's new leg.

Safety: if a follower is closer than --dmin to any other drone, its command is replaced by a push
away from the nearest one.

Run (all drones already running Aerostack2, e.g. the multirotor simulator):
    python3 leader_follower.py --drones drone0 drone1 drone2
Writes a CSV log (time, positions, targets, errors, min separation) and prints a summary.
"""

import argparse
import csv
import math
import threading
import time

import rclpy
from as2_motion_reference_handlers.speed_motion import SpeedMotion
from as2_python_api.drone_interface import DroneInterface


def parse_xyz(text):
    return [float(v) for v in text.split(',')]


def square_path(side, height, origin):
    x0, y0 = origin[0], origin[1]
    return [[x0 + side, y0, height], [x0 + side, y0 + side, height],
            [x0, y0 + side, height], [x0, y0, height]]


class LeaderFollower:

    def __init__(self, args):
        self.args = args
        self.drones = [DroneInterface(drone_id=n, use_sim_time=args.sim_time, verbose=False)
                       for n in args.drones]
        self.speed_refs = [SpeedMotion(d) for d in self.drones[1:]]
        # Per-drone origin in the shared frame (all zeros if the drones already share a frame).
        self.origins = [parse_xyz(o) for o in args.origins] if args.origins else \
            [[0.0, 0.0, 0.0] for _ in self.drones]
        self.v_leader = [0.0, 0.0, 0.0]
        self.integral = [[0.0, 0.0, 0.0] for _ in self.drones]
        self.yaw_f = [None for _ in self.drones]
        self.leader_done = threading.Event()

    # ---- state in the shared frame -------------------------------------------------------
    def pos(self, i):
        p, o = self.drones[i].position, self.origins[i]
        return [p[0] + o[0], p[1] + o[1], p[2] + o[2]]

    def yaw(self, i):
        return self.drones[i].orientation[2]

    # ---- phases -------------------------------------------------------------------------
    def all_do(self, name, fn):
        """Run fn(drone) on every drone in parallel; True if all succeeded."""
        results = [False] * len(self.drones)

        def run(i):
            results[i] = bool(fn(self.drones[i]))
        threads = [threading.Thread(target=run, args=(i,)) for i in range(len(self.drones))]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        print(f'{name}: {results}', flush=True)
        return all(results)

    def fly_leader(self):
        a, leader = self.args, self.drones[0]
        o = self.origins[0]
        start = self.pos(0)
        for wp in square_path(a.side, a.height, start):
            local = [wp[0] - o[0], wp[1] - o[1], wp[2] - o[2]]   # leader's own frame
            ok = leader.go_to.go_to_point_path_facing(local, speed=a.leader_speed)
            print(f'leader go_to {[round(v, 1) for v in wp]}: {"OK" if ok else "FAILED"}', flush=True)
        self.leader_done.set()

    def update_headings(self, dt):
        """Chain headings h_i: the frame each drone's follower places its offset in.

        h_0 follows the leader's real yaw; h_i follows h_(i-1) (i >= 1). Both are rate-limited
        (--yaw-rate), so at a corner the target swings round on an arc instead of jumping sideways
        (run 1: 0.45 m separation), and the turn propagates down the chain one drone after another.
        Followers do not use their own measured yaw (run 4: it did not follow the commanded yaw in
        the simulator, so the next follower's target stayed in a fixed frame).
        """
        step = self.args.yaw_rate * dt
        for i in range(len(self.drones)):
            goal = self.yaw(0) if i == 0 else self.yaw_f[i - 1]
            if self.yaw_f[i] is None:
                self.yaw_f[i] = goal
                continue
            d = math.atan2(math.sin(goal - self.yaw_f[i]), math.cos(goal - self.yaw_f[i]))
            self.yaw_f[i] += max(-step, min(step, d))

    def follower_command(self, k, dt):
        """P(+I) + feedforward command for follower k (k >= 1), tracking drone k-1."""
        a = self.args
        p_pred, yaw_pred, p = self.pos(k - 1), self.yaw_f[k - 1], self.pos(k)
        ox, oy, oz = a.offset
        c, s = math.cos(yaw_pred), math.sin(yaw_pred)
        target = [p_pred[0] + c * ox - s * oy, p_pred[1] + s * ox + c * oy, p_pred[2] + oz]
        e = [target[j] - p[j] for j in range(3)]
        if a.ki > 0:
            self.integral[k] = [max(-a.imax, min(a.imax, self.integral[k][j] + e[j] * dt))
                                for j in range(3)]
        # Feedforward: the main leader's speed, along the predecessor's heading. Same as the leader
        # velocity on a straight leg; at a corner it no longer pushes a follower that has not
        # turned yet into the leader's next leg (run 2: drone2 came within 0.43 m of the leader).
        vl = math.hypot(self.v_leader[0], self.v_leader[1])
        ff = [vl * math.cos(yaw_pred), vl * math.sin(yaw_pred), self.v_leader[2]]
        u = [a.kff * ff[j] + a.kp * e[j] + a.ki * self.integral[k][j] for j in range(3)]

        # Separation: soft repulsion inside dsafe, hard override inside dmin.
        others = [(math.dist(p, self.pos(j)), j) for j in range(len(self.drones)) if j != k]
        for d, j in others:
            if 0.0 < d < a.dsafe:
                q = self.pos(j)
                u[0] += a.krep * (a.dsafe - d) * (p[0] - q[0]) / d
                u[1] += a.krep * (a.dsafe - d) * (p[1] - q[1]) / d
        dmin, jmin = min(others)
        if dmin < a.dmin:
            q = self.pos(jmin)
            away = [p[j] - q[j] for j in range(2)] + [0.0]
            n = math.hypot(away[0], away[1]) or 1.0
            u = [a.vmax * away[0] / n, a.vmax * away[1] / n, 0.0]

        # Saturate horizontal and vertical speed.
        h = math.hypot(u[0], u[1])
        if h > a.vmax:
            u[0], u[1] = u[0] * a.vmax / h, u[1] * a.vmax / h
        u[2] = max(-a.vzmax, min(a.vzmax, u[2]))
        return target, e, u, float(self.yaw_f[k])

    def run(self):
        a = self.args
        ok = self.all_do('arm', lambda d: d.arm())
        ok = ok and self.all_do('offboard', lambda d: d.offboard())
        ok = ok and self.all_do('takeoff', lambda d: d.takeoff(height=a.height, speed=1.0))
        if not ok:
            return False

        names = self.args.drones
        f = open(a.log, 'w', newline='')
        log = csv.writer(f)
        log.writerow(['t'] + [f'{n}_{c}' for n in names for c in ('x', 'y', 'z')] +
                     [f'{n}_{c}' for n in names[1:] for c in ('tx', 'ty', 'tz', 'err')] +
                     ['min_sep'] + [f'{n}_yaw' for n in names] + [f'{n}_h' for n in names])

        dt = 1.0 / a.rate
        last_leader = self.pos(0)
        t0 = time.time()
        leader_thread = None
        stats = {'err': [[] for _ in names], 'min_sep': math.inf}
        end_time = None
        while True:
            t = time.time() - t0
            # Leader velocity by finite difference, low-pass filtered (feedforward term).
            pl = self.pos(0)
            raw = [(pl[j] - last_leader[j]) / dt for j in range(3)]
            last_leader = pl
            self.v_leader = [a.alpha * raw[j] + (1 - a.alpha) * self.v_leader[j] for j in range(3)]
            self.update_headings(dt)

            row, extra = [t] + [v for i in range(len(names)) for v in self.pos(i)], []
            for k in range(1, len(names)):
                target, e, u, yaw = self.follower_command(k, dt)
                self.speed_refs[k - 1].send_speed_command_with_yaw_angle(
                    u, twist_frame_id='earth', yaw_angle=yaw)
                err = math.sqrt(sum(v * v for v in e))
                extra += target + [err]
                if leader_thread is not None:
                    stats['err'][k].append(err)
            sep = min(math.dist(self.pos(i), self.pos(j))
                      for i in range(len(names)) for j in range(i + 1, len(names)))
            if leader_thread is not None:
                stats['min_sep'] = min(stats['min_sep'], sep)
            yaws = [self.yaw(i) for i in range(len(names))]
            log.writerow([round(v, 3) for v in row + extra + [sep] + yaws + list(self.yaw_f)])

            # Phases: settle into formation, then the leader flies, then a short tail.
            if leader_thread is None and t > a.settle:
                print('formation settled, leader starts the path', flush=True)
                leader_thread = threading.Thread(target=self.fly_leader)
                leader_thread.start()
            if self.leader_done.is_set() and end_time is None:
                end_time = t + a.tail
            if end_time is not None and t > end_time:
                break
            time.sleep(max(0.0, dt - (time.time() - t0 - t)))
        f.close()

        for k in range(1, len(names)):
            e = stats['err'][k]
            rms = math.sqrt(sum(v * v for v in e) / len(e)) if e else float('nan')
            print(f'{names[k]}: formation error RMS {rms:.2f} m, max {max(e or [0]):.2f} m', flush=True)
        print(f'min separation during the path: {stats["min_sep"]:.2f} m', flush=True)
        print(f'log: {a.log}', flush=True)

        self.all_do('land', lambda d: d.land(speed=0.5))
        return True


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--drones', nargs='+', default=['drone0', 'drone1', 'drone2'],
                    help='leader first, then followers in chain order')
    ap.add_argument('--offset', type=parse_xyz, default=[-4.0, 0.0, 0.0],
                    help='follower target in the predecessor body frame (FLU), "x,y,z"')
    ap.add_argument('--origins', nargs='+',
                    help='per-drone "x,y,z" origin in the shared frame, if each drone '
                         'reports positions from its own takeoff point (AERPAW)')
    ap.add_argument('--kp', type=float, default=0.8, help='follower P gain (1/s)')
    ap.add_argument('--ki', type=float, default=0.0, help='follower I gain')
    ap.add_argument('--imax', type=float, default=2.0, help='integral clamp (m*s)')
    ap.add_argument('--kff', type=float, default=1.0, help='leader-velocity feedforward gain')
    ap.add_argument('--alpha', type=float, default=0.3, help='leader velocity low-pass (0-1)')
    ap.add_argument('--vmax', type=float, default=3.0)
    ap.add_argument('--vzmax', type=float, default=1.0)
    ap.add_argument('--dmin', type=float, default=2.0, help='hard minimum separation (m)')
    ap.add_argument('--dsafe', type=float, default=3.0, help='soft repulsion starts here (m)')
    ap.add_argument('--krep', type=float, default=1.5, help='repulsion gain (1/s)')
    ap.add_argument('--yaw-rate', type=float, default=0.35,
                    help='max turn rate of the offset frame (rad/s); 0.35 = 90 deg in 4.5 s')
    ap.add_argument('--rate', type=float, default=10.0, help='follower control rate (Hz)')
    ap.add_argument('--height', type=float, default=3.0)
    ap.add_argument('--side', type=float, default=10.0, help='leader square side (m)')
    ap.add_argument('--leader-speed', type=float, default=1.0)
    ap.add_argument('--settle', type=float, default=8.0, help='s to form up before the leader moves')
    ap.add_argument('--tail', type=float, default=6.0, help='s to keep following after the path')
    ap.add_argument('--sim-time', action='store_true')
    ap.add_argument('--log', default='leader_follower_log.csv')
    args = ap.parse_args()

    rclpy.init()
    lf = LeaderFollower(args)
    try:
        lf.run()
    finally:
        for d in lf.drones:
            d.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
