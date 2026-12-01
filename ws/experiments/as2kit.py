"""as2kit: the plumbing every experiment script repeats. No algorithm code lives here.

    swarm = Swarm(args)          connect to the drones in args.drones
    swarm.start()                arm (sim) or wait for the safety pilot (aerpaw), offboard, takeoff
    swarm.pos(n), swarm.yaw(n)   position [x, y, z] (m, shared frame) and yaw (rad) of drone n
    swarm.go_to(n, xyz, speed)   fly drone n to a point and wait until it is there (checked)
    swarm.send_velocity(n, v, yaw)   speed reference [vx, vy, vz] (m/s, shared frame) (checked)
    swarm.land()                 land all (aerpaw: each over its own takeoff point first)
    rec = Recorder(args, name)   results/<name>_<date>/: log.csv, positions.csv, summary.json
    rec.track(swarm)             log every drone's position (5 Hz) for the whole run
    every(rate, step)            call step(t, dt) at a fixed rate until it returns False

"checked" = the safety rules in check_point / check_velocity run before anything is sent:
altitude band, distance from the start, minimum separation between drones.
Targets: --target sim (Aerostack2 multirotor simulator) or --target aerpaw (real AERPAW, our
MAVLink platform in AERPAW mode: the pilot arms, waypoints only, altitude 20-120 m).
"""

import argparse
import csv
import json
import math
import os
import threading
import time

import rclpy
from as2_python_api.drone_interface import DroneInterface

LIMITS = {  # per target: altitude band (m), max distance from own start (m), takeoff height (m)
    'sim': {'alt': (0.5, 50.0), 'radius': 100.0, 'takeoff': 3.0},
    'aerpaw': {'alt': (20.0, 120.0), 'radius': 60.0, 'takeoff': 25.0},
}


def common_args(description):
    """Arguments every experiment has. Add your own, then call .parse_args()."""
    ap = argparse.ArgumentParser(description=description)
    ap.add_argument('--target', choices=['sim', 'aerpaw'], default='sim')
    ap.add_argument('--drones', nargs='+', default=['drone0'], help='ROS namespaces')
    ap.add_argument('--origins', nargs='+', metavar='X,Y,Z',
                    help='start point of each drone in the shared frame, if each drone reports '
                         'positions from its own takeoff point (AERPAW); sim needs none')
    ap.add_argument('--dmin', type=float, default=2.0, help='hard minimum separation (m)')
    ap.add_argument('--dsafe', type=float, default=3.0, help='soft push-apart starts (m)')
    ap.add_argument('--vmax', type=float, default=3.0, help='max horizontal speed (m/s)')
    ap.add_argument('--results', default='results', help='folder for run logs')
    return ap


class Swarm:

    def __init__(self, args):
        self.args = args
        self.limits = LIMITS[args.target]
        self.names = list(args.drones)
        rclpy.init()
        self.drones = {n: DroneInterface(drone_id=n, use_sim_time=False, verbose=False)
                       for n in self.names}
        self._speed = {}
        self.origin = {n: [0.0, 0.0, 0.0] for n in self.names}
        if args.origins:
            for n, o in zip(self.names, args.origins):
                self.origin[n] = [float(v) for v in o.split(',')]
        self.home = {}

    # ---- state (shared frame) -----------------------------------------------------------
    def pos(self, n):
        p, o = self.drones[n].position, self.origin[n]
        return [p[0] + o[0], p[1] + o[1], p[2] + o[2]]

    def yaw(self, n):
        return self.drones[n].orientation[2]

    def positions(self):
        """{'drone0_x': .., 'drone0_y': .., 'drone0_z': .., ...} for logging."""
        return {f'{n}_{c}': v for n in self.names for c, v in zip('xyz', self.pos(n))}

    def separation(self, n):
        """(distance, name) of the closest other drone."""
        return min(((math.dist(self.pos(n), self.pos(m)), m) for m in self.names if m != n),
                   default=(math.inf, None))

    def min_separation(self):
        return min((self.separation(n)[0] for n in self.names), default=math.inf)

    # ---- phases -------------------------------------------------------------------------
    def all_do(self, label, fn):
        """Run fn(name) for every drone in parallel; print and return True if all succeeded."""
        ok = {}
        threads = [threading.Thread(target=lambda n=n: ok.__setitem__(n, bool(fn(n))))
                   for n in self.names]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        print(f'{label}: {ok}', flush=True)
        return all(ok.values())

    def start(self):
        if self.args.target == 'aerpaw':
            # The safety pilot arms (OEO console "1 arm" in Development). With the AS2 1.1.3
            # binary arm() returns False if already armed, so check first.
            print('waiting for the safety pilot to arm...', flush=True)
            ok = self.all_do('armed by pilot', lambda n: self.drones[n].info['armed']
                             or self.drones[n].arm())
        else:
            ok = self.all_do('arm', lambda n: self.drones[n].arm())
        ok = ok and self.all_do('offboard', lambda n: self.drones[n].offboard())
        h = self.limits['takeoff']
        ok = ok and self.all_do(f'takeoff to {h} m',
                                lambda n: self.drones[n].takeoff(height=h, speed=1.0))
        self.home = {n: self.pos(n) for n in self.names}
        return ok

    def land(self):
        if self.args.target == 'aerpaw':   # the filter only allows LAND within 5 m of takeoff
            self.all_do('back over takeoff point', lambda n: self.go_to(
                n, [self.home[n][0], self.home[n][1], self.limits['alt'][0]], 2.0))
        for n in self.names:
            self._speed.pop(n, None)
        return self.all_do('land', lambda n: self.drones[n].land(speed=0.5))

    def close(self):
        for d in self.drones.values():
            d.shutdown()
        rclpy.shutdown()

    # ---- commands (checked) -------------------------------------------------------------
    def check_point(self, n, xyz):
        lo, hi = self.limits['alt']
        if not lo <= xyz[2] <= hi:
            return f'altitude {xyz[2]:.1f} m outside {lo}-{hi} m'
        h = self.home.get(n, self.pos(n))
        if math.dist(xyz[:2], h[:2]) > self.limits['radius']:
            return f'more than {self.limits["radius"]} m from the start'
        return None

    def go_to(self, n, xyz, speed, tol=1.0, timeout=120.0, face_path=False):
        """Fly drone n to xyz (shared frame) and wait until it is within tol. True on arrival."""
        problem = self.check_point(n, xyz)
        if problem:
            print(f'{n} go_to {xyz} REFUSED: {problem}', flush=True)
            return False
        self._speed.pop(n, None)
        o = self.origin[n]
        local = [xyz[0] - o[0], xyz[1] - o[1], xyz[2] - o[2]]
        g = self.drones[n].go_to
        sent = (g.go_to_point_path_facing(local, speed=speed) if face_path
                else g.go_to_point(local, speed=speed))
        # go_to can report success early (emulator, Nov 2026), so also wait on the position.
        t0 = time.time()
        while math.dist(self.pos(n), xyz) > tol and time.time() - t0 < timeout:
            time.sleep(0.2)
        return bool(sent) and math.dist(self.pos(n), xyz) <= tol

    def check_velocity(self, n, v):
        """Clip to vmax/1 m/s vertical, push apart inside dsafe, never close in inside dmin."""
        a, p = self.args, self.pos(n)
        v = list(v)
        for m in self.names:
            if m == n:
                continue
            q = self.pos(m)
            d = math.hypot(p[0] - q[0], p[1] - q[1])
            if d <= 0.0 or d >= a.dsafe:
                continue
            ux, uy = (p[0] - q[0]) / d, (p[1] - q[1]) / d       # unit vector away from m
            v[0] += 1.5 * (a.dsafe - d) * ux
            v[1] += 1.5 * (a.dsafe - d) * uy
            closing = v[0] * ux + v[1] * uy
            if d < a.dmin and closing < 0:                    # remove the closing component
                v[0] -= closing * ux
                v[1] -= closing * uy
        h = math.hypot(v[0], v[1])
        if h > a.vmax:
            v[0], v[1] = v[0] * a.vmax / h, v[1] * a.vmax / h
        v[2] = max(-1.0, min(1.0, v[2]))
        lo, hi = self.limits['alt']                              # do not leave the altitude band
        if (p[2] <= lo and v[2] < 0) or (p[2] >= hi and v[2] > 0):
            v[2] = 0.0
        return v

    def send_velocity(self, n, v, yaw=None):
        """Speed reference [vx, vy, vz] in the shared frame; yaw in rad (None = keep current)."""
        if self.args.target == 'aerpaw':
            raise NotImplementedError(
                'velocity commands are not enabled in our AERPAW mode yet (waypoints only); '
                'use go_to, or run with --target sim')
        if n not in self._speed:
            from as2_motion_reference_handlers.speed_motion import SpeedMotion
            self._speed[n] = SpeedMotion(self.drones[n])
        v = self.check_velocity(n, v)
        yaw = float(self.yaw(n) if yaw is None else yaw)
        return self._speed[n].send_speed_command_with_yaw_angle(
            v, twist_frame_id='earth', yaw_angle=yaw)


class Recorder:
    """results/<name>_<UTC date-time>/: log.csv (one row per record()), positions.csv (every
    drone, 5 Hz, whole run, once track() is called), args.json, summary.json."""

    def __init__(self, args, name):
        stamp = time.strftime('%Y%m%d_%H%M%S', time.gmtime())
        self.folder = os.path.join(args.results, f'{name}_{stamp}')
        os.makedirs(self.folder, exist_ok=True)
        self._file = open(os.path.join(self.folder, 'log.csv'), 'w', newline='')
        self._csv = None
        self._tracking = False
        self._min_sep = math.inf
        with open(os.path.join(self.folder, 'args.json'), 'w') as f:
            json.dump(vars(args), f, indent=1, default=str)

    def track(self, swarm, hz=5.0):
        """Log every drone's position and the min separation to positions.csv until summary()."""
        self._tracking = True

        def run():
            with open(os.path.join(self.folder, 'positions.csv'), 'w', newline='') as f:
                w = None
                t0 = time.time()
                while self._tracking:
                    sep = swarm.min_separation()
                    self._min_sep = min(self._min_sep, sep)
                    row = {'t': round(time.time() - t0, 2), **{
                        k: round(v, 3) for k, v in swarm.positions().items()},
                        'min_sep': round(sep, 3)}
                    if w is None:
                        w = csv.DictWriter(f, fieldnames=list(row))
                        w.writeheader()
                    w.writerow(row)
                    time.sleep(1.0 / hz)
        self._thread = threading.Thread(target=run, daemon=True)
        self._thread.start()

    def record(self, **values):
        if self._csv is None:
            self._csv = csv.DictWriter(self._file, fieldnames=list(values))
            self._csv.writeheader()
        self._csv.writerow({k: round(v, 3) if isinstance(v, float) else v
                            for k, v in values.items()})

    def min_sep(self):
        """Smallest distance between any two drones seen by track() (None with one drone)."""
        return None if math.isinf(self._min_sep) else round(self._min_sep, 2)

    def summary(self, **values):
        if self._tracking:
            self._tracking = False
            self._thread.join(timeout=2.0)
        self._file.close()
        with open(os.path.join(self.folder, 'summary.json'), 'w') as f:
            json.dump(values, f, indent=1)
        for k, v in values.items():
            print(f'  {k}: {v}', flush=True)
        print(f'results: {self.folder}', flush=True)


def every(rate, step):
    """Call step(t, dt) every 1/rate s (t = seconds since start) until it returns False."""
    dt = 1.0 / rate
    t0 = time.time()
    k = 0
    while step(time.time() - t0, dt) is not False:
        k += 1
        time.sleep(max(0.0, t0 + k * dt - time.time()))
