"""as2kit: start, command and land several Aerostack2 drones from one script.

    swarm = Swarm(['drone0', 'drone1'])
    swarm.start()                     arm, offboard, takeoff (all drones at once)
    swarm.pos(n), swarm.yaw(n)        position [x, y, z] (m, x east, y north) and yaw (rad)
    swarm.home[n]                     position right after takeoff
    swarm.go_to(n, xyz, speed)        fly there and wait until within 1 m
    swarm.send_velocity(n, v, yaw)    speed reference [vx, vy, vz] (m/s)
    swarm.all_do(label, fn)           fn(n) for every drone in parallel
    swarm.land(); swarm.close()
    every(rate, step)                 step(t, dt) at a fixed rate until it returns False

The same in the simulator and on AERPAW; on AERPAW the platform's AERPAW mode applies the rules.
"""

import math
import threading
import time

import rclpy
from as2_motion_reference_handlers.speed_motion import SpeedMotion
from as2_python_api.drone_interface import DroneInterface


class Swarm:

    def __init__(self, names, takeoff_height=3.0):
        rclpy.init()
        self.names = list(names)
        self.drones = {n: DroneInterface(drone_id=n, use_sim_time=False) for n in self.names}
        self.speed = {n: SpeedMotion(self.drones[n]) for n in self.names}
        self.takeoff_height = takeoff_height
        self.home = {}

    def pos(self, n):
        return self.drones[n].position

    def yaw(self, n):
        return self.drones[n].orientation[2]

    def all_do(self, label, fn):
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
        # In AERPAW mode arm() waits for the safety pilot. The AS2 1.1.3 binary's arm() returns
        # False if the drone is already armed, so check that first.
        ok = self.all_do('arm', lambda n: self.drones[n].info['armed'] or self.drones[n].arm())
        ok = ok and self.all_do('offboard', lambda n: self.drones[n].offboard())
        ok = ok and self.all_do('takeoff', lambda n: self.drones[n].takeoff(
            height=self.takeoff_height, speed=1.0))
        self.home = {n: self.pos(n) for n in self.names}
        return ok

    def go_to(self, n, xyz, speed, face_path=False):
        g = self.drones[n].go_to
        sent = (g.go_to_point_path_facing(xyz, speed=speed) if face_path
                else g.go_to_point(xyz, speed=speed))
        # go_to can report success before the drone is there (emulator, Nov 2026): wait for it.
        t0 = time.time()
        while math.dist(self.pos(n), xyz) > 1.0 and time.time() - t0 < 120.0:
            time.sleep(0.2)
        return sent and math.dist(self.pos(n), xyz) <= 1.0

    def send_velocity(self, n, v, yaw=None):
        yaw = float(self.yaw(n) if yaw is None else yaw)
        return self.speed[n].send_speed_command_with_yaw_angle(
            list(v), twist_frame_id='earth', yaw_angle=yaw)

    def land(self):
        return self.all_do('land', lambda n: self.drones[n].land(speed=0.5))

    def close(self):
        for d in self.drones.values():
            d.shutdown()
        rclpy.shutdown()


def every(rate, step):
    dt, t0, k = 1.0 / rate, time.time(), 0
    while step(time.time() - t0, dt) is not False:
        k += 1
        time.sleep(max(0.0, t0 + k * dt - time.time()))
