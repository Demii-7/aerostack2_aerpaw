#!/usr/bin/env python3
"""LEADER-FOLLOWER: a chain of drones follows a leader flying a square.

The leader (first drone) flies a square with go_to, facing along the path. Each follower k
tracks a point SPACING m behind the drone ahead of it, in that drone's frame:

    target_k = p_(k-1) - SPACING * [cos h_(k-1), sin h_(k-1)]
    v_k      = |v_leader| * [cos h_(k-1), sin h_(k-1)] + KP * (target_k - p_k)

h is the chain heading: h_0 follows the leader's yaw, h_k follows h_(k-1), each turning at most
YAW_RATE, so at a corner the target swings round instead of jumping sideways. The feedforward
is the leader's speed along the heading of the drone ahead.

Run (simulator; followers need velocity commands, which AERPAW mode does not offer yet):
    python3 leader_follower.py --drones drone0 drone1 drone2
"""

import argparse
import math
import threading

from as2kit import Swarm, every

SPACING = 4.0     # m behind the drone ahead
KP = 0.8          # 1/s
YAW_RATE = 0.35   # rad/s, chain heading turn rate
RATE = 10.0       # Hz, follower loop


def fly_square(swarm, leader, side, speed):
    x0, y0, z = swarm.home[leader]
    for corner in [[x0 + side, y0, z], [x0 + side, y0 + side, z], [x0, y0 + side, z], [x0, y0, z]]:
        swarm.go_to(leader, corner, speed, face_path=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--drones', nargs='+', default=['drone0', 'drone1', 'drone2'])
    ap.add_argument('--side', type=float, default=20.0, help='square side (m)')
    ap.add_argument('--speed', type=float, default=1.0, help='leader speed (m/s)')
    args = ap.parse_args()

    swarm = Swarm(args.drones)
    names = swarm.names
    try:
        if not swarm.start():
            return
        leader = threading.Thread(target=fly_square, args=(swarm, names[0], args.side, args.speed))
        leader.start()
        h = [swarm.yaw(names[0])] * len(names)
        last = swarm.pos(names[0])

        def step(t, dt):
            nonlocal last
            p0 = swarm.pos(names[0])
            speed = math.hypot(p0[0] - last[0], p0[1] - last[1]) / dt
            last = p0
            for i in range(len(names)):
                goal = swarm.yaw(names[0]) if i == 0 else h[i - 1]
                d = math.atan2(math.sin(goal - h[i]), math.cos(goal - h[i]))
                h[i] += max(-YAW_RATE * dt, min(YAW_RATE * dt, d))
            for k in range(1, len(names)):
                ahead, me = swarm.pos(names[k - 1]), swarm.pos(names[k])
                c, s = math.cos(h[k - 1]), math.sin(h[k - 1])
                target = [ahead[0] - SPACING * c, ahead[1] - SPACING * s, ahead[2]]
                v = [speed * c + KP * (target[0] - me[0]),
                     speed * s + KP * (target[1] - me[1]),
                     KP * (target[2] - me[2])]
                swarm.send_velocity(names[k], v)
            return leader.is_alive()

        every(RATE, step)
    finally:
        swarm.land()
        swarm.close()


if __name__ == '__main__':
    main()
