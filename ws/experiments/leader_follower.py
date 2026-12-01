#!/usr/bin/env python3
"""LEADER-FOLLOWER (chain) on Aerostack2.

The leader flies a square of waypoints. Each follower tracks a point SPACING m behind the drone
directly ahead of it, in that drone's own frame, using a P controller plus the leader's speed as
feedforward.

Run (simulator; followers need velocity commands, which AERPAW mode does not offer yet):
    python3 leader_follower.py --drones drone0 drone1 drone2
"""

import argparse
import math
import threading

from as2kit import Swarm, every

SPACING = 4.0     # m: how far behind the drone ahead each follower's target is
KP = 0.8          # 1/s: follower P gain (1 m of error -> 0.8 m/s of correction)
YAW_RATE = 0.35   # rad/s: fastest the "forward" direction may turn (90 deg in 4.5 s)
RATE = 10.0       # Hz: how often the followers' commands are updated


# ---- Leader: fly a square of waypoints with Aerostack2's go_to (PID position control) -------
def fly_square(swarm, leader, side, speed):
    # Start from where the leader is right after takeoff; fly east, north, west, back south.
    x0, y0, z = swarm.home[leader]
    for corner in [[x0 + side, y0, z], [x0 + side, y0 + side, z], [x0, y0 + side, z], [x0, y0, z]]:
        # face_path=True: the leader turns to face where it is going. Its yaw is what the
        # followers use to know which way is "behind" it. go_to returns once it is there.
        swarm.go_to(leader, corner, speed, face_path=True)


def main():
    # ---- Settings from the command line ----------------------------------------------------
    ap = argparse.ArgumentParser()
    ap.add_argument('--drones', nargs='+', default=['drone0', 'drone1', 'drone2'])
    ap.add_argument('--side', type=float, default=20.0, help='square side (m)')
    ap.add_argument('--speed', type=float, default=1.0, help='leader speed (m/s)')
    args = ap.parse_args()

    # ---- Connect: first name = leader; each other drone follows the one listed before it
    # (drone1 follows drone0, drone2 follows drone1, ...).
    swarm = Swarm(args.drones)
    names = swarm.names
    try:
        # ---- Start: all drones arm, switch to offboard and take off together ---------------
        if not swarm.start():
            return

        # ---- The leader flies its square in the background, so the followers' loop below
        # can run at the same time.
        leader = threading.Thread(target=fly_square, args=(swarm, names[0], args.side, args.speed))
        leader.start()

        # h[i] = the "forward" direction of drone i as seen by its follower.
        # All start at the leader's current yaw.
        h = [swarm.yaw(names[0])] * len(names)
        last = swarm.pos(names[0])     # leader position one loop ago (to get its speed)

        # ---- Followers: this runs RATE times a second until the leader is done ------------
        def step(t, dt):
            nonlocal last

            # Leader speed = distance it moved since the last loop / loop time. Followers add
            # this speed so they keep up before any error builds up.
            p0 = swarm.pos(names[0])
            speed = math.hypot(p0[0] - last[0], p0[1] - last[1]) / dt
            last = p0

            # Turn each "forward" direction: h[0] toward the leader's yaw, h[i] toward the
            # direction of the drone ahead, h[i-1], at most YAW_RATE. At a corner the turn
            # passes down the chain gradually instead of making the targets jump sideways.
            for i in range(len(names)):
                goal = swarm.yaw(names[0]) if i == 0 else h[i - 1]
                d = math.atan2(math.sin(goal - h[i]), math.cos(goal - h[i]))   # shortest turn
                h[i] += max(-YAW_RATE * dt, min(YAW_RATE * dt, d))           # rate-limited

            for k in range(1, len(names)):
                # Follower k looks at the drone directly ahead of it, k-1.
                ahead, me = swarm.pos(names[k - 1]), swarm.pos(names[k])
                c, s = math.cos(h[k - 1]), math.sin(h[k - 1])     # that drone's "forward"

                # Target: SPACING m behind that drone, along its "forward", at its height.
                target = [ahead[0] - SPACING * c, ahead[1] - SPACING * s, ahead[2]]

                # Command: leader speed along "forward" + KP x (target - my position).
                v = [speed * c + KP * (target[0] - me[0]),
                     speed * s + KP * (target[1] - me[1]),
                     KP * (target[2] - me[2])]
                swarm.send_velocity(names[k], v)

            # Keep looping while the leader is still flying its square.
            return leader.is_alive()

        every(RATE, step)
    finally:
        # ---- End: all drones land (also after an error or Ctrl-C) ---------------------------
        swarm.land()
        swarm.close()


if __name__ == '__main__':
    main()
