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

SPACING = 4.0     # m: how far each follower stays behind the drone ahead of it
KP = 0.8          # 1/s: follower P gain (1 m of error -> 0.8 m/s of correction)
YAW_RATE = 0.35   # rad/s: fastest the chain heading may turn (90 deg takes 4.5 s)
RATE = 10.0       # Hz: how often the followers' commands are updated


# ---- LEADER: flies a square with Aerostack2's go_to (its own PID position controller) -----
def fly_square(swarm, leader, side, speed):
    # Start from where the leader is right after takeoff; fly east, north, west, back south.
    x0, y0, z = swarm.home[leader]
    for corner in [[x0 + side, y0, z], [x0 + side, y0 + side, z], [x0, y0 + side, z], [x0, y0, z]]:
        # face_path=True: the leader turns to face where it is going. Its yaw is what the
        # followers use to know which way is "behind" it. go_to returns once it is there.
        swarm.go_to(leader, corner, speed, face_path=True)


def main():
    # ---- SETTINGS from the command line ------------------------------------------------------
    ap = argparse.ArgumentParser()
    ap.add_argument('--drones', nargs='+', default=['drone0', 'drone1', 'drone2'])
    ap.add_argument('--side', type=float, default=20.0, help='square side (m)')
    ap.add_argument('--speed', type=float, default=1.0, help='leader speed (m/s)')
    args = ap.parse_args()

    # ---- CONNECT: first name = leader, the rest = followers in chain order ------------------
    # drone1 follows drone0, drone2 follows drone1, and so on.
    swarm = Swarm(args.drones)
    names = swarm.names
    try:
        # ---- START: all drones arm, switch to offboard and take off together ----------------
        if not swarm.start():
            return

        # ---- LEADER STARTS: its square runs in the background (a separate thread) -----------
        # so that the follower loop below can run at the same time.
        leader = threading.Thread(target=fly_square, args=(swarm, names[0], args.side, args.speed))
        leader.start()

        # h[i] = "chain heading" of drone i: the direction drone i's follower treats as
        # forward. All start at the leader's current yaw.
        h = [swarm.yaw(names[0])] * len(names)
        last = swarm.pos(names[0])     # leader position one step ago (to get its speed)

        # ---- FOLLOWER LOOP: called RATE times a second until the leader has finished --------
        def step(t, dt):
            nonlocal last

            # 1. Leader speed (feedforward): distance it moved since the last step / step time.
            #    Followers move at this speed even before an error appears, so they do not lag.
            p0 = swarm.pos(names[0])
            speed = math.hypot(p0[0] - last[0], p0[1] - last[1]) / dt
            last = p0

            # 2. Chain headings: h[0] turns toward the leader's real yaw, each h[i] turns toward
            #    the heading of the drone ahead, h[i-1]. Each turns at most YAW_RATE, so at a
            #    corner the turn travels down the chain gradually instead of all at once.
            for i in range(len(names)):
                goal = swarm.yaw(names[0]) if i == 0 else h[i - 1]
                d = math.atan2(math.sin(goal - h[i]), math.cos(goal - h[i]))   # shortest turn
                h[i] += max(-YAW_RATE * dt, min(YAW_RATE * dt, d))           # rate-limited

            # 3. Each follower k tracks a point SPACING m behind drone k-1 along h[k-1].
            for k in range(1, len(names)):
                ahead, me = swarm.pos(names[k - 1]), swarm.pos(names[k])
                c, s = math.cos(h[k - 1]), math.sin(h[k - 1])     # unit vector "forward"
                target = [ahead[0] - SPACING * c, ahead[1] - SPACING * s, ahead[2]]

                # 4. Velocity = feedforward (leader speed, pointing forward)
                #             + P correction (KP x distance to the target), same height as ahead.
                v = [speed * c + KP * (target[0] - me[0]),
                     speed * s + KP * (target[1] - me[1]),
                     KP * (target[2] - me[2])]
                swarm.send_velocity(names[k], v)

            # 5. Keep looping while the leader is still flying its square.
            return leader.is_alive()

        every(RATE, step)
    finally:
        # ---- END: all drones land (also after an error or Ctrl-C) -----------------------------
        swarm.land()
        swarm.close()


if __name__ == '__main__':
    main()
