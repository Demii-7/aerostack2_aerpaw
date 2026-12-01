#!/usr/bin/env python3
"""LEADER-FOLLOWER (chain) on Aerostack2. The comments mark where each algorithm step happens:

  STEP 1  The leader tracks a path of waypoints with a standard controller (PID).
  STEP 2  Each follower's target is a point given as an offset in the LOCAL frame of the robot
          ahead of it (its predecessor), not a fixed global offset.
  STEP 3  Each follower tracks that moving target with its own P controller (gain KP).
  STEP 4  Chain: follower k tracks robot k-1 (drone1 -> drone0, drone2 -> drone1, ...).
  STEP 5  The main leader's velocity is added as a feedforward term, so followers do not lag and
          small speed ripples do not grow down the chain.

    v_k = |v_leader| * forward(h_(k-1))  +  KP * (target_k - p_k)          (STEP 5 + STEP 3)
          target_k = p_(k-1) - SPACING * forward(h_(k-1))                  (STEP 2 + STEP 4)

Implementation detail of STEP 2: the predecessor's "local frame" uses a chain heading h that turns
at most YAW_RATE (h_0 follows the leader's yaw, h_k follows h_(k-1)). Using the raw yaw made the
target jump sideways at each 90 deg corner and the followers cut across (0.45 m separation in a
test); the rate limit makes it swing round instead.

Run (simulator; followers need velocity commands, which AERPAW mode does not offer yet):
    python3 leader_follower.py --drones drone0 drone1 drone2
"""

import argparse
import math
import threading

from as2kit import Swarm, every

SPACING = 4.0     # m: STEP 2 offset, how far behind the robot ahead the target is
KP = 0.8          # 1/s: STEP 3 P gain K (1 m of error -> 0.8 m/s of correction)
YAW_RATE = 0.35   # rad/s: STEP 2 detail, fastest the local frame may turn (90 deg in 4.5 s)
RATE = 10.0       # Hz: how often the followers' commands are updated


# ---- STEP 1: the leader tracks a path of waypoints with a standard controller (PID) -------
# Aerostack2's go_to sends each corner to its PID position controller.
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

    # ---- STEP 4 (chain order): first name = leader, then each follower follows the one
    # before it: drone1 follows drone0, drone2 follows drone1, and so on.
    swarm = Swarm(args.drones)
    names = swarm.names
    try:
        # ---- START: all drones arm, switch to offboard and take off together ----------------
        if not swarm.start():
            return

        # ---- STEP 1 runs in the background (a separate thread), so the followers' loop
        # (STEPS 2-5) can run at the same time.
        leader = threading.Thread(target=fly_square, args=(swarm, names[0], args.side, args.speed))
        leader.start()

        # h[i] = heading of drone i's local frame (STEP 2): the direction its follower treats
        # as "forward". All start at the leader's current yaw.
        h = [swarm.yaw(names[0])] * len(names)
        last = swarm.pos(names[0])     # leader position one step ago (to get its speed)

        # ---- FOLLOWERS (STEPS 2-5): called RATE times a second until the leader is done -----
        def step(t, dt):
            nonlocal last

            # STEP 5 (part 1): the main leader's speed = distance moved since the last step / dt.
            # It is the feedforward: followers move at this speed before any error builds up.
            p0 = swarm.pos(names[0])
            speed = math.hypot(p0[0] - last[0], p0[1] - last[1]) / dt
            last = p0

            # STEP 2 detail: update each local frame's heading. h[0] turns toward the leader's
            # yaw, h[i] toward the heading of the robot ahead, h[i-1] (STEP 4), at most YAW_RATE,
            # so at a corner the turn travels down the chain instead of jumping.
            for i in range(len(names)):
                goal = swarm.yaw(names[0]) if i == 0 else h[i - 1]
                d = math.atan2(math.sin(goal - h[i]), math.cos(goal - h[i]))   # shortest turn
                h[i] += max(-YAW_RATE * dt, min(YAW_RATE * dt, d))           # rate-limited

            # STEP 4: each follower k looks at the robot directly ahead of it, k-1.
            for k in range(1, len(names)):
                ahead, me = swarm.pos(names[k - 1]), swarm.pos(names[k])
                c, s = math.cos(h[k - 1]), math.sin(h[k - 1])     # robot ahead's "forward"
                # STEP 2: target = SPACING m behind the robot ahead, in ITS local frame
                # (rotates with it), at its height.
                target = [ahead[0] - SPACING * c, ahead[1] - SPACING * s, ahead[2]]

                # STEP 5 (part 2) + STEP 3: velocity = leader speed along "forward" (feedforward)
                #                          + KP x (target - my position)      (P controller)
                v = [speed * c + KP * (target[0] - me[0]),
                     speed * s + KP * (target[1] - me[1]),
                     KP * (target[2] - me[2])]
                swarm.send_velocity(names[k], v)

            # Keep looping while the leader is still flying its path (STEP 1).
            return leader.is_alive()

        every(RATE, step)
    finally:
        # ---- END: all drones land (also after an error or Ctrl-C) -----------------------------
        swarm.land()
        swarm.close()


if __name__ == '__main__':
    main()
