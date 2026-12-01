# Leader-follower (chain) on Aerostack2

`leader_follower.py`: drone0 (leader) flies a square with Aerostack2's go_to (PID position control,
path-facing). Each follower tracks a point 4 m behind its predecessor in the predecessor's frame
(P control + leader-speed feedforward), sent as speed references. Details in the file's docstring.

## Run in the Aerostack2 multirotor simulator (Chameleon, container lf_sim)
1. `sim/start_sim.sh` (run on chameleon) starts drone0-2 at x = 0, -4, -8 (sim/world_lf.yaml),
   each with platform, ground-truth state estimator, PID speed controller and motion behaviors
   (sim/lf_swarm.yaml; the official project's behavior-tree mission window is left out).
2. In the container:
   `python3 leader_follower.py --side 20 --log /tmp/lf.csv`

## Results (Nov 27 - Dec 1, 2026; 3 drones, 4 m spacing, 3 m altitude, leader 1 m/s)
| Run | Change | F1 err RMS / max | F2 err RMS / max | min separation |
|-----|--------|------------------|------------------|----------------|
| 1 | first version, 10 m square | 1.42 / 5.07 m | 2.14 / 7.37 m | 0.45 m |
| 2 | rate-limited heading for the offset frame | 0.72 / 1.85 | 1.37 / 4.98 | 0.43 |
| 3 | feedforward along predecessor heading | 0.87 / 3.00 | 1.84 / 6.37 | 1.04 |
| 4 | same, 20 m square | 1.12 / 5.01 | 2.82 / 10.50 | 0.39 |
| 5 | chain heading (not followers' measured yaw), 20 m square | **0.38 / 1.15** | **0.85 / 2.67** | **3.34** |

Findings:
- At a corner the predecessor's heading turns 90 deg, so an offset in its frame jumps ~1.4 x 4 m
  sideways; the followers cut the corner. Fix: rate-limit the heading (0.35 rad/s).
- Leader-velocity feedforward pushed a follower that had not turned yet into the leader's next leg.
  Fix: leader speed along the predecessor's heading.
- In the simulator the followers did not turn to the commanded yaw (speed + yaw angle reference):
  measured yaw stayed ~0 deg while 90/180/270 deg was commanded (run 5 log). The chain heading
  is therefore passed down the chain instead of read from each follower. Open: why the yaw
  reference is not applied.

## Not yet
- AERPAW: our platform's AERPAW mode sends waypoints (DO_REPOSITION) only; the followers here need
  speed references (velocity SET_POSITION_TARGET is allowed by the filter but not enabled yet).
  Multi-drone on AERPAW also needs the drones' ROS 2 graphs (one E-VM each) to see each other.
