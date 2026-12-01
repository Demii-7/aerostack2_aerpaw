# Experiments

Each experiment is one Python file. `as2kit.py` (about 90 lines) starts, commands and lands the
drones; everything the drones do is written in the experiment file.

| File | What it is |
|------|------------|
| `template.py` | Copy to start an experiment: write `mission()` for each drone |
| `square.py` | Each drone flies a square |
| `leader_follower.py` | Followers track the drone ahead while the leader flies a square (velocity loop) |
| `as2kit.py` | `Swarm`: start, `pos`/`yaw`/`home`, `go_to`, `send_velocity`, `all_do`, land; `every()` loop |
| `run_sim.sh`, `sim_drone.yaml` | Start/stop N simulated drones |
| `qgc_view.py` | Show the simulated drones in QGroundControl (TCP 5760, view only) |
| `LIVE_DEMO.md` | Step by step: leader-follower in the simulator, square on real AERPAW |

as2kit adds no rules: in the simulator commands go straight to Aerostack2; on AERPAW our
platform's AERPAW mode (`launch_as2.bash -a`) applies AERPAW's rules (pilot arms, waypoints only,
20-110 m, land within 5 m of takeoff). Velocity experiments (leader_follower) run in the simulator
only until AERPAW mode supports speed control.
