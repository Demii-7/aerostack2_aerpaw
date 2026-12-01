# Experiments: one template for every experiment

Every experiment is **one Python file**, made by copying `template.py` and filling in the parts
marked YOUR. The behavior is written in that file. The only other file it uses is `as2kit.py`,
the plumbing every experiment repeats (no algorithms in it).

| File | What it is |
|------|------------|
| `template.py` | Copy this to start any experiment |
| `square.py` | Each drone flies a square; only what flying it needs (no logging, no loop) |
| `leader_follower.py` | Template filled in: leader flies a square (mission), followers track it (control loop) |
| `as2kit.py` | Plumbing: connect, takeoff, checked commands, logging, land |
| `run_sim.sh`, `sim_drone.yaml` | Start/stop N simulated drones |

## The template
Five parts you fill in, then a `main()` you never change:

| Part | What you write | Leave as is to skip |
|------|----------------|---------------------|
| `NAME` | experiment name (results folder) | |
| `settings(ap)` | every number you might change, as an option with units | |
| `mission(swarm, args, n)` | waypoint steps for drone n (`swarm.go_to`); runs for every drone in parallel | `return True` |
| `setup()` + `control_step(swarm, args, state, t, dt)` | a loop called `--rate` times a second; reads the drones, sends velocity (`swarm.send_velocity`); returns values to log | `return {}` |
| `summarize(swarm, args, state)` | numbers that describe the run | `return {}` |

`main()`: start (arm, offboard, takeoff) -> mission and control loop at the
same time -> when every mission has returned and the loop has run `--duration` s, plus `--after`
s -> land -> summary. Every drone's position is logged for the whole run.

Which part to use:
- Waypoint experiments (paths, task allocation, planning output): `mission`.
- Feedback control (formation, consensus, rendezvous, coverage, avoidance): `control_step`. Sim only
  for now: our platform's AERPAW mode offers no speed control yet and refuses speed references.
- Both, like leader-follower: some drones in `mission`, the others in `control_step`.
  Never send velocity to a drone that is in a `go_to`.

## What as2kit gives you
| Call | Does |
|------|------|
| `swarm.names`, `swarm.home[n]` | drone names; where drone n was right after takeoff |
| `swarm.pos(n)`, `swarm.yaw(n)` | position [x, y, z] m (shared frame, x east, y north, z up); yaw rad |
| `swarm.go_to(n, xyz, speed)` | fly there, wait until within 1 m; False if refused or not reached |
| `swarm.send_velocity(n, v, yaw)` | speed reference [vx, vy, vz] m/s (sim only for now) |
| `swarm.min_separation()` | closest distance between any two drones now |

Every command gets the same generic checks before it is sent: altitude band (`--min-alt` 0.5 m,
`--max-alt` 120 m), within `--radius` 100 m of the drone's start, separation (push apart inside
`--dsafe` 3 m, never close in inside `--dmin` 2 m), speed limit `--vmax`.
Other options every experiment has: `--drones`, `--origins`, `--takeoff-height`, `--rate`,
`--duration`, `--after`, `--results` (`python3 <file> -h` lists them all).

**as2kit is the same in the simulator and on AERPAW: it adds no AERPAW rules or steps.** On AERPAW
the rules come from our platform's AERPAW mode (`launch_as2.bash -a`: `arm()` waits for the safety
pilot, waypoints only, 20-110 m, land within 5 m of takeoff), the filter guard and AERPAW's filter.
An experiment that has to land at its takeoff point flies back there in its own mission.

Results: `results/<NAME>_<UTC date>/` with `positions.csv` (all drones, 5 Hz, whole run),
`log.csv` (what control_step returned), `args.json` (every setting), `summary.json`.

## Run in the simulator (Chameleon)
Once: on chameleon,
```
docker run -d --name lf_sim aerostack2/humble sleep infinity
docker exec lf_sim git clone https://github.com/aerostack2/project_as2_multirotor_simulator.git /root/project_as2_multirotor_simulator
docker cp ws/experiments lf_sim:/root/experiments
```
Each run, in the container (`docker exec -it lf_sim bash`, `cd /root/experiments`):
```
./run_sim.sh start 3
python3 leader_follower.py
./run_sim.sh stop
```
Start the simulator again before each run so the drones begin at their start points.

## Run on AERPAW (not tested there yet)
Start the platform on the E-VM as in `ws/aerpaw/AERPAW_STEPS.md` (guard + `launch_as2.bash -a`), then
the same kind of command, e.g. the Nov 23 mission:
```
python3 square.py --drones drone0 --side 20 --east -1
```
and arm from the OEO console (`1 arm`).

## Start a new experiment
```
cp template.py my_experiment.py
```
Set `NAME`, fill in the YOUR parts, test with `./run_sim.sh start N` and `python3 my_experiment.py --drones ...`.
