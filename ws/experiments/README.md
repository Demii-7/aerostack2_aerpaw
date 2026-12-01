# Experiments: one template for every experiment

Every experiment is **one Python file**, made by copying `template.py` and filling in the parts
marked YOUR. The behavior is written in that file. The only other file it uses is `as2kit.py`,
the plumbing every experiment repeats (no algorithms in it).

| File | What it is |
|------|------------|
| `template.py` | Copy this to start any experiment |
| `square.py` | Template filled in: each drone flies a square (mission only; runs on AERPAW too) |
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

`main()`: start (arm or wait for the pilot, offboard, takeoff) -> mission and control loop at the
same time -> when every mission has returned and the loop has run `--duration` s, plus `--after`
s -> land -> summary. Every drone's position is logged for the whole run.

Which part to use:
- Waypoint experiments (paths, task allocation, planning output): `mission`. Runs in sim and on AERPAW.
- Feedback control (formation, consensus, rendezvous, coverage, avoidance): `control_step`. Sim only
  until velocity commands are enabled in our AERPAW mode.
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

Every command is checked before it is sent: altitude band (sim 0.5-50 m, AERPAW 20-120 m),
within 100 m (sim) / 60 m (AERPAW) of the start, separation (push apart inside `--dsafe` 3 m,
never close in inside `--dmin` 2 m), speed limit `--vmax`.
Options every experiment has: `--target sim|aerpaw`, `--drones`, `--origins`, `--dmin`, `--dsafe`,
`--vmax`, `--rate`, `--duration`, `--after`, `--results` (`python3 <file> -h` lists them all).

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

## Run on AERPAW
Start the platform on the E-VM as in `ws/aerpaw/AERPAW_STEPS.md` (guard + `launch_as2.bash -a`), then
```
python3 square.py --target aerpaw --drones drone0
```
and arm from the OEO console (`1 arm`). `send_velocity` refuses on AERPAW with a clear message
until velocity commands are enabled in AERPAW mode.

## Start a new experiment
```
cp template.py my_experiment.py
```
Set `NAME`, fill in the YOUR parts, test with `./run_sim.sh start N` and `python3 my_experiment.py --drones ...`.
