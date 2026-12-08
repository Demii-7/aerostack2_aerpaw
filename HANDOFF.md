# Handoff: Aerostack2 on AERPAW (independent study)

Written Dec 8, 2026 for the agent taking over. Facts below were last checked on the date shown;
re-check anything about a live system (AERPAW session, containers) before relying on it.

## 1. The project in one paragraph
Demarce Williams (NYU Abu Dhabi, based in Dubai, UTC+4) is doing an independent study with
supervisor **Fraida Fund** (NYU, New York time): prototype multi-UAV coordination, control and
planning algorithms with **Aerostack2 (AS2)** and run them on **AERPAW** (NSF drone testbed). Path
so far: AS2 platform for ArduPilot via MAVROS -> AERPAW "AERPAW mode" that obeys AERPAW's MAVLink
filter -> first AS2 flight on real AERPAW Development (Nov 23) -> experiment-script structure and a
leader-follower algorithm in the AS2 simulator (Dec 1). Next big step: leader-follower (and other
coordination algorithms) on AERPAW, which needs velocity commands in AERPAW mode and a multi-drone
experiment.

## 2. Where everything is
| What | Where |
|---|---|
| Main repo | `github.com/Demii-7/aerostack2_aerpaw`, branch **`stage5-pivot-mavlink-platform`** (latest b362ae9, Dec 1) |
| Platform (submodule) | `ws/src/as2_platform_mavlink` -> `github.com/Demii-7/as2_platform_mavlink`, branch **`aerpaw`**, commit **a89d610** |
| Old platform (obsolete) | `ws/src/as2_platform_aerpaw`: aerpawlib-based skeleton, replaced by the MAVLink platform (see `ws/notes/platform_comparison.md`) |
| Experiments (current way to write/run things) | `ws/experiments/` (README.md, LIVE_DEMO.md) |
| AERPAW launch + safety | `ws/project_emulator/launch_as2.bash`, `aerpaw_filter_guard.py`, `config/config_aerpaw.yaml`, `config/control_modes_aerpaw.yaml`, `mission_aerpaw.py` (the mission that flew Nov 23) |
| AERPAW how-to | `ws/aerpaw/AERPAW_STEPS.md` (plain steps), `ws/experiments/LIVE_DEMO.md` section B |
| Older AERPAW workaround tools | `ws/aerpaw/dev_tools/` (`rrun.sh`, `oeo.sh`, ... made for the VPN packet-size problem; mostly superseded by the MTU fix) |
| Notes and evidence | `ws/notes/` (first flight Nov 23 + logs in `runs_2026-11-23/`, filter findings Nov 10, testbed plan, pseudocode for 9 coordination algorithms), `ws/coordination/leader_follower/` (dev runs + CSV logs) |
| Project Google Doc | Doc ID `12VHLb_lbRbVUKqV1ke3toC--fF2tz-37KXi-7s8TckI`; tab "Documentation" = `t.pgzhvhii1tsd`. Also syllabus, meeting notes, "Deliverable 2" algorithm list |

Clone with submodules:
```
git clone -b stage5-pivot-mavlink-platform --recurse-submodules https://github.com/Demii-7/aerostack2_aerpaw.git
```
Keep the clone somewhere durable: a copy kept in `/tmp` was wiped by system cleanup once.

## 3. Architecture and routing
On real AERPAW (one drone, everything on the E-VM):
```
experiment script (ws/experiments/*.py or mission_aerpaw.py)
 -> AS2 Python API (DroneInterface) -> AS2 behaviors (takeoff / go_to / land)
 -> as2_platform_mavlink in AERPAW mode (launch_as2.bash -a)
 -> MAVROS (UDP :14570) -> filter guard on the E-VM (:14550)
 -> AERPAW MAVLink filter on the C-VM (192.168.32.25:14651) -> ArduPilot (SITL in Development)
telemetry back the same way; state estimator = raw_odometry (MAVROS local odom)
arming: OEO console "1 arm" -> MQTT 192.168.32.30 -> C-VM agent -> dronekit (bypasses the filter)
QGC: OEO VM mavlink-router TCP 5760 -> ssh -L 5760 tunnel -> QGC localhost:5760
```
AERPAW mode (`src/aerpaw_mode.cpp` in the platform): arm = wait for pilot; offboard = DO_SET_MODE
GUIDED (176, mode 4); takeoff = NAV_TAKEOFF (22, height from config, 25 m); position = COMMAND_INT
DO_REPOSITION (192) GPS waypoint, resent every 2 s, refused outside 20-110 m; land = DO_SET_MODE
LAND (9) only within 5 m of takeoff; only HOVER and POSITION control modes (no speed/trajectory).
MAVROS loads only sys_status, command, global_position, local_position, imu; telemetry requested
once with REQUEST_DATA_STREAM.

In the AS2 simulator (Chameleon, container `lf_sim`):
```
experiment -> as2kit -> DroneInterface -> behaviors / speed references
 -> AS2 PID speed controller -> as2_platform_multirotor_simulator (ground-truth state, shared "earth" frame)
QGC view: qgc_view.py (MAVLink TCP 5760 in the container) -> ssh -L 5760:172.17.0.2:5760 chameleon
```

## 4. Experiment code (ws/experiments) - the agreed standard
- One Python file per experiment; the behavior is written in that file. Copy `template.py`.
- `as2kit.py` (~90 lines) is the only shared code: `Swarm(names)`, `start()` (arm, offboard,
  takeoff, all drones in parallel), `pos/yaw/home`, `go_to` (waits until within 1 m),
  `send_velocity`, `all_do`, `land`, `close`, `every(rate, step)`.
- **as2kit must add no AERPAW rules or steps**; AERPAW rules live in the platform's AERPAW mode,
  the guard and AERPAW's filter. Demarce asked for this explicitly.
- **Keep everything minimal**: he asked to remove anything not needed (no logging, no extra checks,
  no unused options). Measurement tools stay outside the experiment files.
- `square.py`: each drone flies a square (`--side --speed --east --north --alt`).
- `leader_follower.py`: leader flies a square with go_to (PID); each follower tracks a point 4 m
  behind the drone ahead in that drone's frame, P gain 0.8 + leader speed as feedforward; the
  "forward" heading is rate-limited (0.35 rad/s) and passed down the chain. Comments describe each
  stage in plain words (he asked for no "STEP n" labels).
- `run_sim.sh start N | stop`, `sim_drone.yaml`: N simulated drones in a line 4 m apart.
- `qgc_view.py`: view-only MAVLink bridge so QGC shows the simulator's drones.

## 5. Status (what is proven, what is not)
| Item | Status |
|---|---|
| Platform + guard + `mission_aerpaw.py` on real AERPAW **Development** | **Flew Nov 23, run 2**: pilot arm, GUIDED, takeoff 24 m, 20 m square W/N at 25 m, LAND 0.6 m from start, nothing blocked |
| Run on Nov 24 | My rehearsal killed the filter (OEO mode change). Demarce restarted and ran it himself; on Dec 1 the drone was found disarmed in LAND, so it probably flew, outcome not confirmed |
| `square.py` / `as2kit` on AERPAW | **Not flown on AERPAW.** Sim only |
| Leader-follower | **Sim only**, 3 drones. Best measured (version before Dec 1 clean-up, same law + velocity low-pass): follower error RMS 0.37 / 0.85 m, min separation 3.3 m. Clean-up version flies and lands; accuracy **not re-measured** |
| `qgc_view.py` | Verified 3 MAVLink vehicles served while LF ran; **never opened in QGC itself** |
| AERPAW Emulation / Testbed (real drone) | **Not submitted** |
| Multi-drone on AERPAW | Not started (needs new experiment + velocity + inter-E-VM comms) |

AERPAW session state, last seen Dec 1 ~19:00 Dubai: experiment 1600 was in `saving_development`
after Save & Exit; Initiate Development had NOT been clicked by me. Check the portal.

## 6. Access and machines
- **AERPAW portal**: `https://user-web-portal.aerpaw.ncsu.edu/experiments/1600`, experiment
  `as2_aerpaw_demarce2` (ID 1600, canonical 1541, project nyunetworks, one vehicle LPN1). Login via
  CILogon in Demarce's Chrome (has signed in automatically). 1599 is obsolete.
- **VPN**: Tunnelblick config `aerpaw-XM-X1541-common` (Layer 2). Connect:
  `osascript -e 'tell application "Tunnelblick" to connect "aerpaw-XM-X1541-common"'`.
  Mac gets 192.168.122.5x on `tap0`.
- **Packet-size problem**: the VPN drops packets over ~1400 bytes while tap0 MTU is 1500, so ssh
  hangs. Fix after each connect: `sudo ifconfig tap0 mtu 1300` (needs Demarce's password; the agent
  cannot run it). Without it use `ws/aerpaw/dev_tools/rrun.sh` (paced gzip output,
  `-o KexAlgorithms=curve25519-sha256`).
- **SSH**: key `~/.ssh/id_aerpaw_rsa`, user root. E-VM `192.168.122.1` (Ubuntu 22.04, unprivileged
  container: no docker; AS2 1.1.3 from apt, repo at `/root/aerostack2_aerpaw`, built). OEO console VM
  `192.168.122.62`. The C-VM is not reachable. Keys added to the portal profile after an
  experiment's first Initiate Development are never picked up: new key -> new experiment.
- **OEO console** (the emulated safety pilot): on the OEO VM, after the prompt appears:
  `source /root/.ap-set-experiment-env.sh && /root/workarea/AERPAW-Dev/OEO/OEO-CONSOLE/InstallScripts/startOEOConsole.sh`;
  command syntax `<node> <command>`: **`1 arm`**.
- **Chameleon**: ssh alias `chameleon` (129.114.26.63, user cc, key ~/.ssh/id_ed25519). Containers:
  `lf_sim` (aerostack2/humble, AS2 source build in /root/aerostack2_ws, official
  project_as2_multirotor_simulator in /root, our experiments in /root/experiments, pymavlink
  installed, IP 172.17.0.2), and the AERPAW emulator `E-VM-X0841-M1`, `C-VM-X0841-M1`,
  `MAVLink-Gateway-X0841` (one ArduPilot drone; QGC via `ssh -N -L 5760:127.0.0.1:5760 chameleon`).
- Tool notes for an agent: ssh to AERPAW from the Bash tool was denied in this session, so it ran
  through a terminal tab; ssh to chameleon from Bash worked. `gh` and git are logged in as Demii-7.

## 7. Hard-won rules (break these and the session dies or the flight fails)
1. **Never change the vehicle mode from the OEO console** (set_mode, takeoff, land, rtl). AERPAW's
   filter treats any mode change it did not command as a violation and exits (AERPAW README says
   so; it happened Nov 24). Only `1 arm`.
2. **Once the filter exits, only portal Save & Exit + Initiate Development restores it** (~5-7 min).
   OEO `restart_cvm` does not (it reaches the E-VM agent).
3. **One flight per session**: after landing the drone sits in LAND, which cannot be armed. A fresh
   session starts in ALT_HOLD.
4. **Geofence**: the start point is < 20 m from the fence's east edge; a waypoint 20 m east killed
   run 1 on Nov 23. Fly west/north (`--east -1`). The guard checks the KML.
5. AS2 1.1.3 `arm()` returns False if already armed: check `info['armed']` first.
6. AS2 `go_to` can report success before arrival: wait on the position (as2kit does).
7. On AERPAW fly at a fixed altitude (`--alt 25`): the position read just after takeoff lagged
   (22.5 m once); below 20 m the platform refuses every waypoint.
8. Filter allows: HEARTBEAT, PARAM_REQUEST_*, COMMAND_LONG/INT for 21, 22, 115, 176 (modes 4 and 9
   only), 178, 192, 511, 512, 520, MISSION_*, REQUEST_DATA_STREAM, velocity-only
   SET_POSITION_TARGET_*. Not ARM (400): the pilot arms. Details: `ws/notes/aerpaw_filter_findings_2026-11-10.md`.
9. NumPy 1.x/2.x tracebacks when a mission starts on the E-VM are harmless (astropy fails to load,
   pymap3d continues). `pip install "numpy<2"` would silence them; only between flights.
10. In the AS2 simulator, followers ignore the yaw angle sent with speed references (open question).

## 8. How to run things
- Leader-follower in the simulator with QGC: `ws/experiments/LIVE_DEMO.md` section A.
- Square on real AERPAW: `ws/experiments/LIVE_DEMO.md` section B (`square.py ... --side 20 --east -1
  --alt 25`, untested on AERPAW) or `ws/aerpaw/AERPAW_STEPS.md` with `mission_aerpaw.py` (flown).

## 9. Next steps (in order)
1. Confirm a real AERPAW flight with `square.py` (fresh session; fall back to `mission_aerpaw.py`).
2. **Velocity commands in AERPAW mode**: add SPEED control to `aerpaw_mode.cpp` using velocity-only
   SET_POSITION_TARGET_LOCAL_NED/GLOBAL_INT (allowed by the filter), let the guard pass them, update
   `control_modes_aerpaw.yaml` (its comment that velocity is rejected is out of date), rebuild on the
   E-VM, test on the Chameleon emulator first. ~1-2 days.
3. New AERPAW experiment with 2-3 vehicles; find out whether E-VMs can reach each other (ROS 2
   across E-VMs) or how to share positions.
4. Leader-follower on AERPAW Development (2 drones, then 3); then Emulation / Testbed submission
   (E-VM startup must run the guard + AS2 without a person typing).
5. Re-measure the cleaned-up leader-follower in the sim (use an outside monitor, not code in the
   experiment), and the other Deliverable 2 algorithms (`ws/notes/coordination_pseudocode.md`).
6. Optional clean-up: remove `ws/src/as2_platform_aerpaw` and `ws/aerpaw/dev_tools` once no longer needed.

## 10. Working with Demarce (preferences)
- **Simple and minimal**: plain commands, no complicated bash scripts, no unnecessary code,
  options or constraints. He rejected script-heavy demos.
- Instructions: one command per code block, in order, saying where to run it; he runs live demos
  himself and wants to understand each step.
- **Step by step**: don't jump ahead of the agreed order; ask before pushing new experiment code
  that wasn't requested. (He asked for leader-follower himself in late November, after the first AERPAW flight.)
- Commit and push after each change (his global rule); commit messages end with the co-author line.
- Be explicit about what was tested where (sim vs AERPAW Development vs testbed). Don't overclaim.
- Google Doc Documentation tab: newest entry on top, dated H3 headings (bold 11 pt), BULLET_DISC
  bullets, explicit commands; guard writes with `requiredRevisionId`. Last entry: Nov 23 ("Stage 8
  results"). Dec 1 work (experiments structure, leader-follower, QGC view) is **not documented yet**.
- **Weekly update to Fraida**: Fridays, Slack (user U1ASDMKDM), via scheduled task
  `fraida-weekly-update` (Fridays 17:00 Dubai, Slack scheduled send for 10:00 New York). Style:
  starts "Hi,", a few casual sentences (~70 words), only what happened since their last Tuesday
  meeting. **Check**: the task's state file still shows its last Friday as Nov 6, 2026; updates
  after that may not have gone out.
