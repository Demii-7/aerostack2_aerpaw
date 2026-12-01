# Live demo

## A. Leader-follower, 3 drones (Aerostack2 simulator on Chameleon), watched in QGroundControl

Four terminals on the Mac. Run each command once the previous one's prompt is back.

**Terminal 1: start the 3 simulated drones**
```
ssh chameleon
```
```
docker exec -it lf_sim bash
```
```
cd /root/experiments && ./run_sim.sh start 3
```
Wait ~25 s for three lines: `drone0: position: x: 0.0 y: 0.0`, `drone1: ... x: -4.0`,
`drone2: ... x: -8.0` (a line, 4 m apart, leader in front).

**Terminal 2: QGroundControl view (the simulator's drones as MAVLink on port 5760)**
```
ssh chameleon
```
```
docker exec -it lf_sim bash
```
```
source /root/aerostack2_ws/install/setup.bash && cd /root/experiments && python3 qgc_view.py
```
It prints `waiting for QGroundControl on TCP port 5760...`. Leave it running.

**Terminal 3: tunnel from the Mac to that port** (172.17.0.2 is the container's address on
Chameleon; if the container was recreated, get the new one on Chameleon with
`docker inspect -f '{{range .NetworkSettings.Networks}}{{.IPAddress}}{{end}}' lf_sim`)
```
ssh -N -L 5760:172.17.0.2:5760 chameleon
```
Leave it running (no output is normal).

**QGroundControl:** Application Settings > Comm Links > Add > Type TCP, Server 127.0.0.1,
Port 5760 > OK > select it > Connect. Terminal 2 prints `QGroundControl connected`.
Three vehicles appear in a line near Madrid (the simulator's map origin): 1 = drone0 (leader),
2 = drone1, 3 = drone2. QGroundControl may warn about missing parameters; that is expected,
it is a view only.

**Terminal 1 again: run the experiment**
```
python3 leader_follower.py --drones drone0 drone1 drone2
```
It prints `arm`, `offboard`, `takeoff` (all True). In QGroundControl the three take off, the
leader flies a 20 m square at 1 m/s (~90 s) with the followers 4 m behind each other, then
`land: ... True`.

**To run it again** (Terminal 1):
```
./run_sim.sh stop
```
```
./run_sim.sh start 3
```
then the `python3 leader_follower.py ...` line. Terminal 2 and 3 can stay running; in
QGroundControl disconnect and reconnect the link if the vehicles do not reappear.

(qgc_view.py needs pymavlink, installed in lf_sim on Dec 1; in a new container run
`pip3 install pymavlink` once.)

**When done:** Ctrl-C in Terminals 2 and 3, `./run_sim.sh stop` and `exit` in Terminal 1.

What to say:
- The leader flies the square with Aerostack2's go_to (PID position control).
- Each follower tracks a point 4 m behind the drone ahead of it, in that drone's frame, with a P
  controller (gain 0.8) plus the leader's speed as feedforward.
- The heading that defines "behind" turns at most 0.35 rad/s and is passed down the chain, so at a
  corner the target swings round instead of jumping sideways.
- Result in the simulator (Dec 1, the version just before today's clean-up, same control law plus
  a filter on the leader's speed): followers within 0.37 / 0.85 m (RMS) of their targets, never
  closer than 3.3 m to each other. The cleaned-up version flies and lands normally; its accuracy
  has not been re-measured.
- Not on AERPAW yet: the followers need velocity commands; our AERPAW mode sends waypoints only.

## B. Square on real AERPAW (Development)

1. Portal (aerpaw.org), experiment as2_aerpaw_demarce2: Development session running.
2. VPN: Tunnelblick `aerpaw-XM-X1541-common` connected, then once:
```
sudo ifconfig tap0 mtu 1300
```
3. QGroundControl, Terminal 1:
```
ssh -i ~/.ssh/id_aerpaw_rsa -N -L 5760:127.0.0.1:5760 root@192.168.122.62
```
   QGroundControl: Comm Links > Add > TCP, 127.0.0.1, port 5760 > Connect. Only watch.
4. E-VM, Terminal 2:
```
ssh -i ~/.ssh/id_aerpaw_rsa root@192.168.122.1
cd /root/aerostack2_aerpaw && git pull && cd ws/project_emulator
export RESULTS_DIR=/root/Results/run_$(date +%m%d_%H%M) && mkdir -p $RESULTS_DIR
screen -dmS as2_guard python3 aerpaw_filter_guard.py --log $RESULTS_DIR/guard.log --geofence /root/AERPAW-Dev/AHN/C-VM/MAVLink_Filter/Geofences/copter_geofence.kml
./launch_as2.bash -a -S -w /root/aerostack2_aerpaw/ws -u udp://:14570@127.0.0.1:14550 -s 1
```
   Wait 45 s, then:
```
source /opt/ros/humble/setup.bash && source /root/aerostack2_aerpaw/ws/install/setup.bash
cd /root/aerostack2_aerpaw/ws/experiments
python3 square.py --drones drone0 --side 20 --east -1 --alt 25
```
   It prints `arm` and waits for the safety pilot.
5. OEO console, Terminal 3:
```
ssh -i ~/.ssh/id_aerpaw_rsa root@192.168.122.62
```
   then (after the prompt appears):
```
source /root/.ap-set-experiment-env.sh && /root/workarea/AERPAW-Dev/OEO/OEO-CONSOLE/InstallScripts/startOEOConsole.sh
```
   In the console: `1 arm`. Use nothing else there (any mode change stops AERPAW's filter).
6. Watch QGroundControl: takeoff to 25 m, 20 m square west then north, back, land.
   Terminal 2 prints `square: {'drone0': True}` and `land: {'drone0': True}`.
7. One flight per session: the drone ends in LAND. To fly again: portal Save & Exit, then
   Initiate Development (~5 min), and start from step 2.
