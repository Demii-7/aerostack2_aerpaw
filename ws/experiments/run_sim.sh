#!/bin/bash
# run_sim.sh: start or stop N simulated drones (Aerostack2 multirotor simulator).
# Run inside an aerostack2/humble container that has project_as2_multirotor_simulator in /root
# (see README.md "Simulator setup").
#   ./run_sim.sh start 3     drone0, drone1, drone2 at x = 0, -4, -8 (ready in ~25 s)
#   ./run_sim.sh stop
# Each drone runs: platform (simulator), state estimator (ground truth), PID speed controller,
# motion behaviors. Logs: /tmp/<drone>_<part>.log
here="$(cd "$(dirname "$0")" && pwd)"
project=/root/project_as2_multirotor_simulator
source /root/aerostack2_ws/install/setup.bash 2>/dev/null || source /opt/ros/humble/setup.bash

case "$1" in
  start)
    n=${2:-1}
    tmux kill-server 2>/dev/null
    world=/tmp/world_sim.yaml
    printf '/**:\n  platform:\n    ros__parameters:\n      gps_origin: {latitude: 40.4405287, longitude: -3.6898277, altitude: 100.0}\n' > $world
    for i in $(seq 0 $((n - 1))); do
      printf 'drone%d:\n  platform:\n    ros__parameters:\n      vehicle_initial_pose: {x: %d.0, y: 0.0, z: 0.0}\n' $i $((-4 * i)) >> $world
    done
    for i in $(seq 0 $((n - 1))); do
      tmuxinator start -n drone$i -p "$here/sim_drone.yaml" drone=drone$i project=$project world=$world >/dev/null
    done
    sleep 25
    for i in $(seq 0 $((n - 1))); do
      p=$(timeout 6 ros2 topic echo --once /drone$i/self_localization/pose 2>/dev/null | grep -A2 "position:" | tr -s ' \n' ' ')
      echo "drone$i: ${p:-NO POSE (see /tmp/drone${i}_*.log)}"
    done
    ;;
  stop)
    tmux kill-server 2>/dev/null; echo stopped
    ;;
  *)
    sed -n 2,9p "$0"
    ;;
esac
