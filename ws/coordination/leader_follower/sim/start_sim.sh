# Run on chameleon (files already copied to /tmp/lf): start 3 simulated drones in lf_sim, then check poses.
P=/root/project_as2_multirotor_simulator
docker cp /tmp/lf/world_lf.yaml lf_sim:$P/config/world_lf.yaml
docker cp /tmp/lf/lf_swarm.yaml lf_sim:$P/tmuxinator/lf_swarm.yaml
docker cp /tmp/lf/leader_follower.py lf_sim:$P/leader_follower.py
docker exec lf_sim bash -c "
source /root/aerostack2_ws/install/setup.bash 2>/dev/null || source /opt/ros/humble/setup.bash
cd $P; tmux kill-server 2>/dev/null
for n in drone0 drone1 drone2; do tmuxinator start -n \$n -p tmuxinator/lf_swarm.yaml drone_namespace=\$n >/dev/null 2>&1; done
sleep 25; tmux ls
for n in drone0 drone1 drone2; do echo \"== \$n pose\"; timeout 6 ros2 topic echo --once /\$n/self_localization/pose | grep -A4 -E 'frame_id|position:' | head -8; done
grep -h -i -E 'error|exception' /tmp/drone*_*.log | head -10"
