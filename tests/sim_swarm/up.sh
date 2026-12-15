#!/bin/bash
# A simulated swarm on ROS domain 42 (never 0): Aerostack2's multirotor simulator flying
# drone0, drone1, drone2 (or the names given), placed as CW2's world_swarm.yaml places them,
# restricted to the Crazyflie platform's own control modes. ../sim_drive/down.sh stops it.
set -u
CW2=${CW2:-/home/drone/challenge_multi_drone_cw}
C=$CW2/src/challenge_multi_drone/config_sim/config_multicopter
LOGS=${TMPDIR:-/tmp}/flightdeck_sim_swarm
NAMES=("$@")
[ ${#NAMES[@]} -eq 0 ] && NAMES=(drone0 drone1 drone2)
mkdir -p "$LOGS"
set +u; source /opt/ros/humble/setup.bash; source "$CW2/install/setup.bash" 2>/dev/null; set -u
export ROS_DOMAIN_ID=42
for NS in "${NAMES[@]}"; do
  setsid ros2 launch as2_platform_multirotor_simulator as2_platform_multirotor_simulator.launch.py namespace:=$NS \
    config_file:=$C/config.yaml uav_config:=$C/uav_config.yaml world_config:=$C/world_swarm.yaml \
    control_modes_file:=$CW2/src/as2_platform_crazyflie/config/control_modes.yaml > "$LOGS/$NS-platform.log" 2>&1 &
  setsid ros2 launch as2_state_estimator state_estimator_launch.py namespace:=$NS config_file:=$C/config.yaml > "$LOGS/$NS-estimator.log" 2>&1 &
  setsid ros2 launch as2_motion_controller controller_launch.py namespace:=$NS config_file:=$C/config.yaml \
    plugin_name:=pid_speed_controller plugin_config_file:=$C/pid_speed_controller.yaml > "$LOGS/$NS-controller.log" 2>&1 &
  setsid ros2 launch as2_behaviors_motion motion_behaviors_launch.py namespace:=$NS config_file:=$C/config.yaml > "$LOGS/$NS-behaviors.log" 2>&1 &
done
echo "Simulated swarm (${NAMES[*]}) starting on ROS domain 42 (logs in $LOGS); give it about 15 s."
