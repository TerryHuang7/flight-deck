#!/bin/bash
# Aerostack2's multirotor simulator as crazy01, on ROS domain 42 (never 0: the real crazy01 and the
# arena live on 0). Restricted to the Crazyflie platform's own control modes, with the behaviour
# plugins of config_optitrack.yaml and a ground-truth pose. ./down.sh stops it.
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
CW2=${CW2:-/home/drone/challenge_multi_drone_cw}
C=$CW2/src/challenge_multi_drone/config_sim/config_multicopter
LOGS=${TMPDIR:-/tmp}/flightdeck_sim_drive
mkdir -p "$LOGS"
set +u; source /opt/ros/humble/setup.bash; source "$CW2/install/setup.bash" 2>/dev/null; set -u
export ROS_DOMAIN_ID=42
setsid ros2 launch as2_platform_multirotor_simulator as2_platform_multirotor_simulator.launch.py namespace:=crazy01 \
  config_file:=$C/config.yaml uav_config:=$C/uav_config.yaml world_config:=$HERE/world.yaml \
  control_modes_file:=$CW2/src/as2_platform_crazyflie/config/control_modes.yaml > "$LOGS/platform.log" 2>&1 &
setsid ros2 launch as2_state_estimator state_estimator_launch.py namespace:=crazy01 config_file:=$C/config.yaml > "$LOGS/estimator.log" 2>&1 &
setsid ros2 launch as2_motion_controller controller_launch.py namespace:=crazy01 config_file:=$C/config.yaml \
  plugin_name:=pid_speed_controller plugin_config_file:=$C/pid_speed_controller.yaml > "$LOGS/controller.log" 2>&1 &
setsid ros2 launch as2_behaviors_motion motion_behaviors_launch.py namespace:=crazy01 config_file:=$C/config.yaml > "$LOGS/behaviors.log" 2>&1 &
setsid ros2 launch as2_behaviors_trajectory_generation generate_polynomial_trajectory_behavior_launch.py namespace:=crazy01 \
  config_file:=$C/config.yaml > "$LOGS/trajgen.log" 2>&1 &
setsid python3 "$HERE/battery.py" > "$LOGS/battery.log" 2>&1 &
echo "Simulated crazy01 starting on ROS domain 42 (logs in $LOGS); give it about 12 s."
