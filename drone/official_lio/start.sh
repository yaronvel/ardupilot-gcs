#!/bin/bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /ws_livox/install/setup.bash
source /ws_fastlio/install/setup.bash

ros2 launch livox_ros_driver2 msg_MID360s_launch.py &
sleep 2
ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml rviz:=false &
sleep 1
if [ -x /opt/official_lio/record.sh ]; then
  /opt/official_lio/record.sh &
fi
python3 /opt/official_lio/bridge.py --host 0.0.0.0 --port 8091 \
  --mount-roll 0 \
  --mount-pitch -20 \
  --mount-yaw 180
