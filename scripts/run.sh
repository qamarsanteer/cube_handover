#!/bin/bash
# تشغيل كلشي بأمر واحد: bash run.sh
source /opt/ros/humble/setup.bash
cd ~/ros2_ws && colcon build --symlink-install || exit 1
source install/setup.bash
trap 'kill 0' EXIT
ros2 launch cube_handover world_launch.py &
sleep 30
ros2 run cube_handover matrix_reader --ros-args -p timeout:=600.0 &
python3 ~/ros2_ws/src/cube_handover/scripts/mission.py
