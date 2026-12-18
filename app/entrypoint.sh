#!/bin/bash
set -e
source /opt/ros/$ROS_DISTRO/setup.bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9090 &
exec python3 /app/server.py
