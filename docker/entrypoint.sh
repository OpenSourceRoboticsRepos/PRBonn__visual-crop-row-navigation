#!/bin/bash
# Sets up ROS/Gazebo env (ports derived from ROS_DOMAIN_ID) and a virtual X display.
source /opt/ros/melodic/setup.bash
source /ws/devel/setup.bash
: "${ROS_DOMAIN_ID:=331}"
export ROS_MASTER_PORT=$((11300 + ROS_DOMAIN_ID))
export ROS_MASTER_URI=http://localhost:${ROS_MASTER_PORT}
export GAZEBO_MASTER_URI=http://localhost:$((11400 + ROS_DOMAIN_ID))
export ROS_HOSTNAME=localhost
if [ -z "$DISPLAY" ]; then
  export DISPLAY=:99
  Xvfb :99 -screen 0 1280x1024x24 -nolisten tcp >/dev/null 2>&1 &
  sleep 1
fi
exec "$@"
