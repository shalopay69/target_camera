#!/usr/bin/env bash

cd "$HOME/robot_ws" || exit 1

source /opt/ros/jazzy/setup.bash
source "$HOME/robot_ws/.venv/bin/activate"
source "$HOME/robot_ws/install/setup.bash"

export ROS_DOMAIN_ID=17
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

unset ROS_AUTOMATIC_DISCOVERY_RANGE
unset ROS_STATIC_PEERS
unset ROS_LOCALHOST_ONLY
