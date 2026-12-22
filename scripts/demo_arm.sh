#!/bin/bash
source "$(dirname "$0")/env.sh" || exit 1
exec ros2 run mobile_manipulator arm.py "${1:-demo}" --ros-args -p use_sim_time:=true
