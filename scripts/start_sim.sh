#!/bin/bash
source "$(dirname "$0")/env.sh" || exit 1
command -v gz >/dev/null || { echo 'Не найден Gazebo Harmonic'; exit 1; }
[[ -f "$deps/ardupilot_gazebo/build/libArduPilotPlugin.so" ]] || { echo 'Сначала соберите ArduPilotPlugin'; exit 1; }
exec ros2 launch mobile_manipulator lab.launch.py "$@"
