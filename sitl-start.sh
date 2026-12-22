#!/bin/bash
# Based on asmaslov/ros2_ws sitl-start.sh. Keep MAVProxy in the foreground.
source "$(dirname "$0")/scripts/env.sh" || exit 1
vehicle="$deps/ardupilot/Tools/autotest/sim_vehicle.py"
[[ -x "$vehicle" ]] && command -v mavproxy.py >/dev/null || { echo 'Не найдены SITL или MAVProxy'; exit 1; }
mkdir -p sitl
cd sitl
exec nice "$vehicle" --out 127.0.0.1:14550 --out 127.0.0.1:14551 -v Rover \
  --add-param-file="$root/wildthumper.parm" --model JSON --aircraft wildthumper --no-rebuild "$@"
