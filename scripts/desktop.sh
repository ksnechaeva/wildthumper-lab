#!/bin/bash
set -e
read -r password
Xvfb :1 -screen 0 1680x1050x24 -nolisten tcp +extension GLX &
for i in {1..100}; do
  if glxinfo -B 2>/dev/null; then break; fi
  sleep .1
done
glxinfo -B >/dev/null
source /opt/ros/humble/setup.bash
source install/setup.bash
openbox &
for n in 1 2 3; do
  xterm -fa 'DejaVu Sans Mono' -fs 11 -geometry "78x12+0+$((260*(n-1)))" -title "Lab $n" &
done
auth=$(mktemp)
chmod 600 "$auth"
x11vnc -storepasswd "$password" "$auth" >/dev/null
exec x11vnc -rfbauth "$auth" -display :1 -forever -shared -rfbport 5900 -noxdamage
