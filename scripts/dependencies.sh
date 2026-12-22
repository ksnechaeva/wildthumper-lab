#!/bin/bash
set -eo pipefail
export GZ_VERSION=harmonic
dest="${LAB_DEPS:-$HOME/.wildthumper}"
mkdir -p "$dest"
cd "$dest"
# Resolve the two submodule SHAs from the exact teaching revision.
if [[ ! -d .git ]]; then git init -q; fi
git fetch --depth 1 https://github.com/asmaslov/ros2_ws.git 5b143ecdd626c21a7156915a66c328a966fe4a56
git checkout FETCH_HEAD -- .gitmodules 3rdparty
git submodule update --init --recursive --depth 1 3rdparty/ardupilot_gazebo 3rdparty/ardupilot
cd 3rdparty
cmake -S ardupilot_gazebo -B ardupilot_gazebo/build -DCMAKE_BUILD_TYPE=Release
cmake --build ardupilot_gazebo/build -j2
cd ardupilot
./waf configure --board sitl
./waf rover -j2
