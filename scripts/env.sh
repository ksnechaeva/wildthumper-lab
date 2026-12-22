set -e
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
if [[ ! -r /opt/ros/humble/setup.bash || ! -r install/setup.bash ]]; then
  echo 'Нужны Ubuntu 22.04, ROS Humble и colcon build. См. README.md.' >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
source install/setup.bash
export GZ_VERSION=harmonic
deps="${LAB_DEPS:-$HOME/.wildthumper}/3rdparty"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$deps/ardupilot_gazebo/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
