#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$here/lib/ros_network.bash" navigation
export PYTHONPATH="$here${PYTHONPATH:+:$PYTHONPATH}"
build="${XDG_CACHE_HOME:-$HOME/.cache}/mppi_cmd_vel_bridge"
bin="$build/cmd_vel_bridge"
if [[ "$1" == --build || ( ( "$1" == --start || "$1" == --panel ) && ( ! -x "$bin" ||
      "$here/cmd_vel_bridge/main.cpp" -nt "$bin" ||
      "$here/cmd_vel_bridge/CMakeLists.txt" -nt "$bin" ) ) ]]; then
    cmake -S "$here/cmd_vel_bridge" -B "$build" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$build" --target cmd_vel_bridge -j 1
    if [[ "$1" == --build ]]; then exit 0; fi
fi
exec python3 -m nav_ctl.cmd_vel_bridge "$bin" "$@"
