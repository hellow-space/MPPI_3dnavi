#!/usr/bin/env bash
# 统一导航启停、状态查询、托管录包与停录三栏自动验包入口。
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

if [[ -r /opt/ros/humble/setup.bash ]]; then
    source /opt/ros/humble/setup.bash
fi
if [[ -r "${PROJECT_ROOT}/install/setup.bash" ]]; then
    source "${PROJECT_ROOT}/install/setup.bash"
fi

source "$SCRIPT_DIR/lib/ros_network.bash" navigation
export PYTHONPATH="${SCRIPT_DIR}${PYTHONPATH:+:${PYTHONPATH}}"

exec python3 -m nav_ctl.cli --project-root "${PROJECT_ROOT}" "$@"
