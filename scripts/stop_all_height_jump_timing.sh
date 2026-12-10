#!/usr/bin/env bash

# 配套计时版停止：非 --dry-run 统一经由 nav_ctl 同一层停栈仲裁（含 Ctrl+C 等待 CSV 写盘）。
set -uo pipefail
PROJECT_ROOT="${MPPI_PROJECT_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
SESSION=livo_system_timing
TIMEOUT=${TIMING_STOP_TIMEOUT_SECONDS:-30}
DRY_RUN=false
EXTRA_ARGS=()

while (( $# > 0 )); do
    case "$1" in
        --dry-run)
            DRY_RUN=true
            shift
            ;;
        --adopt-legacy)
            EXTRA_ARGS+=(--adopt-legacy)
            shift
            ;;
        *)
            echo "用法：$0 [--dry-run] [--adopt-legacy]" >&2
            exit 1
            ;;
    esac
done
if [[ ! $TIMEOUT =~ ^[0-9]+$ ]]; then
    echo '参数错误；TIMING_STOP_TIMEOUT_SECONDS 必须是非负整数。' >&2
    exit 1
fi

if "$DRY_RUN"; then
    source "$PROJECT_ROOT/scripts/lib/height_stack_common.bash" || exit 1
    echo '[1/3] 关闭已认领的 HeightJump 导航、keep_zero 和 initial_pose_tf'
    source "$PROJECT_ROOT/scripts/lib/navigation_session.bash"
    run stop_navigation_session height_jump
    echo '[2/3] 关闭已认领的高程图及 elevation_env 容器'
    run docker stop --timeout 10 elevation_env
    echo "[3/3] [预览] 向 $SESSION 各窗格发送 Ctrl+C，等待最多 $TIMEOUT 秒；退出后关闭会话，超时保留。"
    echo '预览结束：未关闭任何进程或容器。'
    exit 0
fi

if [[ -r /opt/ros/humble/setup.bash ]]; then
    set +u
    source /opt/ros/humble/setup.bash
    set -u
fi
if [[ -r "$PROJECT_ROOT/install/setup.bash" ]]; then
    set +u
    source "$PROJECT_ROOT/install/setup.bash"
    set -u
fi
export TIMING_STOP_TIMEOUT_SECONDS="$TIMEOUT"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export PYTHONPATH="$PROJECT_ROOT/scripts${PYTHONPATH:+:$PYTHONPATH}"

exec python3 -m nav_ctl.cli --project-root "$PROJECT_ROOT" stop "${EXTRA_ARGS[@]}"
