#!/usr/bin/env bash
# 单导航会话入口（2D / 手绘路径），统一委托至 nav_ctl 同一层仲裁与资源所有权管理。
set -eo pipefail

usage() {
    echo "用法：$0 {start|stop} {2d|draw} [手绘模式的 Nav2 参数文件名.yaml] [--allow-unvalidated-2d] [--adopt-legacy]" >&2
    exit 2
}

if (( $# < 2 )); then
    usage
fi

ACTION="$1"
MODE="$2"
shift 2

case "${ACTION}" in
    start|stop) ;;
    *) usage ;;
esac
case "${MODE}" in
    2d|draw) ;;
    *) usage ;;
esac

CUSTOM_PARAMS=""
ALLOW_2D=false
ADOPT_LEGACY=false

while (( $# > 0 )); do
    case "$1" in
        --allow-unvalidated-2d)
            ALLOW_2D=true
            shift
            ;;
        --adopt-legacy)
            ADOPT_LEGACY=true
            shift
            ;;
        -*)
            usage
            ;;
        *)
            if [[ "${ACTION}" == "start" && "${MODE}" == "draw" && -z "${CUSTOM_PARAMS}" ]]; then
                CUSTOM_PARAMS="$1"
                shift
            else
                usage
            fi
            ;;
    esac
done

PROJECT_ROOT="$(cd "$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")/.." && pwd)"
if [[ -r /opt/ros/humble/setup.bash ]]; then
    source /opt/ros/humble/setup.bash
fi
if [[ -r "${PROJECT_ROOT}/install/setup.bash" ]]; then
    source "${PROJECT_ROOT}/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export PYTHONPATH="${PROJECT_ROOT}/scripts${PYTHONPATH:+:${PYTHONPATH}}"

CLI_ARGS=(--project-root "${PROJECT_ROOT}" _nav-session "${ACTION}" "${MODE}")
if [[ -n "${CUSTOM_PARAMS}" ]]; then
    CLI_ARGS+=(--custom-params "${CUSTOM_PARAMS}")
fi
if "${ALLOW_2D}"; then
    CLI_ARGS+=(--allow-unvalidated-2d)
fi
if "${ADOPT_LEGACY}"; then
    CLI_ARGS+=(--adopt-legacy)
fi

exec python3 -m nav_ctl.cli "${CLI_ARGS[@]}"
