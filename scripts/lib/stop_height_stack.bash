# 公共停止入口，统一委托至 nav_ctl 同一层仲裁（仅关闭已认领资源，绝不无条件强杀外部共享容器）。
set -uo pipefail

NAV_PROFILE=$1
NAV_LABEL=$2
shift 2

PROJECT_ROOT="${MPPI_PROJECT_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
LIVO_DIR="${MPPI_LIVO_SCRIPT_DIR:-/home/nvidia/wsnew/start&close_script}"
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

if "$DRY_RUN"; then
    source "$PROJECT_ROOT/scripts/lib/height_stack_common.bash" || exit 1
    echo "[1/3] 关闭已认领的 ${NAV_LABEL} (${NAV_PROFILE}) 导航、keep_zero 和 initial_pose_tf"
    source "$PROJECT_ROOT/scripts/lib/navigation_session.bash"
    run stop_navigation_session "$NAV_PROFILE"
    echo '[2/3] 关闭已认领的高程图及 elevation_env 容器（未认领外部容器默认不越权关闭）'
    run docker stop --timeout 10 elevation_env
    echo '[3/3] 关闭已认领的雷达、FAST-LIVO2 和 PCL'
    run bash "$LIVO_DIR/stop_livo.sh"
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
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export PYTHONPATH="$PROJECT_ROOT/scripts${PYTHONPATH:+:$PYTHONPATH}"

exec python3 -m nav_ctl.cli --project-root "$PROJECT_ROOT" stop "${EXTRA_ARGS[@]}"
