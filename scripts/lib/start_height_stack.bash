# 公共流程，由普通版全栈入口传入模式、显示名称和用户参数。
# 非 --dry-run 运行统一委托至 nav_ctl.sh 同一层状态锁、冲突检测与就绪门禁。
set -eo pipefail

NAV_PROFILE=$1
NAV_LABEL=$2
shift 2

PROJECT_ROOT="${MPPI_PROJECT_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
LIVO_DIR="${MPPI_LIVO_SCRIPT_DIR:-/home/nvidia/wsnew/start&close_script}"
LIVO_WAIT_SECONDS=${LIVO_WAIT_SECONDS:-5}
ELEVATION_WAIT_SECONDS=${ELEVATION_WAIT_SECONDS:-5}
DRY_RUN=false

case "${1:-}" in
    '') ;;
    --dry-run) DRY_RUN=true ;;
    *) echo "用法：$0 [--dry-run]" >&2; exit 1 ;;
esac
if (( $# > 1 )); then
    echo "用法：$0 [--dry-run]" >&2
    exit 1
fi
if [[ ! $LIVO_WAIT_SECONDS =~ ^[0-9]+$ || ! $ELEVATION_WAIT_SECONDS =~ ^[0-9]+$ ]]; then
    echo '等待时间必须是非负整数（秒）。' >&2
    exit 1
fi

if ! "$DRY_RUN"; then
    exec "$PROJECT_ROOT/scripts/nav_ctl.sh" start "$NAV_PROFILE" \
        --livo-wait "$LIVO_WAIT_SECONDS" \
        --elevation-wait "$ELEVATION_WAIT_SECONDS"
fi

for dependency in gnome-terminal tmux docker; do
    command -v "$dependency" >/dev/null || { echo "缺少命令：$dependency" >&2; exit 1; }
done
for file in /opt/ros/humble/setup.bash "$PROJECT_ROOT/install/setup.bash" \
    "$LIVO_DIR/start_livo.sh" "$PROJECT_ROOT/scripts/lib/navigation_session.bash"; do
    [[ -r $file ]] || { echo "找不到或无法读取：$file" >&2; exit 1; }
done

source "$PROJECT_ROOT/scripts/lib/height_stack_common.bash" || exit 1
source "$PROJECT_ROOT/scripts/lib/navigation_session.bash"
cd "$PROJECT_ROOT"
run source /opt/ros/humble/setup.bash
run source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID  RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"

echo '[1/3] 启动雷达与定位（独立 LIVO SYSTEM 窗口）'
run bash -c 'cd "/home/nvidia/wsnew/start&close_script" && ./start_livo.sh'
run sleep "$LIVO_WAIT_SECONDS"

start_elevation

echo "[3/3] 启动 ${NAV_LABEL} 导航（独立导航窗口）"
run start_navigation_session "$NAV_PROFILE" "$PROJECT_ROOT"

echo '预览结束：未启动雷达、容器或导航。'
