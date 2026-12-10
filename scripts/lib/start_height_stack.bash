# 公共流程，由普通版全栈入口传入模式、显示名称和用户参数。
set -eo pipefail

NAV_PROFILE=$1
NAV_LABEL=$2
shift 2

PROJECT_ROOT=/home/nvidia/MPPI_3dnavi
LIVO_DIR='/home/nvidia/wsnew/start&close_script'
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
# ROS 的 setup 脚本可能引用未定义变量，因此本脚本不启用 set -u。
run source /opt/ros/humble/setup.bash
run source install/setup.bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID  RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"

# tmux 已运行时，新会话使用服务端环境，需要同步这两个 ROS 设置。
# 没有服务端时，start_livo.sh 创建的服务端会直接继承本脚本环境。
if ! "$DRY_RUN" && tmux list-sessions >/dev/null 2>&1; then
    for existing_nav in mppi_nav_height_obstacle mppi_nav_height_jump mppi_nav_with_tf mppi_nav_draw_path livo_system_timing; do
        if tmux has-session -t "=$existing_nav" 2>/dev/null; then
            echo "拒绝启动：检测到已有运行中的会话 $existing_nav，请先执行停止脚本或 ./scripts/nav_ctl.sh stop。" >&2
            exit 1
        fi
    done
    tmux set-environment -g ROS_DOMAIN_ID "$ROS_DOMAIN_ID"
    tmux set-environment -g RMW_IMPLEMENTATION "$RMW_IMPLEMENTATION"
fi

echo '[1/3] 启动雷达与定位（独立 LIVO SYSTEM 窗口）'
run bash -c 'cd "/home/nvidia/wsnew/start&close_script" && ./start_livo.sh'
run sleep "$LIVO_WAIT_SECONDS"

start_elevation

echo "[3/3] 启动 ${NAV_LABEL} 导航（独立导航窗口）"
run start_navigation_session "$NAV_PROFILE" "$PROJECT_ROOT"

if "$DRY_RUN"; then
    echo '预览结束：未启动雷达、容器或导航。'
else
    echo '三阶段启动命令已执行，请在各自终端查看节点日志。'
fi
