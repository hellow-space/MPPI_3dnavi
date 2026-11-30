# 公共流程，由普通版全栈入口传入模式、显示名称和用户参数。
set -uo pipefail

NAV_PROFILE=$1
NAV_LABEL=$2
shift 2

PROJECT_ROOT=/home/nvidia/MPPI_3dnavi
LIVO_DIR='/home/nvidia/wsnew/start&close_script'
DRY_RUN=false
FAILED=0

case "${1:-}" in
    '') ;;
    --dry-run) DRY_RUN=true ;;
    *) echo "用法：$0 [--dry-run]" >&2; exit 1 ;;
esac
if (( $# > 1 )); then
    echo "用法：$0 [--dry-run]" >&2
    exit 1
fi

source "$PROJECT_ROOT/scripts/lib/height_stack_common.bash" || exit 1

echo "[1/3] 关闭 ${NAV_LABEL} 导航、keep_zero 和 initial_pose_tf"
source "$PROJECT_ROOT/scripts/lib/navigation_session.bash"
run_stop stop_navigation_session "$NAV_PROFILE"

echo '[2/3] 关闭高程图及 elevation_env 容器（最多等待 10 秒后强制结束）'
run_stop docker stop --timeout 10 elevation_env

echo '[3/3] 关闭雷达、FAST-LIVO2 和 PCL'
run_stop bash "$LIVO_DIR/stop_livo.sh"

# 现有雷达停止脚本最后一行是 echo，额外确认目标会话确实消失。
if ! "$DRY_RUN"; then
    if ! command -v tmux >/dev/null; then
        echo '缺少 tmux，无法确认导航和雷达会话是否关闭。' >&2
        FAILED=1
    else
        for session in "mppi_nav_${NAV_PROFILE}" livo_system; do
            if tmux has-session -t "=$session" 2>/dev/null; then
                echo "关闭失败：$session 仍在运行。" >&2
                FAILED=1
            fi
        done
    fi
fi

if "$DRY_RUN"; then
    echo '预览结束：未关闭任何进程或容器。'
elif (( FAILED )); then
    echo '部分组件关闭失败，请检查上方错误。' >&2
else
    echo '导航、高程图容器、雷达与定位已关闭，对应终端自动退出。'
fi
exit "$FAILED"
