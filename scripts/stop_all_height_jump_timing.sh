#!/usr/bin/env bash

# 配套计时版启动。向 ROS launch 发 Ctrl+C，确认进程退出后才关闭定位会话。
set -uo pipefail
PROJECT_ROOT=/home/nvidia/MPPI_3dnavi
SESSION=livo_system_timing
TIMEOUT=${TIMING_STOP_TIMEOUT_SECONDS:-30}
DRY_RUN=false
FAILED=0
case "${1:-}" in
    '') ;;
    --dry-run) DRY_RUN=true ;;
    *) echo "用法：$0 [--dry-run]" >&2; exit 1 ;;
esac
if (( $# > 1 )) || [[ ! $TIMEOUT =~ ^[0-9]+$ ]]; then
    echo '参数错误；TIMING_STOP_TIMEOUT_SECONDS 必须是非负整数。' >&2
    exit 1
fi
run_stop() {
    if "$DRY_RUN"; then
        printf '[预览] '; printf '%q ' "$@"; printf '\n'
    elif ! "$@"; then
        echo '本步骤关闭失败，继续关闭其余组件。' >&2
        FAILED=1
    fi
}

# 导航与高程图沿用公共名称，先核对归属再执行任何停止动作。
if ! "$DRY_RUN"; then
    if ! command -v tmux >/dev/null; then
        echo '缺少 tmux，无法确认计时会话；未执行停止操作。' >&2
        exit 1
    fi
    if tmux has-session -t '=livo_system' 2>/dev/null; then
        echo '原版 livo_system 正在运行；请用 stop_all_height_jump.sh，计时版未执行停止操作。' >&2
        exit 1
    fi
    if ! tmux has-session -t "=$SESSION" 2>/dev/null; then
        echo "$SESSION 当前没有运行；未停止公共导航或高程图。"
        exit 0
    fi
fi

echo '[1/3] 关闭 HeightJump 导航、keep_zero 和 initial_pose_tf'
run_stop bash "$PROJECT_ROOT/scripts/stop_navigation_height_jump.sh"
echo '[2/3] 关闭高程图及 elevation_env 容器'
run_stop docker stop --timeout 10 elevation_env
echo '[3/3] 正常退出雷达、计时版 FAST-LIVO2 和 PCL，等待 CSV 写完'
if "$DRY_RUN"; then
    echo "[预览] 向 $SESSION 各窗格发送 Ctrl+C，等待最多 $TIMEOUT 秒；退出后关闭会话，超时保留。"
elif ! command -v tmux >/dev/null; then
    echo '缺少 tmux，无法关闭定位会话。' >&2
    FAILED=1
elif tmux has-session -t "=$SESSION" 2>/dev/null; then
    saved_dir=$(tmux show-environment -t "=$SESSION" FASTLIVO_TIMING_DIR 2>/dev/null || true)
    if [[ $saved_dir == FASTLIVO_TIMING_DIR=* ]]; then
        echo "本次计时目录：${saved_dir#*=}"
    fi
    panes=$(tmux list-panes -s -t "=$SESSION" -F '#{pane_id} #{pane_dead}') || exit 1
    while read -r pane dead; do
        if [[ $dead == 0 ]]; then
            run_stop tmux send-keys -t "$pane" C-c
        fi
    done <<< "$panes"
    deadline=$((SECONDS + TIMEOUT))
    while :; do
        if ! tmux has-session -t "=$SESSION" 2>/dev/null; then
            break
        fi
        panes=$(tmux list-panes -s -t "=$SESSION" -F '#{pane_id} #{pane_dead}') || { FAILED=1; break; }
        running=false
        while read -r pane dead; do
            if [[ $dead != 1 ]]; then running=true; fi
        done <<< "$panes"
        if ! "$running"; then
            run_stop tmux kill-session -t "=$SESSION"
            break
        fi
        if (( SECONDS >= deadline )); then
            echo "等待退出超时：未强制关闭 $SESSION，以保留退出和写盘机会。请检查 LIVO TIMING 窗口，稍后再次运行本脚本。" >&2
            FAILED=1
            break
        fi
        sleep 1
    done
else
    echo "$SESSION 当前没有运行。原版 livo_system 请用原停止脚本。"
fi
if "$DRY_RUN"; then
    echo '预览结束：未关闭任何进程或容器。'
elif (( FAILED )); then
    echo '部分组件未能正常关闭，请检查上方提示。' >&2
else
    echo '计时版关闭流程完成；计时 CSV 保留在本次实验目录。'
fi
exit "$FAILED"
