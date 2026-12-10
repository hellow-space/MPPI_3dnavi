#!/usr/bin/env bash

# 计时版：沿用 start_all_height_jump.sh 三阶段流程，FAST-LIVO2 使用独立诊断安装。
# 使用：./scripts/start_all_height_jump_timing.sh [--dry-run]
# 调整等待时间：LIVO_WAIT_SECONDS=10 ELEVATION_WAIT_SECONDS=10 ./scripts/start_all_height_jump_timing.sh
# 等待时间仅用于错开启动，不代表节点已经就绪。
set -eo pipefail

PROJECT_ROOT="${MPPI_PROJECT_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
SESSION=livo_system_timing
DIAG_PREFIX="${MPPI_FASTLIVO_TIMING_PREFIX:-/home/nvidia/.cache/fastlivo_timing_install/on_optimized_0b4da33}"
EXPECTED_SOURCE_COMMIT=0b4da33843cd74593fc5df0dafc9fc848ece343a
TIMING_ROOT=${FASTLIVO_TIMING_DIR:-/home/nvidia/fastlivo_timing}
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

# 外部直接执行时先经由 nav_ctl 统一仲裁（避免绕过状态锁与 GID 唯一发布权检查）；
# 当由 StackManager 作为子后端拉起时（MPPI_NAV_CTL_INTERNAL_BACKEND=1），直接执行底层流程避免父子重复取锁。
if ! "$DRY_RUN" && [[ "${MPPI_NAV_CTL_INTERNAL_BACKEND:-0}" != "1" ]]; then
    exec "$PROJECT_ROOT/scripts/nav_ctl.sh" start height_jump --livo timing \
        --livo-wait "$LIVO_WAIT_SECONDS" \
        --elevation-wait "$ELEVATION_WAIT_SECONDS"
fi

for dependency in gnome-terminal tmux docker; do
    command -v "$dependency" >/dev/null || { echo "缺少命令：$dependency" >&2; exit 1; }
done
for file in /opt/ros/humble/setup.bash "$PROJECT_ROOT/install/setup.bash" \
    "$DIAG_PREFIX/share/fast_livo/launch/nav_test.py" \
    "$DIAG_PREFIX/share/fast_livo/config/nav_test.yaml" \
    "$DIAG_PREFIX/share/fast_livo/FASTLIVO_BUILD_ID" \
    "$PROJECT_ROOT/scripts/lib/navigation_session.bash"; do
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

# 在任何启动操作前检查，避免原版脚本直接杀旧会话的行为。
if ! "$DRY_RUN"; then
    for session in livo_system livo_system_timing mppi_nav_height_jump; do
        if tmux has-session -t "=$session" 2>/dev/null; then
            echo "已有会话 $session。请先运行对应停止脚本（计时版用 stop_all_height_jump_timing.sh）。" >&2
            exit 1
        fi
    done
    if pgrep -f '(^|/)fastlivo_mapping([[:space:]]|$)' >/dev/null; then
        echo '已有 FAST-LIVO2 进程，请先结束旧定位再启动计时版。' >&2
        exit 1
    fi
fi
DIAG_EXE="$DIAG_PREFIX/lib/fast_livo/fastlivo_mapping"
if [[ ! -x $DIAG_EXE ]] || ! grep -a -q 'FASTLIVO_TIMING_DIR' "$DIAG_EXE"; then
    echo "缺少带计时代码的可执行文件：$DIAG_EXE" >&2
    exit 1
fi
BUILD_ID_FILE="$DIAG_PREFIX/share/fast_livo/FASTLIVO_BUILD_ID"
CONFIG_FILE="$DIAG_PREFIX/share/fast_livo/config/nav_test.yaml"
LAUNCH_FILE="$DIAG_PREFIX/share/fast_livo/launch/nav_test.py"
for expected_id in \
    "source_commit=$EXPECTED_SOURCE_COMMIT" \
    'diagnostics=ON' \
    'openmp_threads=8' \
    'filter_size_surf=0.15'; do
    if ! grep -Fqx "$expected_id" "$BUILD_ID_FILE"; then
        echo "FAST-LIVO2 安装身份不匹配：$expected_id" >&2
        exit 1
    fi
done
EXPECTED_BINARY_SHA=$(awk -F= '$1 == "binary_sha256" { print $2 }' "$BUILD_ID_FILE")
EXPECTED_CONFIG_SHA=$(awk -F= '$1 == "config_sha256" { print $2 }' "$BUILD_ID_FILE")
EXPECTED_LAUNCH_SHA=$(awk -F= '$1 == "launch_sha256" { print $2 }' "$BUILD_ID_FILE")
ACTUAL_BINARY_SHA=$(sha256sum "$DIAG_EXE" | awk '{ print $1 }')
ACTUAL_CONFIG_SHA=$(sha256sum "$CONFIG_FILE" | awk '{ print $1 }')
ACTUAL_LAUNCH_SHA=$(sha256sum "$LAUNCH_FILE" | awk '{ print $1 }')
if [[ $ACTUAL_BINARY_SHA != "$EXPECTED_BINARY_SHA" || \
      $ACTUAL_CONFIG_SHA != "$EXPECTED_CONFIG_SHA" || \
      $ACTUAL_LAUNCH_SHA != "$EXPECTED_LAUNCH_SHA" ]]; then
    echo 'FAST-LIVO2 二进制、配置或 launch 文件与已登记安装不一致。' >&2
    exit 1
fi
echo "FAST-LIVO2 构建：source=$EXPECTED_SOURCE_COMMIT OpenMP=8 filter_size_surf=0.15 sha256=$ACTUAL_BINARY_SHA"
if ! "$DRY_RUN"; then
    selected_prefix=$(
        source /home/nvidia/wsnew/ws_livox/install/setup.bash
        export AMENT_PREFIX_PATH="$DIAG_PREFIX:${AMENT_PREFIX_PATH:-}"
        ros2 pkg prefix fast_livo
    )
    if [[ $selected_prefix != "$DIAG_PREFIX" ]]; then
        echo "诊断包路径不匹配：$selected_prefix" >&2
        exit 1
    fi
    mkdir -p -- "$TIMING_ROOT"
    RUN_DIR=$(mktemp -d "$TIMING_ROOT/session_$(date +%Y%m%d_%H%M%S).XXXXXX")
else
    RUN_DIR="$TIMING_ROOT/session_PREVIEW"
fi
# 使用绝对路径，窗格切换工作目录后仍然写入同一实验目录。
if ! "$DRY_RUN"; then RUN_DIR=$(realpath -- "$RUN_DIR"); fi
echo "计时版安装：$DIAG_PREFIX"
echo "本次计时目录：$RUN_DIR（节点在其中创建 run_*/events.csv）"

# 现有 tmux 服务端可能保留旧环境；各个进程在自身命令中明确设置 ROS 参数。
# exec + remain-on-exit 让 stop 脚本可以确认窗格内 launch 真正退出。
COMMON_ENV='source /opt/ros/humble/setup.bash && source /home/nvidia/wsnew/ws_livox/install/setup.bash && export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp'
DRIVER_BODY="$COMMON_ENV"' && cd /home/nvidia/wsnew/ws_livox && exec ros2 launch livox_ros_driver2 msg_MID360_launch.py'
LIO_BODY="$COMMON_ENV"' && export AMENT_PREFIX_PATH="$1:${AMENT_PREFIX_PATH:-}" FASTLIVO_TIMING_DIR="$2" && cd /home/nvidia/wsnew/ws_livox && test "$(ros2 pkg prefix fast_livo)" = "$1" && exec ros2 launch fast_livo nav_test.py'
PCL_BODY='source /opt/ros/humble/setup.bash && cd /home/nvidia/MPPI_3dnavi && source install/setup.bash && export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && exec ros2 launch fishbot_navigation2 pcl_to_scan.launch.py'
printf -v DRIVER_COMMAND '%q ' bash -c "$DRIVER_BODY"
printf -v LIO_COMMAND '%q ' bash -c "$LIO_BODY" bash "$DIAG_PREFIX" "$RUN_DIR"
printf -v PCL_COMMAND '%q ' bash -c "$PCL_BODY"

echo '[1/3] 启动雷达与计时版定位（LIVO TIMING 窗口）'
if "$DRY_RUN"; then
    run tmux new-session -d -s "$SESSION" -n main
    LIVO_TARGET="$SESSION"
else
    CREATED_LIVO_TOKEN=$(tmux new-session -d -s "$SESSION" -n main -P -F '#{session_id}:#{session_created}') || exit 1
    LIVO_TARGET="${CREATED_LIVO_TOKEN%%:*}"
    if [[ -n "${MPPI_NAV_CTL_RUN_ID:-}" ]]; then
        tmux set-environment -t "$LIVO_TARGET" MPPI_NAV_CTL_RUN_ID "$MPPI_NAV_CTL_RUN_ID" || true
    fi
    echo "MPPI_CREATED_LIVO_TOKEN=${CREATED_LIVO_TOKEN}"
fi
run tmux set-option -w -t "${LIVO_TARGET}:0" remain-on-exit on
run tmux set-option -t "$LIVO_TARGET" mouse on
run tmux set-option -t "$LIVO_TARGET" pane-border-status top
run tmux set-option -t "$LIVO_TARGET" pane-border-format ' #{pane_index} | #{pane_title} '
run tmux set-environment -t "$LIVO_TARGET" FASTLIVO_TIMING_DIR "$RUN_DIR"
run tmux split-window -h -t "${LIVO_TARGET}:0.0"
run tmux split-window -v -t "${LIVO_TARGET}:0.1"
run tmux select-pane -t "${LIVO_TARGET}:0.0" -T 'Livox Driver'
run tmux select-pane -t "${LIVO_TARGET}:0.1" -T 'FAST-LIVO2 TIMING'
run tmux select-pane -t "${LIVO_TARGET}:0.2" -T 'PCL'
run tmux respawn-pane -k -t "${LIVO_TARGET}:0.0" "$DRIVER_COMMAND"
run sleep 2
run tmux respawn-pane -k -t "${LIVO_TARGET}:0.1" "$LIO_COMMAND"
run sleep 2
run tmux respawn-pane -k -t "${LIVO_TARGET}:0.2" "$PCL_COMMAND"
if [[ "${MPPI_NAV_CTL_HEADLESS:-0}" != "1" ]]; then
    run gnome-terminal --window --title='LIVO TIMING' -- bash -c "tmux attach-session -t $LIVO_TARGET"
fi
run sleep "$LIVO_WAIT_SECONDS"

if "$DRY_RUN"; then
    start_elevation
else
    echo '[2/3] 独占启动高程图容器（Docker Engine API 204/304 原子校验）'
    set +e
    CREATED_ELEV_LINE=$(
        PYTHONPATH="$PROJECT_ROOT/scripts${PYTHONPATH:+:$PYTHONPATH}" \
        python3 -m nav_ctl.cli --project-root "$PROJECT_ROOT" _docker-start-exclusive elevation_env
    )
    ELEV_RC=$?
    set -e
    if [[ -n "$CREATED_ELEV_LINE" ]]; then
        echo "$CREATED_ELEV_LINE"
    fi
    if (( ELEV_RC != 0 )); then
        exit "$ELEV_RC"
    fi
    if [[ "${MPPI_NAV_CTL_HEADLESS:-0}" != "1" ]]; then
        elevation_command=$(cat <<'COMMAND'
exec docker exec -it elevation_env bash -lc '
cd /root/elevation_map &&
source /opt/ros/humble/setup.bash &&
source install/setup.bash &&
export ROS_DOMAIN_ID=42 &&
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp &&
exec ros2 launch elevation_mapping_cupy raw_elevation.launch.py
'
COMMAND
        )
        gnome-terminal --window --title='Elevation Map' -- bash -c "$elevation_command"
    fi
    sleep "$ELEVATION_WAIT_SECONDS"
fi

if ! "$DRY_RUN"; then
    tmux set-environment -g ROS_DOMAIN_ID "$ROS_DOMAIN_ID"
    tmux set-environment -g RMW_IMPLEMENTATION "$RMW_IMPLEMENTATION"
fi
echo '[3/3] 启动 HeightJump 导航（独立导航窗口）'
MPPI_NAV_CTL_NO_REPLACE=1 run start_navigation_session height_jump "$PROJECT_ROOT"

if "$DRY_RUN"; then
    echo '预览结束：未启动雷达、容器或导航。'
else
    echo '三阶段启动命令已执行，请在各自终端查看节点日志。'
    echo '停止请用：./scripts/stop_all_height_jump_timing.sh'
fi
