# 普通版和计时版共用的命令预览、高程图启动和停止错误处理。
run() {
    if "$DRY_RUN"; then
        printf '[预览] '
        printf '%q ' "$@"
        printf '\n'
    else
        "$@"
    fi
}

run_stop() {
    if ! run "$@"; then
        echo '本步骤关闭失败，继续关闭其余组件。' >&2
        FAILED=1
    fi
}

start_elevation() {
    echo '[2/3] 启动高程图（独立 Elevation Map 窗口）'
    run bash -c 'docker start elevation_env >/dev/null'
    launch_elevation_terminal
    run sleep "$ELEVATION_WAIT_SECONDS"
}

launch_elevation_terminal() {
    local elevation_command
    elevation_command=$(cat <<COMMAND
# 直接让 Docker 客户端接管终端；停止容器后进程退出，窗口随之关闭。
exec docker exec -it elevation_env bash -lc '
cd /root/elevation_map &&
source /opt/ros/humble/setup.bash &&
source install/setup.bash &&
${MPPI_ROS_SETUP:?} &&
exec ros2 launch elevation_mapping_cupy raw_elevation.launch.py
'
COMMAND
    )
    run gnome-terminal --window --title='Elevation Map' -- bash -c "$elevation_command"
}
