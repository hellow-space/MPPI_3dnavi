close_navigation_session() {
    local session=$1 pane
    while read -r pane; do
        tmux send-keys -t "$pane" C-c 2>/dev/null || true
    done < <(tmux list-panes -s -t "$session" -F '#{pane_id}' 2>/dev/null || true)
    sleep 2
    if ! tmux kill-session -t "$session" 2>/dev/null &&
        tmux has-session -t "$session" 2>/dev/null; then
        echo "关闭失败：$session 仍在运行" >&2
        return 1
    fi
}

stop_navigation_session() {
    local session="mppi_nav_$1"
    if ! tmux has-session -t "$session" 2>/dev/null; then
        echo "$session 当前没有运行"
        return 0
    fi
    echo "正在关闭导航会话 $session..."
    close_navigation_session "$session" || return 1
    echo "已关闭"
}

start_navigation_session() {
    local profile=$1 project_root=$2 session="mppi_nav_$1"
    local label params_file launch_file=navigation2.launch.py quoted_root
    case "$profile" in
        height_jump)     label=HeightJump; params_file=nav2_params_height_jump.yaml ;;
        height_obstacle) label=HeightObstacle; params_file=nav2_params_height_obstacle.yaml ;;
        with_tf)         label="+ TF"; params_file=2d_params.yaml ;;
        draw_path)
            label="Draw Path"
            launch_file=navigation_draw_path.launch.py
            params_file=${3-nav2_params_height_obstacle.yaml}
            if [[ ! "$params_file" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*\.yaml$ ||
                  "$params_file" == *..* || ! -f "$project_root/src/fishbot_navigation2/config/$params_file" ]]; then
                echo "需要 config 目录中已有的 YAML 文件名：$params_file" >&2
                return 1
            fi
            ;;
        *) echo "未知导航模式：$profile" >&2; return 1 ;;
    esac
    printf -v quoted_root '%q' "$project_root"

    if tmux has-session -t "$session" 2>/dev/null; then
        echo "发现旧的 $session，正在关闭..."
        close_navigation_session "$session" || return 1
    fi

    tmux new-session -d -s "$session" -n main
    tmux set-option -t "$session" mouse on
    tmux set-option -t "$session" pane-border-status top
    tmux set-option -t "$session" pane-border-format \
        ' #{pane_index} | #{pane_title} '

    tmux split-window -h -t "$session:0.0"
    if [[ $profile == with_tf ]]; then
        tmux split-window -v -t "$session:0.0"
    fi
    tmux split-window -v -t "$session:0.1"
    tmux select-layout -t "$session:0" tiled

    # pane 0：Nav2
    tmux select-pane -t "$session:0.0" -T "Navigation ${label}"
    tmux send-keys -t "$session:0.0" "cd $quoted_root" C-m
    tmux send-keys -t "$session:0.0" 'source install/setup.bash' C-m
    tmux send-keys -t "$session:0.0" \
        "ros2 launch fishbot_navigation2 ${launch_file} params_file:=$quoted_root/src/fishbot_navigation2/config/${params_file}" C-m

    local nodes=(keep_zero initial_pose_tf)
    if [[ $profile == with_tf ]]; then
        nodes+=(scan_level_tf)
    fi
    local index node pane
    for index in "${!nodes[@]}"; do
        node=${nodes[index]}
        pane="$session:0.$((index + 1))"
        tmux select-pane -t "$pane" -T "$node"
        tmux send-keys -t "$pane" "cd $quoted_root" C-m
        tmux send-keys -t "$pane" "source install/setup.bash && ros2 run fishbot_navigation2 $node.py" C-m
    done

    tmux select-pane -t "$session:0.0"

    gnome-terminal --window \
        --title="MPPI Navigation ${label}" \
        -- bash -lc "tmux attach-session -t $session"
}
