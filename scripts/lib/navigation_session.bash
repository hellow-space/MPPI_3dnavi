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

    local session_target="$session"
    local created_token=""
    if [[ "${MPPI_NAV_CTL_NO_REPLACE:-0}" == "1" ]]; then
        if tmux has-session -t "=$session" 2>/dev/null; then
            echo "拒绝启动：同名会话 $session 已存在，不自动替换外部会话。" >&2
            return 1
        fi
        created_token=$(tmux new-session -d -s "$session" -n main -P -F '#{session_id}:#{session_created}') || return 1
        if [[ -z "$created_token" || "$created_token" != *:* ]]; then
            echo "创建会话 $session 失败：未返回实例 token。" >&2
            return 1
        fi
        session_target="${created_token%%:*}"
        if [[ -n "${MPPI_NAV_CTL_RUN_ID:-}" ]]; then
            tmux set-environment -t "$session_target" MPPI_NAV_CTL_RUN_ID "$MPPI_NAV_CTL_RUN_ID" || true
        fi
        echo "MPPI_CREATED_SESSION_TOKEN=${created_token}"
    else
        if tmux has-session -t "$session" 2>/dev/null; then
            echo "发现旧的 $session，正在关闭..."
            close_navigation_session "$session" || return 1
        fi
        tmux new-session -d -s "$session" -n main
    fi

    tmux set-option -t "$session_target" mouse on
    tmux set-option -t "$session_target" pane-border-status top
    tmux set-option -t "$session_target" pane-border-format \
        ' #{pane_index} | #{pane_title} '

    tmux split-window -h -t "${session_target}:0.0"
    if [[ $profile == with_tf ]]; then
        tmux split-window -v -t "${session_target}:0.0"
    fi
    tmux split-window -v -t "${session_target}:0.1"
    tmux select-layout -t "${session_target}:0" tiled

    local ros_env_prefix="source /opt/ros/humble/setup.bash && source install/setup.bash"
    if [[ -n "${ROS_DOMAIN_ID:-}" ]]; then
        ros_env_prefix+=" && export ROS_DOMAIN_ID=$(printf '%q' "$ROS_DOMAIN_ID")"
    fi
    if [[ -n "${RMW_IMPLEMENTATION:-}" ]]; then
        ros_env_prefix+=" && export RMW_IMPLEMENTATION=$(printf '%q' "$RMW_IMPLEMENTATION")"
    fi
    if [[ -n "${ROS_LOCALHOST_ONLY:-}" ]]; then
        ros_env_prefix+=" && export ROS_LOCALHOST_ONLY=$(printf '%q' "$ROS_LOCALHOST_ONLY")"
    fi
    if [[ -n "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ]]; then
        ros_env_prefix+=" && export FASTRTPS_DEFAULT_PROFILES_FILE=$(printf '%q' "$FASTRTPS_DEFAULT_PROFILES_FILE")"
    fi
    if [[ -n "${SKIP_DEFAULT_XML:-}" ]]; then
        ros_env_prefix+=" && export SKIP_DEFAULT_XML=$(printf '%q' "$SKIP_DEFAULT_XML")"
    fi

    # pane 0：Nav2
    tmux select-pane -t "${session_target}:0.0" -T "Navigation ${label}"
    tmux send-keys -t "${session_target}:0.0" "cd $quoted_root" C-m
    tmux send-keys -t "${session_target}:0.0" "$ros_env_prefix" C-m
    tmux send-keys -t "${session_target}:0.0" \
        "ros2 launch fishbot_navigation2 ${launch_file} params_file:=$quoted_root/src/fishbot_navigation2/config/${params_file}" C-m

    local nodes=(keep_zero initial_pose_tf)
    if [[ $profile == with_tf ]]; then
        nodes+=(scan_level_tf)
    fi
    local index node pane
    for index in "${!nodes[@]}"; do
        node=${nodes[index]}
        pane="${session_target}:0.$((index + 1))"
        tmux select-pane -t "$pane" -T "$node"
        tmux send-keys -t "$pane" "cd $quoted_root" C-m
        tmux send-keys -t "$pane" "$ros_env_prefix && ros2 run fishbot_navigation2 $node.py" C-m
    done

    tmux select-pane -t "${session_target}:0.0"

    if [[ "${MPPI_NAV_CTL_HEADLESS:-0}" != "1" ]]; then
        gnome-terminal --window \
            --title="MPPI Navigation ${label}" \
            -- bash -lc "tmux attach-session -t ${session_target}"
    fi
}
