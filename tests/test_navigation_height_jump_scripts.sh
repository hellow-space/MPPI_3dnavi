#!/usr/bin/env bash

set -euo pipefail

PROJECT_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# 直接验证全栈入口使用的导航步骤，避免启动雷达和 Docker。
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=0
unset FASTRTPS_DEFAULT_PROFILES_FILE SKIP_DEFAULT_XML
start_navigation() {
    bash -euo pipefail -c '
        source "$1"
        start_navigation_session height_jump "$2"
    ' bash "$PROJECT_ROOT/scripts/lib/navigation_session.bash" "$1"
}

stop_navigation() {
    bash -euo pipefail -c '
        source "$1"
        stop_navigation_session height_jump
    ' bash "$PROJECT_ROOT/scripts/lib/navigation_session.bash"
}

FAKE_BIN=$(mktemp -d)
CALL_LOG=$(mktemp)
SPACED_ROOT=$(mktemp -d "/tmp/mppi height jump test.XXXXXX")

cleanup() {
    rm -rf "$FAKE_BIN"
    rm -rf "$SPACED_ROOT"
    rm -f "$CALL_LOG"
}
trap cleanup EXIT

cat > "$FAKE_BIN/tmux" <<'EOF'
#!/usr/bin/env bash
{
    printf 'tmux'
    printf ' %q' "$@"
    printf '\n'
} >> "$FAKE_CALL_LOG"

case "${1:-}" in
    has-session)
        exit "${FAKE_TMUX_HAS_SESSION_EXIT:-1}"
        ;;
    send-keys)
        exit "${FAKE_TMUX_SEND_KEYS_EXIT:-0}"
        ;;
    kill-session)
        exit "${FAKE_TMUX_KILL_SESSION_EXIT:-0}"
        ;;
    list-panes)
        printf '%%0\n%%1\n%%2\n'
        ;;
esac
EOF

cat > "$FAKE_BIN/gnome-terminal" <<'EOF'
#!/usr/bin/env bash
{
    printf 'gnome-terminal'
    printf ' %q' "$@"
    printf '\n'
} >> "$FAKE_CALL_LOG"
EOF

cat > "$FAKE_BIN/sleep" <<'EOF'
#!/usr/bin/env bash
{
    printf 'sleep'
    printf ' %q' "$@"
    printf '\n'
} >> "$FAKE_CALL_LOG"
EOF

chmod +x "$FAKE_BIN/tmux" "$FAKE_BIN/gnome-terminal" "$FAKE_BIN/sleep"

assert_log_contains() {
    local expected=$1
    if ! grep -Fq -- "$expected" "$CALL_LOG"; then
        printf 'FAIL: expected command log to contain: %s\n' "$expected" >&2
        printf '%s\n' '--- command log ---' >&2
        cat "$CALL_LOG" >&2
        exit 1
    fi
}

assert_log_not_contains() {
    local unexpected=$1
    if grep -Fq -- "$unexpected" "$CALL_LOG"; then
        printf 'FAIL: expected command log not to contain: %s\n' "$unexpected" >&2
        printf '%s\n' '--- command log ---' >&2
        cat "$CALL_LOG" >&2
        exit 1
    fi
}

assert_log_count() {
    local expected_count=$1
    local pattern=$2
    local actual_count
    actual_count=$(grep -Fc -- "$pattern" "$CALL_LOG" || true)
    if [[ "$actual_count" != "$expected_count" ]]; then
        printf 'FAIL: expected %s occurrences of %s, got %s\n' \
            "$expected_count" "$pattern" "$actual_count" >&2
        cat "$CALL_LOG" >&2
        exit 1
    fi
}

FAKE_CALL_LOG="$CALL_LOG" PATH="$FAKE_BIN:$PATH" \
    start_navigation "$PROJECT_ROOT" > /dev/null

assert_log_contains 'tmux new-session -d -s mppi_nav_height_jump -n main'
assert_log_count 2 'tmux split-window'
expected_setup='source /opt/ros/humble/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=52 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=1 CYCLONEDDS_URI="<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>64</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>"'
printf -v expected_navigation '%q' \
    "$expected_setup && ros2 launch fishbot_navigation2 navigation2.launch.py params_file:=$PROJECT_ROOT/src/fishbot_navigation2/config/nav2_params_height_jump.yaml"
assert_log_count 3 'ROS_DOMAIN_ID=52'
assert_log_not_contains 'ROS_DOMAIN_ID=42'
printf -v expected_guard '%q' "$expected_setup && ros2 run fishbot_navigation2 keep_zero.py"
printf -v expected_initial_pose '%q' \
    "$expected_setup && ros2 run fishbot_navigation2 initial_pose_tf.py"
assert_log_contains \
    "tmux send-keys -t mppi_nav_height_jump:0.0 $expected_navigation C-m"
assert_log_contains \
    "tmux send-keys -t mppi_nav_height_jump:0.1 $expected_guard C-m"
assert_log_contains \
    "tmux send-keys -t mppi_nav_height_jump:0.2 $expected_initial_pose C-m"
assert_log_contains 'gnome-terminal --window --title=MPPI\ Navigation\ HeightJump'

: > "$CALL_LOG"

FAKE_CALL_LOG="$CALL_LOG" PATH="$FAKE_BIN:$PATH" \
    start_navigation "$SPACED_ROOT" > /dev/null

printf -v quoted_spaced_root '%q' "$SPACED_ROOT"
printf -v expected_spaced_cd '%q' "cd $quoted_spaced_root"
assert_log_contains \
    "tmux send-keys -t mppi_nav_height_jump:0.0 $expected_spaced_cd C-m"
assert_log_contains "$expected_initial_pose"

: > "$CALL_LOG"

FAKE_CALL_LOG="$CALL_LOG" FAKE_TMUX_HAS_SESSION_EXIT=0 PATH="$FAKE_BIN:$PATH" \
    start_navigation "$PROJECT_ROOT" > /dev/null

assert_log_contains \
    'tmux list-panes -s -t mppi_nav_height_jump -F \#\{pane_id\}'
assert_log_count 3 'tmux send-keys -t %'
assert_log_contains 'sleep 2'
assert_log_contains 'tmux kill-session -t mppi_nav_height_jump'
assert_log_contains 'tmux new-session -d -s mppi_nav_height_jump -n main'

: > "$CALL_LOG"

start_failure_output=$(mktemp)
if FAKE_CALL_LOG="$CALL_LOG" FAKE_TMUX_HAS_SESSION_EXIT=0 \
    FAKE_TMUX_KILL_SESSION_EXIT=1 PATH="$FAKE_BIN:$PATH" \
    start_navigation "$PROJECT_ROOT" \
        > /dev/null 2> "$start_failure_output"; then
    printf 'FAIL: repeated start should fail when the old session cannot be closed\n' >&2
    exit 1
fi
if ! grep -Fq -- '关闭失败' "$start_failure_output"; then
    printf 'FAIL: repeated start failure should explain that shutdown failed\n' >&2
    cat "$start_failure_output" >&2
    exit 1
fi
rm -f "$start_failure_output"
assert_log_not_contains 'tmux new-session'

: > "$CALL_LOG"

FAKE_CALL_LOG="$CALL_LOG" FAKE_TMUX_HAS_SESSION_EXIT=0 PATH="$FAKE_BIN:$PATH" \
    stop_navigation > /dev/null

assert_log_contains \
    'tmux list-panes -s -t mppi_nav_height_jump -F \#\{pane_id\}'
assert_log_count 3 'tmux send-keys -t %'
assert_log_contains 'tmux kill-session -t mppi_nav_height_jump'

: > "$CALL_LOG"

FAKE_CALL_LOG="$CALL_LOG" FAKE_TMUX_HAS_SESSION_EXIT=0 \
    FAKE_TMUX_SEND_KEYS_EXIT=1 PATH="$FAKE_BIN:$PATH" \
    stop_navigation > /dev/null

assert_log_contains 'tmux kill-session -t mppi_nav_height_jump'

: > "$CALL_LOG"

stop_output=$(mktemp)
FAKE_CALL_LOG="$CALL_LOG" PATH="$FAKE_BIN:$PATH" \
    stop_navigation > "$stop_output"

if ! grep -Fq -- '当前没有运行' "$stop_output"; then
    printf 'FAIL: stopping an absent session should report that it is not running\n' >&2
    cat "$stop_output" >&2
    exit 1
fi
rm -f "$stop_output"
assert_log_not_contains 'tmux kill-session'

printf 'PASS: HeightJump navigation start/stop scripts\n'
