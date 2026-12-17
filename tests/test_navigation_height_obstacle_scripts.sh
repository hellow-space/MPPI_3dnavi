#!/usr/bin/env bash

set -euo pipefail

PROJECT_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
FAKE_BIN=$(mktemp -d)
CALL_LOG=$(mktemp)

cleanup() {
    rm -rf "$FAKE_BIN"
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
    has-session) exit "${FAKE_TMUX_HAS_SESSION_EXIT:-1}" ;;
    list-panes) printf '%%0\n%%1\n%%2\n' ;;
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
exit 0
EOF
chmod +x "$FAKE_BIN/tmux" "$FAKE_BIN/gnome-terminal" "$FAKE_BIN/sleep"

ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0 CYCLONEDDS_URI=file:///wifi.xml RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
FAKE_CALL_LOG="$CALL_LOG" PATH="$FAKE_BIN:$PATH" \
    bash -euc 'source "$1"; start_navigation_session height_obstacle "$2"' bash "$PROJECT_ROOT/scripts/lib/navigation_session.bash" "$PROJECT_ROOT" >/dev/null

grep -Fq -- 'tmux new-session -d -s mppi_nav_height_obstacle -n main' "$CALL_LOG"
grep -Fq -- 'nav2_params_height_obstacle.yaml' "$CALL_LOG"
grep -Fq -- 'ros2\ run\ fishbot_navigation2\ keep_zero.py' "$CALL_LOG"
grep -Fq -- 'initial_pose_tf.py' "$CALL_LOG"
[[ $(grep -c 'ROS_DOMAIN_ID=52.*ros2' "$CALL_LOG") == 3 ]]
[[ $(grep -c 'ROS_LOCALHOST_ONLY=1.*ros2' "$CALL_LOG") == 3 ]]
[[ $(grep -c 'RMW_IMPLEMENTATION=rmw_cyclonedds_cpp.*ros2' "$CALL_LOG") == 3 ]]
[[ $(grep -Fc 'MaxAutoParticipantIndex' "$CALL_LOG") == 3 ]]
! grep -Fq 'wifi.xml' "$CALL_LOG"
! grep -Fq 'ROS_DOMAIN_ID=42' "$CALL_LOG"

: > "$CALL_LOG"
FAKE_CALL_LOG="$CALL_LOG" FAKE_TMUX_HAS_SESSION_EXIT=0 PATH="$FAKE_BIN:$PATH" \
    bash -euc 'source "$1"; stop_navigation_session height_obstacle' bash "$PROJECT_ROOT/scripts/lib/navigation_session.bash" >/dev/null
grep -Fq -- 'tmux kill-session -t mppi_nav_height_obstacle' "$CALL_LOG"

printf 'PASS: HeightObstacle navigation start/stop scripts\n'
