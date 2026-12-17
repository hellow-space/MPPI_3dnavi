# 调用入口传入录制模式和保存目录。
PROFILE=$1
OUT_ROOT=$2
source "$(dirname -- "${BASH_SOURCE[0]}")/../../../scripts/lib/ros_network.bash" navigation
STAMP="$(date +'%Y-%m-%d_%H-%M-%S')"
OUT_DIR="${OUT_ROOT}/nav_baseline_${STAMP}"

mkdir -p "$OUT_ROOT"

TOPICS=(
  /tf
  /tf_static
  /aft_mapped_to_init
  /path
  /amcl_pose
  /command/cmd_twist
  /cmd_vel
  /goal_pose
  /plan
  /transformed_global_plan
  /trajectories
)

if [[ $PROFILE == standard ]]; then
  TOPICS=(/map "${TOPICS[@]}" /local_costmap/costmap /global_costmap/costmap)
  if ros2 topic list | grep -Fxq "/navigate_to_pose/_action/status"; then
    TOPICS+=(/navigate_to_pose/_action/status)
  fi
fi

echo "=========================================="
echo " NAVIGATION EXPERIMENT RECORDING"
echo "=========================================="
echo "Output: $OUT_DIR"
printf '  %s\n' "${TOPICS[@]}"
echo
echo "Start one navigation task per bag."
echo "After arrival press Ctrl-C once."
echo "=========================================="

ros2 bag record --output "$OUT_DIR" "${TOPICS[@]}"
