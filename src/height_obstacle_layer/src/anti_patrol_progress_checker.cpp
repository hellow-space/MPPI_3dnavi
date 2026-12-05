#include "height_obstacle_layer/anti_patrol_progress_checker.hpp"

#include <cmath>
#include <stdexcept>

#include <pluginlib/class_list_macros.hpp>

namespace height_obstacle_layer
{
namespace
{

double readDoubleParam(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & full_name,
  const double default_value)
{
  if (!node->has_parameter(full_name)) {
    node->declare_parameter(full_name, rclcpp::ParameterValue(default_value));
  }
  double value = default_value;
  node->get_parameter(full_name, value);
  return value;
}

}  // namespace

void AntiPatrolProgressChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name)
{
  const auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("AntiPatrolProgressChecker parent node expired");
  }
  clock_ = node->get_clock();
  logger_ = node->get_logger();

  required_movement_radius_ = readDoubleParam(
    node, plugin_name + ".required_movement_radius", 0.25);
  movement_time_allowance_ = readDoubleParam(
    node, plugin_name + ".movement_time_allowance", 6.0);
  novelty_radius_ = readDoubleParam(
    node, plugin_name + ".novelty_radius", 0.60);
  patrol_time_allowance_ = readDoubleParam(
    node, plugin_name + ".patrol_time_allowance", 8.5);

  if (!std::isfinite(required_movement_radius_) || required_movement_radius_ < 0.0 ||
    !std::isfinite(movement_time_allowance_) || movement_time_allowance_ <= 0.0 ||
    !std::isfinite(novelty_radius_) || novelty_radius_ < 0.0 ||
    !std::isfinite(patrol_time_allowance_))
  {
    throw std::invalid_argument(
            "AntiPatrolProgressChecker requires finite non-negative radii and positive "
            "movement_time_allowance");
  }

  reset();
  RCLCPP_INFO(
    logger_,
    "AntiPatrolProgressChecker: required_movement_radius=%.2f movement_time_allowance=%.1f "
    "novelty_radius=%.2f patrol_time_allowance=%.1f",
    required_movement_radius_, movement_time_allowance_,
    novelty_radius_, patrol_time_allowance_);
}

bool AntiPatrolProgressChecker::check(geometry_msgs::msg::PoseStamped & current_pose)
{
  if (!clock_) {
    return false;
  }
  return checkAt(
    current_pose.pose.position.x,
    current_pose.pose.position.y,
    clock_->now().seconds());
}

void AntiPatrolProgressChecker::reset()
{
  baseline_set_ = false;
  baseline_pose_ = Point2D{};
  baseline_time_sec_ = 0.0;
  breadcrumbs_.clear();
  last_novel_time_sec_ = 0.0;
}

bool AntiPatrolProgressChecker::checkAt(
  const double x, const double y, const double now_sec)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(now_sec)) {
    return false;
  }

  // Initialize on first call or safely recover from backwards clock jump.
  if (!baseline_set_ || now_sec < baseline_time_sec_ || now_sec < last_novel_time_sec_) {
    baseline_set_ = true;
    baseline_pose_ = {x, y};
    baseline_time_sec_ = now_sec;
    breadcrumbs_.clear();
    breadcrumbs_.push_back({x, y});
    last_novel_time_sec_ = now_sec;
    return true;
  }

  // 1. Standard local displacement stall check (identical semantics to SimpleProgressChecker).
  const double dist_from_baseline = std::hypot(x - baseline_pose_.x, y - baseline_pose_.y);
  if (dist_from_baseline > required_movement_radius_) {
    baseline_pose_ = {x, y};
    baseline_time_sec_ = now_sec;
  } else if ((now_sec - baseline_time_sec_) > movement_time_allowance_) {
    if (clock_) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 2000,
        "AntiPatrolProgressChecker: failed to move %.2fm within %.1fs",
        required_movement_radius_, movement_time_allowance_);
    }
    return false;
  }

  // 2. Anti-patrol exploration novelty check (disabled when patrol_time_allowance_ <= 0).
  if (patrol_time_allowance_ > 0.0 && novelty_radius_ > 0.0) {
    const double novelty_sq = novelty_radius_ * novelty_radius_;
    bool is_novel = true;
    for (const auto & visited : breadcrumbs_) {
      const double dx = x - visited.x;
      const double dy = y - visited.y;
      if ((dx * dx + dy * dy) <= novelty_sq) {
        is_novel = false;
        break;
      }
    }
    if (is_novel) {
      if (breadcrumbs_.size() >= kMaxBreadcrumbs) {
        breadcrumbs_.pop_front();
      }
      breadcrumbs_.push_back({x, y});
      last_novel_time_sec_ = now_sec;
    } else if ((now_sec - last_novel_time_sec_) > patrol_time_allowance_) {
      if (clock_) {
        RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 2000,
          "AntiPatrolProgressChecker: patrolled visited space for %.1fs without exploring >%.2fm new area",
          now_sec - last_novel_time_sec_, novelty_radius_);
      }
      return false;
    }
  }

  return true;
}

}  // namespace height_obstacle_layer

PLUGINLIB_EXPORT_CLASS(
  height_obstacle_layer::AntiPatrolProgressChecker,
  nav2_core::ProgressChecker)
