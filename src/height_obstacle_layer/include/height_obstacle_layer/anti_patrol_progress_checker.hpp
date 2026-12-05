#pragma once

#include <deque>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_core/progress_checker.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace height_obstacle_layer
{

/**
 * @brief Nav2 ProgressChecker combining standard local displacement stall detection
 *        with anti-patrol exploration novelty detection.
 *
 * Standard SimpleProgressChecker resets its baseline whenever the robot moves by
 * required_movement_radius, which allows indefinite back-and-forth patrolling along
 * an uncrossable barrier (e.g. a wide occluded cliff or unmapped wall). This checker
 * additionally records visited breadcrumb poses spaced by novelty_radius and reports
 * lack of progress if the robot spends more than patrol_time_allowance revisiting
 * already-visited space without exploring new territory.
 */
class AntiPatrolProgressChecker : public nav2_core::ProgressChecker
{
public:
  AntiPatrolProgressChecker() = default;
  ~AntiPatrolProgressChecker() override = default;

  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name) override;

  bool check(geometry_msgs::msg::PoseStamped & current_pose) override;

  void reset() override;

  /// Deterministic helper used by check() and unit tests.
  bool checkAt(double x, double y, double now_sec);

private:
  struct Point2D
  {
    double x{0.0};
    double y{0.0};
  };

  static constexpr std::size_t kMaxBreadcrumbs = 2000;

  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("AntiPatrolProgressChecker")};

  double required_movement_radius_{0.25};
  double movement_time_allowance_{6.0};
  double novelty_radius_{0.60};
  double patrol_time_allowance_{8.5};

  bool baseline_set_{false};
  Point2D baseline_pose_{};
  double baseline_time_sec_{0.0};

  std::deque<Point2D> breadcrumbs_;
  double last_novel_time_sec_{0.0};
};

}  // namespace height_obstacle_layer
