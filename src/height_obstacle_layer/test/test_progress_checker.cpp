#include "height_obstacle_layer/anti_patrol_progress_checker.hpp"

#include <gtest/gtest.h>
#include <nav2_util/lifecycle_node.hpp>

#include <cmath>
#include <limits>
#include <memory>

namespace
{

class ProgressCheckerFixture : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  std::shared_ptr<height_obstacle_layer::AntiPatrolProgressChecker> makeChecker(
    double req_radius = 0.25, double move_allow = 6.0,
    double novelty_radius = 0.60, double patrol_allow = 8.5)
  {
    static int serial = 0;
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      rclcpp::Parameter("progress_checker.required_movement_radius", req_radius),
      rclcpp::Parameter("progress_checker.movement_time_allowance", move_allow),
      rclcpp::Parameter("progress_checker.novelty_radius", novelty_radius),
      rclcpp::Parameter("progress_checker.patrol_time_allowance", patrol_allow),
    });
    node_ = std::make_shared<nav2_util::LifecycleNode>(
      "progress_checker_test_" + std::to_string(++serial), "", options);
    auto checker = std::make_shared<height_obstacle_layer::AntiPatrolProgressChecker>();
    checker->initialize(node_, "progress_checker");
    return checker;
  }

  nav2_util::LifecycleNode::SharedPtr node_;
};

TEST_F(ProgressCheckerFixture, ContinuousForwardAndSlowReverseProgressSucceed)
{
  auto checker = makeChecker(0.25, 6.0, 0.60, 8.5);
  // Forward cruise at 0.4 m/s for 30s
  for (int i = 0; i <= 300; ++i) {
    const double t = i * 0.1;
    EXPECT_TRUE(checker->checkAt(0.4 * t, 0.0, t));
  }

  // Reset and verify slow corridor reverse (-0.18 m/s over 2.0m) never trips
  checker->reset();
  for (int i = 0; i <= 120; ++i) {
    const double t = 100.0 + i * 0.1;
    EXPECT_TRUE(checker->checkAt(-0.18 * (i * 0.1), 0.0, t));
  }
}

TEST_F(ProgressCheckerFixture, StationaryStallFailsAfterMovementAllowance)
{
  auto checker = makeChecker(0.25, 6.0, 0.60, 8.5);
  EXPECT_TRUE(checker->checkAt(1.0, 2.0, 10.0));
  EXPECT_TRUE(checker->checkAt(1.10, 2.0, 15.9));
  EXPECT_FALSE(checker->checkAt(1.10, 2.0, 16.1));
}

TEST_F(ProgressCheckerFixture, BackAndForthPatrollingFailsAfterPatrolAllowance)
{
  auto checker = makeChecker(0.25, 6.0, 0.60, 8.5);
  // First explore y from 0.0 -> 1.8 in 4.0s
  for (int i = 0; i <= 40; ++i) {
    const double t = i * 0.1;
    EXPECT_TRUE(checker->checkAt(3.1, 0.45 * t, t));
  }
  // Now patrol back and forth between y=1.8 and y=0.0 at 0.45 m/s (each 0.25m takes 0.55s << 6.0s,
  // so SimpleProgressChecker would NEVER trip!). AntiPatrolProgressChecker MUST trip within ~8.5s.
  bool tripped = false;
  double trip_time = 0.0;
  for (int i = 1; i <= 120; ++i) {
    const double t = 4.0 + i * 0.1;
    const double phase = std::fmod(i * 0.1, 8.0);
    const double y = phase <= 4.0 ? (1.8 - 0.45 * phase) : (0.45 * (phase - 4.0));
    if (!checker->checkAt(3.1, y, t)) {
      tripped = true;
      trip_time = t - 4.0;
      break;
    }
  }
  EXPECT_TRUE(tripped);
  // Last breadcrumb before turnaround was at y=1.26 (t=2.8s), so 8.5s allowance trips at t~11.4s (7.4s after t=4.0s).
  EXPECT_GT(trip_time, 7.0);
  EXPECT_LT(trip_time, 9.0);
}

TEST_F(ProgressCheckerFixture, ResetClearsVisitedBreadcrumbs)
{
  auto checker = makeChecker(0.25, 6.0, 0.60, 8.5);
  for (int i = 0; i <= 30; ++i) {
    EXPECT_TRUE(checker->checkAt(3.1, 0.05 * i, i * 0.1));
  }
  checker->reset();
  // Revisiting same coordinates after reset counts as fresh exploration
  EXPECT_TRUE(checker->checkAt(3.1, 1.5, 50.0));
  EXPECT_TRUE(checker->checkAt(3.1, 0.8, 52.0));
  EXPECT_TRUE(checker->checkAt(3.1, 0.1, 54.0));
}

TEST_F(ProgressCheckerFixture, DisabledPatrolAllowanceFallsBackToSimpleCheck)
{
  auto checker = makeChecker(0.25, 6.0, 0.60, 0.0);
  for (int i = 0; i <= 200; ++i) {
    const double t = i * 0.1;
    const double y = 1.5 * std::sin(0.5 * t);
    EXPECT_TRUE(checker->checkAt(3.1, y, t));
  }
}

TEST_F(ProgressCheckerFixture, NonFinitePoseRejectedAndRosCheckWorks)
{
  auto checker = makeChecker(0.25, 6.0, 0.60, 8.5);
  EXPECT_FALSE(checker->checkAt(std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0));
  geometry_msgs::msg::PoseStamped pose;
  pose.pose.position.x = 0.0;
  pose.pose.position.y = 0.0;
  EXPECT_TRUE(checker->check(pose));
}

}  // namespace
