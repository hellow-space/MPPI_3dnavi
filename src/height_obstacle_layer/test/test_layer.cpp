#include "height_obstacle_layer/height_obstacle_layer.hpp"

#include <gtest/gtest.h>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_core/iterators/GridMapIterator.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/inflation_layer.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <tf2_ros/buffer.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <random>
#include <thread>
#include <vector>

namespace
{
constexpr float kThreshold = 0.30f;

float referenceDifference(grid_map::GridMap & map, const grid_map::Position & center, double radius)
{
  std::vector<float> known;
  for (int ix = -1; ix <= 1; ++ix) {
    for (int iy = -1; iy <= 1; ++iy) {
      const grid_map::Position p(center.x() + ix * radius, center.y() + iy * radius);
      if (!map.isInside(p)) {continue;}
      grid_map::Index index;
      if (!map.getIndex(p, index) || (index < grid_map::Index::Zero()).any() ||
        (index >= map.getSize()).any()) {continue;}
      const float z = map.atPosition("elevation", p);
      if (std::isfinite(z)) {known.push_back(z);}
    }
  }
  return known.empty() ? std::numeric_limits<float>::quiet_NaN() :
    *std::max_element(known.begin(), known.end()) - *std::min_element(known.begin(), known.end());
}

grid_map::GridMap makeMap(double resolution = 0.10)
{
  grid_map::GridMap map({"elevation"});
  map.setGeometry(grid_map::Length(2.6, 1.82), resolution, grid_map::Position(0.2, -0.1));
  map.setFrameId("map");
  map["elevation"].setZero();
  return map;
}

class LayerHarness
{
public:
  explicit LayerHarness(
    bool rolling = false, bool unknown_obstacle = false, double radius = 0.10,
    bool rasterize_obstacle_cells = false,
    int unknown_cluster_min_neighbors = 0,
    double startup_unknown_ignore_radius = 0.0,
    bool with_inflation = false,
    double unknown_cluster_max_range = 0.0)
  : radius_(radius), unknown_obstacle_(unknown_obstacle)
  {
    static int serial = 0;
    const auto id = std::to_string(++serial);
    const auto input_topic = "/offline_height_input_" + id;
    const auto difference_topic = "/offline_height_difference_" + id;
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      rclcpp::Parameter("height.map_topic", input_topic),
      rclcpp::Parameter("height.jump_radius", radius),
      rclcpp::Parameter("height.rasterize_obstacle_cells", rasterize_obstacle_cells),
      rclcpp::Parameter("height.max_height_jump", static_cast<double>(kThreshold)),
      rclcpp::Parameter("height.unknown_as_obstacle", unknown_obstacle),
      rclcpp::Parameter("height.unknown_cluster_min_neighbors", unknown_cluster_min_neighbors),
      rclcpp::Parameter("height.unknown_cluster_max_range", unknown_cluster_max_range),
      rclcpp::Parameter("height.startup_unknown_ignore_radius", startup_unknown_ignore_radius),
      rclcpp::Parameter("height.publish_height_difference", true),
      rclcpp::Parameter("height.height_difference_topic", difference_topic),
      rclcpp::Parameter("inflation.inflation_radius", 0.85),
      rclcpp::Parameter("inflation.cost_scaling_factor", 3.0)});
    node_ = std::make_shared<nav2_util::LifecycleNode>("offline_height_" + id, "", options);
    tf_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    layered_ = std::make_unique<nav2_costmap_2d::LayeredCostmap>("map", rolling, false);
    layered_->resizeMap(80, 60, 0.05, -2.0, -1.5);
    layer_ = std::make_shared<height_obstacle_layer::HeightObstacleLayer>();
    layered_->addPlugin(layer_);
    auto cb_group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    layer_->initialize(layered_.get(), "height", tf_.get(), node_, cb_group);
    layer_->activate();
    if (with_inflation) {
      inflation_ = std::make_shared<nav2_costmap_2d::InflationLayer>();
      layered_->addPlugin(inflation_);
      inflation_->initialize(layered_.get(), "inflation", tf_.get(), node_, cb_group);
      inflation_->activate();
    }
    publisher_ = node_->create_publisher<grid_map_msgs::msg::GridMap>(input_topic, rclcpp::SensorDataQoS());
    publisher_->on_activate();
    difference_ = node_->create_subscription<grid_map_msgs::msg::GridMap>(
      difference_topic, rclcpp::SensorDataQoS(),
      [this](grid_map_msgs::msg::GridMap::ConstSharedPtr msg) {last_difference_ = msg;});
    executor_.add_node(node_->get_node_base_interface());
    wait([&]() {return publisher_->get_subscription_count() > 0 && difference_->get_publisher_count() > 0;});
  }

  ~LayerHarness()
  {
    if (inflation_) {inflation_->deactivate();}
    layer_->deactivate();
    executor_.remove_node(node_->get_node_base_interface());
  }

  void send(grid_map::GridMap & map, double x = 0, double y = 0)
  {
    const auto stamp = node_->now().nanoseconds();
    map.setTimestamp(stamp);
    publisher_->publish(*grid_map::GridMapRosConverter::toMessage(map));
    wait([&]() {return last_difference_ && rclcpp::Time(last_difference_->header.stamp).nanoseconds() == stamp;});
    update(x, y);
    ASSERT_TRUE(layer_->isCurrent());
  }

  void sendStale(grid_map::GridMap map)
  {
    map.setTimestamp(node_->now().nanoseconds() - 5000000000LL);
    publisher_->publish(*grid_map::GridMapRosConverter::toMessage(map));
    wait([&]() {update(); return !layer_->isCurrent();});
  }

  void update(double x = 0, double y = 0) {layered_->updateMap(x, y, 0);}
  void reset()
  {
    layer_->reset();
    if (inflation_) {inflation_->reset();}
    update();
  }
  bool isLayeredCurrent() const {return layered_->isCurrent();}
  bool isLayerCurrent() const {return layer_->isCurrent();}
  bool isInflationCurrent() const {return inflation_ && inflation_->isCurrent();}

  bool lethalAt(double x, double y)
  {
    const auto * costmap = layered_->getCostmap();
    unsigned int mx, my;
    return costmap->worldToMap(x, y, mx, my) &&
           costmap->getCost(mx, my) == nav2_costmap_2d::LETHAL_OBSTACLE;
  }

  void check(grid_map::GridMap & source)
  {
    const auto * actual = layered_->getCostmap();
    nav2_costmap_2d::Costmap2D expected(actual->getSizeInCellsX(), actual->getSizeInCellsY(),
      actual->getResolution(), actual->getOriginX(), actual->getOriginY(), nav2_costmap_2d::FREE_SPACE);
    grid_map::GridMap difference;
    ASSERT_NE(last_difference_, nullptr);
    ASSERT_TRUE(grid_map::GridMapRosConverter::fromMessage(*last_difference_, difference));
    for (grid_map::GridMapIterator iterator(source); !iterator.isPastEnd(); ++iterator) {
      grid_map::Position p;
      ASSERT_TRUE(source.getPosition(*iterator, p));
      const float jump = referenceDifference(source, p, radius_);
      const float published = difference.atPosition("height_difference", p);
      if (std::isnan(jump)) {ASSERT_TRUE(std::isnan(published));}
      else {ASSERT_EQ(jump, published) << "at " << p.transpose();}
      const bool obstacle = std::isfinite(jump) ? jump >= kThreshold : unknown_obstacle_;
      unsigned int mx, my;
      if (obstacle && expected.worldToMap(p.x(), p.y(), mx, my)) {
        expected.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
    for (unsigned int y = 0; y < actual->getSizeInCellsY(); ++y) {
      for (unsigned int x = 0; x < actual->getSizeInCellsX(); ++x) {
        ASSERT_EQ(expected.getCost(x, y), actual->getCost(x, y)) << "costmap cell " << x << ',' << y;
      }
    }
  }

private:
  void wait(const std::function<bool()> & done)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    do {
      executor_.spin_some();
      if (done()) {return;}
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    } while (std::chrono::steady_clock::now() < deadline);
    throw std::runtime_error("height layer callback/discovery timeout");
  }

  double radius_;
  bool unknown_obstacle_;
  nav2_util::LifecycleNode::SharedPtr node_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<nav2_costmap_2d::LayeredCostmap> layered_;
  std::shared_ptr<height_obstacle_layer::HeightObstacleLayer> layer_;
  std::shared_ptr<nav2_costmap_2d::InflationLayer> inflation_;
  rclcpp_lifecycle::LifecyclePublisher<grid_map_msgs::msg::GridMap>::SharedPtr publisher_;
  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr difference_;
  grid_map_msgs::msg::GridMap::ConstSharedPtr last_difference_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

class HeightLayerIntegration : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(HeightLayerIntegration, WritesAndRemovesObstaclesAndPublishesMatchingDifferences)
{
  LayerHarness harness;
  auto map = makeMap();
  harness.send(map); harness.check(map);
  map.atPosition("elevation", grid_map::Position(0.225, -0.075)) = 0.4f;
  harness.send(map); harness.check(map);
  harness.reset(); harness.check(map);
  map["elevation"].setZero();
  harness.send(map); harness.check(map);
}

TEST_F(HeightLayerIntegration, RollingGridAndNonIntegralRadiusPreserveWorldCells)
{
  LayerHarness harness(false, false, 0.17);
  auto map = makeMap(0.13);
  map.atPosition("elevation", grid_map::Position(0.225, -0.075)) = 0.4f;
  map.move(map.getPosition() + grid_map::Position(0.39, -0.26));
  harness.send(map); harness.check(map);
}

TEST_F(HeightLayerIntegration, RollingCostmapKeepsObstaclesAtWorldPositions)
{
  LayerHarness harness(true);
  auto map = makeMap();
  map.atPosition("elevation", grid_map::Position(0.225, -0.075)) = 0.4f;
  harness.send(map); harness.check(map);
  harness.update(0.4, -0.3); harness.check(map);
}

TEST_F(HeightLayerIntegration, UnknownPoliciesKeepExistingClassification)
{
  for (bool block : {false, true}) {
    LayerHarness harness(false, block);
    auto map = makeMap();
    map["elevation"].setConstant(std::numeric_limits<float>::quiet_NaN());
    harness.send(map); harness.check(map);
    map.atPosition("elevation", grid_map::Position(0.225, -0.075)) = 0;
    harness.send(map); harness.check(map);
  }
}

TEST_F(HeightLayerIntegration, KeepsFlatApproachFreeBesideA35CentimeterDrop)
{
  auto map = makeMap();
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    ASSERT_TRUE(map.getPosition(*it, p));
    if (p.x() > 0.0) {map.at("elevation", *it) = 0.35f;}
  }
  LayerHarness baseline;
  LayerHarness rasterized(false, false, 0.10, true);
  baseline.send(map);
  rasterized.send(map);
  EXPECT_FALSE(baseline.lethalAt(0.25, -0.10));
  EXPECT_FALSE(rasterized.lethalAt(0.25, -0.10));
  EXPECT_TRUE(rasterized.lethalAt(0.025, -0.10));
  EXPECT_FALSE(rasterized.lethalAt(-0.25, -0.10));
  EXPECT_FALSE(rasterized.lethalAt(0.45, -0.10));
}

TEST_F(HeightLayerIntegration, KeepsShallowStepsAndUnknownBoundaryUnderExistingPolicy)
{
  auto map = makeMap();
  LayerHarness rasterized(false, false, 0.10, true);
  for (const float low : {0.36f, std::numeric_limits<float>::quiet_NaN()}) {
    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      grid_map::Position p;
      ASSERT_TRUE(map.getPosition(*it, p));
      map.at("elevation", *it) = p.x() > 0.0 ? 0.48f : low;
    }
    rasterized.send(map);
    EXPECT_FALSE(rasterized.lethalAt(0.25, -0.10));
    EXPECT_FALSE(rasterized.lethalAt(-0.25, -0.10));
  }
}

TEST_F(HeightLayerIntegration, FlatGroundResetAndStaleRecoveryKeepInflationCurrent)
{
  for (bool rolling : {false, true}) {
    SCOPED_TRACE(testing::Message() << "rolling=" << rolling);
    LayerHarness harness(rolling, false, 0.10, true, 0, 0.0, true);
    // Before any fresh elevation map arrives, costmap must NOT claim to be current.
    harness.update();
    EXPECT_FALSE(harness.isLayerCurrent());
    EXPECT_FALSE(harness.isLayeredCurrent());

    // First frame on 100% flat obstacle-free ground: InflationLayer must become current
    // without synthesizing any obstacles.
    auto flat = makeMap();
    harness.send(flat);
    EXPECT_TRUE(harness.isLayerCurrent());
    EXPECT_TRUE(harness.isInflationCurrent());
    EXPECT_TRUE(harness.isLayeredCurrent());
    EXPECT_FALSE(harness.lethalAt(0.0, 0.0));

    // After ClearEntireCostmap (reset on both layers) on flat ground, InflationLayer must
    // recover current=true immediately on the next update without deadlocking.
    harness.reset();
    EXPECT_TRUE(harness.isLayerCurrent());
    EXPECT_TRUE(harness.isInflationCurrent());
    EXPECT_TRUE(harness.isLayeredCurrent());
    EXPECT_FALSE(harness.lethalAt(0.0, 0.0));

    // Stale input must mark layer non-current; returning to fresh flat input must restore current.
    harness.sendStale(flat);
    EXPECT_FALSE(harness.isLayerCurrent());
    EXPECT_FALSE(harness.isLayeredCurrent());
    harness.send(flat);
    EXPECT_TRUE(harness.isLayerCurrent());
    EXPECT_TRUE(harness.isInflationCurrent());
    EXPECT_TRUE(harness.isLayeredCurrent());
  }
}

TEST_F(HeightLayerIntegration, UnknownClusterMarksContiguousVoidButIgnoresIsolatedHolesAndMapEdges)
{
  auto map = makeMap();
  // Isolated single-cell NaN hole at (-0.45, -0.10) -> must stay free.
  map.atPosition("elevation", grid_map::Position(-0.45, -0.10)) =
    std::numeric_limits<float>::quiet_NaN();
  // Contiguous unknown cliff void for x >= 0.40 -> must become lethal.
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    ASSERT_TRUE(map.getPosition(*it, p));
    if (p.x() >= 0.40) {
      map.at("elevation", *it) = std::numeric_limits<float>::quiet_NaN();
    }
  }

  LayerHarness harness(false, false, 0.10, true, 5, 0.0);
  harness.send(map);
  // Isolated hole is ignored
  EXPECT_FALSE(harness.lethalAt(-0.45, -0.10));
  // Known flat cells on the map perimeter (outside neighbors are out-of-bounds, NOT InsideUnknown) stay free
  EXPECT_FALSE(harness.lethalAt(-1.05, -0.95));
  // Contiguous occluded void is marked lethal
  EXPECT_TRUE(harness.lethalAt(0.45, -0.10));
  EXPECT_TRUE(harness.lethalAt(0.75, -0.10));
  // Known flat approach stays free
  EXPECT_FALSE(harness.lethalAt(0.25, -0.10));
}

TEST_F(HeightLayerIntegration, StartupUnknownExemptionStaysFixedAndNeverExemptsHeightObstacles)
{
  auto map = makeMap();
  // Contiguous unknown near startup (0, 0) AND ahead at (0.95, 0.0)
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    ASSERT_TRUE(map.getPosition(*it, p));
    if (std::hypot(p.x(), p.y()) <= 0.25 || p.x() >= 0.85) {
      map.at("elevation", *it) = std::numeric_limits<float>::quiet_NaN();
    }
  }
  // Known 0.40m height obstacle INSIDE the startup exemption radius at (0.35, -0.10)
  map.atPosition("elevation", grid_map::Position(0.35, -0.10)) = 0.40f;

  LayerHarness harness(false, false, 0.10, true, 5, 0.50);
  harness.send(map, 0.0, 0.0);
  // Startup unknown around (0, 0) is exempted
  EXPECT_FALSE(harness.lethalAt(0.0, 0.0));
  // Known height obstacle inside startup circle is NEVER exempted
  EXPECT_TRUE(harness.lethalAt(0.35, -0.10));
  // Unknown void outside startup circle is marked lethal
  EXPECT_TRUE(harness.lethalAt(0.95, 0.0));

  // Moving robot to (0.90, 0.0) must NOT move the startup exemption circle over the cliff!
  harness.update(0.90, 0.0);
  EXPECT_TRUE(harness.lethalAt(0.95, 0.0));
}

TEST_F(HeightLayerIntegration, UnknownClusterMaxRangeLimitsUnknownMarksWithoutHidingHeightObstacles)
{
  auto map = makeMap();
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    ASSERT_TRUE(map.getPosition(*it, p));
    if (p.x() >= 0.40) {
      map.at("elevation", *it) = std::numeric_limits<float>::quiet_NaN();
    }
  }
  // Known height obstacle far at (-0.95, -0.10) (> 0.70m from robot at 0,0) must still be marked!
  map.atPosition("elevation", grid_map::Position(-0.95, -0.10)) = 0.40f;

  LayerHarness harness(false, false, 0.10, true, 5, 0.0, false, 0.70);
  harness.send(map, 0.0, 0.0);
  // Near unknown void (x=0.55 <= 0.70m) is marked lethal
  EXPECT_TRUE(harness.lethalAt(0.55, 0.0));
  // Far unknown void (x=1.05 > 0.70m) is ignored by range limit
  EXPECT_FALSE(harness.lethalAt(1.05, 0.0));
  // Known height obstacle outside unknown range limit is NEVER suppressed
  EXPECT_TRUE(harness.lethalAt(-0.95, -0.10));
}

TEST_F(HeightLayerIntegration, StaleInputRetainsLastObstacleSnapshot)
{
  LayerHarness harness;
  auto map = makeMap();
  map.atPosition("elevation", grid_map::Position(0.225, -0.075)) = 0.4f;
  harness.send(map); harness.check(map);
  auto empty = makeMap();
  harness.sendStale(empty); harness.check(map);
}

TEST_F(HeightLayerIntegration, MixedMapsMatchReferenceAcrossResolutionsAndUnknownPolicies)
{
  for (double resolution : {0.05, 0.10, 0.13}) {
    for (double radius : {0.10, 0.17}) {
      for (bool rolling : {false, true}) {
        for (bool unknown : {false, true}) {
          SCOPED_TRACE(testing::Message() << "resolution=" << resolution << " radius=" << radius
            << " rolling=" << rolling << " unknown=" << unknown);
          LayerHarness harness(false, unknown, radius);
          auto map = makeMap(resolution);
          std::mt19937 random(20261018);
          auto & matrix = map["elevation"];
          for (int i = 0; i < matrix.size(); ++i) {
            const auto key = random();
            matrix.data()[i] = key % 9 == 0 ? std::numeric_limits<float>::quiet_NaN() :
              (key % 57 == 0 ? 0.30f : (key % 19 == 0 ? 0.29f : 0));
          }
          if (rolling) {map.move(map.getPosition() + grid_map::Position(3 * resolution, -2 * resolution));}
          harness.send(map); harness.check(map);
        }
      }
    }
  }
}
}  // namespace
