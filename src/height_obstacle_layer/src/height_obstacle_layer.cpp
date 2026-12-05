#include "height_obstacle_layer/height_obstacle_layer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <grid_map_core/GridMap.hpp>
#include <grid_map_core/iterators/GridMapIterator.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "height_obstacle_layer/height_difference.hpp"
#include "height_obstacle_layer/neighborhood_sampler.hpp"
#include "height_obstacle_layer/snapshot_policy.hpp"

namespace height_obstacle_layer
{
namespace
{

template<typename T>
T readParameter(
  nav2_costmap_2d::Layer & layer,
  const nav2_util::LifecycleNode::SharedPtr & node,
  const std::string & name,
  const T & default_value)
{
  layer.declareParameter(name, rclcpp::ParameterValue(default_value));
  T value = default_value;
  node->get_parameter(layer.getFullName(name), value);
  return value;
}

bool validGeometry(const grid_map_msgs::msg::GridMap & message, const std::string & layer)
{
  const auto & info = message.info;
  const auto layer_count = std::count(message.layers.begin(), message.layers.end(), layer);
  return !message.header.frame_id.empty() && layer_count == 1 &&
         message.layers.size() == message.data.size() &&
         std::isfinite(info.resolution) && info.resolution > 0.0 &&
         std::isfinite(info.length_x) && info.length_x > 0.0 &&
         std::isfinite(info.length_y) && info.length_y > 0.0 &&
         std::isfinite(info.pose.position.x) && std::isfinite(info.pose.position.y);
}

}  // namespace

bool HeightObstacleLayer::Bounds::valid() const
{
  return min_x <= max_x && min_y <= max_y;
}

void HeightObstacleLayer::Bounds::include(const double x, const double y)
{
  min_x = std::min(min_x, x);
  min_y = std::min(min_y, y);
  max_x = std::max(max_x, x);
  max_y = std::max(max_y, y);
}

void HeightObstacleLayer::Bounds::include(const Bounds & other)
{
  if (!other.valid()) {
    return;
  }
  include(other.min_x, other.min_y);
  include(other.max_x, other.max_y);
}

void HeightObstacleLayer::onInitialize()
{
  const auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("HeightObstacleLayer parent node expired");
  }

  enabled_ = readParameter(*this, node, "enabled", true);
  map_topic_ = readParameter(*this, node, "map_topic", std::string{});
  elevation_layer_ = readParameter(*this, node, "elevation_layer", std::string{"elevation"});
  jump_radius_ = readParameter(*this, node, "jump_radius", 0.10);
  max_height_jump_ = static_cast<float>(
    readParameter(*this, node, "max_height_jump", 0.30));
  map_timeout_ = readParameter(*this, node, "map_timeout", 1.0);
  unknown_as_obstacle_ = readParameter(*this, node, "unknown_as_obstacle", false);
  unknown_cluster_min_neighbors_ =
    readParameter(*this, node, "unknown_cluster_min_neighbors", 0);
  unknown_cluster_max_range_ =
    readParameter(*this, node, "unknown_cluster_max_range", 0.0);
  startup_unknown_ignore_radius_ =
    readParameter(*this, node, "startup_unknown_ignore_radius", 0.0);
  rasterize_obstacle_cells_ = readParameter(*this, node, "rasterize_obstacle_cells", false);
  publish_height_difference_ =
    readParameter(*this, node, "publish_height_difference", false);
  height_difference_topic_ = readParameter(
    *this, node, "height_difference_topic",
    std::string{"height_difference_map"});

  if (map_topic_.empty() || elevation_layer_.empty() ||
    !std::isfinite(jump_radius_) || jump_radius_ <= 0.0 ||
    !std::isfinite(max_height_jump_) || max_height_jump_ <= 0.0F ||
    !std::isfinite(map_timeout_) || map_timeout_ <= 0.0 ||
    unknown_cluster_min_neighbors_ < 0 || unknown_cluster_min_neighbors_ > 9 ||
    !std::isfinite(unknown_cluster_max_range_) || unknown_cluster_max_range_ < 0.0 ||
    !std::isfinite(startup_unknown_ignore_radius_) || startup_unknown_ignore_radius_ < 0.0 ||
    (publish_height_difference_ && height_difference_topic_.empty()))
  {
    throw std::invalid_argument(
            "HeightObstacleLayer requires a map topic, finite positive radius/threshold/timeout, "
            "unknown_cluster_min_neighbors in [0, 9], and non-negative unknown range/startup radii");
  }

  matchSize();
  setDefaultValue(nav2_costmap_2d::NO_INFORMATION);
  resetMaps();

  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  subscription_ = node->create_subscription<grid_map_msgs::msg::GridMap>(
    map_topic_, rclcpp::SensorDataQoS().keep_last(1),
    std::bind(&HeightObstacleLayer::mapCallback, this, std::placeholders::_1), options);

  if (publish_height_difference_) {
    height_difference_publisher_ = node->create_publisher<grid_map_msgs::msg::GridMap>(
      height_difference_topic_, rclcpp::QoS(1).best_effort());
  }

  current_ = false;
  force_bounds_update_ = true;
  was_stale_ = true;
  startup_captured_ = false;
  RCLCPP_INFO(
    logger_,
    "HeightObstacleLayer: topic=%s layer=%s radius=%.3f threshold=%.3f unknown=%s "
    "unknown_cluster_min_neighbors=%d unknown_cluster_max_range=%.2f "
    "startup_unknown_ignore_radius=%.2f rasterize_obstacle_cells=%s",
    map_topic_.c_str(), elevation_layer_.c_str(), jump_radius_, max_height_jump_,
    unknown_as_obstacle_ ? "obstacle" : "traversable",
    unknown_cluster_min_neighbors_, unknown_cluster_max_range_,
    startup_unknown_ignore_radius_, rasterize_obstacle_cells_ ? "true" : "false");
}

void HeightObstacleLayer::activate()
{
  if (height_difference_publisher_) {
    height_difference_publisher_->on_activate();
  }
}

void HeightObstacleLayer::deactivate()
{
  if (height_difference_publisher_) {
    height_difference_publisher_->on_deactivate();
  }
}

void HeightObstacleLayer::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  resetMaps();
  if (latest_snapshot_) {
    dirty_bounds_.include(latest_snapshot_->obstacle_bounds);
  }
  force_bounds_update_ = true;
  was_stale_ = true;
  current_ = false;
}

bool HeightObstacleLayer::isExemptStartupUnknown(const double x, const double y) const
{
  return startup_captured_ && startup_unknown_ignore_radius_ > 0.0 &&
         std::isfinite(x) && std::isfinite(y) &&
         std::hypot(x - startup_x_, y - startup_y_) <= startup_unknown_ignore_radius_;
}

bool HeightObstacleLayer::isFresh(const Snapshot & snapshot, const int64_t now_ns) const
{
  if (!isSnapshotTimestampFresh(snapshot.stamp_ns, now_ns, map_timeout_)) {
    return false;
  }
  const double receipt_age = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - snapshot.received).count();
  return receipt_age <= map_timeout_;
}

void HeightObstacleLayer::mapCallback(
  const grid_map_msgs::msg::GridMap::ConstSharedPtr message)
{
  const std::string expected_frame = layered_costmap_->getGlobalFrameID();
  if (!validGeometry(*message, elevation_layer_) || message->header.frame_id != expected_frame) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_input_valid_ = false;
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 2000,
      "HeightObstacleLayer rejected invalid map or frame (expected '%s', got '%s')",
      expected_frame.c_str(), message->header.frame_id.c_str());
    return;
  }

  grid_map::GridMap elevation_map;
  try {
    if (!grid_map::GridMapRosConverter::fromMessage(
        *message, elevation_map, {elevation_layer_}, false, false))
    {
      throw std::runtime_error("GridMap conversion failed");
    }
  } catch (const std::exception & error) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_input_valid_ = false;
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 2000, "HeightObstacleLayer map conversion: %s", error.what());
    return;
  }

  auto next = std::make_shared<Snapshot>();
  next->stamp_ns = rclcpp::Time(message->header.stamp).nanoseconds();
  next->received = std::chrono::steady_clock::now();
  if (!isSnapshotTimestampFresh(next->stamp_ns, clock_->now().nanoseconds(), map_timeout_)) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_input_valid_ = false;
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 2000,
      "HeightObstacleLayer rejected a zero, future or stale elevation-map timestamp");
    return;
  }

  grid_map::GridMap difference_map({"height_difference"});
  if (publish_height_difference_) {
    difference_map.setGeometry(
      elevation_map.getLength(), elevation_map.getResolution(), elevation_map.getPosition());
    difference_map.setFrameId(elevation_map.getFrameId());
    difference_map.setTimestamp(elevation_map.getTimestamp());
  }

  const NeighborhoodSampler sampler(elevation_map, elevation_layer_, jump_radius_);
  const double half_extent = rasterize_obstacle_cells_ ? elevation_map.getResolution() * 0.5 : 0.0;

  for (grid_map::GridMapIterator iterator(elevation_map); !iterator.isPastEnd(); ++iterator) {
    grid_map::Position center;
    if (!elevation_map.getPosition(*iterator, center)) {
      continue;
    }

    const auto detailed = sampler.sampleDetailed(center);

    const auto result = classifyNeighborhood(detailed.heights, max_height_jump_);
    if (publish_height_difference_) {
      difference_map.atPosition("height_difference", center) = result.height_difference;
    }
    if (result.is_obstacle) {
      next->obstacles.push_back({center.x(), center.y(), half_extent});
      next->obstacle_bounds.include(center.x() - half_extent, center.y() - half_extent);
      next->obstacle_bounds.include(center.x() + half_extent, center.y() + half_extent);
    } else {
      const bool blocked_all_unknown = unknown_as_obstacle_ && !result.has_known_height;
      const bool blocked_unknown_cluster =
        unknown_cluster_min_neighbors_ > 0 &&
        detailed.center_inside_unknown &&
        detailed.inside_unknown_count >= unknown_cluster_min_neighbors_;
      if (blocked_all_unknown || blocked_unknown_cluster) {
        next->unknown_obstacles.push_back({center.x(), center.y(), half_extent});
        next->obstacle_bounds.include(center.x() - half_extent, center.y() - half_extent);
        next->obstacle_bounds.include(center.x() + half_extent, center.y() + half_extent);
      }
    }
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    const int64_t latest_stamp_ns = latest_snapshot_ ? latest_snapshot_->stamp_ns : 0;
    if (!shouldAcceptSnapshot(
        next->stamp_ns, clock_->now().nanoseconds(), map_timeout_, latest_stamp_ns))
    {
      // A stale candidate makes the input unavailable. A fresh duplicate or
      // out-of-order frame is simply ignored and cannot resurrect old terrain.
      if (!isSnapshotTimestampFresh(
          next->stamp_ns, clock_->now().nanoseconds(), map_timeout_))
      {
        latest_input_valid_ = false;
      }
      return;
    }
    if (latest_snapshot_) {
      dirty_bounds_.include(latest_snapshot_->obstacle_bounds);
    }
    dirty_bounds_.include(next->obstacle_bounds);
    latest_snapshot_ = std::move(next);
    latest_input_valid_ = true;
  }

  if (height_difference_publisher_ && height_difference_publisher_->is_activated()) {
    height_difference_publisher_->publish(
      *grid_map::GridMapRosConverter::toMessage(difference_map));
  }
}

void HeightObstacleLayer::updateBounds(
  const double robot_x, const double robot_y, double,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }

  Bounds update_bounds;
  bool need_full_window = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (std::isfinite(robot_x) && std::isfinite(robot_y)) {
      last_robot_x_ = robot_x;
      last_robot_y_ = robot_y;
      has_robot_pose_ = true;
    }
    cycle_snapshot_ = latest_snapshot_;
    if (cycle_snapshot_) {
      update_bounds.include(cycle_snapshot_->obstacle_bounds);
    }
    update_bounds.include(dirty_bounds_);
    dirty_bounds_ = Bounds{};
    const bool fresh = latest_input_valid_ && cycle_snapshot_ &&
      isFresh(*cycle_snapshot_, clock_->now().nanoseconds());
    current_ = fresh;
    if (fresh) {
      if (startup_unknown_ignore_radius_ > 0.0 && !startup_captured_ &&
        std::isfinite(robot_x) && std::isfinite(robot_y))
      {
        startup_x_ = robot_x;
        startup_y_ = robot_y;
        startup_captured_ = true;
        RCLCPP_INFO(
          logger_,
          "HeightObstacleLayer fixed startup unknown exemption: x=%.3f y=%.3f radius=%.3f",
          startup_x_, startup_y_, startup_unknown_ignore_radius_);
      }
      if (force_bounds_update_ || was_stale_) {
        need_full_window = true;
        force_bounds_update_ = false;
        was_stale_ = false;
      }
    } else {
      was_stale_ = true;
    }
  }

  if (!current_) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 2000,
      "HeightObstacleLayer is using its last valid obstacle snapshot; elevation map is unavailable or stale");
  }
  if (need_full_window) {
    // Ensure downstream layers (notably InflationLayer) receive a valid update
    // window after startup, reset(), or stale->fresh recovery even on obstacle-free
    // flat ground, without synthesizing any obstacles.
    const double size_x = getSizeInMetersX();
    const double size_y = getSizeInMetersY();
    if (size_x > 0.0 && size_y > 0.0) {
      if (layered_costmap_->isRolling() && std::isfinite(robot_x) && std::isfinite(robot_y)) {
        update_bounds.include(robot_x - 0.5 * size_x, robot_y - 0.5 * size_y);
        update_bounds.include(robot_x + 0.5 * size_x, robot_y + 0.5 * size_y);
      } else {
        update_bounds.include(getOriginX(), getOriginY());
        update_bounds.include(getOriginX() + size_x, getOriginY() + size_y);
      }
    }
  }
  if (update_bounds.valid()) {
    const double padding = std::max(jump_radius_, getResolution());
    touch(update_bounds.min_x - padding, update_bounds.min_y - padding, min_x, min_y, max_x, max_y);
    touch(update_bounds.max_x + padding, update_bounds.max_y + padding, min_x, min_y, max_x, max_y);
  }
}

void HeightObstacleLayer::markPoint(
  const Point & obstacle,
  const int bounded_min_i, const int bounded_min_j,
  const int bounded_max_i, const int bounded_max_j)
{
  if (obstacle.half_extent * 2.0 > getResolution()) {
    // An elevation cell can cover several finer costmap cells.
    const double lo_x = obstacle.x - obstacle.half_extent;
    const double hi_x = obstacle.x + obstacle.half_extent;
    const double lo_y = obstacle.y - obstacle.half_extent;
    const double hi_y = obstacle.y + obstacle.half_extent;
    int first_x, first_y, last_x, last_y;
    worldToMapNoBounds(lo_x, lo_y, first_x, first_y);
    worldToMapNoBounds(hi_x, hi_y, last_x, last_y);
    for (int y = std::max(first_y, bounded_min_j); y <= std::min(last_y, bounded_max_j - 1); ++y) {
      for (int x = std::max(first_x, bounded_min_i); x <= std::min(last_x, bounded_max_i - 1); ++x) {
        double wx, wy;
        mapToWorld(x, y, wx, wy);
        if (lo_x <= wx && wx < hi_x && lo_y <= wy && wy < hi_y) {
          setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
        }
      }
    }
    return;
  }
  unsigned int mx = 0;
  unsigned int my = 0;
  if (worldToMap(obstacle.x, obstacle.y, mx, my)) {
    setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
}

void HeightObstacleLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  const int min_i, const int min_j, const int max_i, const int max_j)
{
  if (!enabled_ || !cycle_snapshot_) {
    return;
  }

  if (layered_costmap_->isRolling()) {
    updateOrigin(master_grid.getOriginX(), master_grid.getOriginY());
  }

  const int bounded_min_i = std::max(0, min_i);
  const int bounded_min_j = std::max(0, min_j);
  const int bounded_max_i = std::min(static_cast<int>(getSizeInCellsX()), max_i);
  const int bounded_max_j = std::min(static_cast<int>(getSizeInCellsY()), max_j);
  if (bounded_min_i >= bounded_max_i || bounded_min_j >= bounded_max_j) {
    return;
  }

  resetMap(
    static_cast<unsigned int>(bounded_min_i), static_cast<unsigned int>(bounded_min_j),
    static_cast<unsigned int>(bounded_max_i), static_cast<unsigned int>(bounded_max_j));

  for (const Point & obstacle : cycle_snapshot_->obstacles) {
    markPoint(obstacle, bounded_min_i, bounded_min_j, bounded_max_i, bounded_max_j);
  }
  for (const Point & obstacle : cycle_snapshot_->unknown_obstacles) {
    if (isExemptStartupUnknown(obstacle.x, obstacle.y)) {
      continue;
    }
    if (unknown_cluster_max_range_ > 0.0 && has_robot_pose_ &&
      std::hypot(obstacle.x - last_robot_x_, obstacle.y - last_robot_y_) >
      unknown_cluster_max_range_)
    {
      continue;
    }
    markPoint(obstacle, bounded_min_i, bounded_min_j, bounded_max_i, bounded_max_j);
  }
  updateWithMax(master_grid, bounded_min_i, bounded_min_j, bounded_max_i, bounded_max_j);
}

}  // namespace height_obstacle_layer

PLUGINLIB_EXPORT_CLASS(
  height_obstacle_layer::HeightObstacleLayer,
  nav2_costmap_2d::Layer)
