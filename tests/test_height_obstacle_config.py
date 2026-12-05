#!/usr/bin/env python3

from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "src/fishbot_navigation2/config/nav2_params_height_obstacle.yaml"


def main() -> None:
    params = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))

    controller = params["controller_server"]["ros__parameters"]["FollowPath"]
    critics = controller["critics"]
    assert "CostCritic" in critics
    assert "HeightJumpCritic" in critics
    assert "PathAngleCritic" in critics
    assert critics.index("CostCritic") < critics.index("HeightJumpCritic")
    assert controller["CostCritic"]["consider_footprint"] is True
    assert controller["CostCritic"]["collision_cost"] == 1_000_000.0
    assert controller["CostCritic"]["inflation_layer_name"] == "inflation_layer"
    assert controller["HeightJumpCritic"]["enabled"] is True

    # Velocity smoother limits must align with MPPI limits
    smoother = params["velocity_smoother"]["ros__parameters"]
    assert smoother["max_velocity"][0] == controller["vx_max"]
    assert smoother["min_velocity"][0] == controller["vx_min"]
    assert smoother["max_velocity"][2] == controller["wz_max"]

    # Shared simple-safe Behavior Trees must exist and exclude blind Spin/BackUp
    bt_params = params["bt_navigator"]["ros__parameters"]
    for key in ("default_nav_to_pose_bt_xml", "default_nav_through_poses_bt_xml"):
        rel = bt_params[key]
        bt_path = ROOT / "src/fishbot_navigation2" / rel
        assert bt_path.is_file(), f"Missing BT XML: {bt_path}"
        xml_text = bt_path.read_text(encoding="utf-8")
        assert "<Spin" not in xml_text
        assert "<BackUp" not in xml_text

    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    global_ = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert local["plugins"] == ["height_obstacle_layer", "inflation_layer"]
    assert global_["plugins"] == ["static_layer", "height_obstacle_layer", "inflation_layer"]
    # Inflation radius must exceed 1.2x0.9m footprint circumscribed radius (0.75m)
    assert local["inflation_layer"]["inflation_radius"] > 0.75
    assert global_["inflation_layer"]["inflation_radius"] > 0.75

    for costmap in (local, global_):
        layer = costmap["height_obstacle_layer"]
        assert layer["plugin"] == "height_obstacle_layer::HeightObstacleLayer"
        assert layer["map_topic"] == "/elevation_mapping_node/elevation_map"
        assert layer["elevation_layer"] == "elevation"
        assert layer["jump_radius"] == 0.10
        assert layer["max_height_jump"] == 0.30
        assert layer["map_timeout"] == 1.0
        assert layer["unknown_as_obstacle"] is False
        assert layer["rasterize_obstacle_cells"] is True

    assert local["height_obstacle_layer"]["unknown_cluster_min_neighbors"] == 5
    assert 0.0 < local["height_obstacle_layer"]["startup_unknown_ignore_radius"] <= 0.70
    assert global_["height_obstacle_layer"]["unknown_cluster_min_neighbors"] == 0
    assert local["height_obstacle_layer"]["publish_height_difference"] is True
    assert global_["height_obstacle_layer"]["publish_height_difference"] is False
    # Progress checker must guard against both stationary stall and cliff-edge patrolling
    progress = params["controller_server"]["ros__parameters"]["progress_checker"]
    assert progress["plugin"] == "height_obstacle_layer::AntiPatrolProgressChecker"
    assert progress["required_movement_radius"] == 0.25
    assert progress["movement_time_allowance"] == 6.0
    assert 0.4 <= progress["novelty_radius"] <= 0.8
    assert 6.0 <= progress["patrol_time_allowance"] <= 12.0

    # Behavior server only loads stationary wait so all motion goes through MPPI
    assert params["behavior_server"]["ros__parameters"]["behavior_plugins"] == ["wait"]


if __name__ == "__main__":
    main()
