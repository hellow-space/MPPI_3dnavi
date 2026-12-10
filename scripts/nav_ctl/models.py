"""Data models and profile specifications for nav_ctl."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional


@dataclass(frozen=True)
class ProfileSpec:
    name: str
    nav_session_profile: str
    label: str
    params_file: str
    is_25d: bool
    requires_elevation_container: bool
    recording_profile: str  # "elevation" | "baseline"
    enabled_for_field: bool
    disabled_reason: str = ""
    required_live_topics: tuple[str, ...] = ()


PROFILES: Dict[str, ProfileSpec] = {
    "height_obstacle": ProfileSpec(
        name="height_obstacle",
        nav_session_profile="height_obstacle",
        label="2.5D HeightObstacle",
        params_file="nav2_params_height_obstacle.yaml",
        is_25d=True,
        requires_elevation_container=True,
        recording_profile="elevation",
        enabled_for_field=True,
        required_live_topics=(
            "/aft_mapped_to_init",
            "/elevation_mapping_node/elevation_map",
            "/local_costmap/costmap",
        ),
    ),
    "height_jump": ProfileSpec(
        name="height_jump",
        nav_session_profile="height_jump",
        label="2.5D HeightJump",
        params_file="nav2_params_height_jump.yaml",
        is_25d=True,
        requires_elevation_container=True,
        recording_profile="elevation",
        enabled_for_field=True,
        required_live_topics=(
            "/aft_mapped_to_init",
            "/elevation_mapping_node/elevation_map",
            "/local_costmap/costmap",
        ),
    ),
    "2d": ProfileSpec(
        name="2d",
        nav_session_profile="with_tf",
        label="2D Navigation (with_tf)",
        params_file="2d_params.yaml",
        is_25d=False,
        requires_elevation_container=False,
        recording_profile="baseline",
        enabled_for_field=False,
        disabled_reason="2D 模式尚未完成从冷启动到可导航的真机全栈验收，默认禁用桌面与常规启动。",
        required_live_topics=(
            "/aft_mapped_to_init",
            "/scan",
            "/local_costmap/costmap",
        ),
    ),
}

MANAGED_NAV_SESSIONS = (
    "mppi_nav_height_obstacle",
    "mppi_nav_height_jump",
    "mppi_nav_with_tf",
    "mppi_nav_draw_path",
)
MANAGED_LIVO_SESSIONS = ("livo_system", "livo_system_timing")
ELEVATION_CONTAINER_NAME = "elevation_env"
RECORDER_TMUX_SESSION = "mppi_bag_record"

CORE_LIFECYCLE_NODES = (
    "controller_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "velocity_smoother",
)
EXPECTED_CMD_VEL_PUBLISHER = "/keep_alive_zero"


@dataclass
class OwnedResources:
    """Tracks only resources explicitly started/claimed by nav_ctl."""

    livo_tmux_session: Optional[str] = None
    nav_tmux_session: Optional[str] = None
    started_elevation_container: bool = False
    recorder_tmux_session: Optional[str] = None
    active_bag_dir: Optional[str] = None


@dataclass
class RuntimeState:
    """Persisted ownership and lifecycle state (never trusted blindly over live probes)."""

    phase: str = "IDLE"  # IDLE | STARTING | READY | STOPPING | FAULT
    run_id: Optional[str] = None
    profile: Optional[str] = None
    livo_mode: str = "standard"  # standard | timing
    livo_build_id: Optional[str] = None
    git_sha: Optional[str] = None
    git_dirty: bool = False
    params_file: Optional[str] = None
    ros_domain_id: str = "42"
    rmw_implementation: str = "rmw_cyclonedds_cpp"
    started_at: Optional[str] = None
    updated_at: Optional[str] = None
    fault_reason: Optional[str] = None
    owned: OwnedResources = field(default_factory=OwnedResources)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, raw: Dict[str, Any]) -> "RuntimeState":
        data = dict(raw or {})
        owned_raw = data.pop("owned", None) or {}
        valid_owned = {
            k: v for k, v in owned_raw.items() if k in OwnedResources.__dataclass_fields__
        }
        valid_top = {
            k: v for k, v in data.items() if k in cls.__dataclass_fields__ and k != "owned"
        }
        return cls(owned=OwnedResources(**valid_owned), **valid_top)


@dataclass
class StopSafetyOutcome:
    cancel_status: str  # "accepted" | "no_active_goal" | "timeout" | "skipped" | "error"
    zero_cmd_observed: bool
    zero_cmd_duration_s: float
    chassis_stop_status: str = "unconfirmed_no_wheel_feedback"
    notes: List[str] = field(default_factory=list)


@dataclass
class ColumnReport:
    verdict: str  # "PASS" | "WARN" | "FAIL" | "INDETERMINATE"
    summary: str
    items: List[str] = field(default_factory=list)
    metrics: Dict[str, Any] = field(default_factory=dict)


@dataclass
class BagVerificationReport:
    bag_dir: str
    checked_at: str
    profile: str
    activity_mode: str  # "active_navigation" | "static_idle"
    file_integrity: ColumnReport
    data_analyzability: ColumnReport
    anomaly_scan: ColumnReport

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)
