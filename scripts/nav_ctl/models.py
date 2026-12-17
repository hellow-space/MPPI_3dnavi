"""Data models and profile specifications for nav_ctl."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional

from .ros_network import NAVIGATION_NETWORK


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
    # (topic, max_fresh_age_s) aligned with actual runtime timeouts (e.g. map_timeout=1.0s)
    required_live_topic_limits: tuple[tuple[str, float], ...] = ()

    @property
    def required_live_topics(self) -> tuple[str, ...]:
        return tuple(t for t, _ in self.required_live_topic_limits)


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
        required_live_topic_limits=(
            ("/aft_mapped_to_init", 0.8),
            ("/elevation_mapping_node/elevation_map", 1.0),
            ("/local_costmap/costmap", 1.5),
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
        required_live_topic_limits=(
            ("/aft_mapped_to_init", 0.8),
            ("/elevation_mapping_node/elevation_map", 1.0),
            ("/local_costmap/costmap", 1.5),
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
        required_live_topic_limits=(
            ("/aft_mapped_to_init", 0.8),
            ("/scan", 1.0),
            ("/local_costmap/costmap", 1.5),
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
    """Tracks only resources explicitly started/claimed by nav_ctl with concrete instance identities."""

    livo_tmux_session: Optional[str] = None
    livo_session_token: Optional[str] = None  # e.g. "$1:1700000000"
    nav_tmux_session: Optional[str] = None
    nav_session_token: Optional[str] = None
    started_elevation_container: bool = False
    elevation_container_token: Optional[str] = None  # "<id>:<StartedAt>"

    def any_claimed(self) -> bool:
        return bool(
            self.livo_tmux_session
            or self.nav_tmux_session
            or self.started_elevation_container
        )


@dataclass
class RuntimeState:
    """Persisted navigation stack ownership and generation state."""

    phase: str = "IDLE"  # IDLE | STARTING | READY | STOPPING | FAULT
    generation: int = 0
    stop_epoch: int = 0  # Monotonic stop counter; invalidates any pre-stop start tickets even after IDLE
    run_id: Optional[str] = None
    in_flight_stage: Optional[str] = None  # e.g. "livo" | "elevation" | "nav"
    in_flight_run_id: Optional[str] = None
    in_flight_owner_pid: Optional[int] = None
    in_flight_handoff_open: bool = False
    profile: Optional[str] = None
    livo_mode: str = "standard"  # standard | timing
    livo_build_id: Optional[str] = None
    git_sha: Optional[str] = None
    git_dirty: bool = False
    params_file: Optional[str] = None
    ros_domain_id: str = NAVIGATION_NETWORK.domain_id
    rmw_implementation: str = NAVIGATION_NETWORK.rmw
    ros_localhost_only: Optional[str] = NAVIGATION_NETWORK.localhost_only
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
class RecorderLease:
    """Independent persisted ownership for managed rosbag recording (decoupled from stack state)."""

    active: bool = False
    generation: int = 0
    recorder_id: Optional[str] = None
    stack_run_id: Optional[str] = None
    tmux_session: Optional[str] = None
    session_token: Optional[str] = None
    bag_dir: Optional[str] = None
    profile: Optional[str] = None
    started_at: Optional[str] = None
    stopping: bool = False
    updated_at: Optional[str] = None

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, raw: Dict[str, Any]) -> "RecorderLease":
        data = dict(raw or {})
        valid = {k: v for k, v in data.items() if k in cls.__dataclass_fields__}
        return cls(**valid)


@dataclass
class StopSafetyOutcome:
    deactivate_status: str  # "deactivated" | "finalized_sealed" | "already_inactive_sealed" | "unsealed_mid_start" | "late_activation_unsealed" | "partial" | "skipped" | "error"
    cancel_status: str  # "accepted" | "no_active_goal" | "rejected" | "service_missing" | "timeout" | "skipped" | "error"
    zero_cmd_observed: bool
    zero_cmd_duration_s: float
    sole_publisher_verified: bool = False
    lifecycle_manager_paused: bool = False
    late_activation_detected: bool = False
    stop_control_verified: bool = False
    process_teardown_ok: Optional[bool] = None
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
    activity_mode: str  # "active_navigation" | "static_idle" | "unknown"
    manifest_summary: Dict[str, Any]
    file_integrity: ColumnReport
    data_analyzability: ColumnReport
    anomaly_scan: ColumnReport

    def has_failure(self) -> bool:
        return (
            self.file_integrity.verdict == "FAIL"
            or self.data_analyzability.verdict == "FAIL"
            or self.anomaly_scan.verdict == "FAIL"
        )

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)
