"""ROS settings for managed navigation, including idle probes and recording."""

from dataclasses import dataclass
import os
import shlex
from typing import Optional


# Raised localhost participant cap for non-multicast loopback (lo) on Jetson.
# Quote-free XML so double-quoted shell interpolation stays valid inside single-quoted wrappers.
LOCAL_CYCLONEDDS_URI = (
    "<CycloneDDS><Domain><Discovery>"
    "<ParticipantIndex>auto</ParticipantIndex>"
    "<MaxAutoParticipantIndex>64</MaxAutoParticipantIndex>"
    "</Discovery></Domain></CycloneDDS>"
)


@dataclass(frozen=True)
class RosNetwork:
    domain_id: str
    rmw: str
    localhost_only: Optional[str] = None

    def child_env(self) -> dict[str, str]:
        env = os.environ.copy()
        env["ROS_DOMAIN_ID"] = self.domain_id
        env["RMW_IMPLEMENTATION"] = self.rmw
        if self.localhost_only is not None:
            if self.localhost_only == "1" and self.rmw == "rmw_cyclonedds_cpp":
                env["CYCLONEDDS_URI"] = LOCAL_CYCLONEDDS_URI
            else:
                env.pop("CYCLONEDDS_URI", None)
            env["ROS_LOCALHOST_ONLY"] = self.localhost_only
        return env

    def shell_setup(self) -> str:
        # Apply after setup.bash, including inside tmux panes and Docker login shells.
        setup = (
            f"export ROS_DOMAIN_ID={shlex.quote(self.domain_id)} "
            f"RMW_IMPLEMENTATION={shlex.quote(self.rmw)}"
        )
        if self.localhost_only is not None:
            if self.localhost_only == "1" and self.rmw == "rmw_cyclonedds_cpp":
                setup = (
                    f"{setup} ROS_LOCALHOST_ONLY={shlex.quote(self.localhost_only)} "
                    f'CYCLONEDDS_URI="{LOCAL_CYCLONEDDS_URI}"'
                )
            else:
                setup = f"unset CYCLONEDDS_URI && {setup} ROS_LOCALHOST_ONLY={shlex.quote(self.localhost_only)}"
        return setup


NAVIGATION_NETWORK = RosNetwork("52", "rmw_cyclonedds_cpp", "1")
