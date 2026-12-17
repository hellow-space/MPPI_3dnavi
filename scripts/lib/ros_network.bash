# Source after setup.bash. The active profile, including recording, always stays local.
case "${1:-}" in
    navigation) export ROS_DOMAIN_ID=52 ;;
    replay)     export ROS_DOMAIN_ID=43 ;;
    *) echo "需要指定 ROS 网络用途 navigation 或 replay" >&2; return 2 ;;
esac
# Jetson's loopback interface (lo) lacks MULTICAST, so CycloneDDS defaults to
# MaxAutoParticipantIndex=9 (10 participants max) under ROS_LOCALHOST_ONLY=1,
# exhausting slots before Nav2 + initial_pose_tf launch. Raise the localhost cap
# without re-declaring lo (which rmw_cyclonedds_cpp already adds for localhost).
export CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>64</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=1

# tmux panes and docker exec can load an unrelated login environment.
# Keep double quotes around the quote-free XML so single-quoted wrappers stay valid.
MPPI_ROS_SETUP="export ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY CYCLONEDDS_URI=\"$CYCLONEDDS_URI\""
