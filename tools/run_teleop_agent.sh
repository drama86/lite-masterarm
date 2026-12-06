#!/usr/bin/env bash
set -eo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
python3 "$repo_root/tools/make_dds_profile.py" --upgrade-existing "$HOME/.config/masterarm/fastdds-ad10.xml"
source /opt/ros/humble/setup.bash
source "$repo_root/ros2_ws/install_ad10/setup.bash"
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/.config/masterarm/fastdds-ad10.xml"
unset FASTDDS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER RMW_FASTRTPS_USE_QOS_FROM_XML FASTDDS_BUILTIN_TRANSPORTS
exec ros2 launch slavearm_pkg teleop_agent.launch.py
