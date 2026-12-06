#!/usr/bin/env bash
# PC entry for local CAN control and the deployed Jetson console.
set -eo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
dds_profile="$HOME/.config/masterarm/fastdds-pc.xml"
for required in /opt/ros/humble/setup.bash "$repo_root/ros2_ws/install_pc/setup.bash"; do
  if [[ ! -f "$required" ]]; then
    echo "Missing $required; see the environment and build instructions in README.md." >&2
    exit 1
  fi
done
source /opt/ros/humble/setup.bash
source "$repo_root/ros2_ws/install_pc/setup.bash"
# This entry selects the deployment profile explicitly for the GUI and all
# children. Do not let inherited discovery-server/XML overrides replace it.
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER
unset RMW_FASTRTPS_USE_QOS_FROM_XML FASTDDS_BUILTIN_TRANSPORTS
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
if [[ -e "$dds_profile" || -L "$dds_profile" ]]; then
  if ! python3 "$repo_root/tools/make_dds_profile.py" --upgrade-existing "$dds_profile"; then
    echo "Invalid Fast DDS configuration: $dds_profile" >&2
    exit 1
  fi
  export MASTERARM_PC_MODE=dual ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
  export FASTRTPS_DEFAULT_PROFILES_FILE="$dds_profile"
else
  export MASTERARM_PC_MODE=local ROS_DOMAIN_ID=168 ROS_LOCALHOST_ONLY=1
fi
cd "$repo_root"
exec python3 "$repo_root/ros2_ws/src/masterarm_pkg/src/main.py" "$@"
