#!/usr/bin/env bash
set -euo pipefail

usage() {
  printf '%s\n' 'Usage: tools/dev.sh build pc|jetson [colcon build options...]' \
    '       tools/dev.sh test pc|jetson'
}

if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  usage
  exit 0
fi
if (( $# < 2 )); then
  usage >&2
  exit 2
fi

action="$1"
role="$2"
shift 2
case "$action" in
  build) ;;
  test)
    if (( $# )); then
      usage >&2
      exit 2
    fi
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac

role_arch="$(uname -m)"
case "$role" in
  pc)
    suffix=pc
    opposite=ad10
    package=masterarm_pkg
    ;;
  jetson)
    if [[ "$role_arch" != aarch64 && "$role_arch" != arm64 ]]; then
      echo 'Run Jetson builds and tests on the ARM64 target.' >&2
      exit 1
    fi
    suffix=ad10
    opposite=pc
    package=slavearm_pkg
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
workspace="$repo_root/ros2_ws"
underlay=/opt/ros/humble/setup.bash
if [[ ! -f "$underlay" ]]; then
  echo 'ROS 2 Humble is required.' >&2
  exit 1
fi

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
if [[ "$action" == build ]]; then
  if [[ ":${AMENT_PREFIX_PATH:-}:" == *"/install_$opposite/"* ]]; then
    echo 'The opposite machine install prefix is sourced; use a clean terminal.' >&2
    exit 1
  fi
  # Keep the generated setup scripts tied to the Humble underlay.
  unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
  set +u
  source "$underlay"
  set -u

  cd "$workspace"
  build_dir="build_$suffix"
  arch_file="$build_dir/.teleop_arch"
  if [[ -f "$arch_file" && "$(cat "$arch_file")" != "$role_arch" ]]; then
    echo 'Build artifacts belong to another architecture; use a fresh role directory.' >&2
    exit 1
  fi
  mkdir -p "$build_dir"
  printf '%s\n' "$role_arch" > "$arch_file"

  printf 'Role: %s; architecture: %s; packages: teleop_interfaces %s\n' "$role" "$role_arch" "$package"
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
  exec colcon --log-base "log_$suffix" build --base-paths src/teleop_interfaces "src/$package" \
    --build-base "$build_dir" --install-base "install_$suffix" \
    --packages-select teleop_interfaces "$package" --symlink-install "$@"
fi

set +u
source "$underlay"
source "$workspace/install_$suffix/setup.bash"
set -u

# Keep test discovery on loopback, independent of the deployment profiles.
export ROS_LOCALHOST_ONLY=1
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
unset ROS_DISCOVERY_SERVER RMW_FASTRTPS_USE_QOS_FROM_XML FASTDDS_BUILTIN_TRANSPORTS
if [[ "$role" == pc ]]; then
  python3 "$repo_root/tests/test_teleop_core.py"
else
  export ROS_DOMAIN_ID=152
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest "$workspace/src/slavearm_pkg/test" -q
fi
