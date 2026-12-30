#!/usr/bin/env bash
# Start the AGX vessel or Ground PC with matching DDS/service transport.
set -eo pipefail
role=${1:-}
case "$role" in
  vessel) launch_file=agx_bringup.launch.py ;;
  ground) launch_file=ground_pc.launch.py ;;
  *) echo 'Usage: run_agx_pair.sh <vessel|ground> [--rmw cyclonedds|fastdds] [launch arguments...]' >&2; exit 64 ;;
esac
shift
rmw=cyclonedds
if [[ "${1:-}" == --rmw ]]; then
  [[ $# -ge 2 ]] || { echo 'Missing --rmw value' >&2; exit 64; }
  rmw="$2"
  shift 2
fi
[[ "$rmw" == cyclonedds || "$rmw" == fastdds ]] || { echo "Unsupported RMW: $rmw" >&2; exit 64; }
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
source /opt/ros/jazzy/setup.bash
source "${workspace}/install/setup.bash"
export PATH="${HOME}/.local/bin:${PATH}"
if [[ "$rmw" == fastdds ]]; then
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE RMW_FASTRTPS_USE_QOS_FROM_XML
  export ROS_DOMAIN_ID=126 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
  unset ROS_LOCALHOST_ONLY
else
  source "$(dirname -- "${BASH_SOURCE[0]}")/agx_dds.bash" "$role"
fi
cd "${workspace}"
exec ros2 launch robot "${launch_file}" enable_critical_link:=false "$@"
