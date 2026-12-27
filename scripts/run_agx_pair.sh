#!/usr/bin/env bash
# Start the AGX vessel or Ground PC with matching DDS/service transport.
set -eo pipefail
role=${1:-}
case "$role" in
  vessel) launch_file=agx_bringup.launch.py; domain=126 ;;
  ground) launch_file=ground_pc.launch.py; domain=126 ;;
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
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/jazzy/setup.bash
source "${workspace}/install/setup.bash"
export PATH="${HOME}/.local/bin:${PATH}"
if [[ "$rmw" == fastdds ]]; then
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE RMW_FASTRTPS_USE_QOS_FROM_XML
else
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  if [[ "$role" == ground && -n "${NJORD_GROUND_CYCLONEDDS_URI:-}" ]]; then
    export CYCLONEDDS_URI="$NJORD_GROUND_CYCLONEDDS_URI"
  else
    case "$role" in
      vessel) peer_address=${NJORD_GROUND_ADDRESS:-192.168.1.1} ;;
      ground) peer_address=${NJORD_AGX_ADDRESS:-192.168.1.233} ;;
    esac
    # Route lookup separates the shore link from LiDAR Ethernet, even on the same subnet.
    if ! local_address=$(ip -4 route get "$peer_address" | awk '{for (i=1;i<NF;i++) if ($i=="src") {print $(i+1); exit}}') ||
      [[ ! "$local_address" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
      echo "Cannot select $role DDS interface for $peer_address. Check the IPv4 route to the peer." >&2
      exit 1
    fi
    export CYCLONEDDS_URI="<CycloneDDS><Domain Id=\"any\"><General><Interfaces><NetworkInterface address=\"${local_address}\" /></Interfaces><AllowMulticast>spdp</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>"
    echo "$role DDS interface address: $local_address (route to $peer_address)" >&2
  fi
fi
export ROS_DOMAIN_ID="${domain}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
cd "${workspace}"
exec ros2 launch robot "${launch_file}" enable_critical_link:=false "$@"
