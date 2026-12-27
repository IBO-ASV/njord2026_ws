#!/usr/bin/env bash
# Start the AGX vessel or Ground PC with matching DDS/service transport.
set -eo pipefail
case "${1:-}" in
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
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
source /opt/ros/jazzy/setup.bash
source "${workspace}/install/setup.bash"
export PATH="${HOME}/.local/bin:${PATH}"
if [[ "$rmw" == fastdds ]]; then
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE RMW_FASTRTPS_USE_QOS_FROM_XML
else
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [[ "$launch_file" == ground_pc.launch.py ]]; then
  if [[ -n "${NJORD_GROUND_CYCLONEDDS_URI:-}" ]]; then
    export CYCLONEDDS_URI="$NJORD_GROUND_CYCLONEDDS_URI"
  else
    # Select the Ground interface on the route to the AGX sharing client.
    agx_address="${NJORD_AGX_ADDRESS:-192.168.1.233}"
    if ! agx_route=$(ip -4 route get "$agx_address"); then
      echo "No IPv4 route to AGX at $agx_address. Check the Ground network connection or NJORD_AGX_ADDRESS." >&2
      exit 1
    fi
    ground_address=$(awk '{for (i=1;i<NF;i++) if ($i=="src") {print $(i+1); exit}}' <<< "$agx_route")
    if [[ ! "$ground_address" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
      echo "Cannot select DDS interface for $agx_address; set NJORD_GROUND_CYCLONEDDS_URI explicitly." >&2
      exit 1
    fi
    if [[ -z "${NJORD_AGX_ADDRESS:-}" ]] &&
       [[ ! "$ground_address" =~ ^192\.168\.1\.[0-9]+$ || "$agx_route" == *" via "* || "$ground_address" == "$agx_address" ]]; then
      echo "Expected a direct route to AGX at $agx_address from 192.168.1.0/24. Found: ${agx_route%%$'\n'*}" >&2
      echo "Check the Ground Ethernet sharing connection, or set NJORD_AGX_ADDRESS for a different network." >&2
      exit 1
    fi
    export CYCLONEDDS_URI="<CycloneDDS><Domain Id=\"any\"><General><Interfaces><NetworkInterface address=\"${ground_address}\" /></Interfaces><AllowMulticast>spdp</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>"
    echo "Ground DDS interface address: $ground_address (route to $agx_address)" >&2
  fi
else
  export CYCLONEDDS_URI="${workspace}/src/bringup/robot/config/cyclonedds_agx.xml"
fi
fi
export ROS_DOMAIN_ID="${domain}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
cd "${workspace}"
exec ros2 launch robot "${launch_file}" enable_critical_link:=false "$@"
