#!/usr/bin/env bash
# Start the AGX vessel or Ground PC with matching DDS/service transport.
set -eo pipefail
role=${1:-}
case "$role" in
  vessel) launch_file=agx_bringup.launch.py ;;
  ground) launch_file=ground_pc.launch.py ;;
  *) echo 'Usage: run_agx_pair.sh <vessel|ground> [--rmw cyclonedds|fastdds] [--quest GROUND_IP|--no-quest] [launch arguments...]' >&2; exit 64 ;;
esac
shift
rmw=cyclonedds
quest_ip=
if [[ $role == ground ]]; then quest_ip=192.168.1.1; fi
while (($#)); do
  case "$1" in
    --no-quest) quest_ip=; shift ;;
    --rmw|--quest)
      [[ -n ${2:-} ]] || { echo "Missing $1 value" >&2; exit 64; }
      if [[ $1 == --rmw ]]; then
        rmw=$2
      else
        [[ $role == ground ]] || { echo '--quest requires ground' >&2; exit 64; }
        quest_ip=$2
      fi
      shift 2 ;;
    *) break ;;
  esac
done
[[ "$rmw" == cyclonedds || "$rmw" == fastdds ]] || { echo "Unsupported RMW: $rmw" >&2; exit 64; }
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
source /opt/ros/jazzy/setup.bash
source "${workspace}/install/setup.bash"
export PATH="${HOME}/.local/bin:${PATH}"
configure_fastdds() {
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE RMW_FASTRTPS_USE_QOS_FROM_XML
  export ROS_DOMAIN_ID=126 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
  unset ROS_LOCALHOST_ONLY
}
if [[ "$rmw" == fastdds ]]; then
  configure_fastdds
else
  source "$(dirname -- "${BASH_SOURCE[0]}")/agx_dds.bash" "$role"
fi
cd "${workspace}"
launch=(ros2 launch robot "$launch_file" enable_critical_link:=false "$@")
[[ -n $quest_ip ]] || exec "${launch[@]}"

monitor="$workspace/tools/ros2_shell_monitor/monitor.py"
if [[ ! -r $monitor ]]; then
  echo 'Run git submodule update --init tools/ros2_shell_monitor or start ground with --no-quest.' >&2
  exit 1
fi

# Match the pair's DDS environment even before the vessel nodes start.
setup='source /opt/ros/jazzy/setup.bash'
if [[ $rmw == cyclonedds ]]; then
  setup+="
$(declare -f njord_configure_agx_dds)
njord_configure_agx_dds vessel"
else
  setup+="
$(declare -f configure_fastdds)
configure_fastdds"
fi
access=$(mktemp "${XDG_RUNTIME_DIR:?}/njord-pair.XXXXXX")
env --default-signal=INT python3 -B "$monitor" dashboard \
  --local ground --ssh "agx=${NJORD_AGX_SSH:-ibo@ibo-agx-orin}" --ssh-init "$setup" \
  --probe-ip "ground=$quest_ip" --probe-ip "agx=${NJORD_AGX_ADDRESS:-192.168.1.5}" \
  --quest "$quest_ip" --port 0 > "$access" &
dashboard=$!
cleanup() {
  kill -INT "$dashboard" 2>/dev/null || true
  wait "$dashboard" || true
  rm -f -- "$access"
}
trap cleanup EXIT
for _ in {1..100}; do
  kill -0 "$dashboard" 2>/dev/null || { echo 'Quest dashboard failed to start' >&2; exit 1; }
  if read -r url < "$access" && curl --noproxy '*' -fs --max-time 1 "$url" >/dev/null; then
    echo 'ROS 2 network monitor (Quest 3S)'
    # Keep the access key and QR out of redirected launch logs.
    if [[ -t 1 ]]; then cat "$access"; fi
    echo "Show QR again: cat $access"
    "${launch[@]}"
    exit
  fi
  sleep .1
done
echo 'Quest dashboard timed out' >&2
exit 1
