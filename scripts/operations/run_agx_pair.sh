#!/usr/bin/env bash
# Start the AGX vessel or Ground PC with matching DDS/service transport.
set -eo pipefail
role=${1:-}
case "$role" in
  vessel) launch_file=agx_bringup.launch.py ;;
  ground) launch_file=ground_pc.launch.py ;;
  *) echo 'Usage: run_agx_pair.sh <vessel|ground> [--rmw cyclonedds|fastdds] [--mr|--mr-adb|--mr-https HOST CERT KEY|--quest GROUND_IP|--no-quest] [--mission-control] [--tracker-keys] [--pool25|--map FILE [--initial X Y Z YAW]] [launch arguments...]' >&2; exit 64 ;;
esac
shift
rmw=cyclonedds
mr=false
transport=(--wifi)
tls_check=(--cacert "$HOME/.config/njord/quest-ar/wifi.pem")
ar_pid=
monitor_key=
map_args=()
commands=()
tracker_keys=false
quest_ip=
if [[ $role == ground ]]; then quest_ip=192.168.1.1; mr=true; fi
while (($#)); do
  case "$1" in
    --tracker-keys) [[ $role == ground ]] || exit 64; tracker_keys=true; shift ;;
    --mission-control) commands=(--mission-control); shift ;;
    --mr) mr=true; shift ;;
    --mr-adb) mr=true; transport=(--adb); tls_check=(); shift ;;
    --mr-https)
      (( $# >= 4 )) || { echo 'Expected HOST CERT KEY' >&2; exit 64; }
      mr=true
      transport=(--https "$2" "$3" "$4")
      tls_check=()
      shift 4 ;;
    --pool25)
      mr=true
      map_args+=(--map "$HOME/.local/share/njord-quest/maps/siota_25m.pcd")
      shift ;;
    --map|--initial)
      n=2
      if [[ $1 == --initial ]]; then n=5; fi
      (( $# >= n )) || { echo "Missing $1 value" >&2; exit 64; }
      mr=true
      map_args+=("${@:1:n}")
      shift "$n" ;;
    --no-quest) mr=false; quest_ip=; shift ;;
    --rmw|--quest)
      [[ -n ${2:-} ]] || { echo "Missing $1 value" >&2; exit 64; }
      if [[ $1 == --rmw ]]; then
        rmw=$2
      else
        [[ $role == ground ]] || { echo '--quest requires ground' >&2; exit 64; }
        mr=false
        quest_ip=$2
      fi
      shift 2 ;;
    *) break ;;
  esac
done
[[ "$rmw" == cyclonedds || "$rmw" == fastdds ]] || { echo "Unsupported RMW: $rmw" >&2; exit 64; }
if (( ${#commands[@]} )) && ! $mr; then
  echo '--mission-control requires Ground MR' >&2
  exit 64
fi
if $mr && [[ $quest_ip != 192.168.1.1 ]]; then
  echo '--mr requires ground on 192.168.1.1 with Quest enabled' >&2
  exit 64
fi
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
if $tracker_keys; then
  exec /usr/bin/python3 -sB scripts/operations/tracker_keys.py
fi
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
listen=(--quest "$quest_ip")
if $mr; then
  listen=(--bind 127.0.0.1)
  monitor_key=$(openssl rand -hex 24)
fi
access=$(mktemp "${XDG_RUNTIME_DIR:?}/njord-pair.XXXXXX")
ROSNET_KEY="${monitor_key:-${ROSNET_KEY:-}}" env --default-signal=INT python3 -B "$monitor" dashboard \
  --local ground --ssh "agx=${NJORD_AGX_SSH:-ibo@ibo-agx-orin}" --ssh-init "$setup" \
  --probe-ip "ground=$quest_ip" --probe-ip "agx=${NJORD_AGX_ADDRESS:-192.168.1.5}" \
  "${listen[@]}" --port 0 > "$access" &
dashboard=$!
cleanup() {
  if [[ -n ${ar_pid:-} ]]; then
    kill -INT "$ar_pid" 2>/dev/null || true
    wait "$ar_pid" || true
  fi
  kill -INT "$dashboard" 2>/dev/null || true
  wait "$dashboard" || true
  rm -f -- "$access"
}
trap cleanup EXIT
wait_ready() {
  local pid=$1
  shift
  for _ in {1..100}; do
    kill -0 "$pid" 2>/dev/null || break
    if read -r url < "$access" && curl --noproxy '*' -fs --max-time 1 "$@" "${url%%#*}" >/dev/null; then
      return 0
    fi
    sleep .1
  done
  echo 'Quest server failed to start' >&2
  return 1
}
wait_ready "$dashboard"
if $mr; then
  port=${url%/}
  : > "$access"
  # Keep the monitor on localhost. Only the MR server receives its key.
  ROSNET_KEY="$monitor_key" env --default-signal=INT /usr/bin/python3 -sB \
    "$workspace/scripts/operations/quest_ar/server.py" "${transport[@]}" --port 0 --qr \
    "${commands[@]}" "${map_args[@]}" --network-port "${port##*:}" > "$access" &
  ar_pid=$!
  wait_ready "$ar_pid" "${tls_check[@]}"
  echo 'Quest 3S · MR / Network + Odom'
  if (( ${#commands[@]} )); then echo 'Mission Control enabled: QR grants AUTO start and stop access'; fi
else
  echo 'ROS 2 network monitor (Quest 3S)'
fi
if [[ -t 1 ]]; then cat "$access"; fi
echo "Show QR again: cat $access"
"${launch[@]}"
