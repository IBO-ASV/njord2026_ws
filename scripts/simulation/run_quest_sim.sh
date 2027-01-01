#!/usr/bin/env bash
# Domain 116 stays local unless an explicit simulation peer is supplied.
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
set -u
export ROS_DOMAIN_ID=116 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset ROS_STATIC_PEERS CYCLONEDDS_URI ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER
role=both
if [[ ${1:-} == --plant || ${1:-} == --viewer ]]; then
  role=${1#--}
  export ROS_STATIC_PEERS
  ROS_STATIC_PEERS=$(/usr/bin/python3 -I -c 'from ipaddress import IPv4Address; import sys; print(IPv4Address(sys.argv[1]))' "${2:?peer IPv4 required}")
  shift 2
fi
exec 9>>"${XDG_RUNTIME_DIR:-/tmp}/njord-quest-sim-$UID.lock"
if [[ $role != viewer ]]; then
  flock -n 9 || { echo 'Quest sim already running' >&2; exit 1; }
fi
transport=(--wifi --qr)
network=false
weather=()
for arg in "$@"; do
  case "$arg" in
    --local) transport=() ;;
    --network) network=true ;;
    with_task2:=true|encounter:=head_on|encounter:=port|encounter:=starboard|encounter:=none|wind_speed_mps:=*|wind_direction_rad:=*|wave_force_n:=*|wave_period_s:=*|wave_direction_rad:=*|noise:=*|seed:=*) weather+=("$arg") ;;
    *) echo "Unknown simulation argument: $arg" >&2; exit 2 ;;
  esac
done
plant=(ros2 launch njord_sim mission_sim.launch.py task:=harbor model:=mmg
       foxglove:=false wind_speed_mps:=1.5 wave_force_n:=2.0 "${weather[@]}")
if [[ $role == plant ]]; then
  if $network; then echo 'Use --network on Ground' >&2; exit 2; fi
  exec "${plant[@]}"
fi
if [[ $role == viewer && ${#weather[@]} != 0 ]]; then
  echo 'Set weather on the plant host' >&2; exit 2
fi
children=()
cleanup() {
  for pid in "${children[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
  wait || true
  if [[ -n ${access:-} ]]; then unlink "$access"; fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
viewer_cmd=(/usr/bin/python3 -sB scripts/operations/quest_ar/server.py --sim-vr --port 8772 "${transport[@]}")
if $network; then
  monitor=tools/ros2_shell_monitor/monitor.py
  [[ -f $monitor ]] || { echo 'Missing tools/ros2_shell_monitor submodule' >&2; exit 1; }
  ground=${NJORD_QUEST_IP:-192.168.1.1}
  peer=${ROS_STATIC_PEERS:-${NJORD_AGX_ADDRESS:-192.168.1.5}}
  setup='source /opt/ros/jazzy/setup.bash
unset CYCLONEDDS_URI ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=116 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp'
  printf -v setup '%s ROS_STATIC_PEERS=%q' "$setup" "$ground"
  access=$(mktemp)
  ROSNET_KEY=$(openssl rand -hex 24)
  export ROSNET_KEY
  ROS_STATIC_PEERS="$peer" env --default-signal=INT /usr/bin/python3 -sB "$monitor" dashboard \
    --local ground --ssh "agx=${NJORD_AGX_SSH:-ibo@ibo-agx-orin}" --ssh-init "$setup" \
    --probe-ip "ground=$ground" --probe-ip "agx=$peer" --bind 127.0.0.1 --port 0 >"$access" &
  children+=("$!")
  for i in {1..100}; do
    if read -r url <"$access" && [[ $url =~ ^http://127\.0\.0\.1:([0-9]+) ]]; then
      viewer_cmd+=(--network-port "${BASH_REMATCH[1]}")
      break
    fi
    kill -0 "${children[0]}" || exit 1
    sleep .1
  done
  [[ ${viewer_cmd[-2]} == --network-port ]] || { echo 'Network monitor timeout' >&2; exit 1; }
fi
if [[ $role == both ]]; then
  log=$(mktemp -t njord-harbor-XXXXXX.log)
  echo "SIM VR · domain 116 · $log"
  env --default-signal=INT "${plant[@]}" >"$log" 2>&1 &
  children+=("$!")
fi
env --default-signal=INT "${viewer_cmd[@]}" &
children+=("$!")
wait -n "${children[@]}" || { if [[ -n ${log:-} ]]; then tail -15 "$log" >&2; fi; exit 1; }
