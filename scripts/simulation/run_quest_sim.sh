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
if [[ ${1:-} == --local ]]; then transport=(); shift; fi
viewer_cmd=(/usr/bin/python3 -sB scripts/operations/quest_ar/server.py --sim-vr --port 8772 "${transport[@]}")
if [[ $role == viewer ]]; then
  (( $# == 0 )) || { echo 'Set weather on the plant host' >&2; exit 2; }
  exec "${viewer_cmd[@]}"
fi
for arg in "$@"; do
  case "$arg" in
    with_task2:=true|encounter:=head_on|encounter:=port|encounter:=starboard|encounter:=none|wind_speed_mps:=*|wind_direction_rad:=*|wave_force_n:=*|wave_period_s:=*|wave_direction_rad:=*|noise:=*|seed:=*) ;;
    *) echo "Unknown simulation argument: $arg" >&2; exit 2 ;;
  esac
done
plant=(ros2 launch njord_sim mission_sim.launch.py task:=harbor model:=mmg
       foxglove:=false wind_speed_mps:=1.5 wave_force_n:=2.0 "$@")
if [[ $role == plant ]]; then exec "${plant[@]}"; fi
log=$(mktemp -t njord-harbor-XXXXXX.log)
echo "SIM VR · domain 116 · $log"
env --default-signal=INT "${plant[@]}" >"$log" 2>&1 &
sim=$!
env --default-signal=INT "${viewer_cmd[@]}" &
viewer=$!
cleanup() {
  kill -INT "$viewer" "$sim" 2>/dev/null || true
  wait "$viewer" "$sim" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
wait -n "$sim" "$viewer" || { tail -15 "$log" >&2; exit 1; }
