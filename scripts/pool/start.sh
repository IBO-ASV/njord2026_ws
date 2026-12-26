#!/usr/bin/env bash
set -eo pipefail
cd "$HOME/njord_pool_mr"
source "$HOME/njord2026_ws/install/setup.bash"
source install/local_setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=126
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET NJORD_POOL_TEST=1
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex><Peers><Peer Address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
mkdir -p "$HOME/pool_runs"
exec 9>"$HOME/pool_runs/console.lock"
flock -n 9 || { echo "Pool console already running"; exit 1; }
"$(ros2 pkg prefix foxglove_bridge)/lib/foxglove_bridge/foxglove_bridge" --ros-args -p address:=127.0.0.1 -p port:=8767 -p "capabilities:=[services, parameters, connectionGraph]" > "$HOME/pool_runs/bridge.log" 2>&1 &
bridge=$!
trap 'kill -TERM "$bridge" 2>/dev/null || true' EXIT
python3 scripts/pool/console_node.py
