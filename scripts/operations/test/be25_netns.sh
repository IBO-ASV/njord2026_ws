#!/usr/bin/env bash
# Run only in an empty namespace: sudo unshare -n bash scripts/operations/test/be25_netns.sh
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if [[ $EUID != 0 || -z ${SUDO_USER:-} || ${SUDO_USER:-root} == root ||
      $(readlink /proc/self/ns/net) == "$(readlink /proc/1/ns/net)" ||
      $(ip -o link show | awk '{print $2}') != lo: ]]; then
  echo "Run with sudo unshare -n bash $0 from a non-root account" >&2
  exit 1
fi

# Ground LAN and two independent links to the same AGX subnet.
ip link set lo up
ip link add lan type bridge mcast_snooping 0
ip addr add 192.168.1.1/24 dev lan
ip link set lan up
unshare -n sleep 60 &
ns=$!
trap 'kill "$ns" 2>/dev/null || true' EXIT
for i in {1..50}; do
  [[ $(readlink /proc/$ns/ns/net) != "$(readlink /proc/self/ns/net)" ]] && break
  sleep .02
done
kill -0 "$ns"
[[ $(readlink /proc/$ns/ns/net) != "$(readlink /proc/self/ns/net)" ]]
agx() { nsenter -t "$ns" -n "$@"; }
agx ip link set lo up
for nic in end0 wlP1p1s0; do
  ip link add "v$nic" type veth peer name "$nic" netns "$ns"
  ip link set "v$nic" master lan up
  agx ip link set "$nic" up
done
agx ip addr add 192.168.1.5/24 dev end0 metric 100
agx ip addr add 192.168.1.233/24 dev wlP1p1s0 metric 600
agx ip route add 192.168.1.0/24 dev end0 src 192.168.1.5 metric 5
agx ip route add 192.168.1.151/32 dev end0 metric 100
agx ip route add unreachable 192.168.1.151/32 metric 32760
agx sysctl -qw net.ipv4.conf.end0.ignore_routes_with_linkdown=1

probe='
set -e
source /opt/ros/jazzy/setup.bash
source ../agx_dds.bash "$1"
ROS_DOMAIN_ID=93 python3 - "$1" <<"PY"
import sys, time
import rclpy
from std_msgs.msg import String
role = sys.argv[1]
rclpy.init(args=[])
node = rclpy.create_node("be25_" + role)
topic = "/njord_be25_check"
pub = node.create_publisher(String, topic, 10)
received = []
def receive(msg):
    if msg.data != role:
        received.append(time.monotonic())
node.create_subscription(String, topic, receive, 10)
node.create_timer(0.1, lambda: pub.publish(String(data=role)))
start = time.monotonic()
while time.monotonic() - start < 23:
    rclpy.spin_once(node, timeout_sec=0.1)
end = time.monotonic()
node.destroy_node()
rclpy.shutdown()
if not received or received[0] - start > 4:
    sys.exit(role + " discovery failed or late")
gap = max(b-a for a,b in zip(received, received[1:] + [end]))
print(f"{role} received={len(received)} max_gap={gap:.3f}s")
sys.exit(int(gap >= 0.5))
PY'
agx runuser -u "$SUDO_USER" -- bash -c "$probe" bash vessel &
vessel=$!
runuser -u "$SUDO_USER" -- bash -c "$probe" bash ground &
ground=$!
sleep 6
agx ip route get 192.168.1.151 | grep 'dev end0'
# Drop carrier, keeping end0 administratively up and its address assigned.
ip link set vend0 down
sleep .3
agx ip route get 192.168.1.1 from 192.168.1.5 | grep 'dev wlP1p1s0'
if agx ip route get 192.168.1.151; then exit 1; fi
sleep 4
agx ip route replace 192.168.1.0/24 dev wlP1p1s0 src 192.168.1.233 metric 5
sleep 5
ip link set vend0 up
sleep 3
agx ip route replace 192.168.1.0/24 dev end0 src 192.168.1.5 metric 5
agx ip route get 192.168.1.1 from 192.168.1.5 | grep 'dev end0'
agx ip route get 192.168.1.151 | grep 'dev end0'
status=0
wait "$ground" || status=1
wait "$vessel" || status=1
exit "$status"
