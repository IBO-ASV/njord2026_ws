#!/usr/bin/env bash
# Start the idle velocity tuner in the same ROS domain as the AGX vessel.
set -eo pipefail
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
source /opt/ros/jazzy/setup.bash
source "${workspace}/install/setup.bash"
export PATH="${HOME}/.local/bin:${PATH}"
source "${workspace}/scripts/operations/agx_dds.bash" vessel
if [[ "${1:-}" == yaw ]]; then
  shift
  exec ros2 run velocity_autotuner yaw_autotuner "$@"
fi
exec ros2 launch velocity_autotuner velocity_autotuner.launch.py "$@"
