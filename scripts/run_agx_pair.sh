#!/usr/bin/env bash
# Start the AGX vessel or ground role using the selected YAML backend.
set -eo pipefail

role="${1:-}"
case "$role" in
  vessel|ground) ;;
  *) echo 'Usage: run_agx_pair.sh <vessel|ground> [--sim|--hardware] [--vrx] [--gui] [launch arguments...]' >&2; exit 64 ;;
esac
shift

mode_override=""
simulation_backend=native
gui=false
while [[ $# -gt 0 ]]; do
  case "$1" in
    --sim|--simulation) mode_override=simulation; shift ;;
    --hardware) mode_override=hardware; shift ;;
    --vrx) simulation_backend=vrx; shift ;;
    --gui) gui=true; shift ;;
    --mode)
      if [[ $# -lt 2 ]]; then echo 'Missing value after --mode' >&2; exit 64; fi
      mode_override="$2"
      shift 2
      ;;
    --mode=simulation) mode_override=simulation; shift ;;
    --mode=hardware) mode_override=hardware; shift ;;
    *) break ;;
  esac
done
if [[ -n "$mode_override" && "$mode_override" != "hardware" && "$mode_override" != "simulation" ]]; then
  echo "Invalid mode: $mode_override (choose hardware or simulation)" >&2
  exit 64
fi

workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
config_file="${NJORD_BRINGUP_MODE_FILE:-${workspace}/src/njord_simulation/config/bringup_mode.yaml}"
if [[ ! -f "$config_file" ]]; then
  echo "Bringup mode YAML not found: $config_file" >&2
  exit 66
fi
if [[ -n "$mode_override" ]]; then
  mode="$mode_override"
else
  mode=$(/usr/bin/python3 - "$config_file" <<'PY'
import sys
import yaml

with open(sys.argv[1], encoding="utf-8") as stream:
    config = yaml.safe_load(stream) or {}
mode = config.get("mode")
if mode not in {"hardware", "simulation"}:
    raise SystemExit("mode in bringup_mode.yaml must be 'hardware' or 'simulation'")
print(mode)
PY
  )
fi

if [[ "$simulation_backend" == "vrx" && "$mode" != "simulation" ]]; then
  echo '--vrx requires --sim or mode: simulation in the YAML' >&2
  exit 64
fi
if [[ "$gui" == true && ("$simulation_backend" != "vrx" || "$role" != "vessel" || "$mode" != "simulation") ]]; then
  echo '--gui requires vessel --sim --vrx' >&2
  exit 64
fi
if [[ "$simulation_backend" == "vrx" && "$role" != "vessel" ]]; then
  echo '--vrx is vessel-only; start ground with --sim' >&2
  exit 64
fi

if [[ "$mode" == "hardware" ]]; then
  case "$role" in
    vessel) launch_file=agx_bringup.launch.py; domain=5 ;;
    ground) launch_file=ground_jetson.launch.py; domain=6 ;;
  esac
  ros_distro=jazzy
else
  # The simulator and ground visualization share one host and DDS domain.
  domain=5
  ros_distro=humble
fi

echo "Njord bringup: mode=${mode}, role=${role}, ROS=${ros_distro}, domain=${domain}"
ros_setup="/opt/ros/${ros_distro}/setup.bash"
if [[ ! -r "$ros_setup" ]]; then
  echo "Required ROS setup is missing: $ros_setup" >&2
  exit 69
fi
if [[ ! -r "${workspace}/install/setup.bash" ]]; then
  echo "Workspace overlay is missing: ${workspace}/install/setup.bash" >&2
  exit 69
fi

source "$ros_setup"
if [[ "$mode" == "simulation" ]]; then
  base_overlay="${NJORD_BASE_OVERLAY:-${HOME}/njord2026_ws/install/setup.bash}"
  if [[ -r "$base_overlay" ]]; then source "$base_overlay"; fi
  if [[ "$simulation_backend" == "vrx" ]]; then
    vrx_overlay="${NJORD_VRX_OVERLAY:-${HOME}/vrx_humble_ws/install/setup.bash}"
    if [[ ! -r "$vrx_overlay" ]]; then
      echo "VRX overlay is required for --vrx: $vrx_overlay" >&2
      exit 69
    fi
    source "$vrx_overlay"
  fi
fi
source "${workspace}/install/setup.bash"
export PATH="${HOME}/.local/bin:${PATH}"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${workspace}/src/robot/config/cyclonedds_agx.xml"
export ROS_DOMAIN_ID="${domain}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
cd "${workspace}"

if [[ "$mode" == "hardware" ]]; then
  if [[ "$simulation_backend" == "vrx" ]]; then
    echo '--vrx can only be used with --sim or a simulation YAML mode' >&2
    exit 64
  fi
  exec ros2 launch robot "${launch_file}" "$@"
fi

if [[ "$role" == "vessel" ]]; then
  if [[ "$simulation_backend" == "vrx" ]]; then
    headless=True
    if [[ "$gui" == true ]]; then headless=False; fi
    exec ros2 launch njord_simulation vrx_sensors.launch.py headless:="$headless" "$@"
  fi
  exec ros2 launch njord_simulation navigation.launch.py "$@"
fi
if [[ "$simulation_backend" == "vrx" ]]; then
  echo '--vrx is a vessel-only option; start ground with: run_agx_pair.sh ground --sim' >&2
  exit 64
fi

# Ground visualization joins the simulator's local ROS graph directly.
# This launch publishes markers and Foxglove telemetry only; it has no
# joystick, critical-link, Zenoh, NTRIP, camera receiver, or hardware driver.
exec ros2 launch njord_simulation ground.launch.py "$@"
