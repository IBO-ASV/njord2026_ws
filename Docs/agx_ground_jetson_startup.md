# AGX vessel + ground Jetson startup

Verified on 2026-10-13 (JST). Both workspaces: `/home/ibo/njord2026_ws`.

- Vessel AGX: `ibo@100.73.137.72`, ROS domain 5.
- Ground Jetson: `ibo@100.115.34.103`, ROS domain 6.
- Branch on both: `fix/agx-startup`. Their original `test07089` commit IDs differ.

## Start the current direct DDS pair

Start the receiver first, once per host:

```bash
# Ground Jetson
./scripts/run_agx_pair.sh ground
# Vessel AGX, with thruster output disabled for startup checks
./scripts/run_agx_pair.sh vessel enable_thruster:=false
```

The helper sets the ROS environment before starting `ros2 launch` so component
loading and launch-time service clients use the same transport. Both roles use
ROS domain 126 and CycloneDDS by default on IBO_net. Ground selects its LAN interface
from the route to `NJORD_AGX_ADDRESS` (default `192.168.1.233`). Set
`NJORD_GROUND_CYCLONEDDS_URI` only for a custom Ground profile.
Both roles clear ROS_STATIC_PEERS. Ground prefers multicast data on
`239.192.126.1`. Connect both `end0` and `wlP1p1s0` to the same Deco LAN
before starting AGX nodes. Both interfaces receive DDS data even during
normal operation. AGX unicast transmission relies on OS route failover.
For standalone nodes, source ROS and then `source scripts/agx_dds.bash vessel`
(or `ground`) before starting them. Restart old nodes once to apply the profile.
Use
`--rmw fastdds` immediately after the role on both hosts to select Fast DDS.
The helper defaults to sending joystick and heartbeat over DDS.

The Livox Ethernet network also uses `192.168.1.0/24`. Keep the route to the
installed sensor on its Ethernet port. On this AGX,
`ip -4 route get 192.168.1.151` should select `dev end0 src 192.168.1.5`.

Vessel bringup enables Livox by default. It pings the configured addresses and
selects MID‑360 at `192.168.1.151` or MID‑360S at `192.168.1.114` when exactly
one model replies. If neither replies, the background probe keeps retrying
while the other vessel nodes start and run. The LiDAR driver starts once one
model replies. If both reply, bringup logs a warning and skips the LiDAR
driver. Use `lidar_model:=mid360` or `lidar_model:=mid360s` to bypass the probe,
or `enable_mid360:=false` to disable LiDAR.

The vessel starts Foxglove Bridge at `ws://192.168.1.233:8765`. Pass
`foxglove_address:=<bind-address>` or `foxglove_port:=<port>` to the vessel
command to change the listener. Pass `enable_foxglove_bridge:=false` to disable it.

When ZED 2i is detected at launch, the vessel sends its front video by JPEG-RTP
to Ground PC at `192.168.1.1:5600` over UDP. The Ground PC receives it on
`/ground_video/image/compressed`. The video destination follows
`NJORD_GROUND_ADDRESS` and can be overridden with `ground_video_host:=<ground-ip>`.

The vessel wiring puts MAIN at Y = +100 mm and SUB at Y = −100 mm relative to
`zikoiti_base`. The default UM982 heading baseline correction is −90°.
If the wiring is changed to match the tri omni layout, pass
`swap_gnss_antennas:=false` to update both the URDF and the heading correction.

## October 13 startup record

The historical check used Zenoh over Tailscale and a separate critical link.
Ground Foxglove listened on TCP 8765 and front JPEG-RTP used UDP 5600.
Thruster output, alert lamp output, BMS, back camera, Nav2, and MID360 were
disabled for that check. UM982 and ZED were enabled only when their known by-id
paths existed.

## Installed dependencies and build

AGX required `ros-jazzy-xacro`, `ros-jazzy-robot-localization`, and
`gstreamer1.0-libav`; ground required `gstreamer1.0-libav`.
Both have `rmw_cyclonedds_cpp`. The AGX was missing Zenoh; the existing
ARM64 v1.10.1 executable from the ground Jetson was installed into
`~/.local/bin/zenoh-bridge-ros2dds` on AGX.

The AGX CUDA path must be visible before configuring GPU packages:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PATH=/usr/local/cuda/bin:$PATH
export CUDACXX=/usr/local/cuda/bin/nvcc
export NJORD_PROFILE=jetson
colcon build --symlink-install --packages-select njord_platform zed2i_driver \
  foxglove_image_preview robot --cmake-clean-cache --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon build --symlink-install --packages-select mission_manager robot
```

The authenticated critical link uses UDP 45101 over Tailscale. A newly generated
shared key was provisioned with user approval at `/etc/njord/critical_link.key`
on both machines, mode 0600. The key is not stored in Git or this document.

## Verification

- ZED 2i serial 34432991: SDK opened, HD720 at 15 fps; images measured
  approximately 14.6 Hz and depth approximately 14.2 Hz.
- Hardware JPEG encoding started; ground received approximately 2.7 fps.
- Zenoh TCP connection established over Tailscale.
- Ground `/mission/get_status` returned IDLE, MANUAL requested, AUTO prohibited.
- Ground received transient-local `/mission/status`.
- AGX received `/heartbeat/ground_station` through critical link at 1.0 Hz.
- Hardware thruster writer was not started.
- Final running logs: AGX `/tmp/njord-startup-check/agx-active.log`,
  ground `/tmp/njord-startup-check/ground-complete.log`; no launch process
  crash was found in these final logs. Absent SBUS device warns repeatedly.
- Installed-resource regression tests: 3 passed. Existing registry/geodesy
  tests: 13 passed, 1 failed on the unchanged Task 2 runtime-readiness
  expectation (`buoy_perception` versus an empty set); not changed here.

## Hardware limits

MID360 addresses in the configurations (`192.168.1.114`, `192.168.1.151`)
did not respond to ping or ARP on the connected AGX Ethernet segment. A
192.168.1.5/24 alias was temporarily added for this check and then removed.
MID360 data startup is therefore unverified. The checked-in Livox SDK/driver
submodules already had staged deletions; these existing changes were preserved.

No UM982 by-id device, BMS, SBUS, or back camera was confirmed. The CP2102
serial device was present, but motor actuation was not tested. Autonomous
navigation and vehicle motion were not tested. No boot-time service was enabled.

For a connected MID360, first establish its dedicated network/IP and build the
Livox driver without overwriting existing submodule changes; then explicitly
start `./scripts/run_agx_pair.sh vessel enable_thruster:=false enable_mid360:=true`.

## Fixes

Mission Manager and return-home monitor now locate configuration under the
installed ament package share rather than relative to Python `site-packages`.
The ground wrapper owns Foxglove's port explicitly, avoiding generic `port`
arguments from video receiver includes leaking into the WebSocket server.

DDS/Zenoh deployment reference:
https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds
