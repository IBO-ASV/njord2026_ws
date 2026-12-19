[日本語版](README.ja.md)

# Njord simulation entry point

## AGX pair hardware / simulation mode

The default is the real AGX pair. Run the same role command used by the
hardware procedure; omitting a mode flag selects `hardware` from the YAML:

```bash
# Vessel AGX
./scripts/operations/run_agx_pair.sh vessel

# Ground Jetson
./scripts/operations/run_agx_pair.sh ground
```

For simulation, add `--sim` after the role. On one PC, open two terminals and
run both roles with that flag:

```bash
./scripts/operations/run_agx_pair.sh vessel --sim
./scripts/operations/run_agx_pair.sh ground --sim
```

To open the Gazebo editing GUI in WSLg, add `--gui`:

```bash
./scripts/operations/run_agx_pair.sh vessel --sim --vrx --gui
```

Gazebo Garden opens the VRX scene. Its toolbar includes a scene tree and
transform controls; use these to inspect and move entities while running.
Choose **File → Save world as** in Gazebo to export the current layout. WSLg
must be available (the WSL environment used for this setup exposes
`DISPLAY=:0` and `WAYLAND_DISPLAY`).

The persistent default training layout is
`src/njord_simulation/config/vrx_scenarios/njord_training.yaml`. It defines
the primary vessel pose, optional other WAM-V poses, colored collision-enabled
buoys, and rectangular collision-enabled quay segments. All positions are
Gazebo ENU meters and yaw is radians. Edit this file and restart VRX to load
a repeatable scenario. `other_vessels` spawns additional VRX WAM-Vs.

For competition traffic that follows a timed, straight, constant-speed track,
use `traffic_vessels` instead. Each entry sets its start pose, optional mesh,
collision box, start delay, speed in m/s and duration in seconds. This is a
kinematic Gazebo model moved through the world pose service; it does not run
thruster, wave or hull dynamics. If `mesh` is omitted, a simple placeholder
hull is shown. Put a custom `.dae` or `.obj` file in the Njord package and
reference it relative to the scenario YAML. The visual mesh is separate from
the simplified collision box used for sensor / contact geometry.

Example entry (replace `traffic_vessels: []` in the YAML with this list):

```yaml
traffic_vessels:
  - name: competitor_1
    mesh: ../../models/competitor_vessel/meshes/hull.dae
    mesh_scale: [1.0, 1.0, 1.0]
    collision_size: [6.0, 2.0, 1.0]
    xyz: [-520.0, 177.0, 0.0]
    yaw: 1.0                 # heading in radians
    motion:
      start_delay_s: 5.0
      speed_mps: 1.2
      duration_s: 45.0
```

The model starts at `xyz`, moves along `yaw` after the delay, and remains at the endpoint when the duration expires. The mesh is only its visible shape; `collision_size` controls the simplified box seen by collision sensors.

## VRX scenes for NJORD Tasks 1-3

The built-in `task` selector reuses the existing simtask local coordinates and
places their origin at the VRX WAM-V spawn. Task 1 loads the surveyed cardinal
marks; Task 2 loads the six red/green buoy pairs and a 2-knot opposing vessel
that travels straight from GPS 6 toward GPS 5; Task 3 loads both buoy courses
and both berth geometries. `task3_1` and `task3_2` set the matching start
heading and GNSS anchor.

```bash
./scripts/operations/run_agx_pair.sh vessel --sim --vrx task:=task1 --gui
./scripts/operations/run_agx_pair.sh vessel --sim --vrx task:=task2 --gui
./scripts/operations/run_agx_pair.sh vessel --sim --vrx task:=task3_1 --gui
./scripts/operations/run_agx_pair.sh vessel --sim --vrx task:=task3_2 --gui
```

Use the same `run_agx_pair.sh` entry point and the competition `task`
selector used by the vessel bringup. The selected task launch, its Nav2 /
mission chain, the VRX WAM-V and the force adapter start together. For lower
WSL load, omit `--gui`; set `enable_vrx_sensors:=false` to disable the VRX
camera, GNSS, IMU and LiDAR plugins while retaining each task's existing
simulation sensor model. A custom `scenario:=/path/to/file.yaml` still
overrides the built-in scene. Scenario `origin_xy` keeps existing task-local
waypoint and buoy coordinates.

The WAM-V uses VRX's four-thruster X layout: a front pair and an inverse rear
pair, driven in the Njord channel order `[RR, RL, FR, FL]`. The adapter maps
`/thruster_command` to the four VRX thrust topics and republishes Gazebo pose
as the local odometry/TF interface. It rotates odometry velocity into
`base_link` before publishing, matching the frame declared by
`child_frame_id`. Hardware sensor drivers are not included in the VRX task
path. The rear-axis signs match VRX's X-layout. The tested force scale defaults
to 5.0; override it with `force_scale:=...` when tuning. This scale affects
VRX only and never changes the real thruster driver.

The default scene includes the selected task's buoy course, vessels and berth
geometry. Gazebo's scene editor can be used to explore the placements; copy
pose changes into the scenario YAML for repeatable runs.

To stream a simulated camera, select VRX for the vessel role and keep the
ground role in simulation mode:

```bash
# Terminal 1: VRX WAM-V and its camera / sensor topics
./scripts/operations/run_agx_pair.sh vessel --sim --vrx

# Terminal 2: Foxglove Bridge on the same PC
./scripts/operations/run_agx_pair.sh ground --sim
```

VRX camera images remain on the native topic
`/wamv/sensors/cameras/front_left_camera_sensor/optical/image_raw`
(`sensor_msgs/msg/Image`). In Foxglove add an **Image** panel and select that
topic. The second left/right camera topics can be selected the same way.

With `--vrx task:=task1`, the same vessel bringup also starts the existing
Task 1 Nav2 stack and GPS waypoint publisher, and routes its four-thruster
commands to the VRX WAM-V. The Task 1 GPS YAML is read unchanged; /fromLL
projects every waypoint relative to the YAML's first GPS point. For a lighter
GPS-following run without rendered VRX sensors, use:

```bash
./scripts/operations/run_agx_pair.sh vessel --sim --vrx task:=task1 enable_vrx_sensors:=false
```

This exact route was run in WSL on ROS 2 Humble / Gazebo Sim 7 (Garden): Nav2
accepted all four GPS waypoints, the WAM-V moved under Njord's thruster driver,
and the final pose entered WP4's 2 m tolerance with `Goal succeeded`. This
validates GPS waypoint following and actuation, not rendered-camera or LiDAR
obstacle avoidance. For camera/LiDAR topics, leave `enable_vrx_sensors:=true`.

The default in `src/njord_simulation/config/bringup_mode.yaml` is:

```yaml
mode: hardware
```

`--sim` overrides the YAML for that invocation, so simulation does not require
editing the mode file. `--mode simulation` and `--mode hardware` are also
supported. The YAML may be set to `simulation` when simulation should be the
default for a development machine.

- `hardware` preserves the AGX pair startup: vessel launches
  `robot/agx_bringup.launch.py` on ROS 2 Jazzy / domain 5; ground launches
  `robot/ground_jetson.launch.py` on Jazzy / domain 6. Cyclone DDS, the AGX
  CycloneDDS XML, localhost discovery, and workspace overlay setup match the
  existing script.
- `simulation` uses ROS 2 Humble. Vessel starts the ROS-native Task 1 hull and
  Nav2. Ground starts a simulation-only Foxglove Bridge and path markers on
  the same local ROS domain. It starts no joystick, Zenoh, critical-link, NTRIP,
  camera receiver, or physical-device nodes. Connect Foxglove to
  `ws://localhost:8765` from the same PC.

The AGX hardware pair still runs on two computers. The simulation vessel and
ground roles share one PC, one ROS domain (5), and localhost DDS discovery.
The commands above use the `scripts/operations/run_agx_pair.sh` path, which
delegates to the repository's existing `scripts/run_agx_pair.sh` entry point.

Simulation build and direct command:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
./scripts/operations/run_agx_pair.sh vessel --sim
```

VRX sensor-only mode remains available separately as
`ros2 launch njord_simulation vrx_sensors.launch.py`.

## What this starts

`ros2 launch njord_simulation simulation.launch.py` starts a small, hardware-free simulation using the Njord packages already in this repository:

- `dutyed_tf_pub_with_disturbance` simulates the hull response to the four thruster forces.
- The existing `thruster_driver` converts `/cmd_vel` plus `/odom` feedback into `/thruster_command`.
- `sensor_sim_with_noise` publishes simulated GNSS, heading, IMU and odometry.
- `robot_state_publisher` publishes the static robot model transforms.

It does not start any physical Livox, ZED, GNSS, IMU, serial, or thruster driver. The real-boat launch files are unchanged.

## Verified source contracts

| Stage | ROS interface |
| --- | --- |
| Velocity command | `/cmd_vel`, `geometry_msgs/msg/Twist` |
| Thruster controller output | `/thruster_command`, `std_msgs/msg/Float32MultiArray`, four forces in N |
| Simulated hull feedback | `/odom`, `nav_msgs/msg/Odometry` |
| Moving TF | `odom -> base_link`; fixed parents are `world -> map -> odom` |
| GNSS fix | `/sensor/vehicle_gnss/fix/raw`, `sensor_msgs/msg/NavSatFix` |
| GNSS heading | `/sensor/vehicle_gnss/compass/raw`, `geometry_msgs/msg/PoseWithCovarianceStamped` |
| IMU | `/wit/imu`, `sensor_msgs/msg/Imu` |

Send a basic command from another terminal to check forward motion:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.5}, angular: {z: 0.0}}"
ros2 topic echo /odom
```

Stop the command stream with a zero Twist. The existing thruster controller also has a command watchdog.

## Build and run in WSL

The machine was confirmed as Ubuntu 22.04.5 with ROS 2 Humble. The existing project overlay at `~/njord2026_ws/install` is already built and contains the simulation dependencies. For this worktree, build the new entry package and the thruster driver startup fix against that local overlay:

```bash
cd ~/njord_simulation_worktree
source /opt/ros/humble/setup.bash
sudo apt install ros-humble-twist-mux
source ~/njord2026_ws/install/setup.bash
colcon build --symlink-install \
  --base-paths src/njord_simulation src/sim/sensor_sim_with_noise \
    src/driver/micon/thruster_driver \
  --packages-select njord_simulation sensor_sim_with_noise thruster_driver
source install/setup.bash
ros2 launch njord_simulation simulation.launch.py
```

To monitor key interfaces:

```bash
ros2 topic hz /odom
ros2 topic echo /thruster_command
ros2 topic echo /sensor/vehicle_gnss/fix/raw
ros2 topic echo /wit/imu
ros2 run tf2_tools view_frames
```

RViz2 can display the `world`, `map`, `odom`, and `base_link` frames along with the robot model.

## Step 6: Task 1 GPS route with Nav2

Build the launch entry point above, source the resulting overlay, and start the
simulation with the existing Task 1 Nav2 stack and GPS waypoint publisher:

```bash
ros2 launch njord_simulation navigation.launch.py
```

This launch includes simulation.launch.py; do not start both launch files at
once. It starts Nav2 after five seconds, delays lifecycle transitions until the Nav2
processes have started (18 seconds), and starts the waypoint publisher after
23 seconds. The waypoint publisher reads
waypoint_publisher/config/task1_waypoints.yaml unchanged and sends its
NavigateThroughPoses goal through the existing /fromLL service. The simulated
hull starts at WP1, so this launch starts action execution from WP2; it does not
alter waypoint coordinates or the route geometry.

The first GPS point in that YAML is loaded as the origin for both the simulated
GNSS and robot_localization datum. Every waypoint therefore keeps its source
latitude/longitude and relative ENU position. The existing Task 1 Humble Nav2
parameters, planner, controller, smoother, behavior tree and waypoint action are reused. Nav2 velocity flows through
controller -> velocity smoother -> collision monitor -> twist_mux -> existing
thruster_driver -> hull dynamics. For this direct smoke path, Nav2 reads the
hull simulator's /odom truth estimate. Its simulation-only global costmap uses
fixed free-space bounds from the Task 1 configuration. The local costmap is
enlarged to 20 m to contain the first route segment.
use_sim_time remains false because this simulator does not publish /clock.

Inspect /navigate_through_poses, /plan, /cmd_vel_nav, /cmd_vel, and /odom; RViz2
can show route markers on /sim/task1_gps_waypoint_markers. This is the first
Nav2 wiring stage. The current Nav2 costmaps are configured for /sim_obstacles
and /virtual_obstacles PointCloud2 input; this launch does not synthesize LiDAR
clouds, so LiDAR-based obstacle avoidance is not validated by this route run.

## Time and frame policy

This minimal simulator uses ROS wall time: its dynamics/sensor code does not publish `/clock`, and its existing Humble Nav2 parameters have `use_sim_time: false`. Do not set `use_sim_time:=true` until a Gazebo `/clock` publisher is introduced and every participating node is switched together.

The single moving transform authority is the hull dynamics node for `odom -> base_link`. Do not run a second dynamics node or publish the same transform from an EKF. The current localization launches use the simulator TF plus filtered odometry as configured in `task1_sim`.

## VRX sensor simulation

The VRX Humble branch is built in the separate `~/vrx_humble_ws` overlay using
Gazebo Garden 7.9 and ROS 2 Humble. It adds a 3D WAM-V scene and publishes
simulated camera, LiDAR, GNSS and IMU data. This is a sensor/integration harness;
the Nav2 Task 1 route launch above still uses the light ROS-native hull model.

VRX's default Sydney world reports its own Australia GPS coordinates. The
`vrx_sensors.launch.py` adapter anchors the first received VRX GNSS fix to
waypoint 1 read from `waypoint_publisher/config/task1_waypoints.yaml`. It adds
that same constant offset to all later fixes, so the YAML stays unchanged and
all waypoint-to-waypoint geographic deltas remain intact.

The adapter relays verified sensor messages to Njord input topics:

| Sensor | VRX source | Njord topic |
| --- | --- | --- |
| GNSS | `/wamv/sensors/gps/gps/fix` | `/sensor/vehicle_gnss/fix/raw` (rebased to YAML WP1) |
| IMU | `/wamv/sensors/imu/imu/data` | `/wit/imu` |
| LiDAR PointCloud2 | `/wamv/sensors/lidars/lidar_wamv_sensor/points` | `/livox/lidar` and `/sim_obstacles` |
| Cameras | `/wamv/sensors/cameras/front_left_camera_sensor/optical/image_raw` and the other `.../optical/image_raw` topics | VRX topics remain available directly |

Build and start it in WSL:

~~~
source /opt/ros/humble/setup.bash
source ~/njord2026_ws/install/setup.bash
source ~/vrx_humble_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd ~/njord_simulation_worktree
colcon build --symlink-install --base-paths src/njord_simulation --packages-select njord_simulation
source install/setup.bash
ros2 launch njord_simulation vrx_sensors.launch.py
~~~

Cyclone DDS avoids the Fast DDS shared-memory port errors observed when VRX was
run alongside the existing WSL ROS processes. Keep the same
`RMW_IMPLEMENTATION` in terminals used to inspect or subscribe to VRX topics.
The headless launch is resource-intensive on this PC; use `headless:=True` and
stop it with Ctrl-C when finished.

Check live messages from another sourced terminal:

~~~
ros2 topic hz /sensor/vehicle_gnss/fix/raw
ros2 topic hz /wit/imu
ros2 topic hz /livox/lidar
ros2 topic hz /sim_obstacles
ros2 topic hz /wamv/sensors/cameras/front_left_camera_sensor/optical/image_raw
~~~

The Task 1 Nav2 launch and VRX sensor launch are separate modes. Do not launch
`navigation.launch.py` alongside `vrx_sensors.launch.py`: the former starts its
own ROS-native hull and sensor simulator. The VRX launch currently verifies and
relays sensor streams; its WAM-V thruster dynamics are not yet connected to the
Njord `thruster_driver` or the Task 1 Nav2 control loop. Nav2 route startup and
waypoint relative geometry remain available in the ROS-native Step 6 launch.

VRX Humble uses Gazebo Garden, while Garden is an older, end-of-life Gazebo
release. Keep its packages in the separate VRX overlay; do not source Jazzy or
install Harmonic packages into this Humble environment. VRX is Gazebo-based,
not Unity-based. Unity assets or documentation do not directly configure the
VRX worlds or ROS bridge.


## Troubleshooting

- The full repository dependency build currently fails at `njord_platform` because this WSL environment has no CUDA Toolkit `nvcc`. The focused build command above uses the existing project overlay and builds the simulation entry point, sensor launch and thruster driver.
- The existing Task 1/Nav2 stack depends on twist_mux. It was installed as a
  small ROS package prerequisite in WSL; no existing packages were removed or
  upgraded.
- The Step 6 run started the simulated sensor/control processes and Nav2 nodes, activated the lifecycle-managed Nav2 nodes, loaded the four YAML route points, and accepted the `NavigateThroughPoses` goal from WP2. During execution the controller repeatedly reported `Resulting plan has 0 poses in it`; Nav2 aborted/recovered and the hull drifted outside the configured map bounds. Goal completion and closed-loop route following are **not verified**. This is the current Step 6 blocker; do not treat node startup or goal acceptance as route success.

## Remaining work

1. Diagnose the empty-plan Nav2 controller failure and verify route planning
   and closed-loop arrival. The Humble Task 1 profile uses Regulated Pure Pursuit,
   not MPPI.
2. Connect VRX WAM-V thruster dynamics and odometry to the Njord control loop;
   the VRX sensors currently run in a separate sensor bringup.
3. Feed the VRX PointCloud2 data into Nav2 costmaps and verify obstacle
   avoidance end to end.
4. Add gate and docking scenarios after route following and obstacle avoidance
   are verified.

Nav2 is now wired to the existing route and hull simulator. Startup alone does
not establish successful planning, waypoint arrival, obstacle avoidance, or
competition task completion; those depend on runtime verification.

## Task 2 localization and PCL check

Task 2 passes Gazebo's `use_sim_time` to its EKFs and `navsat_transform_node`.
The simulation-only local EKF fuses VRX `/odom` with simulated IMU yaw rate;
the hardware Livox-acceleration EKF config is not reused. The navsat transform
consumes `/gps/fix` and `/odom`, provides `/fromLL`, and publishes
`/odometry/gps`. This keeps the real sensor topic contracts available without
integrating unbounded simulated IMU acceleration into position.

For the PCL integration check, use `task2_perception_backend:=pcl` with the
`wsl_light` profile. Scenario-derived PointCloud2 goes through the AGX PCL
segmentation/tracker and the existing Task 2 opponent selector. The resulting
`/other_ship/twist` is consumed by the MPPI planner. `/mppi/crm_costmap`
projects cell arrival times at no less than the MPPI target speed, keeping the
risk field visible while the hull accelerates. `wsl_light` uses synthetic
scene point clouds; it does not reproduce the Mid360 scan pattern.
