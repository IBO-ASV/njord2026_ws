# Njord simulation entry point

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
NavigateThroughPoses goal through the existing /fromLL service.

The first GPS point in that YAML is loaded as the origin for both the simulated
GNSS and robot_localization datum. Every waypoint therefore keeps its source
latitude/longitude and relative ENU position. The existing Task 1 Humble Nav2
parameters, planner, controller, smoother, behavior tree and waypoint action are reused. Nav2 velocity flows through
controller -> velocity smoother -> collision monitor -> twist_mux -> existing
thruster_driver -> hull dynamics. For this direct smoke path, Nav2 reads the
hull simulator's /odom truth estimate. Its simulation-only global costmap uses
a rolling free-space window because this setup has no static map server.
use_sim_time remains false because this simulator does not publish /clock.

Inspect /navigate_through_poses, /plan, /cmd_vel_nav, /cmd_vel, and /odom; RViz2
can show route markers on /sim/task1_gps_waypoint_markers. This is the first
Nav2 wiring stage. The current Nav2 costmaps are configured for /sim_obstacles
and /virtual_obstacles PointCloud2 input; this launch does not synthesize LiDAR
clouds, so LiDAR-based obstacle avoidance is not validated by this route run.

## Time and frame policy

This minimal simulator uses ROS wall time: its dynamics/sensor code does not publish `/clock`, and its existing Humble Nav2 parameters have `use_sim_time: false`. Do not set `use_sim_time:=true` until a Gazebo `/clock` publisher is introduced and every participating node is switched together.

The single moving transform authority is the hull dynamics node for `odom -> base_link`. Do not run a second dynamics node or publish the same transform from an EKF. The current localization launches use the simulator TF plus filtered odometry as configured in `task1_sim`.

## Simulator recommendation

The current ROS-native simulator is the best first step for reusing Njord control code, and it avoids changing the existing OS installation. It is a simplified 2D hull model, not a 3D marine simulator. It does not produce a Gazebo LiDAR `PointCloud2`, camera images, or visual water/obstacle scenes.

VRX is the preferred next simulator for 3D water scenes, buoys, camera/LiDAR rendering and docking geometry. Upstream VRX's `humble` branch uses Gazebo Garden with ROS 2 Humble. The current VRX default has moved to Gazebo Harmonic and ROS 2 Jazzy. Current Gazebo compatibility documentation identifies Fortress as Humble's supported pairing; Garden/Humble requires a non-default integration route and is an older release. The WSL installation currently has no Gazebo, `ros_gz`, or Docker. It has an NVIDIA GeForce RTX 3060 Ti.

No Gazebo packages were added because Garden/Humble would mix an older, non-default simulator integration into the existing ROS install. Keep a future VRX build in a separate WSL distro or pinned container. Before writing its adapter, inspect the selected VRX commit's actual WAM-V command topics, sensor frames and odometry source. Map the confirmed interfaces to Njord's `/cmd_vel`, four-element Newton `/thruster_command`, `/odom`, sensor topics and TF without guessing topic names or creating duplicate TF publishers.

## Troubleshooting

- The full repository dependency build currently fails at `njord_platform` because this WSL environment has no CUDA Toolkit `nvcc`. The focused build command above uses the existing project overlay and builds the simulation entry point, sensor launch and thruster driver.
- The existing Task 1/Nav2 stack depends on twist_mux. It was installed as a
  small ROS package prerequisite in WSL; no existing packages were removed or
  upgraded.
- In the Step 6 smoke run, the simulated sensor/control processes and Nav2 nodes started; the waypoint publisher loaded all four route points and Nav2 accepted its `NavigateThroughPoses` goal. An initial lifecycle-manager run exposed a startup race: its state-change request
arrived while the controller was still constructing. The simulation launch now
delays lifecycle transitions; confirm this resolves it. Independent `ros2 node list` / `ros2 topic list` queries timed out. Therefore goal completion, closed-loop motion and the ROS CLI graph are not verified. Check that each terminal sources the same overlays and has matching `ROS_DOMAIN_ID` / `RMW_IMPLEMENTATION`; investigate lifecycle startup before relying on route arrival.

## Remaining work

1. Verify Nav2 lifecycle activation, /fromLL coordinate conversion, route
   planning and closed-loop arrival in this WSL setup. Tune the existing RPP
   controller only after observing the simulated run; the Humble Task 1 profile
   does not use MPPI.
2. Add a PointCloud2 source or bridge simulated detections into the configured
   Nav2 costmap inputs, then verify obstacle avoidance.
3. Add the VRX marine scene separately if 3D buoy, camera and LiDAR rendering
   is needed; validate its actual interfaces before adapting thrusters/sensors.
4. Add gate and docking scenarios after the route and obstacle contracts are
   verified.

Nav2 is now wired to the existing route and hull simulator. Startup alone does
not establish successful planning, waypoint arrival, obstacle avoidance, or
competition task completion; those depend on runtime verification.
