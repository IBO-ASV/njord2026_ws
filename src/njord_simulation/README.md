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
source ~/njord2026_ws/install/setup.bash
colcon build --symlink-install \
  --base-paths src/njord_simulation src/driver/micon/thruster_driver \
  --packages-select njord_simulation thruster_driver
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

## Time and frame policy

This minimal simulator uses ROS wall time: its dynamics/sensor code does not publish `/clock`, and its existing Humble Nav2 parameters have `use_sim_time: false`. Do not set `use_sim_time:=true` until a Gazebo `/clock` publisher is introduced and every participating node is switched together.

The single moving transform authority is the hull dynamics node for `odom -> base_link`. Do not run a second dynamics node or publish the same transform from an EKF. The current localization launches use the simulator TF plus filtered odometry as configured in `task1_sim`.

## Simulator recommendation

The current ROS-native simulator is the best first step for reusing Njord control code, and it avoids changing the existing OS installation. It is a simplified 2D hull model, not a 3D marine simulator. It does not produce a Gazebo LiDAR `PointCloud2`, camera images, or visual water/obstacle scenes.

VRX is the preferred next simulator for 3D water scenes, buoys, camera/LiDAR rendering and docking geometry. Upstream VRX's `humble` branch uses Gazebo Garden with ROS 2 Humble. The current VRX default has moved to Gazebo Harmonic and ROS 2 Jazzy. Current Gazebo compatibility documentation identifies Fortress as Humble's supported pairing; Garden/Humble requires a non-default integration route and is an older release. The WSL installation currently has no Gazebo, `ros_gz`, or Docker. It has an NVIDIA GeForce RTX 3060 Ti.

No Gazebo packages were added because Garden/Humble would mix an older, non-default simulator integration into the existing ROS install. Keep a future VRX build in a separate WSL distro or pinned container. Before writing its adapter, inspect the selected VRX commit's actual WAM-V command topics, sensor frames and odometry source. Map the confirmed interfaces to Njord's `/cmd_vel`, four-element Newton `/thruster_command`, `/odom`, sensor topics and TF without guessing topic names or creating duplicate TF publishers.

## Troubleshooting

- The full repository dependency build currently fails at `njord_platform` because this WSL environment has no CUDA Toolkit `nvcc`. The focused build command above uses the existing project overlay and builds only the simulation entry point and thruster driver.
- The existing Task 1/Nav2 launch currently needs the missing `twist_mux` ROS package in this WSL environment.
- In this machine smoke run, all six launch processes started, but `ros2 node list` and `ros2 topic echo` did not discover the graph before timeout. The ROS graph and command-to-motion path are therefore not confirmed here. Check that every terminal sources the same ROS and workspace overlays and has matching `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION`. Process startup alone does not verify simulation behavior.

## Remaining work

1. Use Nav2 with this hull and tune MPPI to the simplified dynamics. The repository's Task 1/Nav2 configuration is already present, but its launch currently needs the missing `twist_mux` package in this WSL environment.
2. Replace the current Task 1 simulated detections with a PointCloud2 source to exercise the existing LiDAR perception/costmap path.
3. Add a VRX Humble/Garden environment separately, then validate the thrust and sensor adapters against the actual upstream model.
4. Add competition gate and docking scenes after Nav2, PointCloud2 and TF contracts are verified.

The simulation entry point created here covers hull motion and sensor topics. It does not yet claim to validate Nav2 obstacle avoidance, Gazebo, or competition tasks end to end.
