# Njord シミュレーションの使い方

[English](README.md)

## AGX ペアの実機・シミュレーション切り替え

既定は実機モードです。実機と同じ役割のコマンドを実行すると、YAML の `hardware` が選択されます。

```bash
# 船側 AGX
./scripts/operations/run_agx_pair.sh vessel

# 地上側 Jetson
./scripts/operations/run_agx_pair.sh ground
```

シミュレーションでは役割の後に `--sim` を付けます。同じ PC で使う場合は、ターミナルを二つ開きます。

```bash
./scripts/operations/run_agx_pair.sh vessel --sim
./scripts/operations/run_agx_pair.sh ground --sim
```

WSLg で Gazebo の編集 GUI を開くには `--gui` を付けます。

```bash
./scripts/operations/run_agx_pair.sh vessel --sim --vrx --gui
```

Gazebo Garden に VRX のシーンが開きます。ツールバーのシーンツリーと変換操作で、実行中の物体を確認・移動できます。配置を保存するには Gazebo の **File → Save world as** を使用します。WSLg が必要です。構築時の WSL では `DISPLAY=:0` と `WAYLAND_DISPLAY` が利用できました。

既定の訓練配置は `src/njord_simulation/config/vrx_scenarios/njord_training.yaml` にあります。主船、任意の追加 WAM-V、衝突判定付きの色付きブイ、長方形の岸壁を設定します。位置は Gazebo ENU のメートル、yaw はラジアンです。繰り返し同じ配置を使うには、このファイルを編集して VRX を再起動します。`other_vessels` は追加の VRX WAM-V を生成します。

指定時刻から直進する等速の競技相手船には `traffic_vessels` を使います。開始位置、任意のメッシュ、衝突箱、開始までの待ち時間、速度（m/s）、移動時間（秒）を設定します。世界の姿勢設定サービスで移動する運動学モデルで、スラスターや波、船体の力学は計算しません。 `mesh` を省略すると簡単な船体が表示されます。独自の `.dae` または `.obj` を Njord パッケージに置き、シナリオ YAML からの相対パスで指定できます。見た目のメッシュと、センサーや接触判定に使う簡易衝突箱は別です。

YAML の `traffic_vessels: []` を次のリストに置き換える例です。

```yaml
traffic_vessels:
  - name: competitor_1
    mesh: ../../models/competitor_vessel/meshes/hull.dae
    mesh_scale: [1.0, 1.0, 1.0]
    collision_size: [6.0, 2.0, 1.0]
    xyz: [-520.0, 177.0, 0.0]
    yaw: 1.0
    motion:
      start_delay_s: 5.0
      speed_mps: 1.2
      duration_s: 45.0
```

船は `xyz` から開始し、待ち時間の後に `yaw` の方向へ進み、指定時間が過ぎると終点に留まります。

## VRX の Task 1〜3

`task` は既存 simtask のローカル座標を再利用し、その原点を VRX WAM-V の生成位置に合わせます。Task 1 は測量済みの方位標識、Task 2 は赤緑のブイ六組と GPS 6 から GPS 5 へ直進する 2 ノットの相手船、Task 3 は二つのブイコースと二つの着桟場所を読み込みます。`task3_1` と `task3_2` は対応する開始方位と GNSS 原点を設定します。

```bash
./scripts/operations/run_agx_pair.sh vessel --sim --vrx task:=task1 --gui
./scripts/operations/run_agx_pair.sh vessel --sim --vrx task:=task2 --gui
./scripts/operations/run_agx_pair.sh vessel --sim --vrx task:=task3_1 --gui
./scripts/operations/run_agx_pair.sh vessel --sim --vrx task:=task3_2 --gui
```

各コマンドは別々に起動してください。実機の船側起動と同じ `run_agx_pair.sh` と競技用の `task` 指定を使います。選んだタスクの Nav2・ミッション、VRX WAM-V、力の変換ノードが起動します。WSL の負荷を下げるには `--gui` を省略します。`enable_vrx_sensors:=false` は VRX のカメラ、GNSS、IMU、LiDAR プラグインを無効にし、タスク既存の模擬センサーを残します。`scenario:=/path/to/file.yaml` で独自シナリオを指定できます。`origin_xy` はタスク内のブイと waypoint の座標関係を保ちます。

WAM-V は前側と後側が逆向きのハの字になる四つのスラスターを使います。アダプターは Njord の `[RR, RL, FR, FL]` 順の `/thruster_command` を VRX の四つの推力トピックへ変換し、Gazebo の姿勢をローカルの odometry・TF として配信します。速度は `base_link` に回転してから配信します。VRX タスクでは実機センサードライバーを起動しません。後側の符号は VRX の X 配置に合わせています。検証時の推力倍率の既定値は 5.0 です。調整時は `force_scale:=...` を指定できます。実機ドライバーの設定には影響しません。

既定のシーンにはタスクのブイ、船、岸壁が含まれます。Gazebo で配置を確認し、再現したい変更はシナリオ YAML に書き戻してください。

### Foxglove でカメラを見る

船側で VRX を使い、同じ PC の地上側で Foxglove Bridge を起動します。

```bash
# ターミナル 1
./scripts/operations/run_agx_pair.sh vessel --sim --vrx

# ターミナル 2
./scripts/operations/run_agx_pair.sh ground --sim
```

Foxglove で `ws://localhost:8765` に接続し、Image パネルに
`/wamv/sensors/cameras/front_left_camera_sensor/optical/image_raw`
（`sensor_msgs/msg/Image`）を指定します。他の左右カメラも対応する
`.../optical/image_raw` を選択します。

### Task 1 の GPS 追従

`--vrx task:=task1` は既存の Task 1 Nav2 と GPS waypoint publisher を起動し、四つの推力指令を VRX に渡します。GPS YAML は変更せずに読み込み、`/fromLL` が YAML の最初の GPS 点を基準に各点を投影します。レンダリングする VRX センサーを省いて軽く実行する例です。

```bash
./scripts/operations/run_agx_pair.sh vessel --sim --vrx task:=task1 enable_vrx_sensors:=false
```

WSL、ROS 2 Humble、Gazebo Sim 7（Garden）でこの経路を実行し、Nav2 が四つの GPS 点を受け付け、船が WP4 の 2 m 許容範囲に入り `Goal succeeded` になりました。この結果は GPS 追従と推力動作の確認です。カメラ描画や LiDAR 回避はこの走行では確認していません。カメラと LiDAR のトピックが必要なら `enable_vrx_sensors:=true` のまま起動してください。

### モード設定

`src/njord_simulation/config/bringup_mode.yaml` の既定値は次です。

```yaml
mode: hardware
```

`--sim` はその実行だけ YAML より優先されます。`--mode simulation` と `--mode hardware` も使用できます。開発 PC でシミュレーションを既定にする場合は YAML を `simulation` に変更します。

- `hardware` は従来の AGX ペアを起動します。船側は Jazzy、domain 5 の `robot/agx_bringup.launch.py`、地上側は Jazzy、domain 6 の `robot/ground_jetson.launch.py` を使用します。Cyclone DDS、AGX の XML 設定、localhost discovery、ワークスペースの overlay 設定は既存スクリプトに従います。
- `simulation` は ROS 2 Humble を使います。VRX を指定しない船側は ROS 内の Task 1 船体と Nav2、地上側は Foxglove Bridge と経路マーカーを起動します。実機用のジョイスティック、Zenoh、critical-link、NTRIP、カメラ受信、物理デバイスのノードは起動しません。

実機の AGX ペアは二台で動きます。シミュレーションでは船側と地上側が同じ PC、ROS domain 5、localhost DDS discovery を使います。操作用の `scripts/operations/run_agx_pair.sh` は既存の `scripts/run_agx_pair.sh` に処理を委譲します。

シミュレーション起動の前に環境を読み込みます。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
./scripts/operations/run_agx_pair.sh vessel --sim
```

VRX センサーのみの起動は `ros2 launch njord_simulation vrx_sensors.launch.py` です。

## 軽量シミュレーター

`ros2 launch njord_simulation simulation.launch.py` は既存の Njord パッケージを使い、実機を接続せずに次を起動します。

- `dutyed_tf_pub_with_disturbance` が四つの推力に対する船体応答を模擬します。
- `thruster_driver` が `/cmd_vel` と `/odom` から `/thruster_command` を生成します。
- `sensor_sim_with_noise` が GNSS、方位、IMU、odometry を配信します。
- `robot_state_publisher` が静的なロボットモデルの TF を配信します。

Livox、ZED、GNSS、IMU、シリアル、スラスターの物理ドライバーは起動しません。

## ROS インターフェース

| 内容 | ROS インターフェース |
| --- | --- |
| 速度指令 | `/cmd_vel`、`geometry_msgs/msg/Twist` |
| 推力指令 | `/thruster_command`、`std_msgs/msg/Float32MultiArray`、4 個の力（N） |
| 船体 odometry | `/odom`、`nav_msgs/msg/Odometry` |
| 動的 TF | `odom -> base_link`。固定の親は `world -> map -> odom` |
| GNSS | `/sensor/vehicle_gnss/fix/raw`、`sensor_msgs/msg/NavSatFix` |
| GNSS 方位 | `/sensor/vehicle_gnss/compass/raw`、`geometry_msgs/msg/PoseWithCovarianceStamped` |
| IMU | `/wit/imu`、`sensor_msgs/msg/Imu` |

別ターミナルから前進を確認します。

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.5}, angular: {z: 0.0}}"
ros2 topic echo /odom
```

速度指令を止めるときはゼロの Twist を送ります。既存の推力制御には指令のタイムアウト処理もあります。

## WSL でのビルドと起動

構築時の環境は Ubuntu 22.04.5、ROS 2 Humble でした。既存の `~/njord2026_ws/install` に依存パッケージがビルドされています。以下はその overlay を使い、対象パッケージをビルドする例です。ディレクトリは自分の環境に合わせてください。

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

監視コマンドの例です。別ターミナルでも同じ setup を読み込んでください。

```bash
ros2 topic hz /odom
ros2 topic echo /thruster_command
ros2 topic echo /sensor/vehicle_gnss/fix/raw
ros2 topic echo /wit/imu
ros2 run tf2_tools view_frames
```

RViz2 では `world`、`map`、`odom`、`base_link` とロボットモデルを表示できます。

## Task 1 の Nav2 起動

```bash
ros2 launch njord_simulation navigation.launch.py
```

この launch は `simulation.launch.py` を含みます。両方を同時に起動しないでください。Nav2 は 5 秒後、ライフサイクル遷移は Nav2 起動後の 18 秒、waypoint publisher は 23 秒後に開始します。`waypoint_publisher/config/task1_waypoints.yaml` を変更せず読み込み、`/fromLL` を使って `NavigateThroughPoses` を送ります。船は WP1 から始まるため、実行目標は WP2 からです。

YAML の最初の GPS 点を模擬 GNSS と robot_localization の datum に使い、緯度経度と ENU の相対位置を保持します。既存の Task 1 Humble Nav2 設定、planner、controller、smoother、behavior tree、waypoint action を再利用します。速度指令は controller → velocity smoother → collision monitor → twist_mux → thruster_driver → 船体力学の順に流れます。この軽量経路では Nav2 は船体シミュレーターの `/odom` を使います。シミュレーション用 global costmap は Task 1 の固定範囲を使用し、local costmap は最初の区間を含むよう 20 m に拡大しています。 `/clock` がないため `use_sim_time` は false です。

`/navigate_through_poses`、`/plan`、`/cmd_vel_nav`、`/cmd_vel`、`/odom` を確認してください。RViz2 では `/sim/task1_gps_waypoint_markers` で経路を表示できます。この launch の costmap は `/sim_obstacles` と `/virtual_obstacles` を設定していますが、LiDAR 点群は生成しません。この起動だけでは LiDAR 回避を検証できません。

## 時刻と TF

軽量シミュレーターは ROS の実時間を使い、`/clock` を配信しません。既存の Humble Nav2 設定は `use_sim_time: false` です。Gazebo の `/clock` を使う場合は、参加ノードの時刻設定を一緒に切り替えます。

`odom -> base_link` の動的 TF は船体力学ノードだけが配信します。二重起動や EKF からの同じ TF の配信を避けてください。Task 1 の localization はシミュレーター TF と設定済みの filtered odometry を使用します。

## VRX センサー

VRX Humble ブランチは別の `~/vrx_humble_ws` overlay に構築します。Gazebo Garden 7.9 と ROS 2 Humble で 3D WAM-V、カメラ、LiDAR、GNSS、IMU を提供します。センサー接続を確認する起動と Task 1 の軽量 Nav2 起動は別です。VRX タスク統合には上記の `--vrx task:=...` を使用してください。

VRX の Sydney world はオーストラリアの GPS 座標を出します。`vrx_sensors.launch.py` のアダプターは最初の GNSS fix を Task 1 YAML の WP1 に合わせ、以降にも同じオフセットを適用します。YAML と waypoint 間の地理的な差は保持されます。

| センサー | VRX 側 | Njord 側 |
| --- | --- | --- |
| GNSS | `/wamv/sensors/gps/gps/fix` | `/sensor/vehicle_gnss/fix/raw`（WP1 に合わせて補正） |
| IMU | `/wamv/sensors/imu/imu/data` | `/wit/imu` |
| LiDAR PointCloud2 | `/wamv/sensors/lidars/lidar_wamv_sensor/points` | `/livox/lidar` と `/sim_obstacles` |
| カメラ | `/wamv/sensors/cameras/front_left_camera_sensor/optical/image_raw` など | VRX トピックを直接使用 |

```bash
source /opt/ros/humble/setup.bash
source ~/njord2026_ws/install/setup.bash
source ~/vrx_humble_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd ~/njord_simulation_worktree
colcon build --symlink-install --base-paths src/njord_simulation --packages-select njord_simulation
source install/setup.bash
ros2 launch njord_simulation vrx_sensors.launch.py
```

Cyclone DDS を使うと、WSL で VRX と既存 ROS プロセスを併用した際の Fast DDS 共有メモリポートエラーを避けられます。購読側でも同じ `RMW_IMPLEMENTATION` を設定してください。GUI なしでも負荷が高い場合があります。`headless:=True` で起動でき、終了は Ctrl-C です。

```bash
ros2 topic hz /sensor/vehicle_gnss/fix/raw
ros2 topic hz /wit/imu
ros2 topic hz /livox/lidar
ros2 topic hz /sim_obstacles
ros2 topic hz /wamv/sensors/cameras/front_left_camera_sensor/optical/image_raw
```

`navigation.launch.py` と `vrx_sensors.launch.py` はそれぞれ船体・センサーを起動するため、同時に起動しないでください。VRX と制御を一緒に使う場合は `--sim --vrx task:=...` を使います。

VRX Humble は Gazebo Garden を使います。Garden はサポート期間が終了しているため、VRX は別 overlay に保ち、Jazzy の setup や Harmonic パッケージをこの Humble 環境に混在させないでください。VRX は Gazebo ベースです。

## トラブルシューティング

- リポジトリ全体の依存ビルドは、構築時の WSL に CUDA Toolkit の `nvcc` がなく、`njord_platform` で失敗しました。上記の対象限定ビルドは既存 overlay を使用します。
- Task 1/Nav2 は twist_mux に依存します。WSL では `ros-humble-twist-mux` を追加しました。
- 初期の Step 6 検証では Nav2 が `Resulting plan has 0 poses in it` を繰り返し、復旧後に経路を中断しました。これは過去の検証記録です。上記の VRX Task 1 の到達結果とは起動経路が異なります。
- 軽量経路では Nav2 の起動や目標受付だけで到達・回避の成功とは判断できません。アクション結果と odometry を確認してください。

## Task 2 の位置推定と PCL

Task 2 は Gazebo の `use_sim_time` を EKF と `navsat_transform_node` に渡します。シミュレーション用 local EKF は VRX の `/odom` と IMU の yaw rate を融合します。実機用の Livox 加速度 EKF 設定は使いません。navsat transform は `/gps/fix` と `/odom` を購読し、`/fromLL` と `/odometry/gps` を提供します。模擬 IMU の加速度をそのまま積分せず、実機のトピック構成に接続できます。

PCL 接続確認には `wsl_light` プロファイルと `task2_perception_backend:=pcl` を使用します。シナリオから生成した PointCloud2 を AGX の PCL セグメンテーション・トラッカーと既存 Task 2 の相手船選択器に通します。出力の `/other_ship/twist` は MPPI planner が使用します。`/mppi/crm_costmap` はセル到達時刻の計算に少なくとも MPPI の目標速度を使い、加速中もリスク領域を表示します。`wsl_light` の点群はシーンから生成する合成点群で、Mid360 の走査パターンは再現しません。
