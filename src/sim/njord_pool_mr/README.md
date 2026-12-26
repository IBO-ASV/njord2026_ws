# 25 m プールでの Task 1〜3 仮想物体実験

ROS 2 Jazzy。自船の TF を使って仮想物体を観測する。ノード自体は推進指令、ミッション、自己位置、時計を配信しない。サンプルは **25 × 12.5 m の仮定値**。実際の幅と水面高を測って使う。

## センサなしで試す

既存の NJORD ビルドにこのブランチの変更を重ねる例。通常のワークスペースに取り込んだ場合は通常通りビルドする。

```bash
cd ~/njord_pool_mr
source ~/njord2026_ws/install/setup.bash
colcon build --symlink-install --base-paths src/sim/njord_pool_mr src/navigation/buoy_obstacle_publisher src/bringup/robot --allow-overriding robot buoy_obstacle_publisher
source install/local_setup.bash
cfg="$PWD/src/sim/njord_pool_mr/config"
ros2 launch njord_pool_mr pool_mr.launch.py scenario:="$cfg/task2.yaml"
```

別端末も同じ setup を読み込む。プレビューは自船を (2, 幅/2) に固定し、+X 方向に向ける。Foxglove の 3D パネルで frame を `mr_pool_preview` にして `/mr/preview/markers` と `/mr/preview/points` を表示する。ROS 接続は別途必要。実機用トピックやTFには出力しない。

```bash
ros2 topic echo /mr/preview/status --once
ros2 service call /mr/preview/restart std_srvs/srv/Trigger '{}'
```

- task1.yaml は赤緑ゲートと北方位標識。方位標識名は真方位。+Y が北とは限らない。
- task2.yaml は +Y 方向の横切り。始点から終点まで等速で移動後、停止する。restart で時刻を戻す。
- task3.yaml はゲートと桟橋。星印の goal は評価用であり、既存のミッション経路は変更しない。

## 配置を編集する

```bash
cp -n "$cfg/task3.yaml" ~/pool_course.yaml
ros2 run njord_pool_mr pool_editor "$cfg/pool.yaml" ~/pool_course.yaml
ros2 launch njord_pool_mr pool_mr.launch.py scenario:="$HOME/pool_course.yaml"
```

左で種類を選択し、クリックで追加、中心や他船の終点をドラッグして移動、右クリックで削除、Enter で保存する。変更は再起動時に読み込む。画面のない環境では末尾に `--png /tmp/course.png` を付けて書き出せる。

YAML の xy と end は m、size は物体の長さ・幅、yaw_deg は +X から反時計回り、speed は m/s。goal は [x, y, yaw_deg]。寸法・角度・速度は YAML で調整する。物体が境界をはみ出す場合は保存・起動時にエラーになる。

## 四隅を測る

A を内縁の原点、AB を長辺 +X として、上から反時計回りに A,B,C,D を指定する。対辺を平均し直交矩形を当てはめる。最大の角残差 residual_m が 0.2 m を超えると拒否する。これは形状の検査であり、絶対位置精度の保証はない。

### 手持ち測量の着色点群

MID-360 と ZED 2i の取り付けを校正した上で、campus_mapping_ws の binary little endian XYZRGB colored.ply を使用できる。以下では上面図から四隅を順にクリックし、背景に重ねて配置する。

```bash
ros2 run njord_pool_mr pool_survey colored.ply survey_local.yaml --parent map
ros2 run njord_pool_mr pool_editor survey_local.yaml course.yaml --ply colored.ply
```

**手持ちGLIMの原点と艇の原点は別**。上の survey_local.yaml は編集用。艇の map に既に整合した点群の場合のみ実機にも利用できる。別座標の場合は同じ四隅の UM982 測量結果から下記の実機用 YAML を作る。配置ファイルは共通にできる。点群収録・着色・GNSS 時刻同期や手持ち機の外部校正はこのパッケージの対象外。

### 艇の座標への対応付け

ヘッダなし CSV を4行用意する。各行が艇の親座標系での x,y [m] なら1行目のコマンド、緯度,経度 [deg] なら2行目のコマンドを使う。出力名は未使用のものを指定する。

```bash
ros2 run njord_pool_mr pool_survey corners_xy.csv live.yaml --parent odom --water-z 0
ros2 run njord_pool_mr pool_survey corners_ll.csv live.yaml --parent odom --from-ll /fromLL --water-z 0
```

FromLL が初期化済みで、出力座標系が parent と一致することを確認する。AGX のローカル投影では odom。map 投影を使う場合は対応するサービスと --parent map を選ぶ。水面の親座標系での Z [m] は別途測る。原点や方位の変わる再起動・再初期化後は再投影する。走行中の odom ドリフトは補正しない。

## 実機データまたは bag での確認

最初は推進を切り、既存の自己位置推定と同じ ROS_DOMAIN_ID、RMW、DDS 設定で実行する。AGX bringup はドメイン126を内部設定するため別端末でも合わせる。bag の場合は /clock を再生し use_sim_time:=true を追加する。parent → pool の static TF を発行するので同じ子フレームの発行元を重複させない。

```bash
ros2 launch njord_pool_mr pool_mr.launch.py preview:=false \
  pool:="$PWD/live.yaml" scenario:="$PWD/course.yaml" \
  log_path:="$PWD/run-$(date +%s).jsonl"
```

/mr/status の valid、四隅と既知点の位置、艇首方位、点群と自船の重なりを確認する。TF が 0.5 秒を超えて古いと valid=false になり仮想検出と表示を止める。実機モードは /mr/preview/ の代わりに /mr/ を使用。初回の有効な TF から時間が進む。`ros2 service call /mr/restart std_srvs/srv/Trigger '{}'` で遭遇を再開できる。既存の追跡・永続壁・コストマップの状態は別途リセットする。

| 連携先 | pool_mr:=true を付けた場合の入力 |
|---|---|
| AGX Task 1 の cardinal_wall_publisher | 実検出に加えて /mr/buoy_detections_3d。既存の方位確定とステージ条件が必要 |
| AGX Task 2 の task2_cloud_filter | /mr/merged_points。実際の /livox/lidar にセンサ座標の仮想点を追記。GLIM は元の入力を維持 |
| Task 3 の Nav2 プロファイル | local/global obstacle_layer に /mr/points を追加。実点群と Collision Monitor は維持 |

これらは既存 bringup 側で明示的に有効にする。既定は false。AGX は agx_bringup.launch.py の task:=task1 または task:=task2、Task 3 は minipc_bringup.launch.py の active_nav2_profile:=task3 で Nav2 を起動する場合に適用する。接続確認中は **enable_thruster:=false** を明示する。既存の大会経路をプール内に自動変換する処理はない。実験用経路と設定を別途確認する。

- 点群は水平0.2度刻みの最近接交差を水面上0.1、0.3、0.5 mに展開。仮想物体間の遮蔽のみ。実物との遮蔽、カメラ画像合成、反射強度の再現は行わない。ブイ検出は前方±55度、20 mまで。
- 実点群合成は非組織化 little endian PointCloud2 用。時刻に合う TF を最大約150 ms 待ち、欠落時には実点のみ転送する。MR ノード停止中は Task 2 の合成入力も止まる。実機で遅延・追跡成立を確認すること。
- JSONL は評価用。boundary_m は艇中心から最寄りの辺までの符号付き距離、warning は margin 以下、clearance_m は各物体までの距離から艇の近似半径 radius を引いた値。既定の margin=1.5 m、radius=1.0 m は仮値。goal_error_m は目標姿勢での前後・左右誤差、yaw_error_deg は方位誤差。speed_mps は TF 差分の概算。
- **境界警告に停止機能はない**。実験では船体寸法と停止距離を考慮し、独立した境界監視と非常停止を用意する。仮想物体に物理的な接触力はない。

## テスト

```bash
python3 -m pytest -q src/sim/njord_pool_mr/test src/bringup/robot/test/test_pool_mr_launch.py
```
