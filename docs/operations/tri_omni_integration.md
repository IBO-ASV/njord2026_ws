# tri-omni と master の統合試験

Ground と AGX で同じ統合コミットをビルドし、各端末の新しいシェルから起動する。旧 AGX の `njord_interfaces` と統合版の `mission_interfaces`、`control_interfaces` はサービス名が同じでも接続できない。

## ビルド前の確認

- `pcl_segmentation` は tri-omni の `89975bf` に固定した。master の `5b13fb59` は配布元から取得できなかった。
- Jazzy で `camera_lidar_fusion` をビルドする場合は、リポジトリ直下で以下を実行する。AGX のローカルコミット `ecec68e` 相当の変更がサブモジュールに残る。既に対応済みの環境では適用しない。

```bash
git -C src/detection/pcl_segmentation apply --check "$PWD/scripts/setup/pcl_jazzy.patch" &&
git -C src/detection/pcl_segmentation apply "$PWD/scripts/setup/pcl_jazzy.patch"
```

## 推進出力を無効にした接続試験

既存の起動と重複させない。AGX では `scripts/operations/run_agx_pair.sh vessel enable_thruster:=false`、Ground では `scripts/operations/run_agx_pair.sh ground --pool25 --mission-control` を使用する。操作用 QR は共有しない。

1. Ground で起動時と同じ DDS 設定を読み込み、`ros2 service type /mission/list_tasks` が `mission_interfaces/srv/ListTasks` のみを返すことを確認する。
2. Quest の「一覧更新」で `task1_follow`、`yaw_tune`、`x_tune` を確認する。接続試験では AUTO を要求しない。
3. `/mission/status`、`/control/state`、`/control/requirements` の受信と、安全条件を満たしていない場合の開始抑止を確認する。

## 実艇試験前の確認事項

- AGX の推進器順は RR、RL、FR、FL。反転設定は tri-omni の `[true, true, false, false]`、出力上限は master の各 39.90 N を採用した。配線と各軸の出力方向を確認する。三輪 MD10C は別構成で、未同定の動力学プロファイルは起動できない。
- 標準のセンサー配置は master に合わせた。三輪と同じセンサー架台を使う場合は AGX に `tri_sensor_mount:=true` を渡す。GNSS の基線方向と Livox の取り付け角が変わるため、実際の取り付けと TF を照合する。
- 帰還先と地図の原点は潮田25 mプールの角 D に設定した。他の実験場所では `home.yaml` と `return_home_waypoints.yaml` の両方を確認する。
- Ground の `--pool25` は Quest 用。AGX で地図から方位を推定する場合は `pool_map_directory:=...` に `map.pcd` と `georeference/georeference.json` を含む AGX 上のディレクトリを指定する。
- Task 1 の全方向追従には DWB を使う。調整タスクでは `/cmd_vel_tune` を使い、速度フィードバックとタイムアウト時の停止を要求する。AGX の速度フィードバックは既定で無効のため、調整タスクの登録だけでは走行試験は成立しない。
