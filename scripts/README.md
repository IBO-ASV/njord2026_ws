# ワークスペースのスクリプト

コマンド例はワークスペースルートから実行します。旧配置の互換wrapperはありません。

| ディレクトリ | 用途 |
|---|---|
| `setup/` | ビルド、環境設定、依存導入 |
| `operations/` | AGX・bringup・Zenoh起動、サービス、録画、診断 |
| `network/` | Wi-Fi・有線LAN・Livox IP設定 |
| `calibration/` | 速度追従・推力ペア補正・MMG同定（実機への適用は自動で行わない） |
| `simulation/` | mission/suite実行、観測、汎用評価 |
| `visualization/` | Foxglove preview・clip・replay |
| `yolo/` | runtime検証、モデルexport・benchmark、YOLO起動 |
| `benchmark/` | MPPI・intra-process計測 |

```bash
source scripts/setup/njord_env.sh
scripts/setup/build.sh
scripts/operations/run_agx_pair.sh vessel
python3 scripts/simulation/run_sim_suite.py --help
```

生成物の保存先は `artifacts/` とします。simulationは `--output artifacts/<新規実験名>` を指定します。
既存systemdサービスは旧スクリプトパスを保持しているため、移行後に
`scripts/operations/install_bringup_service.sh` で再生成してください。
今回の整理では稼働中のサービスは更新・再起動していません。
ROSパッケージ専用・CI専用スクリプトは各パッケージ・`.github/scripts/` に残します。
8月10日専用スクリプトの処理条件・取得元は [GLIM検証](../docs/validation/glim_experiments.md) を参照してください。

## AGX専用サービス

Orin Nanoの `jetson` ロールとは別に、`agx` ロールを使用します。
Jazzy・domain 126・CycloneDDSで `run_agx_pair.sh vessel` を起動します。

```bash
# ユーザーサービスとして登録・有効化（いまは起動しない）
scripts/operations/install_bringup_service.sh --role agx --ros-distro jazzy --user-service --no-start
systemctl --user status njord-agx-bringup.service
# 実機を起動する際
systemctl --user start njord-agx-bringup.service
```

ユーザーサービスはユーザーマネージャー起動時（通常はログイン時）に起動します。
ログイン前のOS起動時から必要な場合は、管理者権限で `--user-service` を外して
システムサービスを登録してください。同時に両方を有効化しないでください。
`--output-dir artifacts/systemd` はunitの生成だけを行い、登録・起動は行いません。

## 関連テスト

package shareを参照するため、ROSとビルド済みworkspaceをsourceしてから実行します。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="src/sim/njord_sim:${PYTHONPATH:-}" \
  python3 -m pytest -p no:cacheprovider -q \
  src/bringup/robot/test/test_launch_roles.py src/bringup/robot/test/test_platform_manifest.py \
  src/bringup/robot/test/test_livox_config.py scripts/yolo/test/test_cusparselt_metadata.py \
  src/sim/njord_sim/test/test_suite_reporting.py src/sim/njord_sim/test/test_dependencies.py \
  scripts/operations/test/test_bringup_service.py
```


## AGX velocity tuning

With the AGX bringup running from this workspace, start the idle velocity tuner in another AGX terminal with `scripts/operations/run_agx_velocity_tuner.sh`. The script applies the same ROS domain 126 and CycloneDDS profile as `run_agx_pair.sh vessel`; the tuner publishes no movement command until started from Mission Control.
詳細な画面操作・試験結果の見方は `docs/operations/velocity_gain_autotuning.md` を参照してください。

### AGX / Ground PCをDDSで直接接続する

`operations/run_agx_pair.sh vessel`と`operations/run_agx_pair.sh ground`は
ROS_DOMAIN_ID=126、CycloneDDSで起動し、既定でcritical linkを無効にします。
Ground側は`/joy`と`/heartbeat/ground_station`をDDSで直接送信します。
CycloneDDSは固定peerを解除し、標準のSPDPマルチキャストで参加者を探索します。
critical linkを明示的に有効化した場合は専用入力トピックへ切り替わります。

Ground側のDDS NICは`ip -4 route get 192.168.1.233`の送信元IPv4から選択します。
既定では、送信元が`192.168.1.0/24`にあり、別のゲートウェイを経由しない場合に起動します。
AGXの接続先が異なる場合は`NJORD_AGX_ADDRESS=<AGXのLAN IP>`を指定してください。
この変数はNIC選択に使います。DDSの固定peer設定やVPN経由の探索は追加しません。
独自DDS設定を使う場合は`NJORD_GROUND_CYCLONEDDS_URI=/absolute/path/config.xml`を指定できます。
この上書きは独自設定の内容が優先されます。

AGXでは`end0`を優先し、`wlP1p1s0`も起動時に登録します。両方とも同じDeco LANに接続し、
IPv4を取得した状態で起動してください。片方だけでも起動できますが、起動後に追加したNICを
使う場合はノードを再起動してください。両方とも使えない場合は起動できません。

Groundからはデータ用マルチキャスト（`239.192.126.1`）を優先し、AGXは両方のNICで受信します。
Wi-Fiにも平常時から通信が流れます。AGXからGroundへのユニキャストはOSの経路切り替えに依存します。
このスクリプトはOSの経路を変更しません。センサー専用LANに接続したNICでは本設定を使わないでください。

Fast DDSの既定設定を試す場合は、両端で次のように指定します（ROS Jazzyの
`rmw_fastrtps_cpp` が必要）。独自DDSプロファイルを使わず、NICもFast DDSに任せます。
launch引数は `--rmw fastdds` の後に渡せます。両端で同じ方式を選択してください。

```bash
scripts/operations/run_agx_pair.sh vessel --rmw fastdds
scripts/operations/run_agx_pair.sh ground --rmw fastdds
```

この選択は起動プロセスに限ります。別端末のROS CLIや速度チューナーも同じRMWと
ドメインを設定する必要があります。systemdのAGXサービスは既定のCycloneDDSで起動します。
launchの変更後は `robot` パッケージを再ビルドしてください。

Groundを起動すると、端末にQuest 3S用のネットワーク監視QRコードが表示されます。
初回はワークスペースのルートでサブモジュールを取得してください。

```bash
git submodule update --init tools/ros2_shell_monitor
scripts/operations/run_agx_pair.sh ground
```

没入型のネットワーク監視と俯瞰図は `scripts/operations/run_agx_pair.sh ground --mr` で起動します。
[無線 ADB・信頼済み HTTPS・保存地図の照合手順](operations/quest_ar/README.md)を参照してください。

既定の待ち受けアドレスは`192.168.1.1`です。変更する場合はlaunch引数の前に
`--quest <GroundのLAN IPv4>`を指定してください。
Groundにはcurlと、`/usr/bin/python3 -I`で利用できるOpenCVのQRコード生成機能が必要です。
AGXにはSSH BatchModeで接続します。接続先は`NJORD_AGX_SSH`（既定は`ibo@ibo-agx-orin`）、
AGXのUDP試験先は`NJORD_AGX_ADDRESS`（未指定時は`192.168.1.5`）です。
監視用Probeは両端ともDomain 126で、Groundで選択したRMWを使います。
実行中の船体ノードの設定や受信状況は別途確認してください。

ダッシュボードは空きポートで起動し、Groundの終了時に停止します。
ログにリダイレクトした場合やQRコードを再表示する場合は、起動時の`Show QR again`に続く`cat`コマンドを別端末で実行してください。
キーを含むため端末出力は共有せず、信頼できる隔離LANでのみ使ってください。
ダッシュボードの起動に失敗するとGroundのlaunchも開始しません。監視なしで起動する場合は
`scripts/operations/run_agx_pair.sh ground --no-quest`を実行してください。

Fast DDSで試験する別端末では、ROSとworkspaceをsourceした後に以下を設定します。

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=126 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE RMW_FASTRTPS_USE_QOS_FROM_XML
ros2 topic list --no-daemon
```

### 別端末からの通信確認

ROSとworkspaceをsourceした後、各端末で該当する行だけを実行します。
`ros2 launch`を直接使う場合も先に設定してください。すでに動いているノードには再起動が必要です。

```bash
# Ground PC
source ~/njord2026_ws/scripts/operations/agx_dds.bash ground
# AGX（scripts直下に起動スクリプトがあるブランチでは scripts/agx_dds.bash）
source ~/njord2026_ws/scripts/operations/agx_dds.bash vessel
```

試験専用のシェルで両端とも`export ROS_DOMAIN_ID=93`を実行します。
ほかのノードが使っていないドメインを選んでください。
Groundでは次のコマンドで送信します。

```bash
ros2 topic pub -r 10 /njord_failover_check std_msgs/msg/String "{data: ground}"
```

AGXでは`ros2 topic hz /njord_failover_check`で受信間隔を確認します。
送受信の役割を入れ替えて逆方向も確認してください。通常時に10 Hzで受信できても
切り替えの確認にはなりません。試験用UDPだけを片側ずつ遮断し、AGXの送信経路も
試験用UDPに限って切り替え、同じプロセスで受信が続くかを確認します。
終了後は試験用シェルを閉じます。

```bash
# launch変更後はrobotパッケージを再ビルドする
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot --symlink-install
scripts/operations/run_agx_pair.sh ground
```

`ground`は従来の全部入りGround PC launchであり、joyとheartbeat以外に映像受信、
地図・経路表示用ノード、NTRIP casterなども起動します。
Foxglove自体はAGXの`ws://192.168.1.5:8767`へ直接接続できます。
NTRIP casterが不要なら、次のように無効化できます。

```bash
scripts/operations/run_agx_pair.sh ground enable_ntrip_caster:=false
```

Ground PCに`192.168.1.0/24`のNICがない状態でAGX固定のDDS XMLを使うと、
`192.168.1.0: does not match an available interface`でROSノードの起動に失敗します。
NICを選べても通信できるとは限らないため、AGXへのルートとDDSの探索・疎通を別途確認してください。
