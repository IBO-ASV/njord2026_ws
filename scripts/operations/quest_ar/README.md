# Quest 3S で点群と航路をパススルーに重ねる

Ground PC で実行します。初回はこのディレクトリで `npm ci --ignore-scripts` を実行してください。
Three.js は Ground PC から配信するため、現地で CDN への接続は不要です。

## シミュレーションを VR で見る

リポジトリのルートで `scripts/simulation/run_quest_sim.sh` を実行します。QR を Quest Browser で読み取り、「没入型VRを開始」を押してください。実艇の MR と区別するため、艇の近くに SIM VR と表示します。左スティックで移動し、「再位置合わせ」で船体付近に戻れます。ミニマップでは船体を中心に全体を見渡せます。

「一覧更新」でタスクを選び、通常航行の方式と「詳細」の値を設定します。「AUTO開始」→「AUTO確定」でタスクを実行し、「停止→手動」で停止します。IDLE に戻ると、同じ船体位置から別の設定やタスクを試せます。VR を終了してもタスクは停止しません。

[AGX と Ground PC に分けて起動する手順、外力と負荷の測定方法](../../../src/sim/njord_sim/README.md#quest-vr)

## Ground と一緒に起動する

`scripts/operations/run_agx_pair.sh ground` は監視サーバーと MR 用 HTTPS サーバーを起動し、MR の QR を表示します。従来の `--mr` も使えます。監視だけの QR は `ground --quest 192.168.1.1`、Quest なしは `ground --no-quest` です。既に Ground が稼働中の場合は重複起動しないでください。通常の Wi-Fi 接続は自己署名証明書を使います。

通常起動は odom 基準です。潮田の保存地図を重ねる場合は `ground --pool25`、他の現場では `ground --map FILE` を選びます。QR でページを開き、地図がある場合は「3D画面を開く」から「位置合わせ・表示設定」で照合の初期値と視点を設定し、「没入型MRを開始」を押します。地図上で ICP が成立するまで、未照合の艇体や点群は表示しません。

| 位置 | 表示内容 |
|---|---|
| 左上 | Mission Control。Foxglove と同じ `/mission/status`、`/control/state`、`/health/state` から進行状況、要求モード、実際の出力源、停止・抑止理由、各信号の状態を表示します。通常は閲覧専用です。 |
| 左下 | NETWORK。Ground と AGX の双方向の疎通、RTT、損失率、各層の判定。単独起動では監視データなしと表示します。 |
| 右上 | 前方 `/ground_video/image/compressed`、後方 `/ground_video/back_cam_jpeg/compressed` または `/ground_video/back_cam/image_raw` を約5 Hzで更新します。1秒以上新しい画像がなければ未受信と表示します。 |
| 右下 | NAV / XY。俯瞰図に base_link の X・Y（m）と Yaw（度）を表示します。保存地図への照合または ROS の map 変換が有効な場合は map 基準、変換がない場合は odom 基準と明記します。LAT・LON（有効な GNSS 測位）、HDG（GNSS コンパスの北基準方位）、BAT（電池残量）。入力のない項目は「—」です。 |

### タスク開始前に航路を確認する

VR と、`--mission-control` を有効にした MR で使えます。Ground と Mission Manager 側で `mission_interfaces` を、Mission Manager 側で `mission_manager` も再ビルドし、更新した環境を読み込んで起動してください。

1. Mission Control の「一覧更新」を押し、◀ / ▶ でタスクを選びます。選択だけで `/mission/get_task_waypoints` から航路を取得し、空間内に紫の番号付きマーカーを表示します。AUTO 開始は不要です。
2. NAV / XY の紫の破線は選択した waypoint 列、緑の線は計画経路、オレンジの線は実航跡です。実行中に選択を変えても実行タスクは変わりません。「全航路」は艇を中心に半径 30〜500 m で自動調整します。
3. 有効な船体位置、GNSS と HDG がそろうと、北を上にして OpenStreetMap に重ねます。座標は現在の測位と方位からの近似で、誤差や揺れが生じます。固定航路がない場合と waypoint 変換が有効な場合はマーカーを表示しません。

背景地図はブラウザから tile.openstreetmap.org に該当地域のタイルを要求するため、表示地域が外部に伝わります。オフライン時や「背景地図」を外した場合も航路とグリッドは表示できます。

### 通常航行の追従方式と設定を変更する

次節の手順で Mission Control を有効にします。方式の切り替えと設定の変更は IDLE 中だけ可能です。Task 1・3・4 の通常航行で設定を共有します。Task 2 の MPPI と着桟時の DockingSE2 は対象外です。

1. 左上の「通常航行」のプルダウンをトリガーで開き、SE2 FF+P、Holonomic PP、Nav2 MPPI から選びます。
2. 「詳細」で正面に設定パネルを表示し、変更したい行をトリガーで選びます。
3. Ground PC に数値入力欄が開きます。物理キーボードで数値を入力し、正面パネルにも同じ数字が表示されることを確認します。Enter で入力を終えます。Esc または 60 秒のタイムアウトで入力を取り消します。
4. 変更前の値と単位を確認し、トリガーで「適用」を選びます。Enter だけでは設定は変わりません。「取消」で編集中の値を破棄できます。

Ground PC のデスクトップから起動してください。数値入力には Python の Tkinter が必要です。更新後は Ground PC と艇側の両方で `mission_interfaces` とそれを使うパッケージを再ビルドしてください。

| 項目 | 用途 | 入力範囲 |
|---|---|---|
| `reference_speed` | 巡航速度 | 0.05～0.45 m/s |
| `position_gain` | 位置ゲイン（SE2 のみ） | 0.1～2.0 /s |
| `yaw_gain` | 方位ゲイン | 0.1～2.0 /s |
| `lookahead` | PP の先読み距離。SE2 でも終点方位の補間と経路の探索に使用 | 0.25～3.0 m |

Nav2 MPPI では `reference_speed` だけを表示し、並進速度の上限に使います。通常航行の選択には `/mission/set_transit_mode` を使います。旧 `/mission/set_holonomic_pp` からサービス型と名前を変更したため、両端を同時に更新してください。

入力範囲はソフトウェアの制約です。すべての値で実艇の安定性を確認したわけではありません。速度上限、加速度上限、衝突予測の設定はこの画面から変更できません。

Mission Manager は選択と数値を `/mission/transit_config` で配信します。次の FollowPath 開始時に反映し、再計画中も保持します。編集内容は YAML に保存しません。通常の起動では Mission Manager の再起動時に SE2 FF+P と `robot/config/nav2_params_jazzy.yaml` の FollowPath 初期値に戻ります。両方式とも予測した船体外形が障害物に重なると指令を拒否します。迂回には大域経路の再計画が必要です。

### MR からタスクを送信する

実艇に指令を送る場合だけ、Ground 起動時に `scripts/operations/run_agx_pair.sh ground --mission-control` を実行します。保存地図を使う場合は `--pool25` を追加します。デモと再生環境では操作できません。操作用 QR と URL を持つ人は AUTO 開始と停止を要求できるため、操作者以外に共有しないでください。

1. 左手の緑または右手の青のビームを左上の「一覧更新」に向け、トリガーを引きます。◀ と ▶ でタスクを選びます。
2. 周囲と艇の状態を確認し、「AUTO開始」を選びます。タスク名を確認し、7 秒以内に隣の「AUTO確定」を選ぶと開始と AUTO への切り替えを要求します。「取り消し」で中止できます。Ground は送信直前にも IDLE、非常停止、抑止理由、準備許可を確認します。
3. 実行中は「停止→手動」で表示中の実行 ID を指定して停止し、MANUAL への復帰を要求します。タスク終了後も AUTO 要求が残る場合は「手動に戻す」を選びます。

MR を終了してもタスクは停止しません。応答が不明な場合は再送せず、Ground 側で実行状態と出力源を確認してください。

### 追従パネルの距離と MR 操作

開始前は「位置合わせ・表示設定」の「パネル距離」で前方の奥行きを 0.88〜1.98 m の範囲で変更できます。初期値は 1.18 m です。15 / 30 / 100 m の選択は NAV / XY の俯瞰図の半径です。

没入中は視界の下中央に操作バーが表示されます。左右どちらかのコントローラーを向け、色が変わったボタンをトリガーで選びます。

- 「近く」「遠く」で距離を 10 cm ずつ変更します。地図の位置や縮尺は変わりません。
- 「再位置合わせ」で現在の目の位置と正面方向を、開始前に設定した視点に合わせ直します。ボタンの外でトリガーを押しても同じ動作です。微調整には A を使います。
- 「MR終了」でブラウザの3Dプレビューに戻ります。ROS とサーバーは停止しません。

### 没入中に地図とパススルーの重なりを調整する

1. 実寸表示でプールの角や縁など動かない目印を見て、右コントローラーの A を押します。通常時に Mission Control のスクロールに使う右スティックが調整用に切り替わります。
2. 左スティックで視点を前後左右に動かします。右スティックの左右で頭の位置を中心に地図を回し、上下で高さを合わせます。別の角でも一致するか確認します。
3. A で確定し、B で変更を取り消します。トリガーはブラウザで指定した初期視点に戻します。調整はこの没入セッションだけで有効です。ROS の TF や ICP の結果は変更しません。

保存地図の原点を map、ICP の変換先に置いた odom、艇体の base_link を名前付きの軸で示します。保存地図なしの場合は ROS から取得できた map のみ表示します。軸は原点の位置にあるため、視界の外にある場合もあります。

船体は AGX 用 `src/bringup/robot/urdf/robot_agx.urdf_modified.urdf` の固定関節と箱・円柱の visual を水色のワイヤーフレームで表示します。船体の詳細な外形モデルではありません。地図を合わせた後、静止した実艇の向き、センサーの位置、艇体中心とのずれを目視で確認します。実艇の画像認識や誤差の自動測定は行いません。測量データの再生時は機材の TF なので「船体 URDF」は初期状態でオフです。

### Wi-Fi で証明書の警告を出さない方法

**無線 ADB が使える場合**は、最初だけデータ通信対応 USB ケーブルで Quest を接続し、
開発者モードと USB デバッグを有効にして、PC からの接続を Quest 側で許可します。
次の手順は無線 ADB を許可する端末で、信頼できる隔離 LAN 上でのみ使用してください。
Quest の OS や管理ポリシーによっては利用できません。

```bash
# この Ground PC に用意した adb。システムの adb がある場合は関数不要
quest_adb() {
  local root="$HOME/.local/share/njord-quest/adb/usr"
  LD_LIBRARY_PATH="$root/lib/x86_64-linux-gnu/android" "$root/bin/adb" "$@"
}
quest_adb devices
# 一覧で Quest が device になったら実行
quest_adb tcpip 5555
# USB を外し、Quest の Wi-Fi 設定で確認した IPv4 を入力
read -rp 'Quest IPv4: ' quest_ip
quest_adb connect "$quest_ip:5555"
quest_adb devices
export ANDROID_SERIAL="$quest_ip:5555"
```

接続後に `scripts/operations/run_agx_pair.sh ground --mr-adb` を実行します。
QR は Quest のループバックアドレスを開き、ADB が Ground に転送します。
サーバー終了後に `quest_adb -s "$ANDROID_SERIAL" usb` で USB モードに戻し、
`quest_adb disconnect "$ANDROID_SERIAL"` と `unset ANDROID_SERIAL` を実行してください。
[Android の ADB 接続手順](https://developer.android.com/tools/adb)

**USB を一度も使えない場合**は、所有するドメインで [DNS-01](https://letsencrypt.org/docs/challenge-types/) を利用し、
Quest が信頼する CA からホスト名用の証明書を取得します。LAN 内の DNS でその名前を
192.168.1.1 に設定し、Ground と Quest の両方で同じ IP に解決できるようにしてください。
外部にポートを開放する必要はありません。証明書チェーンと秘密鍵は Ground にのみ置き、以下の例を置き換えます。

```bash
scripts/operations/run_agx_pair.sh ground --mr-https mr.example.org /path/fullchain.pem /path/privkey.pem
```

## 保存地図と位置合わせ

この Ground PC には AGX の `siota_25m_20261227_104119/outputs/start_corner/rim_z0/map.pcd` をコピー済みです。
原点はスタート側の角、Z=0 はプール内縁で、水面高は未測定です。地図は Git に含めません。

```bash
MAP="$HOME/.local/share/njord-quest/maps/siota_25m.pcd"
# 現地以外で地図だけを見る。無線 ADB 接続後の例
~/rosnet-quest-test.sh --ar --demo --adb --map "$MAP"
# Ground のブラウザだけなら --adb を外し、表示された URL を開く
```

`--map` は GLIM 出力の binary PCD（x y z、各 float32）を読み込みます。
`--initial` を省略すると地図だけを表示し、異なる場所の odom データを混ぜません。
現地では、起動時の odom 原点が保存地図のどこにあるかを測り、
地図上の X Y Z（m）と odom の +X 方向の Yaw（度、地図の +X から +Y を正）を指定します。

```bash
# 地図と odom の原点・向きが一致する場合に限る例
scripts/operations/run_agx_pair.sh ground --mr-adb --map "$MAP" --initial 0 0 0 0
```

Ground の積算点群を、重力方向が一致する前提で XYZ と Yaw の局所 ICP で合わせます。
大域探索は行いません。初期値は正しい場所の近傍に置いてください。
有効な対応点が不足した場合、残差が大きい場合、更新幅が 1 m または 12° を超えた場合は
「未照合」とし、ライブデータは地図に重ねません。対称なプールでは誤った位置でも残差が小さくなり得ます。
表示する ICP 値は対応点の RMSE であり、絶対位置の誤差ではありません。
ROS の TF や制御には書き戻しません。Quest の視点は別途、地図座標で入力します。
`/usr/bin/python3 -s scripts/operations/quest_ar/check_matching.py "$MAP"` で部分点群の照合を試験できます
（NumPy、SciPy が必要）。

### Quest で初期位置を合わせる

通常の Ground 起動で潮田の地図を使う場合は `scripts/operations/run_agx_pair.sh ground --pool25` を実行します。Ground をすでに起動している場合は重複起動を避けてください。地図の SHA-256 が収録時のファイルと一致した場合だけ、専用の視点と同名の `.rgb.npy` の色を読み込みます。

1. QR を読み取り、2D 地図が出たら「3D画面を開く」を押します。「位置合わせ・表示設定」を開き、再生時の初期視点は「再生・機材の後方 3 m」です。「25 m・収録開始位置」や四隅にも変更できます。収録開始位置は GLIM の最初の LiDAR 位置（1.739, −2.249, 1.569 m、Yaw 82.54°）です。四隅の視点は高さを仮に 1.6 m としています。現地では目の位置と正面方向に合わせて数値を修正します。
2. 「点群照合の初期値」に地図上の odom 原点と方位を入力し、「照合を開始」を押します。収録再生では既定値を使えます。実艇の odom 原点は現地で別途確認してください。この変更は同じ MR サーバーを見る全員に反映されます。視点の変更は端末内だけで有効です。
3. ICP の残差と一致率を確認してから、指定した正面を向いて「没入型MRを開始」を押します。トリガーで現在の視点を再設定できます。Quest のカメラでプールを自動認識する機能はありません。

WebGL が初期化できなかった場合は、2D 地図を表示したまま「3Dを再試行」が出ます。ほかの 3D タブを閉じて再試行してください。Ground では `/usr/bin/python3 -s scripts/operations/quest_ar/check_preview.py` で WebGL を無効にした Chrome の表示を検証できます。

### 固定地図、Livox 再生、ZED 2i の切り替え

1. 地図プレビューで「3D画面を開く」を押します。通常は固定地図の丸い点に水色の Livox 点群を重ねます。「Livox 再生」をオフにするとスキャンごとに変わる点を非表示にできます。再生と照合は継続します。
2. 潮田の地図と色データがあるときは、3D画面下部に「丸い点」と「ZED 2i・ガウス表示」が並びます。没入する前にどちらかを選んでください。初回選択時だけ着色点のデータを取得します。ガウス表示は色を確認できた点だけを使うので、水面やカメラに写らなかった場所には空白が残ります。
3. 「360° MR・実寸 1:1」で没入し、左スティックを倒すと、視線の水平方向を基準に前後左右へ最大 1.5 m/s で移動します。トリガーで現在の頭の位置と向きを基準に、設定した視点に戻ります。ミニマップでは移動できません。

「位置合わせ・表示設定」の「左スティックで仮想移動」は再生、地図プレビュー、デモで初期状態がオンです。ライブの照合中は手動で有効にします。仮想移動後は現地の物体と重畳位置がずれるため、現地で重ね直す場合は元の位置と向きに戻ってトリガーを押してください。ROS の TF、照合結果、船体制御には影響しません。

通常の MR 表示は固定地図 5 px、Livox 8 px、既定の不透明度 75% です。潮田の固定地図は 17,969 点のプレビューです。ガウス表示では ZED 2i の RGB を投影した 70,747 点を奥から順に合成し、近傍の点間隔から決めた幅で中心から周囲へ不透明度を下げます。画像から視線方向ごとの色や楕円体を学習する 3D Gaussian Splatting とは異なります。

### 収録データでの再現試験

AGX では `~/pool_runs/quest25` に配置した `agx_dds.bash` と `replay_pool.py` を使います。船体制御と分けたドメインで、冒頭約12秒の Livox 点群を5 Hzで繰り返し配信します。収録時の軌跡で座標を変換し、ROS 時刻を更新します。収録の静的 TF（livox_frame → base_link）と同時刻の LiDAR 軌跡から測量機材の odom → base_link を復元し、点群と同じ時刻でドメイン 127 に配信します。実艇の位置とは異なります。制御指令は配信しません。

再生時は機材の位置と Yaw を赤（X 前）、緑（Y 左）、青（Z 上）の矢印で示します。TF がある場合は Roll と Pitch も反映します。基準位置のリセット時は再生・デモ・ミニマップに限り自動で再配置します。実艇の実寸表示では元の位置と向きに戻り、トリガーで再設定してください。

```bash
# AGX
cd ~/pool_runs/quest25
source /opt/ros/jazzy/setup.bash
source agx_dds.bash vessel
export ROS_DOMAIN_ID=127
# 複数のプレビューで同時に受信するときは、再生データをユニキャストで送る
export CYCLONEDDS_URI="$(echo "$CYCLONEDDS_URI" | sed 's/<AllowMulticast>true/<AllowMulticast>spdp/')"
timeout 2h python3 -s replay_pool.py ~/campus_maps/sessions/siota_25m_20261227_104119
```

```bash
# Ground の別ターミナル
cd ~/njord2026_ws/scripts/operations/quest_ar
source /opt/ros/jazzy/setup.bash
source ../agx_dds.bash ground
export ROS_DOMAIN_ID=127
umask 077
/usr/bin/python3 -s server.py --wifi --qr --port 8771 \
  --map ~/.local/share/njord-quest/maps/siota_25m.pcd \
  --initial 1.739 -2.249 1.569 82.54 | tee "$XDG_RUNTIME_DIR/quest25.url"
```

同じ Ground PC で `/usr/bin/python3 -I check_pool.py "$XDG_RUNTIME_DIR/quest25.url"` を実行すると認証、入力検証、色、再照合を確認できます。初期値は収録開始位置に戻ります。URL ファイルには認証キーが含まれるので、共有せず終了後に削除してください。

### Livox と ZED 2i の収録データの位置合わせ

潮田の収録から6秒間隔で128組の左画像と深度を同一タイムスタンプで抽出しました。96組の深度点をカメラ内部パラメータで逆投影し、時刻補正後の GLIM 軌跡と地図の局所平面を使って外部変換と時刻差を推定しました。残り32組の20,370点で、地図の最近傍点までの距離の中央値は初期値の9.02 cmから8.28 cmに低下しました。32組中20組で中央値が改善しました。同一セッションでの評価であり、実機での再現性は未確認です。

- 左カメラ光学座標から Livox への変換は並進 (0.06012, −0.05785, −0.06357) m、四元数 (x, y, z, w) = (0.46347, −0.46918, 0.53204, −0.53104)。時刻は `t_lidar = t_image - 0.06677 s` と推定しました。
- 地図への投影で深度差が12 cm未満の70,747点に色を付けました。残りは紫で表示します。PLY は色を付けた点だけを含みます。
- `siota_25m_calib.yaml` と `siota_25m_rgb.ply` は Ground の `~/.local/share/njord-quest/siota/` と AGX の `~/pool_runs/quest25/` に保存しました。校正値はこの収録専用です。元の収録ファイル、実機の静的 TF、ドライバ設定は変更していません。

## Deco の Wi-Fi で表示する

Quest を Ground PC の共有 LAN（192.168.1.0/24）につながる Wi-Fi に接続します。
Ground PC で次のコマンドを実行し、端末に表示された QR コードを Quest で読み取ってください。

```bash
~/rosnet-quest-test.sh --ar --demo --wifi
```

Quest Browser で「没入型MRを開始」を押します。実データに切り替えるには Ctrl+C で停止し、
`~/rosnet-quest-test.sh --ar --wifi` を実行して新しい QR コードを読み取ります。
閲覧キーは起動ごとに変わります。QR コードと URL は共有しないでください。

`--wifi` は 192.168.1.1 のみで待ち受けます。既定ポートは TCP 8770 です。
自己署名証明書と秘密鍵を Ground の `~/.config/njord/quest-ar/wifi.pem` に保存します。
このファイルを Quest にコピーしないでください。証明書の警告が出た場合は、接続先と
SHA-256 指紋を Ground の端末表示と照合してください。確認できない場合やブラウザが
WebXR を許可しない場合は、信頼済みの証明書を使う `--https` 方式を利用してください。

## USB で表示する

1. Quest の開発者モードと USB デバッグを有効にし、データ通信対応の USB ケーブルで Ground PC に接続します。Quest でこの PC のデバッグを許可してください。Ground PC では `adb` を使います。
2. ワークスペースのルートから次のコマンドを実行します。

```bash
./scripts/operations/rosnet-quest-test.sh --ar --demo --usb
```

3. Quest で端末の QR コードを読み取るか、表示された URL 全体を Quest Browser で開きます。URL には閲覧キーが含まれます。第三者に共有しないでください。
4. 表示するレイヤーと不透明度を選び、「没入型MRを開始」を押します。視線を水平に保ち、必要に応じてコントローラーのトリガーで基準位置を再設定します。
5. Ctrl+C でデモを終了します。実データを表示するには Ground と AGX を起動してから別端末で次を実行してください。

```bash
./scripts/operations/rosnet-quest-test.sh --ar --usb
```

USB 転送中はケーブルを接続したままにします。既定ポートは 8770 です。
`--usb` を外すと Ground PC のブラウザでプレビューできます。
既存の証明書で無線接続する場合は、Quest が信頼する証明書とホスト名を用意し、`--usb` の代わりに
`--https HOST CERT KEY` を指定してください。HOST は Ground の LAN 側 IPv4 に名前解決でき、証明書の対象に含まれる必要があります。
平文 HTTP の LAN アドレスでは WebXR を開始できません。

## 360° MR の確認

既定の実寸表示では、開始時の視点を odom の (0, 0, 1.6) m、正面を +X として扱います。
デモでは半径 10 m の点群の輪と 30° ごとの柱が周囲に並びます。
その場で左右や背後を見て、柱が視線に追従せず空間内に残るか確認してください。
船体は周囲を楕円状に移動します。実データでは点群がない方向に柱は表示されません。

## 表示の基準

- ミニマップは船体を中心にした 1/30 スケールの表示です。開始時の正面が odom の +X 方向です。グリッドは実空間換算で 1 m 間隔です。
- 実寸表示では、装着者の両眼の中心の位置を odom の X、Y、Z（m）で指定します。正面方向の Yaw は +X を 0°、+Y を 90° とします。入力した位置でその方向を向き、表示を開始してください。トリガーを押すと現在の視点を同じ入力値に合わせ直します。

実寸表示は手動での位置合わせです。Quest と odom の原点を自動で照合する機能や、移動する観測台の補正はありません。
位置ずれや通信遅延が生じるため、操船や衝突回避の判断には使わないでください。
デモは架空のデータです。

## ROS 2 と試験

起動スクリプトは Domain 126、Cyclone DDS を使用します。別の環境では設定済みのシェルから `python3 scripts/operations/quest_ar/server.py --usb` を実行してください。
`/gui/livox/splat_map` の点群、`/planned_path_marker` の予定航路、`/actual_path_marker` の航跡、TF の `odom → base_link` による船体位置と向きを表示します。
点群は最大 5,000 点、各線は最大 1,500 点に間引きます。変換できないサンプルは破棄し、3 秒間更新がないレイヤーは非表示にします。停船中に航跡の配信が止まった場合も同様です。
実寸表示で現地に重ねる前に、既知の複数の目標と位置が合うか確認してください。

ROS Jazzy を source して `python3 scripts/operations/quest_ar/check_ros.py` を実行すると、ローカルのテスト用データで座標変換と表示期限を検証できます。
