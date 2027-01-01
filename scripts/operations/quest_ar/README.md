# Quest 3S で点群と航路をパススルーに重ねる

Ground PC で実行します。初回はこのディレクトリで `npm ci --ignore-scripts` を実行してください。
Three.js は Ground PC から配信するため、現地で CDN への接続は不要です。

## Ground と一緒に起動する

`scripts/operations/run_agx_pair.sh ground --mr` で、ネットワーク監視と 3D 表示を同時に起動します。
Ground の通常の ROS ノードも起動するので、地図の確認だけなら下記のプレビューを使います。
`--mr` は自己署名証明書を使用します。証明書の警告を避ける場合は次の接続方法を選んでください。

QR コードから「没入型MRを開始」を押すと、頭の向きに追従するパネルが左右に表示されます。
左は Probe の両方向の状態、RTT、損失率、L1〜ROS 2、右は +X を上にした俯瞰図です。
右の中心は船体位置で、位置を取得できないときは表示座標系の原点です。
半径は 15、30、100 m から選択できます。3D 空間の点群と航路は視線に追従しません。
左の監視には Ground 起動時に作成したローカルの監視サーバーを使います。単独デモでは「監視データなし」と表示します。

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
