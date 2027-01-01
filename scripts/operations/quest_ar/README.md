# Quest 3S で点群と航路をパススルーに重ねる

Ground PC で実行します。初回はこのディレクトリで `npm ci --ignore-scripts` を実行してください。
Three.js は Ground PC から配信するため、現地で CDN への接続は不要です。

## USB で表示する

1. Quest の開発者モードと USB デバッグを有効にし、データ通信対応の USB ケーブルで Ground PC に接続します。Quest でこの PC のデバッグを許可してください。Ground PC では `adb` を使います。
2. ワークスペースのルートから次のコマンドを実行します。

```bash
./scripts/operations/rosnet-quest-test.sh --ar --demo --usb
```

3. Quest で端末の QR コードを読み取るか、表示された URL 全体を Quest Browser で開きます。URL には閲覧キーが含まれます。第三者に共有しないでください。
4. 表示するレイヤーと不透明度を選び、「パススルーに重ねる」を押します。視線を水平に保ち、必要に応じてコントローラーのトリガーで基準位置を再設定します。
5. Ctrl+C でデモを終了します。実データを表示するには Ground と AGX を起動してから別端末で次を実行してください。

```bash
./scripts/operations/rosnet-quest-test.sh --ar --usb
```

USB 転送中はケーブルを接続したままにします。既定ポートは 8770 です。
`--usb` を外すと Ground PC のブラウザでプレビューできます。
無線で使う場合は、Quest が信頼する証明書とホスト名を用意し、`--usb` の代わりに
`--https HOST CERT KEY` を指定してください。HOST は Ground の LAN 側 IPv4 に名前解決でき、証明書の対象に含まれる必要があります。
平文 HTTP の LAN アドレスでは WebXR を開始できません。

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
