# 3輪オムニ MD10Cファームウェア

このスケッチは3輪陸上機専用。水上用4 ESCスケッチとはUART形式が異なる。version 1 / type 0x02、符号付きdutyのfloat32を4個とflags（先頭3個を使用、4個目は予約）をCOBS・CRC付きで受ける。ホストは `omni_md10c3.yaml` の3輪専用プロファイルを使う。

| UART順 | 車輪の位置角 | コネクタ | PWM GPIO | DIR GPIO |
|---|---:|---|---:|---:|
| 1 | 0° | J5 | 18 | 25 (G) |
| 2 | +120° | J4 | 17 | 26 (Y) |
| 3 | −120° | J3 | 16 | 27 (R) |

J2のGPIO4はLOW固定。GPIO14はFET制御、GPIO15はリレー状態応答であり、独立した物理緊停入力ではない。GPIO25〜27はDIRに使うためLED指令には使わない。ROS YAMLの各輪の配列はUART順であり、対応を変更する場合は全配列を一緒に並べ替える。正転極性は未確認。

応答はtype `0x82`のCOBS/CRCフレームで、4個の適用済み符号付きduty（4個目は0）とGPIO15を返す。ROS側は先頭3個を `/micon/applied_duty` にpublishする。これは内部PWMカウントであり、PWMピンの実測値ではない。応答が途絶えたら最新値を維持せず、ログの欠損として扱う。

PWMは20 kHz・11 bit。各輪の符号付きdutyは±0.5以下、1フレームの変化は実PWMカウントで0.2以下。反転時は別フレームで0に到達してからDIRを切り替える。車輪停止の検出や時間待ちはない。soft緊停、無効フレーム、250 msの通信途絶で即時PWM 0・FET LOW。部分フレームのタイムアウトは50 ms。

**既定では通常出力も校正出力もロックされている。** `kMotorOutputEnabled` と `kCalibrationOutputEnabled` は両方false。ホスト通常設定にも `safety.actuator_configuration_confirmed: false` がある。校正モードは一輪、duty ±0.15、最大1秒に制限する。極性と配線を確認し、必要なモードのみ設定してからビルドすること。

基板J6はフォトリレー出力でありDIRにプルダウンが必要。U3/U4 ADuM1200はESP32電源断時にPWMがHighになるおそれがある。モーター電源はESP32起動後に入れ、ESP32電源を切る前に遮断する。配線詳細は `~/Njord2025_Thruster_PCB/README.md` を参照する。ESP32書き込み時はモーター電源を切る。

ビルド例: `arduino-cli compile --fqbn esp32:esp32:esp32 Docs/firmware/omni_md10c3`。このブランチのファームウェアは既に実機に書かれた `firm1` とは異なり、そのままでは通信できない。
