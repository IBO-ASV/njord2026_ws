# 陸上3輪と船体の同定・動力学制御

## 現状と前提

陸上機は車輪エンコーダ、各モーター電流、推力計がなく、質量・ヨー慣性・バッテリー実測電圧も未取得。車体速度・姿勢は実機の自己位置推定から取得する。したがって個々のモーター定数、車輪力、車体質量、床摩擦を同時に分離することはできない。ここでは車体全体の局所モデルを同定する。これはギヤ・電源・MD10C・床面を含む経験モデルであり、4Sというセル数だけでは各試験中の電圧は特定できない。

座標はbase_linkの+x前・+y左・+yaw反時計回り。Odometryの `twist.twist` は必ず `child_frame_id=base_link` で、自己位置推定が出力した実測に基づく速度を使う。コマンドから積分した疑似オドメトリ、車輪スリップで破綻した推定値を正解と見なさない。定常停止時に速度と回頭角速度が概ね0か、動かした向きと一致するか、欠測や遅延がないか先に確かめる。

## モーター方程式の扱い

ブラシ付きDCモーターの同一符号系における電気式は `V_motor = R*i + L*di/dt + Ke*omega_motor`。逆起電力を電圧源側に移せば `R*i + L*di/dt = V_motor - Ke*omega_motor`。PWMでは端子電圧・巻線電流が変動し、電源電流の平均は各巻線電流ではない。17:1減速を含むならモーター軸と車輪軸の回転速度を区別する。

現状では `R`, `Ke`, `Kt`, 摩擦・慣性の個別同定はできないため、制御器に仮の値を入れない。将来、実効端子電圧・各巻線電流・モーター軸または減速比を考慮した車輪回転数を同期記録できれば、この式による灰色箱モデルを検討する。4Sの残量変動、降圧・配線損失やPWMの電流リップルも考慮する。

## 実装した局所動力学

三輪の出力は `d=[J5,J4,J3]` の符号付きdutyで、`v=[vx,vy,yaw_rate]` はbase_link速度。近傍の一定電圧・床・荷重において `dv/dt = A*v + B*d + c` を当てはめる。Aは3x3、Bは3x3、cは3要素。`B` は各モーターの純粋なトルク定数ではなく、車体加速度/dutyの有効ゲイン。車輪の回転方向や接地特性も含む。車体座標系の高速時の非線形項やスリップはこの線形式に含まれない。訓練範囲外に外挿しない。

`omni_dynamics.yaml` は `accel_target = response_rate * (cmd_vel - measured_velocity)` とし、`d = B^-1*(accel_target - A*v - c)` を計算する。3輪の最大絶対dutyが上限を超えれば全輪を同じ比率で縮小する。各軸を個別に切り落とすより、算出したdutyの比率を維持できる。ゼロ速度指令はバイアスにかかわらずゼロ出力。`base_link`で有限なodometryが受信時刻とheader時刻の両方で新鮮で、あらかじめ設定した実測速度上限内の場合のみ動作し、cmd_vel/odometry途絶時はROS側からゼロ指令を出す。通常のゼロ指令ではファーム側が1フレームあたり0.2以下で減速する。soft緊停やファームの通信途絶時は直ちにPWM 0となる。入力には既存の速度制限があり、ファーム側もduty ±0.5と1フレームあたり0.2以下を制限する。

**既定では使えない。** A/B/cは未同定、B=0および実測速度上限0で起動拒否。`safety.actuator_configuration_confirmed=false` とファーム出力ロックも維持する。実験と検証で得たBが逆行列を持ち、汎化誤差・向き・電池電圧範囲を確認してから設定する。`thrusters.reverse` は全てfalseのまま、Bの各列が実際のUART duty符号を含む。ホストはROS入力3値をUART type 0x02の4 floatスロット先頭3つに配置し、4つ目は0。水上のtype 0x01・推力[N]とは区別される。

質量・慣性と輪力/dutyの物理単位での関係を後に測定できた場合は、`actuator_model=omni_dynamics` の剛体モデルも利用できる。`omni.mass_kg`, `omni.yaw_inertia_kg_m2`, `omni.force_per_duty_n`, `omni.response_rate_per_sec`, `omni.linear_damping` が必要。車体原点と重心の一致、力/duty近似の妥当な範囲を要確認。未測定値は0で起動拒否する。

## 安全な試験・収録

1. 機体を持ち上げた状態で1輪ずつ低dutyを使い、J5/J4/J3順と回転極性を確認。緊停、電源遮断、通信途絶、ESP32再起動時の挙動も確認する。特にこの基板のADuM1200はESP32電源断時に出力がHighになり得るため、モーター電源を先に遮断する。これらは車体動力学の収録データには使わない。
2. 人と障害物のない広い床で、外部緊停をすぐ使える状態にし、低いdutyから短時間試験する。フレームあたりの変更は最大0.2、絶対値は0.5以下。符号反転前にはいったん停止・車輪の減速を確認する。位置・速度・電流・温度に異常があれば中止。制御入力の振幅や運転時間を事前に決める。
3. 同定には一方向のみの固定yawでは足りない。J5/J4/J3をそれぞれ独立に、正負方向へ小さなパルス状指令で変化させ、前後・左右・yawが互いに区別できるようにする。機体の姿勢に注意し、反復の間は停止する。個別車輪による走行は回転を伴う。入力の独立性や床でのスリップが不十分な場合、解析器は推定を拒否する。
4. 電源電圧をテスターで試験前後に記録し、電池・床・荷重・日時・車輪・モーター温度・接続を記録する。可能なら電圧を同期収録する。異なる充電状態を一つのモデルに混ぜない。訓練と別の試行を検証用に確保する。

校正プロファイルの既存入口は `/omni_calibration_duty_int16`（3要素、1000がduty 1.0）である。例えば `ros2 topic pub --once /omni_calibration_duty_int16 std_msgs/msg/Int16MultiArray '{data: [50, 0, 0]}'` はJ5に+0.05を1回要求する。これは**動作指令**であり、事前の通電・周囲確認が必要。前提は、ファームを校正モード（通常出力ロック、校正出力有効）で書き込み、ホストの `omni_md10c3_calibration.yaml`・`omni_3wheel.urdf`・シリアル側 `omni_md10c3_calibration.yaml` を組にして起動した状態。校正モードは一輪・±0.15・最大1秒に制限され、シリアル側の新鮮な指令が途絶えれば0.25秒で緊停する。3輪目まで試すときは配列の対応要素だけを変更し、正負を混ぜる場合も各試行を分ける。ESP32を再書き込みするときはモーター電源を先に切る。

ROSバッグの例（トピック名は実機起動で確認する）:

```bash
ros2 bag record /odometry/filtered/local /micon/applied_duty /thruster_command /cmd_vel /soft_emg /safety/emergency_stop
ros2 run thruster_controller identification_bag_to_csv.py <training_bag> ground.csv
ros2 run thruster_controller identification_bag_to_csv.py <separate_holdout_bag> ground_holdout.csv
ros2 run thruster_controller identify_body_dynamics.py ground.csv --holdout ground_holdout.csv --window 5 --delay-samples 0
```

この収録には新しいMD10Cファームウェアとserial writerが必要。`/micon/applied_duty` はESP32から返ったPWM設定カウントの符号付き換算値で、測定器で測った波形ではない。送信指令だけを実出力と見なさない。テレメトリが止まる区間は除外する。bag変換は受信時刻を20 Hzに揃え、最新dutyを保持し、odomを線形補間する。受信時刻には通信・自己位置推定の遅延が含まれる。`--delay-samples` や積分窓を変更し、別試行で精度が維持されるか比較する。速度の差分を短い時間で取るとノイズが増えるので、ピーク・符号・遅延を元波形でも確認する。

解析器はCSV `time_s,vx,vy,wz,duty_1,duty_2,duty_3` を読み、速度変化と速度・dutyの時間積分から最小二乗し、時間窓ごとの平均加速度予測RMSEを表示する（単位はx/yがm/s²、yawがrad/s²）。`--holdout` には独立試行を指定する。省略時は同一試行の前70%・後30%で分割し、独立検証とはみなさない。欠測・不均等な時刻・弱い励振・特異行列を拒否するが、合格はモデルの安全性を意味しない。連続した別バッグで再検証し、出力したA/B/cを自動的に制御器へ適用しない。ステップ状入力、ホールドアウト、符号・順序、条件数を確認する。まず低い `response_rate_per_sec` と、訓練した入力の範囲内に収まる小さい `output.duty_limit` を使う。モデルが有効だと確認した速度範囲に `identified_max_velocity` を設定し、その範囲外では出力が停止する。解析器が表示する窓平均の速度・入力最大値は設定の参考情報であり、安全限界ではない。

## 船体・スラスターとの対応

船体も、ボディ速度・yaw速度と、4基それぞれの**入力指令**から、同じ `dv/dt=A*v+B*u+c` のBを3x4として求められる。例えば水上の `/debug/current_force` が各輪の正規化指令として使用可能か、配線順と符号を確認してから次を使う。

```bash
ros2 run thruster_controller identification_bag_to_csv.py <training_bag> boat.csv --input-topic /debug/current_force --input-count 4
ros2 run thruster_controller identification_bag_to_csv.py <separate_holdout_bag> boat_holdout.csv --input-topic /debug/current_force --input-count 4
ros2 run thruster_controller identify_body_dynamics.py boat.csv --holdout boat_holdout.csv --input-count 4 --max-input 1.0
```

これは水上でのスラスター・船体・流体抵抗・電圧・風や流れをまとめた経験モデル。4スラスターを独立に励振しない通常の姿勢・速度制御ログでは入力が相関し、各列を分離できないことがある。水流・風・波・喫水・推進器間干渉を記録し、正逆・複数速度で検証する。水中推力と速度の関係、単基の実推力、質量と推力係数は、力計や追加の既知条件なしには分離できない。

別ブランチ `master` には `velocity_autotuner` があり、船体の前後速度のFF/P/Dを探索するもので、3軸・各スラスターの物理パラメータ同定ではない。陸上の実験データを水中スラスター係数として流用しない。

## `~/njord_pool_mr` にある既存の船体同定

別worktreeの `scripts/calibration/identify_vessel.py` と `src/sim/njord_sim/njord_sim/calibration.py` に、船体向けMMGの積分式同定とスラスター正逆の相対バランス同定がある。MMG同定は**独立holdout、実測質量・慣性、絶対力[N/Nm]、水相対速度**を前提にし、励振不足や物理条件・holdout誤差を検査する。力計も質量もない今回の状態でそれらを仮定して適用しない。pool consoleの速度ステップ試験と記録もあるが、これは陸上3輪用の各輪duty直接励振ではない。

この実装は同じく時間積分を使うが、質量・推力を分離せず、限られた計測から車体全体の入力→加速度を推定する補助経路である。既存のMMGフィットやスラスターの正逆バランス試験を置き換えるものではない。`njord_pool_mr` の該当worktreeをそのまま参照しており、本ブランチにはMMG同定プログラムをコピーしていない。
