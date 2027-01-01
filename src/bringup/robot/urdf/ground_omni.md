# 陸上3輪モデル

車体中心の地面をbase_link原点、+x前、+y左、+z上とする。3輪の位置角は0°、+120°、−120°、配置半径は0.3185 m、車輪ピッチ半径は0.0635 m。ZED2i左カメラフレームは(x,z)=(0.316,0.260) m、MID-360は(0.220,0.264) m、前方に7°下向きと仮定する。両者のyは0と仮定。センサー原点、極性、姿勢は実機で確認する。

`base_link` → `zikoiti_base` の下に、ZED2i左カメラ（`zed2i_left_camera_frame`）、MID-360（`livox_frame`）、GNSS主・副アンテナ（`gnss_link`、`gnss_sub_link`）を固定する。取付部品全体の位置・姿勢は `zikoiti_xyz`（m）と `zikoiti_rpy`（rad）でまとめて調整できる。`zikoiti_xyz` を省略した場合は `0 0 (0.26 + sensor_height_offset)` となる。

アンテナ1（主）とアンテナ2（副）は `zikoiti_base` 基準でそれぞれ Y = −100 mm と +100 mm に配置する。X と Z は両方とも 0 m と仮定する。各アンテナの位置は `gnss_primary_xyz` と `gnss_secondary_xyz` で調整できる。UM982の方位補正パラメータ `heading_baseline_yaw_rad` はURDFとは別に設定する。

駆動プロファイルは生成済みの `omni_3wheel.urdf` を読むため、変更時は同ファイルを再生成する。

```bash
xacro src/bringup/robot/urdf/ground_omni.urdf.xacro -o src/bringup/robot/urdf/omni_3wheel.urdf
```

3輪運動学は `thruster_controller` の既存 `bodyTwistToWheelDuty` を使う。速度からdutyへのゲイン0.05は未校正であり、車速の実測を意味しない。
