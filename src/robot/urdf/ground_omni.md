# 陸上3輪モデル

車体中心の地面をbase_link原点、+x前、+y左、+z上とする。3輪の位置角は0°、+120°、−120°、配置半径は0.3185 m、車輪ピッチ半径は0.0635 m。ZED2i左カメラフレームは(x,z)=(0.316,0.260) m、MID-360は(0.220,0.264) m、前方に7°下向きと仮定する。両者のyは0と仮定。センサー原点、極性、姿勢は実機で確認する。

`ground_omni.urdf.xacro` の `sensor_height_offset` を使えば両センサーの高さを同時に変更できる。既存起動プロファイルは生成済み `omni_3wheel.urdf` を読むため、変更時は同ファイルを再生成する。

```bash
xacro src/robot/urdf/ground_omni.urdf.xacro sensor_height_offset:=0.0 > src/robot/urdf/omni_3wheel.urdf
```

3輪運動学は `thruster_driver` の既存 `bodyTwistToWheelDuty` を使う。速度からdutyへのゲイン0.05は未校正であり、車速の実測を意味しない。
