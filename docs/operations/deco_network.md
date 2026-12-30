# Deco の状態とネットワーク共有

テザリング → ground PC → X50 → BE25 → AGX の構成で使用する Deco の状態と設定を記録する。

[BE25 の電源断試験](be25_failover_20261231.md)では OS が Wi-Fi に切り替わった後も DDS 通信が停止した。

## LED の状態

| LED | 状態 |
|---|---|
| 緑点灯 | 正常。スマートフォンの Deco アプリから接続・設定できる。 |
| 黄点灯 | 起動中。 |
| 赤点灯 | エラー。 |
| 赤点灯から赤点滅に変化 | 接続中。 |

X50 は基本的に起動後に一度だけアドレスを確認するため、その後にアドレスが変わると接続できないことがある。

## ground PC のネットワーク共有

この構成では ground PC のネットワーク共有のサブネットがネットワーク全体のサブネットとなる。LiDAR に合わせるため、共有側を `192.168.1.1/24` に固定することを推奨する。次は接続プロファイルが `Wired connection 3`、インターフェースが `enx00e04c360426` の場合の例であり、環境に合わせて変更する。

```bash
nmcli connection modify 'Wired connection 3' \
    ipv4.method shared ipv4.addresses 192.168.1.1/24 && \
nmcli connection up 'Wired connection 3' ifname enx00e04c360426
```

共有設定を変更した後に X50 が赤点滅しない場合は、X50 を再起動する。BE25 も再起動する必要があるかは未確認。
