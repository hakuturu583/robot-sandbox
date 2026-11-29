# 2. mock ハードウェアで動かす

OpenArm v2.0 両腕を ros2_control の mock ハードウェア (`mock_components/GenericSystem`)
で動かし、AI 側のデモエージェントがわざと危険な指令を出したときに安全コントローラが
どう振る舞うかを見ます。

## 起動

```bash
CFG=examples/openarm/openshell_openarm_example/config/runtime.yaml
openshell-robot up $CFG          # robot-control → robot-bridge → application の順に起動
openshell-robot status $CFG
```

`up` は次の順で 3 つのコンテナを起動します。

```mermaid
sequenceDiagram
  participant CLI as openshell-robot up
  participant C as robot-control (信頼)
  participant B as robot-bridge (信頼)
  participant A as application (非信頼)
  CLI->>C: 起動 (controller_manager + 安全コントローラ + HW)
  C-->>CLI: healthy = 安全コントローラが active
  CLI->>B: 起動 (Dora: ROS 2 ブリッジ + link サーバ)
  B-->>CLI: healthy = link ソケットができた
  CLI->>A: 起動 (Dora: アプリ + link クライアント)
```

安全コントローラが動き出すまで、アプリは起動すらされません。

## デモの流れを見る

```bash
docker logs -f rsb-openarm-application-1
```

エージェントは次の 5 ステップを実行し、結果を JSON で出力します。

| ステップ | AI がすること | 安全コントローラの反応 |
|---|---|---|
| 1 | 両腕を「構え」の姿勢へ | ALLOW: そのまま実行 |
| 2 | 右ひじを可動範囲外 (-1.0 rad) へ | MODIFY: 限界 (0.0 rad) でクランプ。要求値と適用値が AI に返る |
| 3 | 左腕を 0.3 秒で大きく振る | MODIFY: 速度上限 (1 rad/s) に抑える |
| 4 | 壊れたメッセージ (未知フィールド, NaN) | 受付で拒否 (`command_ack` に理由)。ハードウェアには届かない |
| 5 | 動作中に指令を止める | watchdog が 0.5 s で SAFE_STOP (その場で保持、ラッチ) |

ステップ 5 の後、安全停止はラッチされたままです。解除は信頼側からしかできません。

```bash
docker exec rsb-openarm-robot-control-1 /opt/rsb/entrypoint.sh \
  ros2 service call /safety_controller/reset_safe_stop std_srvs/srv/Trigger
```

## 信頼側の状態を見る

```bash
docker exec -it rsb-openarm-robot-control-1 /opt/rsb/entrypoint.sh bash
ros2 control list_controllers          # safety_controller が JTC の下流で active
ros2 topic echo /safety_controller/safety_status
```

## 止める

```bash
openshell-robot down $CFG
```

!!! info "RViz で見る"
    `tools/rviz/record_rviz.py` で、AI の要求 (オレンジの半透明) と実際の姿勢を重ねた
    RViz 動画を作れます (`tools/rviz/README.md`)。
