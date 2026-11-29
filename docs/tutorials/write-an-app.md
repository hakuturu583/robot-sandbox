# 5. 自分のアプリを書く

AI 側のアプリは **普通の Dora ノード** です。ROS 2 も ros2_control も知る必要はなく、
`runtime.yaml` に書いた id で観測を受け取り、指令を送ります。ここでは右腕をゆっくり
振るだけの最小アプリを作り、mock ハードウェアで動かします。

## アプリから見える世界

```mermaid
flowchart LR
  subgraph APP["あなたのアプリ (Dora ノード)"]
    direction TB
    IN["入力 (観測)<br/>joint_states<br/>safety_status<br/>command_ack<br/>tick (20 Hz タイマー)"]
    OUT["出力 (指令)<br/>right_arm_trajectory<br/>left_arm_trajectory"]
  end
  L["link クライアント<br/>(自動で配線)"]
  IN <-- L
  OUT --> L
  L <== "Unix ソケット (許可リスト・サイズ・レート制限)" ==> R["信頼側"]
```

* 入出力の id とメッセージ型は `runtime.yaml` の `transport` で決まります
  ([リファレンス](../reference/app-interface.md))。
* データは Apache Arrow (`pyarrow`) で、ROS メッセージと同じ構造です。
* 指令を作る補助関数が `rsb_dora.schemas` にあります (`joint_trajectory()` など)。

## 最小アプリ

```python title="wave.py"
#!/usr/bin/env python3
"""Wave the right arm: stream a setpoint every tick, print the feedback."""
import math
import time

from dora import Node
from rsb_dora.clock import ROBOT_CLOCK
from rsb_dora.schemas import joint_trajectory

RIGHT = [f'openarm_right_joint{i}' for i in range(1, 8)]

node = Node()
t0 = time.monotonic()
for event in node:
    if event['type'] == 'STOP':
        break
    if event['type'] != 'INPUT':
        continue
    eid = event['id']
    if eid == 'joint_states':
        msg = event['value'].to_pylist()[0]
        ROBOT_CLOCK.observe_message(msg)          # (1) ロボットの時計に合わせる
    elif eid == 'tick':                           # (2) 20 Hz で目標値を送り続ける
        a = 0.4 * math.sin(time.monotonic() - t0)
        pose = [0.8, 0.0, 0.0, 1.2 + a, 0.0, 0.0, 0.0]
        node.send_output('right_arm_trajectory', joint_trajectory(RIGHT, pose, 0.1))
    elif eid == 'command_ack':                    # (3) 受付結果
        ack = event['value'].to_pylist()[0]
        if ack['result'] == 'rejected':
            print('rejected:', ack['stage'], ack['reason'], flush=True)
    elif eid == 'safety_status':                  # (4) 安全コントローラの判定
        s = event['value'].to_pylist()[0]
        if s['decision_name'] != 'ALLOW':
            print(s['decision_name'], [(e['joint'], e['code_name']) for e in s['events']],
                  flush=True)
```

ポイント:

1. **ロボットの時計** — 指令の `header.stamp` はロボットの時計で付けます (軌道コントローラは
   開始時刻として、安全コントローラは古い指令の判定に使います)。観測の stamp を
   `ROBOT_CLOCK` に渡しておけば、`joint_trajectory()` が自動でその時計を使います。実機・mock
   では壁時計、シミュレーションではシミュレーション時刻になります。
2. **送り続ける** — 安全コントローラの watchdog は、指令が 0.5 s 途絶えると安全停止します。
   止まっていてほしいときも、現在の目標値を送り続けてください (`tick` 入力を使う)。
3. **受付結果** — 送った指令メッセージごとに `command_ack` が 1 回返ります
   (`stage`: `link` / `adapter`、`result`: `accepted` / `rejected`、`reason`)。
4. **実行結果** — `safety_status` は 10 Hz で、制限・拒否・停止の判定と、関節ごとの
   要求値と適用値を返します。

## 動かす

アプリのイメージは、配布されている Application Sandbox のイメージに足すだけです。

```dockerfile title="Dockerfile"
FROM ghcr.io/hakuturu583/robot-sandbox/openarm-application:latest
COPY wave.py /opt/rsb/app/wave.py
```

```bash
docker build -t my-wave-app .
```

`runtime.yaml` をコピーして、アプリの部分だけ変えます。

```yaml title="my_runtime.yaml (抜粋)"
name: my-wave
application:
  image: my-wave-app
  node: /opt/rsb/app/wave.py
  network: none
  environment: {}
```

```bash
openshell-robot validate my_runtime.yaml
openshell-robot up my_runtime.yaml
docker logs -f rsb-my-wave-application-1
```

## 試してみる

* `pose` の 4 番目 (ひじ) を `-1.0` にする → `MODIFY` と `POSITION_LIMIT` が出て、ひじは 0.0 で止まる
* `time_from_start` (第 3 引数) を `0.01` にする → `trajectory ends in the past` で受付拒否される
* 送信を 1 秒止める → `SAFE_STOP` (`WATCHDOG_TIMEOUT`)。解除は信頼側から
  ([チュートリアル 2](mock-demo.md#デモの流れを見る))

## より実用的な例

| ファイル | 内容 |
|---|---|
| `dora/agent.py` | mock デモ。各種の危険な指令とフィードバックの扱い |
| `dora/sim_robot.py` | 腕・グリッパの目標値の補間と送信、IK、到達判定、安全停止からの復帰をまとめたクライアント |
| `dora/pick_place_agent.py` | `sim_robot.py` を使った両腕ピック&プレース |
| `dora/claude_pick_place.py` | 同じクライアントを Claude のツールとして公開 |
