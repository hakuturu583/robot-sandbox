# 3. MuJoCo でピック&プレース

信頼側のハードウェアを MuJoCo の物理シミュレーションに置き換え、机の上の赤・青の
キューブを両腕で同時にゴールへ運びます。

* ロボット: OpenArm v2.0 公式の MuJoCo モデル (enactic/openarm_mujoco、改変なし)
* シミュレータ: [mujoco_ros2_control](https://github.com/ros-controls/mujoco_ros2_control) (ros2_control のハードウェアプラグイン)
* 指令経路は mock・実機と同じ: 軌道コントローラ → **安全コントローラ** → MuJoCo のモーター

<div class="rsb-video">
  <iframe src="https://www.youtube-nocookie.com/embed/uCAuF00FVgA"
          title="OpenShell Robot Runtime demo" frameborder="0" loading="lazy"
          allow="accelerometer; encrypted-media; gyroscope; picture-in-picture; fullscreen"
          allowfullscreen></iframe>
</div>

## 起動

```bash
CFG=examples/openarm/openshell_openarm_example/config/runtime_sim.yaml
openshell-robot up $CFG
docker logs -f rsb-openarm-sim-application-1
```

30 秒ほどで両腕が動き終わり、最後に結果が出ます。

```json
{"event": "placed", "arm": "right", "object": "red_cube", "final": [0.296, -0.298, 0.42],
 "goal": [0.3, -0.3], "error_m": 0.0046, "success": true}
{"event": "placed", "arm": "left", "object": "blue_cube", "final": [0.296, 0.298, 0.42],
 "goal": [0.3, 0.3], "error_m": 0.0043, "success": true}
{"event": "done", "success": true, ...}
```

## エージェントが何をしているか

`dora/pick_place_agent.py` は腕ごとに次を実行します (2 本の腕は別スレッドで同時に)。

```mermaid
flowchart TD
  A[グリッパを開く] --> B[物体の上・後ろへ]
  B --> C[物体の手前へ] --> D[指で挟む位置へ]
  D --> E[閉じる]
  E --> F{指が物体で<br/>止まったか?}
  F -- いいえ --> X[失敗として報告]
  F -- はい --> G[持ち上げる]
  G --> H{物体も<br/>上がったか?}
  H -- いいえ --> X
  H -- はい --> I["手の中のずれを観測して<br/>置く位置を補正"]
  I --> J[ゴールの上へ運ぶ] --> K[下ろす] --> L[離す]
  L --> M[真上へ退避 → 後ろへ → ホーム]
  M --> N{物体がゴールの<br/>3 cm 以内か?}
```

ポイント:

* **IK (関節角の計算) はアプリ側** でやります。公式 MJCF を運動学モデルとして使い、
  関節の目標値だけを送ります。関節範囲・速度の検査は信頼側で必ず行われます。
* **閉ループ**: 物体の位置 (`object_states`) は信頼側のシミュレータから観測として
  届きます。つかめたか・持ち上がったか・置けたかを、観測で確かめています。
* **たわみの補正**: MuJoCo のモーター (position actuator) は重力で少したわむので、
  実測の関節角から手先の誤差を計算して補正します。
* **シミュレータの操作はできない**: 物体の瞬間移動やリセットのサービスは信頼側に
  ありますが、アプリには届きません (ブリッジしていない)。

## 安全機能のデモ (非常停止など)

`RSB_SCENARIO=safety_demo` を付けると、安全コントローラの効果が見えるシーンを実行します。

```mermaid
sequenceDiagram
  participant AI as AI (アプリ)
  participant S as 安全コントローラ
  participant OP as オペレーター (信頼側)
  Note over AI,S: 両腕でピック&プレース中
  AI-xS: 指令が途絶える (ハング)
  S->>S: 0.5 s で WATCHDOG_TIMEOUT → SAFE_STOP (その場で保持・ラッチ)
  AI->>S: 復帰して両腕を振り上げようとする
  Note over S: ラッチ中: 指令は無視 (実際の移動 < 0.03 rad)
  AI->>AI: 停止に気づき、要求を現在位置に戻して待つ
  OP->>S: ~/reset_safe_stop
  AI->>S: 中断したステップからやり直し → 作業完了
  AI->>S: 速すぎる指令 → VELOCITY_LIMIT で制限
  AI->>S: 可動範囲外 (上腕 2.6 rad) → 1.57 rad で POSITION_LIMIT
```

解除はアプリからはできません。信頼側で実行します。

```bash
# runtime_sim.yaml の application.environment に RSB_SCENARIO: safety_demo を追加して up
docker logs -f rsb-openarm-sim-application-1 | grep waiting_for_reset   # 解除待ちになったら
docker exec rsb-openarm-sim-robot-control-1 /opt/rsb/entrypoint.sh \
  ros2 service call /safety_controller/reset_safe_stop std_srvs/srv/Trigger
```

`test/test_safety_demo.py` がこの流れを自動で確認します。

## タスクを変える

```yaml title="runtime_sim.yaml"
application:
  environment:
    RSB_PICK_PLACE: '{"red_cube": {"arm": "right", "goal": [0.35, -0.25]}}'
```

シーン (机・キューブ・ゴールの配置) は
`examples/openarm/openshell_openarm_example/sim/openarm_pick_place.xml.in` です。

## ROS 2 だけで動かす (コンテナなし)

```bash
vcs import src < examples/openarm/openarm.repos     # openarm_mujoco も取得される
OPENARM_MUJOCO_DIR=src/openarm_mujoco ros2 launch openshell_openarm_example sim.launch.py
```

## 動画にする

`tools/sim_video/record_sim.py` は安全機能のデモを実行し (オペレーターの解除も自動)、
左に MuJoCo (記録した状態の再描画)、右に RViz (信頼側の ROS 2 から見た状態と、
オレンジ半透明の「AI が要求した姿勢」)、下にシーンの説明と安全判定を並べた MP4 を作ります
(`tools/sim_video/README.md`)。
