# シミュレーション

## 構成

```mermaid
flowchart LR
  subgraph APP["Application Sandbox"]
    PA["pick_place_agent.py / claude_pick_place.py"]
    IK["IK (公式 MJCF を<br/>運動学モデルとして使用)"]
    PA --- IK
  end
  subgraph RS["ROS 2 Sandbox (信頼)"]
    JTC["JTC 腕 ×2 / グリッパ ×2"] --> SC[SafetyController]
    SC --> MJ["MujocoSystemInterface<br/>(mujoco_ros2_control)"]
    MJ --- PHYS[("MuJoCo 物理<br/>1 kHz")]
    MJ --> FJ["FreeJointStatePublisher<br/>/sim/object_states"]
    MJ --> CLK["/clock"]
    SRV["reset_world / set_free_joint_state<br/>set_pause (サービス)"]
    MJ --- SRV
  end
  PA -- "関節の目標値" --> JTC
  FJ -- "物体の位置 (観測)" --> PA
  SRV -. "ブリッジしない" .- APP
```

* ハードウェアプラグインを差し替えるだけで、指令経路 (JTC → 安全コントローラ) は実機・mock と同じ。
* シミュレータの操作 (物体の瞬間移動・リセット・一時停止) は信頼側だけにある。
* `controllers_sim.yaml` はシミュレータに必要な差分だけを上書きする
  (position のみの指令口、`use_sim_time`、物体姿勢の publisher、`interpolate_from_desired_state`)。

## 時刻

ROS の stamp はロボットの時計です。実機・mock では壁時計、シミュレーションでは
シミュレーション時刻 (`/clock`) です。

```mermaid
sequenceDiagram
  participant SIM as シミュレータ (/clock)
  participant CMD as command アダプタ (信頼)
  participant APP as アプリ
  SIM->>APP: joint_states (stamp = sim 時刻)
  Note over APP: ROBOT_CLOCK = 観測の stamp + 受信後の経過時間
  APP->>CMD: 指令 (stamp = 推定したロボット時刻)
  SIM->>CMD: /clock (use_sim_time のときだけ購読)
  Note over CMD: 「終了時刻が過去」の判定はロボット時刻で
  CMD->>SIM: JTC (stamp を開始時刻として使う)
```

壁時計で stamp すると、シミュレーション時刻で動く JTC には「はるか未来に始まる軌道」に
見えて動き出しません。アプリは `rsb_dora.clock` で観測からロボットの時計を推定します
(観測の遅延分だけ古く見積もる = 安全側)。

## 物理シミュレーションで分かったこと

| 現象 | 対応 |
|---|---|
| JTC が新しい軌道を実測値から補間するため、物体で止まった指や重力でたわんだ腕に力が出ない | `interpolate_from_desired_state: true` (前回の目標値から補間) |
| MuJoCo の position actuator は重力補償がなく、腕を伸ばすと 0.1 rad 程度たわむ | アプリが実測の関節角から手先の誤差を求めて補正 (補正は累積、1 回 3 cm まで) |
| 腕を前に出すと手首 (joint6, ゲイン小) が 0.3 rad たわみ、追従誤差フィルタが停止させる | 正しい挙動。デモの姿勢を選んで回避 |
| ひじを下ろすと前腕が机の縁に当たり、追従誤差フィルタが停止させる | 正しい挙動 (衝突の検知としても働く) |
