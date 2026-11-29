# アプリのインターフェース

アプリ (Dora ノード) が受け取る入力と送る出力です。id と型は `runtime.yaml` の
`transport` で決まります。値は 1 要素の Arrow struct 配列 (`event['value'].to_pylist()[0]`
で ROS メッセージと同じ構造の dict)。

## 入力

| id | 型 / 内容 | 頻度 |
|---|---|---|
| `tick` | タイマー (値なし) | 20 Hz。指令の送信に使う |
| `joint_states` | `sensor_msgs/JointState` (実測) | 最大 50 Hz |
| `safety_status` | `safety_msgs/SafetyStatus` (下記) | 10 Hz + 悪化時は即時 |
| `command_ack` | 受付結果 (下記) | 指令メッセージごとに 1 回 |
| `object_states` | `mujoco_ros2_control_msgs/FreeJointStateArray` (シミュレーションのみ) | 最大 30 Hz |

### command_ack

| フィールド | 内容 |
|---|---|
| `id` | 指令の出力 id (`right_arm_trajectory` など) |
| `stage` | `link` (link サーバで破棄) / `adapter` (command アダプタ) |
| `result` | `accepted` / `rejected` |
| `reason` | 拒否理由 (`unknown_id`, `oversize`, `rate_limited`, `unknown field(s) [...]`, `point 0: non-finite value in positions`, `trajectory ends in the past (stale command)` など) |
| `stamp_sec`, `stamp_nanosec`, `frame_id` | 送った指令の `header` (対応付け用) |
| `received` | 受信時刻 |

### safety_status (`safety_msgs/SafetyStatus`)

| フィールド | 内容 |
|---|---|
| `decision`, `decision_name` | ウィンドウ (0.1 s) 中の最も重い判定: `ALLOW` / `MODIFY` / `REJECT` / `SAFE_STOP` |
| `safe_stop_latched` | 安全停止がラッチされているか |
| `has_command`, `command_stamp`, `command_sequence`, `command_age` | 実行中の指令 (送った指令の stamp と一致) |
| `cycles`, `modify_cycles`, `reject_cycles`, `safe_stop_cycles` | ウィンドウ内の周期数 |
| `events[]` | `code_name` (`POSITION_LIMIT`, `VELOCITY_LIMIT`, `WATCHDOG_TIMEOUT`, `STALE_COMMAND`, `TRACKING_ERROR`, `NON_FINITE_COMMAND`, ...)、`joint`、`decision`、`requested` (要求値)、`applied` (実際に書いた値)、`count` |
| `joint_names`, `requested[]`, `applied[]` | 全関節の要求値と適用値 |

## 出力

| id (サンプル) | 型 | 先 |
|---|---|---|
| `left_arm_trajectory`, `right_arm_trajectory` | `trajectory_msgs/JointTrajectory` | 腕の JTC |
| `left_gripper_trajectory`, `right_gripper_trajectory` | 同上 | グリッパの JTC (シミュレーション構成) |

指令の作り方:

```python
from rsb_dora.schemas import joint_trajectory
msg = joint_trajectory(names, positions, seconds)   # 1 点の軌道、stamp はロボットの時計
node.send_output('right_arm_trajectory', msg)
```

受付側 (command アダプタ) の検査:

* Arrow スキーマが ROS 型と完全に一致 (未知フィールド・型違いは拒否)
* 関節名が `joints` に含まれる、点の要素数が関節数と一致
* `time_from_start` が単調増加、値が有限
* 軌道の終了時刻 (`stamp + time_from_start`) が過去でない (ロボットの時計で判定)

## Python ライブラリ (`rsb_dora`)

| モジュール | 内容 |
|---|---|
| `rsb_dora.schemas` | ROS メッセージの Arrow スキーマ、`joint_trajectory()`、`now_stamp()` |
| `rsb_dora.clock` | `ROBOT_CLOCK`: 観測の stamp からロボットの時計を推定 (`observe_message(msg)`) |
| `rsb_dora.ack` | `command_ack` のスキーマ |
| `rsb_dora.validate` | JointTrajectory の検査 (信頼側と同じロジック) |
