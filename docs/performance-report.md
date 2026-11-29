# Performance Report

* 実施: `python3 tests/perf/run_perf.py` (生データ: [`docs/perf/results.json`](perf/results.json))
* 環境: 共有クラウド VM 4 vCPU, kernel 6.18, Docker。**SCHED_FIFO 不許可 / CPU 隔離なし** のため
  リアルタイム保証値ではなく傾向を示す値。OpenArm v2.0 mock hardware、制御周期 100 Hz
  (`update_rate: 100`)、SafetyController は 8 関節 × 3 command interface、6 フィルター。
* 負荷: ベンチシナリオ (エージェントが 20 Hz で JointTrajectory を送信、joint_states を 50 Hz で受信)。

## 1. ros2_control / SafetyController

| 指標 | フルスタック (Dora 負荷あり) | 単体 (Dora なし) |
|---|---|---|
| 制御周期 p99 (SafetyController 計測) | 10.30 ms | 10.20 ms |
| 制御周期 max | 15.0 ms | 19.7 ms |
| 制御周期超過 (> 1.5 × 10 ms) | 1 / 5350 cycles | 1 / 4870 cycles |
| SafetyController update p50 / p95 / p99 | 11 / 14 / 39 µs | 11 / 14 / 35 µs |
| SafetyController update mean / max | 11.4 µs / 1154 µs | 10.5 µs / 88 µs |

フィルター毎の実行時間 (フルスタック, µs):

| Filter | mean | p99 | max |
|---|---|---|---|
| FiniteValueFilter | 1.00 | 2 | 31 |
| RangeLimitFilter | 1.31 | 2 | 247 |
| VelocityLimitFilter | 0.62 | 1 | 298 |
| WatchdogFilter | 0.31 | 1 | 33 |
| FreshnessFilter | 0.42 | 1 | 31 |
| TrackingErrorFilter | 0.40 | 1 | 84 |

ヒストグラムは 1 µs 分解能 (p 値はバケット上端)。max の数百 µs はプリエンプション
(非 RT カーネル・共有 VM) によるもので、フィルター処理自体は平均 1 µs 程度。

## 2. SafetyController 有効 / 無効の比較 (単体, 30 s)

`/joint_states` (JointStateBroadcaster, 制御ループで publish) のタイムスタンプ間隔:

| 構成 | mean | p95 | p99 | max | CPU |
|---|---|---|---|---|---|
| JTC → SafetyController → HW | 10.000 ms | 10.096 | 10.243 | 11.66 | 13.9 % |
| JTC → HW (比較専用構成, `tests/perf/controllers_no_safety.yaml`) | 10.000 ms | 10.077 | 10.123 | 11.31 | 12.7 % |

SafetyController の追加コストは周期あたり平均約 11 µs (100 Hz で CPU 約 0.1 %)、ジッター差は p99 で
約 0.1 ms。

## 3. Dora 経路

| 指標 | 値 |
|---|---|
| Command: App → ROS 2 (SafetyController ingress monitor 計測, 100 ms 窓の最大値の分布) | p50 12.1 / p95 13.3 / p99 15.7 / **max 22.3 ms** |
| Command: 100 ms を超えた指令 | **0 / 598** |
| Command: App → 信頼側 command ノード (Dora + link のみ) | p50 6.4〜7.3 / p99 8.9〜10.9 ms (5 s 窓、外れ値 1 回 54 ms) |
| Observation: ROS 2 → App (joint_states, 5 s 窓 × 9) | p50 4.1〜12.0 / p95 13.5〜14.0 / p99 13.9〜16.5 ms |
| Observation 外れ値 | 窓 max 168 ms, 334 ms (同時刻に `/joint_states` 自体も 330 ms 間隔 → ホスト停止) |
| Observation スループット | 49.7〜50.2 Hz (設定 50 Hz に throttle; 元は 100 Hz) |
| Command スループット | 20.0 Hz (送信レート通り, 欠落なし) |
| 起動 (up → 全 healthy) | 10.7 s |

参考: Python rclpy 購読者で同じ指令を計測すると p50 4.8 ms だが p95 1.06 s と長い裾が出た。
C++ の ingress monitor では同時間帯に 100 ms 超が 0 件のため、rclpy executor 側の遅延と判断
(安全判定は C++ 側の受信時刻を使用)。

## 4. Dora link マイクロベンチ (Unix socket, Arrow IPC, フレーム検証込み)

| Payload | msgs/s | MB/s | mean / msg |
|---|---|---|---|
| 1 KiB | 22,353 | 22.9 | 0.045 ms |
| 64 KiB | 5,766 | 377.9 | 0.173 ms |
| 1 MiB | 549 | 575.2 | 1.82 ms |
| 4 MiB | 132 | 553.7 | 7.58 ms |

初期実装は Arrow IPC への変換コピーを許容している (仕様 9 章)。1 MiB 級 (例: VGA RGB 画像
0.9 MiB) で約 550 msg/s であり、30 fps カメラ数本の転送には足りる。

## 5. リソース使用量 (docker stats, フルスタック)

| Container | CPU | Memory |
|---|---|---|
| robot-control (ros2_control + safety + rsp) | 15.3 % | 71 MiB |
| robot-bridge (Dora + ROS 2 bridge + link) | 22.5 % | 116 MiB |
| application (Dora + agent) | 9.4 % | 63 MiB |

## 6. 改善の経緯

| 版 | bridge CPU | Observation 遅延 p50 | Observation rate |
|---|---|---|---|
| 初版 (subscription polling が busy loop) | 113 % | 33 ms | 36 Hz |
| idle sleep 追加 | 21 % | 9.8 ms | 37〜40 Hz |
| throttle の jitter 許容 (10 %) | 22.5 % | 4〜8 ms | 50 Hz |

## 7. 未計測

* Agnocast による内部転送性能 (kernel module 不可)
* RT カーネル / SCHED_FIFO / CPU 隔離下での周期ジッター
* GPU 推論負荷下の干渉
