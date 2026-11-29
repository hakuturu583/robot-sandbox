# 安全フィルタ

プラグイン名はすべて `safety_filters/<Name>`。パラメータは
`filter_chain.filterN.params.<name>`。関節ごとのパラメータは、数値 1 つ (全関節共通) か
関節数ぶんの配列で指定できます。`on_*` は `clamp` / `reject` / `safe_stop` (フィルタにより選べる値が異なる)。

| フィルタ | 検査 | パラメータ (既定) |
|---|---|---|
| `FiniteValueFilter` | 指令・状態の NaN / Inf | `check_state` (true), `on_command_violation` (reject), `on_state_violation` (safe_stop) |
| `RangeLimitFilter` | 関節の位置範囲 (URDF + joint_limits) | `on_violation` (clamp), `margin` (0.0), `require_limits` (true), `interfaces`, 関節ごと `min` / `max` |
| `RateLimitFilter` | 指令の変化率 | `interface`, 関節ごと `max_rate`, `on_violation` (clamp) |
| `VelocityLimitFilter` | 位置指令から求めた速度 | `on_violation` (clamp), 関節ごと `max_velocity` (既定はモデルの速度制限) |
| `WatchdogFilter` | 外部指令の途絶 (信頼側の受信時刻) | `timeout_ms` (必須), `require_initial_command` (false), `on_timeout` (safe_stop) |
| `FreshnessFilter` | 指令の古さ (受信時刻 − `header.stamp`) | `max_age_ms` (必須), `max_future_ms` (50), `require_stamp` (false), `on_violation` (reject) |
| `TrackingErrorFilter` | 指令と実測の差 (連続周期) | 関節ごと `max_position_error` (必須), `violation_cycles` (3), `on_violation` (safe_stop) |

## SafetyController のパラメータ

| パラメータ | 既定 | 説明 |
|---|---|---|
| `joints` | | 対象の関節 |
| `command_interfaces` | `[position]` | 専有するハードウェアの指令口 (他のコントローラが使えないよう全部指定する) |
| `state_interfaces` | `[position, velocity]` | |
| `mandatory_filters` | `[safety_filters/FiniteValueFilter]` | チェーンに必須のフィルタ |
| `safe_stop.type` | `safety_controllers/HoldPositionStop` | 停止戦略 (`ZeroVelocityStop` もある) |
| `max_consecutive_rejects` | `10` | 連続 REJECT で SAFE_STOP |
| `latch_safe_stop` | `true` | 安全停止をラッチする |
| `reject_hold_tolerance` | `0.0` | REJECT 時の保持の許容差 |
| `ingress.topics` / `types` / `stamped` | | 受信を監視する外部指令トピック |
| `status_rate`, `diagnostics_rate` | `10.0` | `~/safety_status`, `~/status`, `/diagnostics` の頻度 |
| `overrun_tolerance`, `safe_stop_on_overrun` | `0.5`, `false` | 制御周期のオーバーラン |
| `verify_model_limits` | `true` | 制限モデルの検証 |
| `joint_limits.<joint>.*` | | 標準 joint_limits (URDF より厳しい値だけが効く) |

サービス: `~/reset_safe_stop` (`std_srvs/Trigger`) — ラッチした安全停止の解除 (信頼側のみ)。
トピック: `~/safety_status` (`safety_msgs/SafetyStatus`)、`~/status` と `/diagnostics` (`DiagnosticArray`)。
