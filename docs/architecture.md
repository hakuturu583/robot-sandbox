# OpenShell Robot Runtime — Architecture

本書は仕様書 (OpenShell Robot Runtime — Architecture & Implementation Specification) に対する
実装上のアーキテクチャ、設計判断、仕様からの逸脱とその理由を記録する。

## 1. 全体構成

```
Host Linux (dockerd, docker compose)
│
├── OpenShell Gateway ──(UDS gRPC: openshell.compute.v1.ComputeDriver)──┐
│                                                                        │
├── openshell-robot-driver  (信頼済み External Compute Driver, Rust)  ◀──┘
│       │ docker compose (ホストのコンテナランタイムを直接操作 / DinD なし)
│       ▼
└── Robot Sandbox (compose project "osr-<sandbox-id>" / CLI では "rsb-<name>")
    │
    ├── Application Sandbox  [container: application]           ← 非信頼
    │     dora run app_dataflow.yaml
    │       ├── app (AI Agent / VLA / 任意コード; 例: dora/agent.py)
    │       └── link (rsb-link-client)
    │     network: none | egress   ipc: private   cap_drop: ALL
    │     read_only rootfs, no-new-privileges, devices なし, docker.sock なし
    │                    │
    │      Unix domain socket (/run/rsb-link/link.sock) — 唯一の共有物
    │                    │
    └── ROS 2 Sandbox                                            ← 信頼
          ├── robot-control  [Trusted Control Process]
          │     ros2_control_node + SafetyController + Hardware Plugin
          │     robot_state_publisher, spawners
          │     network: "ros" (internal: true)   ipc: shareable
          │     devices / SYS_NICE / rtprio は このコンテナにのみ付与
          │     healthcheck: safety_controller が active であること
          ├── robot-bridge  (net/ipc namespace を robot-control と共有)
          │     dora run robot_dataflow.yaml
          │       ├── observation (Dora ROS 2 Bridge: ROS 2 → Dora)
          │       ├── command     (Dora ROS 2 Bridge: Dora → ROS 2, schema 検証)
          │       └── link        (rsb-link-server: allow-list / size / rate 制限)
          └── robot-nodes-N (任意の追加 ROS 2 ノード; 同一 namespace)
```

起動順序: `robot-control` (healthy = SafetyController active) → `robot-bridge` (healthy = link
socket listen) → `application`。停止は逆順 (compose の依存関係逆順)。`robot-control` は SIGINT で
停止し、SafetyController の `on_deactivate` が hold 指令を書き込む。

### 1.1 制御経路 (Definition of Done)

```
app (Dora node) ─Arrow─▶ link client ═UDS═▶ link server ─▶ command node ─DDS─▶
  /{left,right}_arm_controller/joint_trajectory ─▶ JointTrajectoryController (両腕)
    ─ reference interfaces "safety_controller/<joint>/position" ─▶ SafetyController
      ─ filter chain + mandatory verification ─▶ hardware command interfaces
        ─▶ mock_components/GenericSystem (OpenArm) ─▶ JointStateBroadcaster
          ─▶ /joint_states ─DDS─▶ observation node ─▶ link server ═UDS═▶ link client ─▶ app
```

この経路はコンテナ上で実際に動作確認済み (docs/test-report.md)。

## 2. コンポーネントと責務

| Component | 実装 | 責務 |
|---|---|---|
| OpenShell | 既存 Gateway/CLI (fork なし) + External Compute Driver `robot` | Sandbox ライフサイクル API、ドライバ交渉 |
| openshell-robot-driver | Rust (`crates/robot-compute-driver`) | ComputeDriver gRPC を UDS で提供し、Robot Sandbox を compose で構築 |
| robot-runtime / `openshell-robot` CLI | Rust (`crates/robot-runtime`) | runtime.yaml → compose project (起動順序, namespace, devices, CPU, health) |
| robot-config | Rust (`crates/robot-config`) | runtime.yaml の型・検証 (profile 規則, 隔離不変条件) |
| dora-integration | Rust (`crates/dora-integration`) | 両側の Dora dataflow と link policy を生成 |
| rsb_dora | Python (`openshell-robot/python`) | UDS link (server/client), ROS メッセージ Arrow schema |
| Dora | dora-rs 1.1.0 (PyPI) | Sandbox 内の dataflow 実行, Dora ROS 2 Bridge (`dora.Ros2Context`) |
| ROS 2 | Jazzy | 内部ロボティクス基盤 |
| ros2_control_safety | C++ (`ros2_control_safety/*`) | SafetyController / Safety Filters / Robot Model |
| OpenArm example | `examples/openarm/openshell_openarm_example` | 公式 description を include、mock hardware、Dora ノード、テスト |

## 3. Safety Architecture

### 3.1 標準インターフェースへの準拠

* `safety_controllers/SafetyController` は `controller_interface::ChainableControllerInterface`
  の pluginlib プラグイン。ros2_control 本体は無変更 (ros2_control 4.49.0 / ros2_controllers 4.43.0)。
* Reference Interface 名は `<controller名>/<joint>/<interface>`。JTC は標準パラメータ
  `command_joints: [safety_controller/<joint>]` でここへ書き込む (Jazzy で検証済み)。
* Safety Filter は標準の `filters::FilterBase<safety_interfaces::SafetyFrame>` を実装し、
  pluginlib の基底クラス `filters::FilterBase<safety_interfaces::SafetyFrame>`、パッケージ `filters`
  に登録する。**標準の `filters::FilterChain<SafetyFrame>` でもロード可能** (テスト済み)。
* パラメータは ros/filters 形式 (`filter_chain.filterN.{name,type,params.*}`) を Controller
  Manager YAML に記述。URDF 独自タグなし。
* 関節制限は URDF `<limit>` → `<ros2_control>` command_interface `min/max` → `joint_limits.<joint>.*`
  (joint_limits 標準パラメータ) の順に取り込み、**後段は制限を緩められない (tighten only)**。
* 状態は `diagnostic_msgs/DiagnosticArray` で `/diagnostics` と `~/status` に公開。

### 3.2 SafetyFilterChain (最小限の拡張)

`filters::FilterChain` を直接使わず、同じパラメータ形式・同じプラグインを読む
`safety_controllers::SafetyFilterChain` を実装した。理由 (仕様 11.4 の「必要最小限の拡張」):

| 必要な性質 | 標準 FilterChain | SafetyFilterChain |
|---|---|---|
| フィルター毎の実行時間計測 (16.4) | なし | 固定長ヒストグラム (割当なし) |
| フィルター失敗を無視しない | update=false で以降を中断するが理由不明 | `FILTER_FAILURE` + `SAFE_STOP` を記録、例外も捕捉 |
| filterN の欠番検出 | 最初の欠番で黙って打ち切る | 欠番があれば設定エラー (起動拒否) |
| ロボットモデルでの事前検証 | なし | 任意フック `SafetyFilter::configure_model()` |
| フレームのコピー | 毎フィルター 2 バッファ間コピー | in-place (コピーなし) |

フィルターは `&in == &out` を許す in-place 実装で、標準チェーンとの互換性を維持している。

### 3.3 判定と異常時動作

| 判定 | 動作 |
|---|---|
| ALLOW | 指令をそのまま出力 |
| MODIFY | フィルターが修正した値を出力 |
| REJECT | **条件付き**フォールバック: 前回ハードウェアに送った指令が有限・制限内・(設定時) 実測との差が `reject_hold_tolerance` 以下なら保持。満たさなければ SAFE_STOP。連続 `max_consecutive_rejects` 回で SAFE_STOP へエスカレーション |
| SAFE_STOP | pluginlib の `safety_controllers::SafeStopStrategy` (例: `HoldPositionStop` = 停止開始時の実測位置を保持・速度 0・effort hold/zero)。**ラッチ**され、信頼側サービス `~/reset_safe_stop` でのみ解除 |

フィルター処理後に **必須検証** (有限値、位置/速度/加速度/effort のモデル制限、位置指令の速度制限)
を必ず実行し、違反時は SAFE_STOP。

ラッチは controller の再 activate でも解除されない。理由: 上流 controller の切替時に controller_manager
は chained mode 切替のため SafetyController を deactivate/activate する。活性化時にラッチを解除すると
**controller 切替で安全停止を迂回できる** ことを結合試験で発見し修正した (test_safety_chain.py test_05)。

### 3.4 Watchdog / Freshness と信頼された指令受信時刻

JTC は毎周期 reference を書き込むため、reference の更新では外部指令の途絶を検知できない。
`IngressMonitor` は設定された入力トピック (`ingress.topics/types`) を `rclcpp::GenericSubscription`
で購読し、**型に依存せず** 受信時刻と `std_msgs/Header` の stamp (CDR 先頭 8 byte) を lock-free な
atomics に記録する。`WatchdogFilter` (受信時刻) と `FreshnessFilter` (受信時刻 − stamp) はこれを使う。
制御ループ自体の停止に対しては、独立した Watchdog / ハードウェア E-Stop を併用すること (14 章)。

### 3.5 Mandatory Safety Path (11.3) の検証結果

| 要件 | 実現方法 | 検証 |
|---|---|---|
| 物理 Command Interface の排他使用 | SafetyController が対象関節の **全** command interface (position/velocity/effort) を claim。ResourceManager が排他を保証 | bypass_controller の activate 拒否 (test_07), OpenArm で velocity/effort も claim (test_bringup test_01) |
| 上流は Reference Interface を使用 | `command_joints` | test_01 |
| Safety 未起動なら制御開始しない | Reference Interface は SafetyController active 時のみ存在 → JTC が activate 不可 | test_08, test_startup_refusal, 起動時のレース (ログ) |
| Safety 停止時に危険にならない | upstream が active の間は CM が deactivate を拒否。deactivate 時は hold 指令を書き込む | test_07, test_08 |
| 実行時切替で迂回されない | 切替後も Safety 経由 / ラッチ維持 | test_05, test_07 |
| 非信頼プロセスによる Controller 操作禁止 | **OS レベル**: アプリは ROS 2 ネットワーク・IPC に到達不能 | test_isolation.py |
| 設定不正・プラグイン失敗で起動拒否 | configure 失敗 → inactive | test_startup_refusal (2 構成) |

**Hardware Wrapper (`safety_hardware_adapter`) は実装していない。** Controller Chaining +
ResourceManager の排他 + controller_manager サービスへの OS レベル到達不能化で上表の要件を満たせたため
(仕様 11.3 の条件)。残余リスク: ROS 2 Sandbox 内の信頼された管理者は依然として
controller_manager を操作できる (Production では ROS 2 CLI を管理者のみに制限する運用が前提)。
Phase 7 で、管理者誤操作も防ぐ必要がある場合に Wrapper を追加する。

## 4. 通信アーキテクチャ

### 4.1 Dora の構成 — 仕様からの逸脱と理由

仕様 8.2 は「Dora の Coordinator/Daemon/Bridge 設定は信頼領域で管理」「Agent に Dataflow 管理権限を
与えない」「Dataflow 設定のみをセキュリティ境界とせず OS レベル制限と組み合わせる」を要求する。

Dora 1.1 の Coordinator (TCP 6013, WebSocket) には認証がない。2 つの Sandbox に跨る 1 つの
multi-machine dataflow にすると、アプリ側 Daemon/CLI が Coordinator に到達でき、任意の dataflow を
信頼側 machine に deploy できてしまう。そこで:

* 各 Sandbox がそれぞれ **自分の Dora dataflow** を `dora run` (Coordinator なし) で実行する。
  ノード・dataflow YAML・ROS 2 bridge はすべて標準の Dora のもの。
* 2 つの dataflow を **link** (`rsb_dora.link`) で接続する。1 本の Unix domain socket のみを共有し、
  サンドボックス間に IP 経路は存在しない。
* link server (信頼側) は command id の allow-list、メッセージ毎の最大サイズ、token bucket による
  レート制限、Arrow IPC デコード、フレーム長検査を行い、違反をカウントして破棄する。
* command ノード (信頼側) は受け取った Arrow をその ROS 型の厳密な schema に cast し、未知フィールド・
  型不一致・オーバーフローを拒否する。アプリが ROS トピック名を選ぶことはない。

### 4.2 OS レベルの隔離 (検証済み)

| 対象 | 方法 |
|---|---|
| ROS 2 DDS | アプリは `ros` (internal) ネットワークに接続されない。network: none または別 bridge |
| Dora Coordinator / Daemon | 信頼側は Coordinator を起動しない (`dora run`)。IP 経路なし |
| Agnocast / DDS 共有メモリ | IPC namespace: ROS 2 Sandbox 内で共有 (`ipc: service:robot-control`)、アプリは private |
| 物理デバイス | `devices` は robot-control のみ。アプリは cap_drop ALL / NoNewPrivs |
| Docker ソケット | マウントしない。runtime.yaml の検証でも拒否 |
| ファイルシステム | 全コンテナ read-only rootfs + tmpfs |

### 4.3 Observation / Command インターフェース

runtime.yaml の `transport.observations/commands` で公開トピックと型をロボット毎に指定する。
`/controller_manager/*`, `/rosout`, `/parameter_events`, safety controller のインターフェースは
設定検証で公開を拒否する。Dora ROS 2 bridge は `sensor_msgs/JointState`,
`trajectory_msgs/JointTrajectory`, `diagnostic_msgs/DiagnosticArray` を直接扱えることを確認済み
(publish 側は int32 等の厳密型が必要なため `rsb_dora.schemas` で cast)。

### 4.4 アプリへのフィードバック

アプリ (AI 側) は次の 3 つの観測を Dora で受け取る。

| 観測 | 発生源 (信頼側) | 内容 | タイミング |
|---|---|---|---|
| `joint_states` | JointStateBroadcaster | 実測の関節状態 | 50 Hz (throttle) |
| `command_ack` | link server / command アダプタ | 送った **各指令メッセージ** の受付結果: `id`, `stage` (`link`/`adapter`), `result` (`accepted`/`rejected`), `reason`, 指令の `header.stamp` と `frame_id` | 指令ごとに 1 回 |
| `safety_status` | SafetyController (`~/safety_status`, `safety_msgs/SafetyStatus`) | ウィンドウ中の最も重い判定、ラッチ、**実行中の指令の stamp** (`command_stamp`, 受信時刻の ns 精度) と経過時間、イベント (コード・関節・**要求値と適用値**・回数)、全関節の要求値/適用値 | 10 Hz + REJECT/SAFE_STOP へ悪化した時は次周期で即時 |

* 受付 (admission) と実行 (execution) を分けている。受付 ack は「その指令がロボット側に入ったか」、
  実行フィードバックは「入った指令が安全コントローラでどう扱われたか」を `command_stamp` で指令に
  対応付けて返す (SafetyController は指令メッセージ単位ではなく制御周期単位で動作するため)。
* command アダプタは JointTrajectoryController が拒否する条件 (関節名、点の要素数、時刻の単調増加、
  終了時刻が過去) と有限値を検査し、ack が「コントローラが受け付ける」ことを意味するようにした。
  FollowJointTrajectory アクションは使っていない (SafetyController の watchdog / freshness が
  トピック上の指令受信時刻を使うため)。
* link で破棄された指令 (未許可 id・サイズ・レート・デコード不能) も、送信者に `stage: link` の
  ack で理由を返す。
* 安全停止の解除などの操作は引き続き信頼側のみ (アプリからは不可)。

### 4.5 シミュレーション (MuJoCo) とピック&プレース

`runtime_sim.yaml` では ROS 2 Sandbox の Hardware Plugin を `mujoco_ros2_control/MujocoSystemInterface`
(RoboStack バイナリ 0.1.2、同じ ros2_control 4.49 系) に置き換える。モデルは OpenArm 公式 MJCF
(enactic/openarm_mujoco の v2 pedestal、複製せず include) + 机 + キューブ 2 個。

* **指令経路は実機・mock と同一**: JTC → SafetyController (同じフィルタ設定) → MuJoCo の
  position actuator。`controllers_sim.yaml` はシミュレータに必要な差分のみ (position のみの
  command interface、`use_sim_time`、物体姿勢の publisher、`interpolate_from_desired_state`)。
* **シミュレータは信頼側**: `reset_world` / `set_free_joint_state` (物体の瞬間移動) /
  `set_pause` 等のサービスは制御プロセス内にあり、ブリッジしない。アプリが受け取るのは
  `runtime_sim.yaml` に列挙した観測 (関節状態、`/sim/object_states`、安全状態、ack) だけで、
  ハードウェアを「ずる」で動かす経路はない (e2e で確認)。
* **時刻基準**: ROS の stamp はロボットの時計 (実機/mock = 壁時計、シミュレータ = `/clock`)。
  JTC は `header.stamp` を開始時刻、SafetyController は指令の鮮度判定に使うため、アプリは
  観測の stamp からロボットの時計を推定して指令に付ける (`rsb_dora.clock`、遅延分だけ古く
  見積もる = 保守的)。信頼側の command アダプタは `/clock` があればそれに追従して古い指令を
  判定する (`robotics.ros2.use_sim_time: true` の時のみ購読。`/clock` の購読は発行者が無くても
  Dora ROS 2 bridge の指令遅延を約 4 ms 増やすことを計測したため)。壁時計で stamp するとシミュレーションでは JTC が軌道を開始しない
  (はるか未来の開始時刻になる) ことを結合試験で確認し、この方式にした。
* **ストリーミング指令**: アプリは補間した目標値を 20 Hz で 0.1 s 先の 1 点として送る
  (watchdog を満たし続ける)。JTC は新しい軌道を **前回の目標値** から補間する設定にした
  (`interpolate_from_desired_state`)。実測値から補間すると、把持中の指 (物体で止まる) や重力で
  たわむ腕では実効指令が実測値に張り付き、把持力も補正も生まれない (試験で発見)。
* **IK はアプリ側 (非信頼)**: 公式 MJCF を運動学モデルとして使う減衰最小二乗法。指令は関節空間
  なので、関節制限・速度制限・追従誤差の検査は従来どおり信頼側で行われる。MuJoCo の position
  actuator は重力補償がなく 0.1 rad 程度たわむため、アプリが実測関節から TCP 誤差を求めて補正する。
* **閉ループ**: 把持は指が物体で止まったこと、持ち上げは物体の高さ変化で確認し、置く位置は
  観測した「手の中の物体のずれ」で補正する。結果 (物体の最終位置) も観測で検証する。

## 5. OpenShell Integration

* 既存拡張点 **External Compute Driver** を使用 (OpenShell 本体・proto は無変更。proto は
  `crates/robot-compute-driver/proto/openshell` に commit 659b45f からそのまま vendoring)。
* ゲートウェイ設定: `compute_driver = "robot"`, `[openshell.drivers.robot] socket_path`。
* 交渉: protocol 1.0, capability `openshell.compute.contract`, admission policy 文字列を gateway の
  既定値とバイト一致で返す (実 gateway で確認済み)。
* `CreateSandbox`: caller の image → Application Sandbox。ROS 2 Sandbox はオペレーター登録済みの
  ロボット設定 (`driver.yaml` の `robots`) のみ。caller は `driver_config.robot.robot` でロボット名を
  選べるだけで、devices・ROS 設定・Dora 公開設定・safety 設定は指定できない。
* `WatchSandboxes`: compose の状態から `Ready` 条件を配信 (`driver_reports_runtime_readiness = true`;
  Ready = safety controller active + bridge + application running)。

### 5.1 OpenShell Supervisor と Application Sandbox (application_driver)

OpenShell gateway がサンドボックスを Ready にするには、ドライバの Ready に加えて、
サンドボックス内の **OpenShell Supervisor** が gateway とセッションを張り、配信された設定
(ポリシー) を受け入れたと報告する必要がある (configuration admission)。Supervisor は
アプリのコンテナの PID 1 として動く **OpenShell sandbox runtime** (`openshell-sandbox`:
Landlock・seccomp・ネットワークブローカー) と組で動く。

この配線は OpenShell の docker compute driver (`openshell-driver-docker`) が実装している
(非公開モジュール)。robot ドライバはこれを再実装せず、**Application Sandbox の作成を docker
ドライバに委譲する** (driver.yaml の `application_driver.socket`):

```
gateway ──(compute driver gRPC)──▶ openshell-robot-driver
                                     ├─ docker compose: robot-control + robot-bridge (信頼側)
                                     └─(compute driver gRPC)─▶ openshell-driver-docker (無改変)
                                            ├─ app コンテナ: openshell-sandbox (PID 1) → dora run
                                            └─ supervisor コンテナ ──▶ gateway (セッション・設定)
```

* 作成順: 信頼側 (安全コントローラが active・link ソケット) → app。app には Dora link の
  ディレクトリ (読み書き) と dataflow / link ポリシー (読み取り専用) だけを bind mount で渡す。
  同じ sandbox id・gateway の launch authentication をそのまま渡すので、Supervisor の資格情報は
  docker ドライバが Supervisor にだけ渡す (アプリには渡らない)。
* 状態: 信頼側が健全な間は docker ドライバの状態をそのまま返す。ケイパビリティは
  `driver_reports_runtime_readiness=false` (gateway は Supervisor のセッションと設定報告も待つ)。
* stop / start / delete も転送する (delete はアプリ → 信頼側の順。信頼側が最後に安全停止)。
* アプリのイメージは `/etc/openshell/policy.yaml` に既定ポリシーを同梱する (gateway に
  ポリシーが渡されなかった時に Supervisor が使う): `/opt/conda`・`/opt/rsb` 読み取り専用、
  `/run/rsb-link`・`/tmp`・`/dev/shm` 読み書き、ネットワークなし。
* 結果 (実 gateway, `tests/run_openshell_gateway.sh`): phase **Ready** (Supervisor session
  connected, ConfigurationAccepted)、`openshell sandbox exec` 可、デモシナリオ完走、delete で
  全コンテナ削除。アプリの中は uid 1500・CapEff 0・NoNewPrivs 1・seccomp 有効、Landlock で
  `/opt/rsb` への書き込み不可。
* LLM API: OpenShell の provider で鍵を渡す (`openshell/claude-code-robot.yaml`)。鍵は
  Supervisor のプロキシが `api.anthropic.com` 宛てのリクエストにだけヘッダとして付け、アプリの
  環境変数には入らない (この経路は未試験: API キーなし)。
* 要件: Linux 6.2 以上 (Landlock ABI v3+)、Docker Engine 28 以上、gateway・Supervisor・runtime は
  同じ OpenShell リビジョン。Supervisor イメージ / musl の `openshell-sandbox` が必要
  (本環境では quay.io から取得できないためソースからビルド)。
* アプリの main process の標準出力はコンテナのログではなく OpenShell 側に流れる
  (`openshell logs`、またはアプリ自身の結果ファイルを `exec` で読む)。

`application_driver` を設定しない場合は従来どおり robot ドライバ自身がアプリのコンテナを
Docker の隔離 (network none / 別 bridge, cap_drop ALL, read-only, no-new-privileges) で起動する。
この場合 Supervisor がいないため gateway の phase は Ready で安定せず、exec / ssh / ポリシー配信は
使えない。

## 6. Agnocast

ROS 2 Sandbox の IPC namespace を共有 (`ipc: shareable` / `service:robot-control`) し、アプリとは
共有しない構成を compose 生成で実装済み (`robotics.agnocast.enabled` で `/dev/agnocast` と
`LD_PRELOAD` heaphook を robot-control に付与、ホストに kmod が無ければ `up` 前に失敗)。
Agnocast は kernel module (`/dev/agnocast`) が必須で、本環境では kmod をロードできないため
**Agnocast を用いた転送試験は未実施** (Phase 5)。

## 7. Development / Production

| 項目 | 実装 |
|---|---|
| 外部 DDS | development で `external_dds: true` かつ profile が許可 → robot-control を host network。production では設定エラー |
| アプリ volume | development のみ (テストの結果ディレクトリ等) |
| ROS 2 ノード追加 | `robotics.launch` (同一 namespace)。production の動的追加は運用で制限 |
| Safety Controller | 両 profile で必須 (`safety.required: true` 以外は設定エラー) |
| Hardware 直接操作 | 両 profile で禁止 (`application.hardware_access: true` は設定エラー) |

## 8. ベース OS / パッケージの選択

本開発環境では `packages.ros.org` が到達不能だったため、ROS 2 Jazzy を **RoboStack** (conda-forge,
`robostack-jazzy`) から導入したイメージ (`Dockerfile.ros2-base.robostack`) で全試験を実施した。
apt 版 (`Dockerfile.ros2-base.apt`, CI の `ros2` ジョブ) は同等だが本環境では未実行。
アプリイメージも Docker Hub のレート制限により `mambaorg/micromamba` ベースとした。
