# runtime.yaml

OpenShell Robot Runtime の設定ファイル (形式 `version: 1`) です。Sandbox の構成・
Dora の通信・隔離を記述します。**安全のアルゴリズムの設定は含みません**
(ros2_control のコントローラ設定 YAML に書きます → [チュートリアル 6](../tutorials/safety-config.md))。

```bash
openshell-robot validate <runtime.yaml>       # 形式 + 隔離の不変条件
openshell-robot render   <runtime.yaml>       # compose.yaml / dataflow / link ポリシーを生成
openshell-robot up | status | down <runtime.yaml>
```

## 全体

```yaml
version: 1
name: openarm                 # コンテナ / プロジェクト名 ([A-Za-z0-9_-], 64 文字以内)
profile: development          # development | production
application: {...}            # Application Sandbox (非信頼)
robotics: {...}               # ROS 2 Sandbox (信頼)
transport: {...}              # Dora の観測・指令
safety: {...}
profiles: {...}
```

## application

| キー | 既定 | 説明 |
|---|---|---|
| `image` | (必須) | アプリのイメージ |
| `node` | `/opt/rsb/app/agent.py` | イメージ内の Dora ノードのパス |
| `runtime` | `openshell` | `openshell` / `docker` (どちらも同じ hardening) |
| `network` | `egress` | `none` (link のみ) / `egress` (外向き通信。制限は OpenShell のポリシーで) |
| `environment` | `{}` | 環境変数 (生成ファイルに書かれる。秘密情報は不可) |
| `secret_env` | `[]` | `up` を実行したシェルから **そのまま渡す** 環境変数名 (例 `ANTHROPIC_API_KEY`)。値はファイルに書かれない |
| `resources` | | `cpus`, `memory`, `cpuset`, `pids_limit` |
| `gpu` | `false` | GPU を渡す |
| `hardware_access`, `ros2_access` | `false` | **必ず false** (true は検証エラー) |
| `volumes` | `[]` | 開発用のバインドマウント (`production` では不可、docker.sock や /dev は常に不可) |
| `command` | | コンテナのコマンドを上書き (テスト用) |
| `link_client`, `shm_size` | | 通常は変更不要 |

## robotics

| キー | 既定 | 説明 |
|---|---|---|
| `image` | (必須) | ROS 2 Sandbox のイメージ |
| `ros2.domain_id` | `0` | ROS_DOMAIN_ID (≤ 232) |
| `ros2.external_dds` | `false` | 外部 DDS への公開 (`production` では不可) |
| `ros2.rmw` | `rmw_fastrtps_cpp` | RMW 実装 |
| `ros2.use_sim_time` | `false` | ロボットがシミュレーション時刻で動く。command アダプタが `/clock` に追従する |
| `control.launch` | (必須) | 信頼制御プロセスの launch (`package`, `file`, `arguments`) |
| `control.required_controllers` | `[safety_controller]` | active になるまで他を起動しないコントローラ (ヘルスチェック) |
| `control.devices` | `[]` | 信頼制御プロセス **だけ** に渡すデバイス (例: CAN アダプタ) |
| `control.stop_grace_period_s` | `10` | 終了時の安全停止の猶予 |
| `launch` | `[]` | ROS 2 Sandbox 内の追加ノード (知覚・計画など) |
| `agnocast` | | `enabled`, `ipc_namespace` (`private` のみ), `heaphook` |
| `realtime` | | `enabled`, `rtprio` |
| `resources` | | `cpus`, `memory`, ... |
| `dora_nodes` | | ブリッジノードのパス (通常は変更不要) |

## transport

```yaml
transport:
  type: dora
  link:
    max_frame_bytes: 4194304
  observations:               # 信頼側 → アプリ
    joint_states:             # ← アプリから見える入力 id
      topic: /joint_states
      type: sensor_msgs/msg/JointState
      max_rate_hz: 50
  commands:                   # アプリ → 信頼側
    right_arm_trajectory:     # ← アプリの出力 id
      topic: /right_arm_controller/joint_trajectory
      type: trajectory_msgs/msg/JointTrajectory
      max_rate_hz: 100        # link が超過分を破棄
      max_bytes: 65536        # link が超過メッセージを破棄
      joints: [...]           # command アダプタが関節名を検査
  feedback:
    command_ack: true         # 指令ごとの受付結果 (入力 id `command_ack`)
```

* id は `[A-Za-z0-9_]`、`command_ack` は予約。トピック名・型名は検証される。
* `/controller_manager/*`, `/rosout`, `/parameter_events`、安全コントローラ自身のトピックを
  指令先にすることはできない。

## safety / profiles

```yaml
safety:
  required: true                 # false は検証エラー
  controller: safety_controller  # required_controllers に含まれている必要がある
  hardware_access: trusted_only

profiles:
  development: {dynamic_nodes: true,  external_ros2: optional}
  production:  {dynamic_nodes: false, external_ros2: false}
```

## 検証で拒否される主な構成

* アプリへのハードウェア / ROS 2 アクセス、docker.sock や `/dev` のマウント
* `safety.required: false`、安全コントローラが required_controllers にない
* CM や安全コントローラのトピックを指令として公開
* `production` での外部 DDS・動的ノード・アプリのボリューム
* Agnocast の IPC namespace の共有
* `secret_env` と `environment` に同じ名前

## サンプル

| ファイル | 内容 |
|---|---|
| `config/runtime.yaml` | mock ハードウェア + デモエージェント |
| `config/runtime_claude.yaml` | mock + Claude (Claude Agent SDK) |
| `config/runtime_sim.yaml` | MuJoCo ピック&プレース |
| `config/runtime_claude_sim.yaml` | MuJoCo + Claude |
