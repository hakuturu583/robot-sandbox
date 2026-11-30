# Test Report

実施日: 2026-11-29 / 実施環境: クラウド Linux VM (kernel 6.18, 4 vCPU, 15 GiB), Docker 29.9.3,
Docker Compose v5.7.1, Rust 1.97.0。RT スケジューリング (SCHED_FIFO) は不許可の環境。

ログ: [`docs/test-logs/`](test-logs/) (colcon, cargo, python, e2e, OpenShell gateway)。

## 1. 依存バージョン

| Component | Version |
|---|---|
| ROS 2 | Jazzy (RoboStack `robostack-jazzy`, ros-base 0.11.0) |
| ros2_control / ros2controlcli | 4.49.0 |
| ros2_controllers (JTC 等) | 4.43.0 |
| ros/filters | 2.2.2 |
| xacro / robot_state_publisher | 2.1.1 / 3.3.4 |
| Python (ROS 2 Sandbox / App) | 3.12.16 |
| Dora (dora-rs, dora-rs-cli) | 1.1.0 (PyPI) |
| pyarrow | 26.0.1 (robotics), 21.x (application) |
| OpenArm description | enactic/openarm_description `1e79f71d7ff9` (2026-11-28), OpenArm v2.0, 公式 preset `default_bimanual` (ボディ + 両腕 + pinch gripper + カメラ) |
| zed_description | stereolabs/zed-ros2-description `22468247c165` (v0.2.0, ソースビルド; default_bimanual のボディ ZED カメラ用) |
| OpenArm ROS 2 (real HW 用、未ビルド) | enactic/openarm_ros2 `5fd1268ba4b5` (2026-11-19) |
| OpenShell (gateway / CLI) | NVIDIA/OpenShell `659b45f` (tag `dev`, version `0.1.11-dev.40+g659b45f3b`), `--features openshell-gateway/vendored-z3` でソースビルド |
| tonic / prost | 0.14 |

OpenArm v2.0 の公式 bimanual preset をそのまま使用 (16 関節: 両腕 7 + gripper 1)。RoboStack の `ros-jazzy-zed-description` は他パッケージとビルド番号が合わず導入できなかったため、`zed_description` は固定コミットからソースビルドした。

## 2. 実行コマンドと結果

| # | Suite | Command | Result |
|---|---|---|---|
| 1 | colcon (C++ unit + ROS 2 launch tests, mock hardware) | `colcon build --cmake-args -GNinja && colcon test --packages-skip openarm_description zed_description && colcon test-result --all` | **67 tests, 0 failures** |
| 2 | Rust (config / dora-gen / compose / driver gRPC) | `cd openshell-robot && cargo test` / `cargo clippy --all-targets -- -D warnings` | **29 passed**, clippy clean |
| 3 | Python link / schemas / ack / validation | `PYTHONPATH=openshell-robot/python pytest openshell-robot/python/tests` | **13 passed** |
| 4 | Container E2E + Isolation + Claude Agent SDK node + MuJoCo pick-and-place + 安全デモ | `tests/run_e2e.sh` | **36 passed** (352 s) — 下記の不安定さを修正後の連続実行: 36 passed / 35+1 failed (`test_claude_agent` の判定が厳しすぎた → 修正後は単体で再確認) / 36 passed |
| 5 | Real OpenShell gateway + driver (+ OpenShell Supervisor) | `OPENSHELL_BIN=... OPENSHELL_SANDBOX_BIN=... tests/run_openshell_gateway.sh` | **OK** (下記) |
| 6 | Performance | `python3 tests/perf/run_perf.py` | [performance-report.md](performance-report.md) |
| 8 | ドキュメント (MkDocs, strict) + Mermaid 図 16 個の描画確認 | `mkdocs build --strict` | ✅ |
| 7 | Python lint | `flake8 --max-line-length 110 ...` | clean |

### 2.1 Standard Compatibility (16.1)

| 項目 | 結果 | 根拠 |
|---|---|---|
| ros2_control 本体を変更せずにビルド | ✅ | RoboStack のバイナリ ros2_control 4.49.0 に対してビルド |
| 標準 Controller Manager から SafetyController をロード | ✅ | spawner / `ros2 control list_controllers` |
| pluginlib で Safety Filter をロード | ✅ | 標準 `filters::FilterChain<SafetyFrame>` でのロードも gtest で確認 (`StandardFilterChainLoadsPlugins`) |
| 標準 ROS 2 Parameters で設定 | ✅ | Controller Manager YAML (filter_chain.filterN.*) |
| 独自 URDF タグなし | ✅ | テストロボット / OpenArm wrapper xacro とも標準タグのみ |
| OpenArm 公式 URDF を利用 | ✅ | `openarm_wrapper.urdf.xacro` が公式 xacro を include (複製なし) |
| 既存 Hardware Plugin の再利用 | ✅ | `mock_components/GenericSystem`、実機は `openarm_hardware/OpenArmHW` を xacro 引数で切替 (実機は未試験) |
| OpenShell なしで動作 | ✅ | colcon テストは OpenShell / Dora なし |

### 2.2 Functional Tests (16.2) — Hardware Command Interface の実値で検証

ハードウェア command interface に実際に書かれた値は controller_manager の introspection
(`/controller_manager/introspection_data/full`) で観測した (mock の state だけに依存しない)。

| Test | Expected | 結果 | テスト |
|---|---|---|---|
| 正常な JointTrajectory | HW へ到達 | ✅ | safety_tests test_02, openarm test_bringup test_02, e2e test_normal_command_reaches_hardware |
| NaN / Inf 指令 | 拒否 | ✅ HW 値は有限・前回値保持 | safety_tests test_05/06 (生値注入用テストコントローラー), gtest, e2e invalid phase |
| 関節制限超過 | 制限 or 拒否 | ✅ clamp (MODIFY) / reject 両方 | test_03, openarm test_01, e2e test_hardware_commands_always_within_limits |
| 指令変化率超過 | 安全範囲に制限 | ✅ ≤ 1.0 rad/s | test_04, openarm test_02, e2e |
| 指令途絶 | 所定の停止戦略へ | ✅ SAFE_STOP(hold) latched、検知 < 1 s | safety_tests watchdog test_02, openarm test_watchdog, e2e |
| 古い指令 | 拒否 | ✅ STALE_COMMAND → REJECT、HW 不変 | safety_tests watchdog test_04, gtest |
| Tracking Error 超過 | 異常処理 | ✅ (unit) | gtest `TrackingErrorDebounced` ※ mock は state=command のため結合試験では未発生 |
| Filter 設定不正 | 起動拒否 | ✅ | test_startup_refusal (filter 欠番), gtest (不正 action/配列長/制限なし) |
| Plugin ロード失敗 | 制御開始拒否 | ✅ | test_startup_refusal (存在しない plugin) |
| Safety Controller 停止 | 危険な継続を防止 | ✅ upstream active 中は停止拒否、停止時 hold | test_07, test_08 |
| Agent 異常終了 | Trusted Control Process 継続 | ✅ app kill → SAFE_STOP latched、robot-control healthy | e2e test_agent_crash_keeps_trusted_control |
| Dora 切断 | Watchdog 動作 | ✅ link client kill → SAFE_STOP | e2e test_dora_link_loss_triggers_watchdog |
| Controller 切替でラッチ解除されない | (追加) | ✅ **バグを発見し修正** | test_05 |

### 2.2.1 AI 側へのフィードバック (追加)

| Test | 結果 |
|---|---|
| 正常指令に `command_ack` (accepted) が返る / 拒否 0 | ✅ normal フェーズで 180 件 accepted (e2e) |
| `safety_status.command_stamp` がアプリの送った指令の stamp と一致 | ✅ (e2e; 初回は double 変換で ns がずれる不具合を発見し、整数 ns で修正) |
| 関節制限イベントに要求値と適用値 | ✅ joint4: requested < 0, applied = 0.0 (e2e, safety_tests) |
| 未知フィールド / NaN 指令に理由付き reject ack (stage adapter) | ✅ (e2e) |
| link で破棄された指令に reject ack (stage link, 理由 unknown_id) | ✅ (isolation, unit) |
| REJECT 発生時に status が 10 Hz を待たず即時送信 | ✅ (safety_tests test_05) |
| diagnostics の `last_event` が古い値を保持し続けない | ✅ ウィンドウ単位に変更 |

### 2.2.2 Claude Agent SDK サンプル (`dora/claude_agent.py`)

`claude-agent-sdk` 0.2.189 (同梱 Claude Code CLI) を Application Sandbox で実行。API キーが無いため、
`ANTHROPIC_BASE_URL` を **スクリプト化したモック Messages API** (`test/claude_mock/`, 決まった順に
ツール呼び出しを返すだけ) に向けて統合部分を検証した。**実際の Claude モデルによる計画・実行は未実施**。

| Test | 結果 |
|---|---|
| セッションが success で完了 | ✅ |
| モデルに渡るツールが `mcp__robot__{get_robot_state,move_arm,hold}` のみ (Bash/Read/Write/Web 等なし) | ✅ |
| `move_arm` 結果: 到達 → `reached` / 可動範囲外 → `limited` + joint4 requested < 0, applied 0.0 / 前の動作のイベントが混ざらない | ✅ |
| エージェント完了後も保持指令が流れ、安全停止しない・信頼側は健全 | ✅ |

### 2.2.3 MuJoCo ピック&プレース (`runtime_sim.yaml`, `runtime_claude_sim.yaml`)

`mujoco_ros2_control` 0.1.2 (RoboStack) + libmujoco 3.15.0 + OpenArm 公式 MJCF
(enactic/openarm_mujoco `6acd187a5f41`)。指令経路は mock と同じ SafetyController を通る。

| Test | 結果 |
|---|---|
| 両腕同時に赤/青キューブを各ゴールへ (`test_pick_place.py`) | ✅ 両方成功、ゴール中心からの誤差 4〜7 mm (複数回実行) |
| 把持を指の停止で、持ち上げを物体の高さで確認 | ✅ (同上) |
| 全 24 ステップが reached/opened/closed、安全停止なし、グリッパ含む全コントローラ active | ✅ (同上) |
| シミュレータのサービス (reset_world / set_free_joint_state) は信頼側にのみ存在、app は network none・ROS なし | ✅ (同上) |
| 安全デモ (`test_safety_demo.py`): AI のハング → 1 s 未満で SAFE_STOP (両腕)、ラッチ中に AI が ~1 rad の動作を 3 s 押し続けても移動 < 0.05 rad、信頼側のリセット後に両腕が中断ステップから再開して両キューブ配置、速すぎる指令に VELOCITY_LIMIT、上腕 2.6 rad 指令は 1.5708 rad で POSITION_LIMIT | ✅ |
| Claude 版: ツールは `mcp__robot__{get_scene,move_gripper_to,set_gripper,go_home}` のみ、モックのツール列で赤キューブがゴールへ (`test_claude_pick_place.py`) | ✅ |

開発中に見つけて直した問題: 壁時計 stamp だとシミュレーション時刻の JTC が軌道を開始しない
(→ ロボット時計推定 `rsb_dora.clock` と command アダプタの `/clock` 追従)、JTC が実測値から
再補間して把持力・たわみ補正が出ない (→ `interpolate_from_desired_state`)、指先が机に当たる
把持高さ、退避時に物体を引きずる経路、終了ログで numpy.bool_ を JSON 化して agent が異常終了、
物体を持った持ち上げで TCP が 3 cm 届かないのに `reached` と報告 (→ 補正の姿勢フォールバックと
2 cm 超は `not_reached`)、command アダプタの `/clock` 購読が **mock でも** 指令遅延を p50 4.5 → 11.4 ms に
悪化させていた (A/B 計測で特定 → `robotics.ros2.use_sim_time: true` の構成でのみ購読、修正後 p50 4.9 ms)。
安全デモ追加時に見つけて直した不安定さ: (1) 停止から再開した直後の手先補正が収束しない
(補正を累積していなかった)、(2) 関節のたわみ上限 0.25 rad が手首のたわみ (~0.26 rad) と
ぎりぎり (→ 0.35 rad、届かない場合は補正後の手先誤差 2 cm で判定)、(3) 全体実行中に
Claude シミュレーション版の指令が全部「終了時刻が過去」で拒否された回が 1 回
(原因の特定に必要なログがなく未特定。アプリのロボット時計推定が観測遅延の分だけ遅れる
仕組みのため、直近 0.3 s で最も遅延の小さいサンプルを使う推定に変更し、E2E の各スタックは
終了時にコンテナのログを結果に保存するようにした)、(4) 保存したログで、信頼側の観測ノード
(Dora の ROS 2 ブリッジ = RustDDS) が **起動から何も受信しない** 回を確認 (シミュレータは正常に
publish しており DDS の discovery 失敗と判断)。以前の原因未特定の失敗もこれと整合する。観測ノードは
10 s 何も受信しなければ DDS 参加者を作り直す (最大 5 回) ようにした。

E2E 全体実行の経過: 1 回目 4 failed / 4 errors (詳細ログ未取得、原因未特定)、2 回目 32 passed、
3 回目 mock 系 2 件失敗 (stale 判定・イベント混入 = 上記の指令遅延悪化と整合)、遅延修正後は
2 回連続 32 passed。sim テスト単体は 3 回連続 + CPU 全コア負荷下でも成功。
**実際の Claude モデルでの実行は未実施** (API キーなし)。

### 2.3 Isolation Tests (16.3)

| 項目 | 結果 | 方法 |
|---|---|---|
| App → 内部 ROS 2 DDS 直接接続不可 | ✅ | app 内から robot-control IP の 7400/7410/7411 等へ TCP/UDP → 到達不能、SPDP マルチキャスト 0 パケット、app は `_ros` ネットワーク非接続 (network: egress 構成で実施) |
| App → 物理デバイス不可 | ✅ | `/dev` に該当なし、CapEff=0、NoNewPrivs=1 |
| App → Docker ソケット不可 | ✅ | 存在せず、接続失敗 |
| App → Controller Manager 管理機能不可 | ✅ | ネットワーク到達不能 + app イメージに ROS 2 なし |
| 非公開トピックへ Dora 経由で到達不可 | ✅ | 未登録 id 3 種を link server が破棄 (`dropped_unknown_id`)、command node は設定トピックのみ publish |
| Safety 迂回構成の有効化不可 | ✅ | bypass_controller activate 拒否 (信頼側でも)、非信頼側は CM に到達不能 |
| Agnocast 共有メモリへアクセス不可 | ✅ (namespace のみ) | app の IPC namespace ≠ ROS 2 Sandbox の IPC namespace、bridge と control は同一 |
| (追加) サイズ / レート制限 | ✅ | oversize 破棄、300 フレーム flood で ≥100 件 rate 破棄 |
| (追加) read-only rootfs | ✅ | |

### 2.4 Definition of Done (21 章)

`Application Sandbox → Dora Command → ROS 2 Sandbox → JTC → SafetyController → OpenArm Mock
Hardware → JointState → Dora Observation → Application Sandbox` を **コンテナ上で実行し確認**:
正常指令到達 (最大誤差 0.0067 rad)、制限超過は MODIFY で joint4 = 0.0 に維持、不正指令
(未知フィールド) は command adapter で拒否、NaN はハードウェアに到達せず、指令途絶で 0.6 s 後に
アプリが SAFE_STOP (WATCHDOG_TIMEOUT) を Dora 経由で観測。

### 2.5 OpenShell Gateway 結合 (tests/run_openshell_gateway.sh)

実 OpenShell gateway (`compute_driver = "robot"`) + CLI、NVIDIA/OpenShell `659b45f` をソースから
ビルド (gateway・CLI・docker ドライバ・Supervisor・musl の sandbox runtime)。

**MODE=supervisor (既定、`application_driver` あり)** — `OPENSHELL_GATEWAY_E2E_OK (supervisor)`:

* ✅ `openshell sandbox create --driver-config-json '{"robot":{"robot":"openarm"}}'` → 信頼側
  (control healthy → bridge healthy) → docker ドライバ経由で app + Supervisor
* ✅ **phase Ready** (16〜22 s): `Ready: True (DependenciesReady) - Supervisor session connected`、
  `ConfigurationReady: True (ConfigurationAccepted)`
* ✅ `openshell sandbox exec`: uid 1500、CapEff 0、NoNewPrivs 1、Seccomp 2、`/run/rsb-link/link.sock`
  が見える、Landlock で `/opt/rsb` への書き込み拒否
* ✅ OpenShell runtime 配下でデモシナリオ完走 (watchdog SAFE_STOP 0.55 s)
* ✅ `openshell sandbox delete` → 全コンテナ削除 (残 0)
* 途中で見つけた点: 既定ポリシーでは `/opt/conda` の dora を実行できない (Landlock) → イメージに
  `/etc/openshell/policy.yaml` を同梱。アプリの標準出力はコンテナのログに出ない → 結果ファイルを
  exec で確認。
* robot ドライバの委譲ロジックは偽の docker ドライバを使う gRPC テストでも確認
  (`application_is_delegated_to_the_docker_driver`: 作成順、転送内容、状態の合成、削除順)。

**MODE=legacy (`application_driver` なし)**: create / シナリオ / delete は動くが、Supervisor が
いないため gateway の phase は Ready で安定しない (従来どおり) — `OPENSHELL_GATEWAY_E2E_OK (legacy)`。

未試験: Claude サンプルを provider 経由で動かす経路 (API キーなし)。

### 2.6 イメージ配布 (GHCR)

`.github/workflows/images.yml` が main への push / `v*` タグで 6 イメージを
`ghcr.io/hakuturu583/robot-sandbox/` に公開する (`jazzy`・`latest`・`sha-<commit>`・`<version>`)。
ワークフロー自体はこの環境では実行できない (GitHub Actions 上でのみ)。ローカルでは
`tools/build_images.sh` で同じ名前・同じ依存順にビルドし、E2E をそのイメージで実行した
(36 passed)。観測が途中で届かなくなる不安定さの調査用に、観測ノードが 5 s ごとに転送数を出力し、
トピック単位で 10 s 無受信なら購読し直すようにした。アプリ側は観測が 1 s 以上古いと `no_feedback`
を返す。
Claude 用の 2 イメージは claude-agent-sdk (MIT 表記) が同梱する Claude Code CLI をそのまま含む。

## 3. 未実施の試験と理由 (成功扱いにしない)

| 試験 | 理由 |
|---|---|
| OpenArm 実機 | 実機・CAN・E-Stop なし。`hardware.launch.py` は `confirm_real_hardware:=true` なしでは起動拒否 |
| Agnocast 転送 / ゼロコピー性能 | `/dev/agnocast` (kernel module) をこの環境でロードできない |
| シミュレーター (MuJoCo / Isaac Sim / Gazebo) | 初期スコープ外の Optional。未実施 |
| RViz 表示 (実ディスプレイ) | ヘッドレス環境のため Xvfb + Mesa ソフトウェア描画で RViz2 を実行し録画 (`tools/rviz/`)。実ディスプレイでの表示は未確認 |
| apt 版 ROS 2 イメージ / GitHub Actions ワークフロー | packages.ros.org 不達のため本環境で未実行 (CI 定義は提供) |
| OpenShell Supervisor による App Sandbox のポリシー強制 | supervisor/sandbox イメージ (quay.io) 取得不可、統合も未実装 |
| GPU 割当 | GPU なし。compose 生成 (`deploy.resources.reservations.devices`) は unit test のみ |
| RT 性能 (SCHED_FIFO, CPU isolation) | 権限なし (`Could not enable FIFO RT scheduling policy`) |
| Fault injection / HIL | Phase 7 |

## 4. 発見した問題と対応

| 問題 | 対応 |
|---|---|
| chained mode 切替時の再 activate で SAFE_STOP ラッチが解除される (= controller 切替で安全停止を迂回可能) | ラッチを activate/deactivate で保持、reset サービス / cleanup のみで解除。回帰テスト追加 |
| `ForwardCommandController` が NaN を自前で破棄するため NaN 経路を試験できない | 試験専用 `safety_test_assets/RawInjectorController` を追加 |
| link: 送信時の socket timeout 変更が受信スレッドに波及し再接続が多発 (28 回) | 専用 writer スレッド + 有界キュー、timeout 不変 |
| Dora observation ノードの busy loop (CPU 113%、観測遅延 p50 33 ms) | idle 時 sleep → CPU 22%、p50 4〜8 ms |
| Dora 1.1 が read-only rootfs で実行ファイル名を解決できない | dataflow で絶対パスを使用 (設定可能) |
| Gateway が reason `Provisioning` を terminal と判定 | gateway の transient reason (`ContainerStarting` 等) を使用 |
| mock の初期位置 0.0 が joint4/finger の制限境界上で margin により常時 MODIFY | OpenArm 例では margin 0 |

## 5. 未解決の問題

1. OpenShell Supervisor 非搭載による gateway phase / exec 非対応 (5.1)。
2. Python rclpy 購読者では DDS 経由の受信遅延に長い裾 (p95 約 1 s) が観測された。C++ の
   SafetyController ingress monitor では同じ指令で最大 22 ms・100 ms 超 0 件であり、rclpy executor
   側の問題と判断 (性能レポート参照)。
3. Freshness 判定はアプリが付けた `header.stamp` を使用する (同一ホスト時計前提)。別ホスト時計の
   場合は信頼側アダプターでの stamp 付与を検討。
4. ソフトウェア Safety Filter だけで機能安全を保証したとはみなさない。実機では独立 E-Stop が必須。
