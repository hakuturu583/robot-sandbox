# robot-sandbox — OpenShell Robot Runtime

NVIDIA OpenShell をベースに、AI エージェント / VLA / 一般のロボティクスアプリケーションを
**安全制約付き**でロボット (実機・シミュレーター) に接続する実行基盤。リファレンスロボットは
OpenArm v2.0 両腕 + ボディ (公式 `default_bimanual`, mock hardware)。

```
Application Sandbox (非信頼)            ROS 2 Sandbox (信頼)
  AI Agent / VLA (Dora node)              Dora ROS 2 Bridge ── Private ROS 2 network
  Dora dataflow ── link ═══ UDS ═══ link ─┘                      │
                                          Trusted Control Process: ros2_control
                                            JTC ─▶ SafetyController (filter chain) ─▶ Hardware
```

[![デモ動画 (YouTube)](https://img.youtube.com/vi/uCAuF00FVgA/hqdefault.jpg)](https://youtu.be/uCAuF00FVgA)

▶ [デモ動画 (YouTube)](https://youtu.be/uCAuF00FVgA)

| 役割 | 担当 |
|---|---|
| 隔離・実行環境管理 | OpenShell (External Compute Driver `robot`) + Docker Compose |
| 外部通信 | Dora 1.1 (各 Sandbox 内 dataflow + allow-list 付き UDS link) |
| 内部基盤 | ROS 2 Jazzy (Agnocast は IPC namespace 構成のみ, 試験未実施) |
| ハードウェア抽象化 | ros2_control (無改変) |
| 安全処理の挿入 | `ChainableControllerInterface` (SafetyController) |
| フィルター連結 / ロード | ros/filters 形式 + pluginlib (`filters::FilterBase<SafetyFrame>`) |

## Repository

```
ros2_control_safety/     ros2_control 用 Safety Controller / Filters (OpenShell・Dora 非依存)
openshell-robot/         Rust: runtime config, compose runtime, Dora integration, OpenShell driver
                         Python: Dora link (rsb_dora)
examples/openarm/        OpenArm v2.0 リファレンス例 (launch, config, dora, docker, test)
tests/                   run_e2e.sh, run_openshell_gateway.sh, perf/
docs/                    architecture.md, test-report.md, performance-report.md, test-logs/
.github/workflows/ci.yml CI (Rust, Python, colcon on ROS 2 Jazzy apt, container E2E)
```

## Quick start

前提: Docker (compose v2), Rust toolchain。イメージは GHCR で配布しています
(`ghcr.io/hakuturu583/robot-sandbox/{ros2-base, openarm-robotics, openarm-application,
openarm-application-sim, openarm-application-claude, openarm-application-claude-sim}`)。

```bash
# 1. images: `up` pulls them automatically; to build them yourself instead:
#    tools/build_images.sh [--ca-bundle <ca.crt>]   (same names as the published images)

# 2. demo: Application Sandbox -> Dora -> SafetyController -> OpenArm mock -> Dora -> App
(cd openshell-robot && cargo build)
CFG=examples/openarm/openshell_openarm_example/config/runtime.yaml
openshell-robot/target/debug/openshell-robot up $CFG
docker logs -f rsb-openarm-application-1
openshell-robot/target/debug/openshell-robot down $CFG

# 3. tests
tests/run_e2e.sh                                    # container E2E + isolation + samples
python3 tests/perf/run_perf.py                      # performance -> docs/perf/results.json
OPENSHELL_BIN=<openshell target/debug> tests/run_openshell_gateway.sh   # real OpenShell gateway
```

MuJoCo シミュレーションでのピック&プレース (`config/runtime_sim.yaml`)、ROS 2 だけで試す場合、実機の手順は
[`examples/openarm/openshell_openarm_example/README.md`](examples/openarm/openshell_openarm_example/README.md)。

## 状態 (2026-11-29)

| 項目 | 状態 |
|---|---|
| SafetyController + 7 filters + safe stop strategies | ✅ 66 colcon tests |
| OpenArm mock example (bringup / limits / watchdog) | ✅ |
| Dora E2E (Definition of Done の経路) + agent crash / link loss | ✅ container tests |
| Isolation (DDS, devices, docker.sock, IPC, 非公開 id, rate/size) | ✅ |
| OpenShell external compute driver | ✅ 実 gateway で create → **phase Ready** (OpenShell Supervisor + sandbox runtime、docker ドライバに app を委譲) → exec → delete |
| RViz デモ動画 (両腕, 要求 vs 実際) | ✅ `tools/rviz/record_rviz.py` |
| Claude Agent SDK で制御する Dora ノードのサンプル | ✅ `dora/claude_agent.py` (モック API で結合試験、実モデルでは未実行) |
| MuJoCo シミュレーションでのピック&プレース (両腕, 物体あり, 非常停止デモ) | ✅ `runtime_sim.yaml` (スクリプト) / `runtime_claude_sim.yaml` (Claude, モック API で結合試験) |
| Agnocast / 実機 / シミュレーター | 未実施 (理由は test-report) |

ドキュメント: **https://hakuturu583.github.io/robot-sandbox/** (チュートリアル・構成図・リファレンス。
ローカル表示は `pip install "mkdocs-material==9.6.*" && mkdocs serve`)

詳細: [Architecture](docs/architecture.md) · [Test Report](docs/test-report.md) ·
[Performance Report](docs/performance-report.md)

> ソフトウェアの Safety Filter のみで機能安全を保証するものではない。実機では独立した
> 非常停止機構を必ず維持すること。
