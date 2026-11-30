# 7. OpenShell gateway で動かす

これまでのチュートリアルは `openshell-robot up` (Docker Compose) で直接起動していました。
ここでは本番の形、**OpenShell gateway** からロボットサンドボックスを作ります。アプリは
OpenShell の sandbox runtime (Landlock・seccomp) と Supervisor の下で動き、
`openshell sandbox exec` でアプリのサンドボックスに入れます。

```mermaid
sequenceDiagram
  participant U as openshell CLI
  participant G as gateway
  participant R as robot ドライバ
  participant D as docker ドライバ
  U->>G: sandbox create --driver-config-json {"robot":{"robot":"openarm"}}
  G->>R: CreateSandbox (+ Supervisor の資格情報)
  R->>R: 信頼側を起動 (安全コントローラ → ブリッジ)
  R->>D: CreateSandbox (アプリ: イメージ・dora run・link のマウント)
  D->>D: app (openshell-sandbox) + supervisor を起動
  D-->>G: Supervisor がセッション接続・設定を受理
  G-->>U: Phase: Ready
```

## 1. OpenShell をビルドする

gateway・CLI・docker ドライバ・Supervisor・sandbox runtime は **同じリビジョン** を使います
(このリポジトリは NVIDIA/OpenShell `659b45f` で確認)。

```bash
git clone https://github.com/NVIDIA/OpenShell && cd OpenShell
cargo build -p openshell-cli -p openshell-gateway -p openshell-driver-docker -p openshell-supervisor \
  --features openshell-gateway/vendored-z3
# runtime は静的リンク (musl): sudo apt install musl-tools; rustup target add x86_64-unknown-linux-musl
CC_x86_64_unknown_linux_musl=musl-gcc \
  cargo build --target x86_64-unknown-linux-musl -p openshell-sandbox --bin openshell-sandbox
```

要件: Linux 6.2 以上 (Landlock ABI v3+)、Docker Engine 28 以上。

## 2. 一式を起動して確認する (スクリプト)

`tests/run_openshell_gateway.sh` が、Supervisor イメージのビルド・JWT 鍵の生成・
docker ドライバ・robot ドライバ・gateway の起動・サンドボックスの作成・確認・削除まで
行います。

```bash
OPENSHELL_BIN=<OpenShell>/target/debug \
OPENSHELL_SANDBOX_BIN=<OpenShell>/target/x86_64-unknown-linux-musl/debug/openshell-sandbox \
  tests/run_openshell_gateway.sh
```

```text
  Phase: Ready
    - Ready: True (DependenciesReady) - Supervisor session connected
    - ConfigurationReady: True (ConfigurationAccepted)
== exec through the supervisor
1500                      ← uid (root ではない)
CapEff: 0000000000000000  ← 特権なし
NoNewPrivs: 1
Seccomp: 2
link.sock                 ← 信頼側への Dora link だけが見える
touch: cannot touch '/opt/rsb/x': Permission denied   ← Landlock
...
OPENSHELL_GATEWAY_E2E_OK (supervisor)
```

## 3. 構成の要点 (手で組む場合)

| 部品 | 設定 |
|---|---|
| gateway | `compute_driver = "robot"`、`[openshell.drivers.robot] socket_path`、`[openshell.gateway.gateway_jwt]` (Supervisor の資格情報の署名鍵。`openshell-gateway generate-certs`) — `openshell-robot/config/gateway.example.toml` |
| robot ドライバ | `driver.yaml` に登録ロボットと `application_driver: {socket: ...}` — `openshell-robot/config/driver.example.yaml` |
| docker ドライバ | `supervisor_bin` (runtime)、`supervisor_image`、`enable_bind_mounts = true`、`--admission-config-json` で driver config を許可 — `openshell-robot/config/docker-driver.example.toml` |
| アプリのポリシー | イメージの `/etc/openshell/policy.yaml` (サンプルのイメージに同梱)。`--policy` で上書き可 |

## 4. 使う

```bash
openshell sandbox create --name arm1 --driver-config-json '{"robot":{"robot":"openarm"}}' --detach
openshell sandbox get arm1                  # Phase: Ready
openshell sandbox exec arm1 -- cat /tmp/agent_results.jsonl
openshell logs arm1
openshell sandbox delete arm1               # アプリ → 信頼側の順に停止 (最後に安全停止)
```

!!! note "Claude のサンプルをこの形で動かす場合"
    API キーは環境変数ではなく OpenShell の provider で渡します
    (`examples/openarm/openshell_openarm_example/openshell/claude-code-robot.yaml`)。
    鍵は Supervisor のプロキシが `api.anthropic.com` 宛てにだけ付け、アプリの中には入りません。
    この経路は API キーがないため未試験です。
