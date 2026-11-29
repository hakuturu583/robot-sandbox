# 4. Claude に操作させる

[Claude Agent SDK](https://code.claude.com/docs/en/agent-sdk) を使った Dora ノードで、
Claude にロボットを操作させます。サンプルは 2 つあります。

| 設定 | ノード | Claude に渡すツール |
|---|---|---|
| `runtime_claude_sim.yaml` | `dora/claude_pick_place.py` (MuJoCo) | `get_scene`, `move_gripper_to(arm, x, y, z)`, `set_gripper(arm, open\|close)`, `go_home(arm)` |
| `runtime_claude.yaml` | `dora/claude_agent.py` (mock) | `get_robot_state`, `move_arm(arm, positions[7], duration_s)`, `hold` |

## 起動

```bash
export ANTHROPIC_API_KEY=sk-ant-...
CFG=examples/openarm/openshell_openarm_example/config/runtime_claude_sim.yaml
openshell-robot up $CFG
docker logs -f rsb-openarm-claude-sim-application-1
```

ログには Claude の発言、ツール呼び出し、その結果が 1 行ずつ JSON で出ます。

* API キーは `application.secret_env` で **起動したシェルから** コンテナに渡されます。
  生成される設定ファイルには書き込まれません。
* モデル・effort・タスクは `runtime_claude_sim.yaml` の環境変数で変えられます
  (`RSB_CLAUDE_MODEL` 既定 `claude-fable-5-2`、`RSB_CLAUDE_EFFORT` 既定 `high`、`RSB_TASK`)。

## Claude に与えている権限

```mermaid
flowchart LR
  C["Claude<br/>(Claude Agent SDK)"] -- "MCP ツールのみ" --> T["get_scene / move_gripper_to<br/>set_gripper / go_home"]
  T -- "IK → 関節の目標値" --> D[Dora link]
  D --> S["安全コントローラ<br/>(信頼側)"]
  C -. "なし" .-> X["シェル・ファイル・Web<br/>Claude Code の組み込みツール"]
```

```python
ClaudeAgentOptions(
    mcp_servers={'robot': server},  # ロボット用のツールだけ (同じプロセス内の MCP サーバ)
    tools=[],                       # 組み込みツールは使わせない (シェル・ファイルなし)
    allowed_tools=TOOL_NAMES,       # ロボットのツールは確認なしで実行
    permission_mode='dontAsk',      # それ以外はすべて拒否
    setting_sources=[],             # ディスク上の設定・フックを読まない
)
```

ツールは「実際に何が起きたか」を返すので、Claude は結果を見て計画を直せます。

```json
{"outcome": "reached", "target": [0.45, -0.1, 0.447], "tcp": [0.446, -0.1, 0.44],
 "tcp_error_m": 0.0082, "safety_events": [], ...}
{"outcome": "closed", "finger_position": -0.218, "holding_object": true}
```

`outcome` は `reached` / `not_reached` / `limited` (安全コントローラが制限) /
`rejected` (拒否) / `safe_stop` / `unreachable` (IK 解なし) / `no_feedback` (観測が 1 s 以上届いていない) のどれかです。

!!! warning "ネットワーク"
    Claude 版はアプリ側に外向きの通信 (`network: egress`) が必要です。本番では
    OpenShell のネットワークポリシーで Claude API の宛先だけに絞ってください。

## API キーなしで試す (テスト)

`test/test_claude_pick_place.py` は、決まった順にツールを呼ぶだけの
**モックの Messages API** を同じコンテナで動かし、SDK からロボットまでの経路を
確認します。Claude の計画能力は試していません。

```bash
python3 -m pytest -v examples/openarm/openshell_openarm_example/test/test_claude_pick_place.py
```

!!! note "検証状況"
    本物の Claude モデルでの実行は、このリポジトリではまだ試していません (API キーなし)。
