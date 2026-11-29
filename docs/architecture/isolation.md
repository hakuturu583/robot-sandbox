# 隔離と通信

## 境界

```mermaid
flowchart LR
  subgraph APP["application コンテナ"]
    A[AI] --- LC[link クライアント]
  end
  subgraph BR["robot-bridge コンテナ"]
    LS[link サーバ] --- AD[ROS 2 アダプタ]
  end
  subgraph CT["robot-control コンテナ"]
    R[ros2_control]
  end
  LC -- "Unix ソケット<br/>/run/rsb-link/link.sock" --- LS
  AD -- "非公開 ROS 2 (DDS)<br/>network / IPC 共有" --- R
  X1["インターネット"] -. "egress 時のみ" .- A
  X2["/dev, docker.sock,<br/>ROS 2 ネットワーク"] -. "到達不可" .- A
```

| 項目 | 仕組み | 確認 (E2E) |
|---|---|---|
| AI → 内部 DDS | AI は ROS 2 ネットワークに参加しない、イメージに ROS 2 なし | DDS ポートへの TCP/UDP 不達、SPDP マルチキャスト 0 |
| AI → デバイス / 特権 | `cap_drop: ALL`, `no-new-privileges`, read-only rootfs, デバイスなし | `/dev` 該当なし、CapEff=0 |
| AI → Docker | ソケットをマウントしない (設定検証でも拒否) | 存在せず |
| AI → 非公開トピック | link の許可リスト (id 単位)。未知 id は破棄して reject ack | 未登録 id を破棄 |
| 大量・巨大な送信 | link のサイズ・レート制限 | oversize 破棄、flood で rate 破棄 |
| 共有メモリ | AI は private IPC namespace (Agnocast も private のみ許可) | namespace が異なる |
| 安全迂回の構成 | `runtime.yaml` の検証で拒否 (`safety.required: false`, CM トピックの公開など) | `validate` のテスト |

## Dora の構成

各 Sandbox がそれぞれ自分の Dora dataflow を `dora run` で動かし、両者を
**Unix ソケット 1 本** の link でつなぎます (Dora のデーモンやネットワークを
Sandbox 間で共有しない)。

```mermaid
flowchart LR
  subgraph A["application: app_dataflow.yaml"]
    APPN["app ノード"] <--> LCN["link クライアント"]
    T["timer 20 Hz (tick)"] --> APPN
  end
  subgraph B["robot-bridge: robot_dataflow.yaml"]
    LSN["link サーバ"] --> CMDN["command"]
    OBSN["observation"] --> LSN
    CMDN -- ack --> LSN
  end
  LCN <== "UDS (長さ付きフレーム)" ==> LSN
```

dataflow と link の許可リストは `runtime.yaml` から自動生成されます
(`openshell-robot render` / `dora-gen`)。

## OpenShell との統合

`openshell-robot-driver` は OpenShell の **外部 compute driver** (`robot`) です。
`openshell sandbox create` で渡されたイメージを Application Sandbox にし、ROS 2 Sandbox は
オペレーターが登録したロボット定義からだけ作ります (呼び出し側がハードウェア側の構成を
選べない)。既知の制約は [詳細設計 5.1](../architecture.md#51-既知の制約-openshell-supervisor) を参照。
