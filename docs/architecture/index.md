# アーキテクチャ

## 全体構成

```mermaid
flowchart TB
  subgraph APP["Application Sandbox (非信頼)"]
    AG["AI エージェント / VLA / Claude<br/>(Dora ノード)"] <--> LC["link クライアント"]
  end
  LC <== "Unix ソケット 1 本だけ" ==> LS
  subgraph RS["ROS 2 Sandbox (信頼)"]
    LS["link サーバ<br/>許可リスト・サイズ・レート制限"] --> CMD["command アダプタ<br/>スキーマ・検証・受付 ack"]
    CMD --> JTC["軌道コントローラ (JTC)"]
    JTC --> SC["SafetyController<br/>フィルタチェーン"]
    SC --> HW["ハードウェア<br/>実機 / mock / MuJoCo"]
    HW -- 関節状態・物体 --> OBS["observation アダプタ"]
    SC -- 安全判定 --> OBS
    OBS --> LS
  end
```

* **robot-control** コンテナ: controller_manager + JTC + SafetyController + ハードウェア
  (信頼制御プロセス)。**robot-bridge** コンテナ: Dora (link サーバ・アダプタ)。
  両者は非公開の ROS 2 ネットワークと IPC を共有します。
* **application** コンテナ: AI。ROS 2 もネットワークもなく、link のソケットだけを持ちます。

| | Application Sandbox (非信頼) | ROS 2 Sandbox (信頼) |
|---|---|---|
| 動くもの | AI / VLA / アプリ (Dora ノード) | ros2_control・安全コントローラ・ハードウェア・Dora ブリッジ |
| ネットワーク | なし、または外向きのみ (`egress`) | 非公開の内部ネットワークのみ |
| ROS 2 | なし (イメージにも入っていない) | あり |
| デバイス・特権 | なし (`cap_drop: ALL`, read-only rootfs) | デバイスは信頼制御プロセスだけ |
| ロボットとの接点 | link の Unix ソケット 1 つ | — |

## 起動順序

信頼側が安全な状態になるまで、AI 側は起動されません。

```mermaid
stateDiagram-v2
  [*] --> control: openshell-robot up
  control --> control_healthy: 安全コントローラが active
  control_healthy --> bridge: robot-bridge 起動
  bridge --> bridge_healthy: link ソケット作成
  bridge_healthy --> app: application 起動
  app --> [*]
```

## 誰が何を担当するか

| 役割 | 担当 | 改変 |
|---|---|---|
| 隔離・実行環境 | OpenShell (外部 compute driver `robot`) + Docker Compose | ドライバを追加 (本体は改変なし) |
| 外部通信 | Dora 1.1 (各 Sandbox 内の dataflow + 許可リスト付き link) | link ノードを追加 |
| 内部基盤 | ROS 2 Jazzy | なし |
| ハードウェア抽象化 | ros2_control (mock_components / OpenArm HW / mujoco_ros2_control) | なし |
| 安全処理の挿入 | `ChainableControllerInterface` (SafetyController) | コントローラを追加 |
| フィルタの連結とロード | ros/filters 形式 + pluginlib | フィルタを追加 |

## 詳しく

* [指令と安全の経路](safety-path.md) — 1 つの指令がどう検査され、何が AI に返るか
* [隔離と通信](isolation.md) — Sandbox 間の境界と Dora link
* [シミュレーション](simulation.md) — MuJoCo 構成と時刻の扱い
* [詳細設計](../architecture.md) — 設計判断と仕様からの逸脱の理由
