# 1. 準備 (イメージのビルド)

## 必要なもの

* Linux (x86_64)、Docker (Compose v2 プラグイン込み)
* Rust ツールチェーン (`cargo`) — ランタイムの CLI `openshell-robot` をビルドするため
* ディスク 15 GB 程度 (ROS 2 / MuJoCo 入りのイメージ)

ROS 2 をホストに入れる必要はありません。ROS 2 は信頼側のコンテナの中だけで動きます。

## イメージを用意する

イメージは GitHub Container Registry で配布しています (`linux/amd64`)。

| イメージ (`ghcr.io/hakuturu583/robot-sandbox/…`) | 役割 | 中身 |
|---|---|---|
| `ros2-base:jazzy` | ベース | ROS 2 Jazzy + ros2_control 4.49 (RoboStack) |
| `openarm-robotics:jazzy` | **ROS 2 Sandbox (信頼)** | 安全コントローラ, OpenArm 公式モデル, mujoco_ros2_control, Dora ブリッジ |
| `openarm-application:latest` | Application Sandbox (非信頼) | Python + Dora + デモエージェント (ROS 2 なし) |
| `openarm-application-sim:latest` | 同上 | + MuJoCo (IK 用) + ピック&プレースのエージェント |
| `openarm-application-claude:latest` | 同上 | + Claude Agent SDK (mock のサンプル) |
| `openarm-application-claude-sim:latest` | 同上 | sim + Claude Agent SDK |

タグ: `jazzy` / `latest` (main の最新)、`sha-<コミット>` (固定)、`<バージョン>` (リリース)。

=== "配布イメージを使う (おすすめ)"

    ```bash
    git clone https://github.com/hakuturu583/robot-sandbox && cd robot-sandbox
    (cd openshell-robot && cargo build)
    alias openshell-robot=$PWD/openshell-robot/target/debug/openshell-robot

    # openshell-robot up が足りないイメージを自動で pull します。先に取得するなら:
    docker pull ghcr.io/hakuturu583/robot-sandbox/openarm-robotics:jazzy
    docker pull ghcr.io/hakuturu583/robot-sandbox/openarm-application:latest
    ```

=== "自分でビルドする"

    ```bash
    git clone https://github.com/hakuturu583/robot-sandbox && cd robot-sandbox
    tools/build_images.sh            # all | base | robotics | apps  (配布と同じ名前で作る)
    (cd openshell-robot && cargo build)
    alias openshell-robot=$PWD/openshell-robot/target/debug/openshell-robot
    ```

    初回は 20〜40 分ほどかかります。

!!! tip "TLS を中継するプロキシの内側でビルドする場合"
    `tools/build_images.sh all --ca-bundle <CA 証明書>` (個別の `docker build` なら
    `--secret id=ca_bundle,src=<CA 証明書>`)。ビルド中だけ CA として使われ、イメージには残りません。

!!! note "apt 版のベースイメージ"
    `Dockerfile.ros2-base.apt` は公式 `ros:jazzy` (apt) ベースの同等イメージです。
    このリポジトリのテストは RoboStack 版で行っています。

## 動作確認

```bash
openshell-robot validate examples/openarm/openshell_openarm_example/config/runtime.yaml
# ok: openarm (Development profile)
```

`validate` は設定ファイルの形式に加え、**隔離の不変条件** (アプリにハードウェアや
ROS 2 を渡していないか、安全コントローラが必須になっているか、など) を検査します。
詳しくは [runtime.yaml リファレンス](../reference/runtime-yaml.md)。
