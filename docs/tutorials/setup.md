# 1. 準備 (イメージのビルド)

## 必要なもの

* Linux (x86_64)、Docker (Compose v2 プラグイン込み)
* Rust ツールチェーン (`cargo`) — ランタイムの CLI `openshell-robot` をビルドするため
* ディスク 15 GB 程度 (ROS 2 / MuJoCo 入りのイメージ)

ROS 2 をホストに入れる必要はありません。ROS 2 は信頼側のコンテナの中だけで動きます。

## イメージをビルドする

| イメージ | 役割 | 中身 |
|---|---|---|
| `rsb/ros2-base:jazzy` | ベース | ROS 2 Jazzy + ros2_control 4.49 (RoboStack) |
| `rsb/openarm-robotics:jazzy` | **ROS 2 Sandbox (信頼)** | 安全コントローラ, OpenArm 公式モデル, mujoco_ros2_control, Dora ブリッジ |
| `rsb/openarm-application:latest` | Application Sandbox (非信頼) | Python + Dora + デモエージェント (ROS 2 なし) |
| `rsb/openarm-application-claude:latest` | 同上 | + Claude Agent SDK |
| `rsb/openarm-application-sim:latest` | 同上 | + MuJoCo (IK 用) + ピック&プレースのエージェント |

```bash
git clone https://github.com/hakuturu583/robot-sandbox && cd robot-sandbox

E=examples/openarm/openshell_openarm_example/docker
docker build -f openshell-robot/docker/Dockerfile.ros2-base.robostack -t rsb/ros2-base:jazzy openshell-robot/docker
docker build -f $E/Dockerfile.robotics           -t rsb/openarm-robotics:jazzy .
docker build -f $E/Dockerfile.application        -t rsb/openarm-application:latest .
docker build -f $E/Dockerfile.application.claude -t rsb/openarm-application-claude:latest .
docker build -f $E/Dockerfile.application.sim    -t rsb/openarm-application-sim:latest .

(cd openshell-robot && cargo build)
alias openshell-robot=$PWD/openshell-robot/target/debug/openshell-robot
```

!!! tip "TLS を中継するプロキシの内側でビルドする場合"
    各 `docker build` に `--secret id=ca_bundle,src=<CA 証明書>` を付けてください。
    ビルド中だけ CA として使われ、イメージには残りません。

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
