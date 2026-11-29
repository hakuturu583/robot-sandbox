# OpenShell Robot Runtime

AI エージェント・VLA・一般のロボティクスアプリケーションを、**安全制約付きで**
ロボット (実機・シミュレーター) につなぐための実行基盤です。

AI は「信頼しないコード」として隔離されたサンドボックスで動き、ロボットへは
決められた口 (Dora) からしか指令を出せません。指令はすべて信頼側の
**安全コントローラ** (ros2_control) を通ってからモーターに届きます。

```mermaid
flowchart LR
  subgraph APP["Application Sandbox (非信頼)"]
    AI["AI エージェント / VLA<br/>(Dora ノード)"]
  end
  subgraph ROS["ROS 2 Sandbox (信頼)"]
    BR["Dora ブリッジ<br/>(許可リスト・検証)"]
    JTC["軌道コントローラ<br/>(JTC)"]
    SC["安全コントローラ<br/>(フィルタチェーン)"]
    HW["ハードウェア<br/>実機 / mock / MuJoCo"]
  end
  AI -- "指令 (関節の目標値)" --> BR --> JTC --> SC --> HW
  HW -- "関節状態・物体の位置" --> BR
  SC -- "安全判定・受付結果" --> BR
  BR -- "観測・フィードバック" --> AI
```

## デモ動画

<div class="rsb-video">
  <iframe src="https://www.youtube-nocookie.com/embed/uCAuF00FVgA"
          title="OpenShell Robot Runtime demo" frameborder="0" loading="lazy"
          allow="accelerometer; encrypted-media; gyroscope; picture-in-picture; fullscreen"
          allowfullscreen></iframe>
</div>

[YouTube で見る](https://youtu.be/uCAuF00FVgA)

## 何ができるか

| | |
|---|---|
| **安全な指令経路** | 関節範囲・速度・NaN・指令途絶 (watchdog)・古い指令・追従誤差を ros2_control の中で検査。迂回できない構成をランタイムが検証する |
| **隔離** | AI 側はネットワーク・ROS 2・デバイス・Docker ソケットに触れない。通信は許可リスト付きの Dora link だけ |
| **フィードバック** | 指令ごとの受付結果、安全コントローラの判定 (要求値と実際に適用した値)、関節状態、物体の位置を AI 側へ返す |
| **既存 OSS を改変しない** | ros2_control・ros/filters・pluginlib・OpenArm 公式モデル・mujoco_ros2_control をそのまま使う |
| **サンプル** | OpenArm v2.0 両腕: mock でのデモ、MuJoCo での両腕ピック&プレース、Claude (Claude Agent SDK) による操作 |

## まず読む

1. [チュートリアル](tutorials/index.md) — イメージをビルドして、mock → シミュレーション → Claude の順に動かす
2. [アーキテクチャ](architecture/index.md) — 構成図と、指令がどう検査されるか
3. [自分のアプリを書く](tutorials/write-an-app.md) — AI 側のノードの書き方

!!! warning "安全について"
    ソフトウェアの安全フィルタだけで機能安全を保証するものではありません。実機では
    独立した非常停止機構を必ず維持してください。実機での動作はこのリポジトリでは未試験です。

## リポジトリ構成

```
ros2_control_safety/     安全コントローラ / フィルタ (ros2_control プラグイン, OpenShell・Dora 非依存)
openshell-robot/         Rust: 設定・Docker Compose ランタイム・Dora 連携・OpenShell ドライバ
                         Python: Dora link (rsb_dora)
examples/openarm/        OpenArm v2.0 のサンプル (launch, config, Dora ノード, Docker, テスト)
tools/                   動画作成ツール (RViz / MuJoCo)
tests/                   E2E・OpenShell gateway・性能テスト
docs/                    このドキュメント (MkDocs)
```

公開版: <https://hakuturu583.github.io/robot-sandbox/> (main への push で GitHub Actions が更新)。
ローカル表示:

```bash
pip install "mkdocs-material==9.6.*"
mkdocs serve        # http://127.0.0.1:8000
```
