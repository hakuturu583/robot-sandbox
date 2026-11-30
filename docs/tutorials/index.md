# チュートリアル

上から順に進めると、ビルド → mock での動作確認 → MuJoCo でのピック&プレース →
Claude による操作 → 自分のアプリ作成 → 安全設定の調整、まで一通り体験できます。

| # | 内容 | 必要なもの | 所要時間の目安 |
|---|---|---|---|
| 1 | [準備 (イメージのビルド)](setup.md) | Docker, Rust | 20〜40 分 (初回ビルド) |
| 2 | [mock ハードウェアで動かす](mock-demo.md) | 1 | 5 分 |
| 3 | [MuJoCo でピック&プレース](pick-and-place.md) | 1 | 5 分 |
| 4 | [Claude に操作させる](claude.md) | 1 + Anthropic API キー | 5 分 |
| 5 | [自分のアプリを書く](write-an-app.md) | 1 | 30 分 |
| 6 | [安全フィルタを設定する](safety-config.md) | ROS 2 Jazzy (またはコンテナ) | 20 分 |
| 7 | [OpenShell gateway で動かす](openshell.md) | OpenShell (ソースビルド) | 60 分 (初回ビルド) |

すべてのチュートリアルはリポジトリのルートで実行する前提です。
