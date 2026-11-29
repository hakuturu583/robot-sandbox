# 指令と安全の経路

## 1 つの指令の旅

```mermaid
sequenceDiagram
  autonumber
  participant AI as AI (Application Sandbox)
  participant L as link サーバ (信頼)
  participant C as command アダプタ (信頼)
  participant J as JTC
  participant S as SafetyController
  participant H as ハードウェア
  AI->>L: right_arm_trajectory (Arrow)
  alt id が許可リスト外 / サイズ超過 / レート超過 / デコード不能
    L-->>AI: command_ack rejected (stage=link, 理由)
  else
    L->>C: 転送
    alt スキーマ不一致 / 関節名 / NaN / 終了時刻が過去
      C-->>AI: command_ack rejected (stage=adapter, 理由)
    else
      C->>J: ROS 2 publish
      C-->>AI: command_ack accepted
      Note over S: ingress monitor が受信時刻と stamp を記録
      loop 制御周期 (100 Hz)
        J->>S: 参照値 (safety_controller/<joint>/position)
        S->>S: フィルタチェーン → ALLOW / MODIFY / REJECT / SAFE_STOP
        S->>H: 検査済みの値だけ
      end
      S-->>AI: safety_status (10 Hz: 判定・要求値と適用値・イベント)
    end
  end
```

* **受付** (`command_ack`) と **実行** (`safety_status`) を分けて返します。受付は
  「指令がロボット側に入ったか」、実行は「入った指令が安全コントローラでどう扱われたか」。
  実行中の指令は `command_stamp` (送った指令の `header.stamp`) で対応付けられます。
* 安全コントローラは指令メッセージ単位ではなく **制御周期単位** で動きます。AI が
  何を送っても、ハードウェアに書かれるのは毎周期フィルタを通った値だけです。

## フィルタチェーンと判定

```mermaid
flowchart LR
  IN["JTC の参照値<br/>+ 状態 + 受信情報"] --> F1
  F1["finite<br/>NaN/Inf"] --> F2["range<br/>関節範囲"] --> F3["velocity<br/>速度"] --> F4["watchdog<br/>途絶"] --> F5["freshness<br/>古い指令"] --> F6["tracking<br/>追従誤差"]
  F6 --> D{"最も重い判定"}
  D -- ALLOW --> W1["そのまま書く"]
  D -- MODIFY --> W2["修正後の値を書く"]
  D -- REJECT --> W3["直前の値を保持<br/>(連続で SAFE_STOP へ)"]
  D -- SAFE_STOP --> W4["停止戦略 (保持)<br/>ラッチ"]
```

| 判定 | 意味 | ハードウェアに書く値 |
|---|---|---|
| `ALLOW` | 問題なし | 参照値そのまま |
| `MODIFY` | 安全な値に修正 (クランプ等) | 修正後の値 |
| `REJECT` | その周期の指令を破棄 | 直前の安全な値 (`max_consecutive_rejects` 回連続で SAFE_STOP) |
| `SAFE_STOP` | 停止 | 停止戦略 (既定: その場で保持)。**ラッチ** され、信頼側の `~/reset_safe_stop` でのみ解除 |

フィルタの失敗 (例外・`false`)・周期のオーバーラン (設定時)・状態の読み取り失敗なども
SAFE_STOP 扱いです。ラッチはコントローラの再起動 (再アクティブ化) でも解除されません。

## 安全停止とその解除

```mermaid
stateDiagram-v2
  [*] --> 動作中
  動作中 --> 安全停止: watchdog / 追従誤差 / NaN 状態 /<br/>連続 REJECT / フィルタ失敗
  安全停止 --> 安全停止: AI の指令 (無視される)
  安全停止 --> 動作中: オペレーターが ~/reset_safe_stop<br/>(信頼側のみ)
```

AI 側からは解除できません (サービスはブリッジされず、AI は ROS 2 に到達できない)。

!!! example "動画"
    MuJoCo のピック&プレース中に AI を止めると、0.5 s で両腕がその場で停止し、AI が
    指令を送り続けても動かず、オペレーターの解除後に作業を再開する様子を
    `tools/sim_video/record_sim.py` で動画にできます。
