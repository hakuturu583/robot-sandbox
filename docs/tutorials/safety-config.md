# 6. 安全フィルタを設定する

安全の設定は `runtime.yaml` ではなく、**ros2_control の標準のコントローラ設定 YAML**
(`config/controllers.yaml`) に書きます。安全コントローラは ros2_control の
`ChainableControllerInterface` で、フィルタは ros/filters 形式のプラグイン
(pluginlib) です。ROS 2 の知識だけで読み書きでき、OpenShell や Dora に依存しません。

## 構成を読む

```yaml title="config/controllers.yaml (抜粋)"
safety_controller:
  ros__parameters:
    type: safety_controllers/SafetyController
    joints: [openarm_left_joint1, ..., openarm_right_finger_joint1]
    command_interfaces: [position, velocity, effort]   # ハードウェアの指令口をすべて専有
    state_interfaces: [position, velocity, effort]
    safe_stop:
      type: safety_controllers/HoldPositionStop        # 停止時はその場で保持
    ingress:                                           # 外部指令の受信を監視するトピック
      topics: [/left_arm_controller/joint_trajectory, ...]
      types: [trajectory_msgs/msg/JointTrajectory, ...]
    joint_limits:                                      # 標準 joint_limits (URDF より厳しくのみ)
      openarm_left_joint1:
        has_velocity_limits: true
        max_velocity: 1.0
    filter_chain:                                      # 上から順に適用
      filter1: {name: finite,    type: safety_filters/FiniteValueFilter}
      filter2: {name: range,     type: safety_filters/RangeLimitFilter}
      filter3: {name: velocity,  type: safety_filters/VelocityLimitFilter}
      filter4: {name: watchdog,  type: safety_filters/WatchdogFilter,  params: {timeout_ms: 500.0}}
      filter5: {name: freshness, type: safety_filters/FreshnessFilter, params: {max_age_ms: 500.0}}
      filter6: {name: tracking,  type: safety_filters/TrackingErrorFilter,
                params: {max_position_error: 0.3}}

left_arm_controller:                                   # 標準の JTC
  ros__parameters:
    type: joint_trajectory_controller/JointTrajectoryController
    command_joints: [safety_controller/openarm_left_joint1, ...]   # 安全コントローラへ連結
```

軌道コントローラ (JTC) はハードウェアではなく **安全コントローラの参照インターフェース**
(`safety_controller/<joint>/position`) に書き込みます。ハードウェアの指令口は安全コントローラが
専有しているので、他のコントローラが割り込むことはできません。

```mermaid
flowchart LR
  JTC["JTC<br/>command_joints:<br/>safety_controller/*"] -- 参照 --> SC
  subgraph SC["safety_controller"]
    direction LR
    F1[finite] --> F2[range] --> F3[velocity] --> F4[watchdog] --> F5[freshness] --> F6[tracking]
  end
  SC -- "専有した指令口" --> HW[ハードウェア]
```

## 例 1: 速度上限を下げる

```yaml
    joint_limits:
      openarm_right_joint1:
        has_velocity_limits: true
        max_velocity: 0.5        # 1.0 → 0.5 rad/s
```

`joint_limits` は URDF の制限を **厳しくする方向にしか** 効きません (URDF より緩い値は警告を出して無視)。

## 例 2: 範囲外の指令をクランプではなく拒否する

```yaml
      filter2:
        name: range
        type: safety_filters/RangeLimitFilter
        params:
          on_violation: reject   # clamp (既定) | reject | safe_stop
          margin: 0.05           # 制限の 0.05 rad 内側で判定
```

拒否 (`REJECT`) では、その周期の指令を破棄して直前の安全な値を保持します。
`max_consecutive_rejects` (既定 10) 回連続すると安全停止に移ります。

## 例 3: 指令途絶の検知を厳しくする

```yaml
      filter4:
        name: watchdog
        type: safety_filters/WatchdogFilter
        params:
          timeout_ms: 200.0
          require_initial_command: true   # 一度も指令が来ていない状態も異常とする
```

## 設定を試す

ROS 2 だけで試せます (コンテナ不要)。

```bash
ros2 launch openshell_openarm_example bringup.launch.py controllers_file:=/path/to/my_controllers.yaml
ros2 topic echo /safety_controller/safety_status
colcon test --packages-select openshell_openarm_example   # 制限・watchdog の launch テスト
```

コンテナで試す場合は、イメージに自分の YAML を含めて `runtime.yaml` の
`robotics.control.launch.arguments` で `controllers_file` を渡します。

## 起動拒否されるケース

設定の誤りは「警告して動く」ではなく **起動しない** 側に倒しています。

* フィルタ番号の欠番、存在しないプラグイン、未知の `on_violation`
* 範囲フィルタが必要とする関節の制限がない (`require_limits: true` 既定)
* 必須フィルタ (`mandatory_filters`、既定 `FiniteValueFilter`) がチェーンにない

各フィルタのパラメータは [安全フィルタのリファレンス](../reference/safety-filters.md) にあります。

## 自分のフィルタを作る

フィルタは `safety_interfaces::SafetyFilter` (= `filters::FilterBase<SafetyFrame>`) を
継承した pluginlib プラグインです。

```cpp
#include "safety_interfaces/safety_filter.hpp"

class MaxJoint1Filter : public safety_interfaces::SafetyFilter
{
public:
  bool configure() override
  {
    return getParam("max", max_, true, 1.0);
  }
  bool update(const safety_interfaces::SafetyFrame & in,
              safety_interfaces::SafetyFrame & out) override
  {
    if (&in != &out) {out = in;}
    auto * pos = out.find(safety_interfaces::InterfaceType::POSITION);
    if (pos && pos->value[0] > max_) {
      pos->value[0] = max_;   // 指令をその場で修正
      out.report(safety_interfaces::Decision::MODIFY,
                 safety_interfaces::EventCode::POSITION_LIMIT, 0, in.find(
                   safety_interfaces::InterfaceType::POSITION)->value[0]);
    }
    return true;
  }
private:
  double max_ = 1.0;
};
PLUGINLIB_EXPORT_CLASS(MaxJoint1Filter, filters::FilterBase<safety_interfaces::SafetyFrame>)
```

プラグインの XML は `filters` パッケージ向けに登録し (`safety_filters/safety_filters.xml` と同じ形)、
`filter_chain` に `type: my_pkg/MaxJoint1Filter` で追加します。`update()` が `false` を返すと
チェーン全体が失敗扱いになり、安全停止します。
