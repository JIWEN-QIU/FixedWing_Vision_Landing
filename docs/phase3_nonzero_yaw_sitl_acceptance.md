# Phase 3 非零初始航向 G006 验收

该流程只验证离地前对准和 PX4 进入 `THROTTLE_RAMP`。它不验证、调试或宣称原生自动起飞完成。

`phase3_alignment_oracle.py` 只订阅 Gazebo `/gazebo/model_states` 和 bridge 的只读状态主题。Gazebo 真值只用作验收 oracle；它不发布到视觉、bridge、MAVLink 或 PX4，因此不能成为运行控制路径。

## 固定场景

- 默认启动姿态：世界坐标 `(x, y, z) = (0, 1, 0.2)` m，`yaw = -pi/4`
  rad（等价四元数 `z=-0.382683, w=0.923880`）。它只在 Gazebo
  `spawn_model` 时使用一次，不构成运行时真值或控制路径。
- 非零 yaw 验收是独立且显式覆盖的场景：`spawn_x:=0.0 spawn_y:=1.0`
  `spawn_z:=0.2 spawn_yaw_rad:=0.35`；其 yaw 必须大于 `0.046` rad 对准容差。
- 跑道 oracle yaw：`0.0` rad。
- 最终容差：`abs(wrap_pi(model_yaw - runway_yaw)) <= 0.046` rad。
- 稳定时长：连续 `0.5` 秒；该只读 oracle 驻留时间与隔离 Phase 3
  airframe 的 PX4-owned `P3A_STB=0.5` 一致，不能改变 PX4 的交接门。
- 全程 landed：模型 base-link `z = 0.222 +/- 0.03` m；任一采样离地即失败。
- PX4 交接：bridge 状态必须同时报告 `px4_state == 4` 和 `px4_handoff_eligible == true`。这是 PX4-owned `THROTTLE_RAMP` 的唯一接受条件；不能用 ROS candidate 或 Gazebo yaw 代替。

## 运行和归档

在已 source ROS workspace 的终端执行：

```bash
roslaunch bringup phase3_ground_alignment_sitl.launch calibrated_yaw_sign:=-1 spawn_x:=0.0 spawn_y:=1.0 spawn_z:=0.2 spawn_yaw_rad:=0.35
```

在第二个终端执行（在启动后的 60 秒内完成）：

```bash
rosrun bringup phase3_alignment_oracle.py --require-nonzero-initial-yaw --output /tmp/phase3-nonzero-yaw-evidence.json
```

归档该 JSON、PX4 build SHA、启动日志、bridge status trace 和 ULog。JSON 必须为 `result: "accepted"`，并包含初始/最终 yaw、误差、容差、稳定时长、全程 landed 与 PX4 handoff 字段。ULog 只用于交叉审计 PX4 状态；验收在 handoff 时停止。其后的加速、离地、飞行或中止均不属于本 Phase 3 验收。
