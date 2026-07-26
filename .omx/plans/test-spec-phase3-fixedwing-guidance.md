# Phase 3 测试规格

## 不变量

1. Phase 2 的 `GuidanceCommand` v2 仅增加经批准的布尔安全语义
   `edge_recovery_authorized`；原有 sign convention、限幅、平滑、correction 值、
   目标和可用性不变，v1 producer/consumer 必须 fail-closed。
2. Semantic Adapter 只把有效且受限的视觉建议转换为独立内部请求；不输出 PWM、RC override、virtual RC 或 Offboard setpoint。
3. PX4 必须能拒绝请求；`px4_interface` 不得强制 mode/arm/takeoff。
4. Ground truth 只在 SITL 判定/观测，绝不作为运行输入。
5. Phase 3 在安全交接时结束；不测试或调试原生 auto-takeoff 逻辑本身。

## 单元测试

| 编号 | 被测项 | 通过条件 |
| --- | --- | --- |
| U1 | Semantic Adapter 有效输入 | 仅同 nonce 且新鲜的 PX4 `vehicle_heading_rad_ned` 可与 image-relative `visual_correction_deg` 按 `wrap_pi(psi + sigma*deg2rad(correction))` 映射为 `target_ground_heading_rad_ned`；校准 sigma、正负/零/最大限幅和角度归一化向量均通过 |
| U2 | 不可用/单位/符号/NaN | 不生成可执行请求，给出明确撤出原因 |
| U3 | Phase 2 保护 | `heading_error_deg` 不能替代/绕开已平滑限幅的 `visual_correction_deg` |
| U4 | 缓存时效 | 仅在配置短超时内重用最后有效请求；超时后撤出 |
| U5 | 方向性风险门 | high 不修改 Phase 2 correction；只有有符号视觉证据证明其向中心恢复时才可产生新请求，向外/未知只可在短超时内保留已有最后有效请求 |
| U6 | PX4 ground-alignment 状态机 | 仅 ground+low-speed+PX4 本地授权闸门开启+PX4 healthy 且 wheel model/mapping 已确认时进入 `ALIGNMENT_ACTIVE`；WAIT 为中性 wheel/安全油门，ACTIVE 受配置速度/油门上限约束，任何条件丢失均清 target、恢复中性并退出 |
| U7 | 对准完成 | ROS 侧仅报告 candidate；PX4 连续满足自身稳定计数后才从 `ALIGNMENT_ACTIVE` 原子进入 `THROTTLE_RAMP` |
| U8 | request/status wire contract | PX4 用接收时自身 hrt 对 relative TTL 计时，要求当前 `px4_boot_nonce`，拒绝未知版本、nonce 不匹配、已见/跨-session replay、TTL 无效、本地授权闸门关闭或不兼容语义；status 回显 nonce/session/sequence |
| U9 | 重启与时钟隔离 | ROS/PX4 重启、跨 session replay 和任意 ROS/PX4 单调时钟偏差均不得延长 PX4 request 有效期；PX4 reboot 后捕获的旧 nonce request 必须拒绝，bridge 必须重新 handshake。新 sender session 只可经 local-gate cycle 注册；active session sequence 必须严格超过 high-watermark |
| U9a | 航向来源时效 | 缺失、nonce 不同、过期或未校准的 PX4 heading status 时 Semantic Adapter fail-closed；不得生成 target |
| U10 | schema 去原始角度 | custom MAVLink 和 uORB request schema 不得含 `visual_correction_deg`/`heading_error_deg`；集成 trace 仅显示 adapted target 到达 PX4 |

## 集成测试

| 编号 | 场景 | 证据 |
| --- | --- | --- |
| I1 | PX4 接入点 | build/test 证明 custom MAVLink dialect -> receiver -> uORB -> `ALIGNMENT_ACTIVE` -> 既有 wheel-control 执行链；不使用 nudge/RC override |
| I2 | Phase 2 到 bridge | `/phase2/takeoff_heading_guidance/guidance_command` 被 bridge 消费；Phase 1 topics/adapter 不在依赖图 |
| I3 | PX4 拒绝 | mode/health/authorization 不符时，无转向请求被执行且 bridge 可观测拒绝原因 |
| I4 | 故障退出 | stale、timeout、takeover、mode/local-gate loss、PX4 health loss、速度越界都清除 target、恢复中性 wheel/安全油门并使 visual request 撤出 |
| I5 | launch isolation | Phase 3 launch 不重复启动 vision，不改 baseline/Phase 2 isolated launch |
| I6 | 前轮执行链 | `landing_gear_wheel` 经 Phase 3 airframe/mixer mapping 驱动 `front_steer_joint`；禁止 motion helper 订阅或参与 |
| I7 | truth 缺失 | Gazebo truth topics 不存在或 malformed 时，Camera -> GuidanceCommand -> Semantic Adapter 仍可产生相同有效 request；truth 不被 bridge、MAVLink 或 PX4 acceptance 消费 |
| I8 | 全状态转换 | disabled/WAIT/ACTIVE/ABORTED/THROTTLE_RAMP 的每行按 PRD 转换表验证输出、target 清除、native-ramp 禁止/允许和恢复路径 |

## SITL 场景

| 编号 | 场景 | 通过条件 |
| --- | --- | --- |
| S1 | Ground-truth 对准 | 初始机体航向偏差存在；飞机未离地时，Gazebo 真值夹角进入配置容差并持续配置时长 |
| S2 | 对准后正向交接 | 达到 S1 后视觉输出不再影响请求；PX4 接受交接并进入原生 `THROTTLE_RAMP` 入口，有 request/status/uORB/日志证据；不验证自动起飞完成 |
| S2N | 对准后拒绝 | 在 health/mode/authorization 不符时，PX4 安全拒绝且不进入 `THROTTLE_RAMP` |
| S3 | 视觉闭环 | Camera 到 GuidanceCommand 的真实链驱动 S1，不经 `steer_cmd` 或 motion adapter |
| S4 | 短暂丢帧 | 在短超时内行为符合缓存策略；超时后停止对准/等待或中止 |
| S5 | 高风险方向性仲裁 | 保留 Phase 2 原始 risk/correction；验证边缘向中心恢复获准、向外/未知被拒绝或仅使用短缓存，并记录原因 |
| S6 | 基线回归 | Phase 1 manifest 与 Phase 2 state/guidance/separation tests 全部通过 |

## 可观测性与证据

- 每次请求须记录 request id/version、转换输入/输出、有效期、拒绝/撤出/交接原因；不得记录为 PX4 actuator command。
- 留存 PX4 build SHA、patch diff、参数、PX4 uORB log、ROS topic trace、Gazebo truth trace 和 rosbag/脚本命令。
- 对每个 SITL 场景记录初始偏差、容差、稳定时长、是否离地、状态转换时间线。

## 退出条件

若第 1 步发现无法在不替代 PX4 低层控制器且不采用 virtual RC/Offboard 的条件下安全加入预对准状态，则停止实现；交付源码证据、失败测试和重新规划请求，不能静默退化为视觉门控。
