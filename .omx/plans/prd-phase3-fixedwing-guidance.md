# Ralplan PRD：Phase 3 Fixed-Wing GuidanceCommand 执行集成

## 规划边界

输入规格：`.omx/specs/deep-interview-phase3-fixedwing-guidancecommand-px4-integration.md`。

交付一个离地前、低速的 PX4 地面对准子阶段：冻结的 Phase 2 `GuidanceCommand` 经 `px4_interface` 内部的 Semantic Adapter 变成独立的 PX4 Ground Alignment Request；PX4 内部最小扩展仅在已授权、地面、低速且请求未超时时运行。达到对准条件后，视觉退出，PX4 原生自动起飞按其既有逻辑接管。

本计划不实现或调试原生自动起飞，不使用 virtual RC、Offboard、PWM、RC override、Gazebo motion adapter，也不包含 QGC 任务启动、任务拦截或航线恢复。QGC 相关流程是后续阶段议题。

## 已证实的本地事实

- Phase 2 发布 JSON `GuidanceCommand`，其 `visual_correction_deg` 是有界、平滑后的 image/runway-relative 建议；`heading_error_deg` 是诊断上下文。[`takeoff_heading_guidance.py:39-46,220-239`](../../ros_ws/src/fixedwing_visual_guidance/scripts/takeoff_heading_guidance.py)
- Phase 2 明确未选择 PX4/MAVROS topic、模式、setpoint 或 frame。[`phase2_takeoff_heading_guidance_contract.md:95-97`](../../docs/phase2_takeoff_heading_guidance_contract.md)
- 当前 PX4 runway takeoff 的状态起始于 `THROTTLE_RAMP`，随后是 `CLAMPED_TO_RUNWAY`；它不是预对准状态机。[`RunwayTakeoff.h:56-63,161`](../../PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/RunwayTakeoff.h)
- `FixedWingModeManager` 发布 `fixed_wing_runway_control`，其中现有 nudge 值来自摇杆 yaw；`FixedwingAttitudeControl` 只在 auto、近期 runway-control 和 `FW_W_EN` 条件下启用 wheel controller。[`FixedWingModeManager.cpp:1110-1189`](../../PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.cpp)；[`FixedwingAttitudeControl.cpp:359-400`](../../PX4-Autopilot/src/modules/fw_att_control/FixedwingAttitudeControl.cpp)

## RALPLAN-DR（短模式）

### 原则

1. Phase 2 是只读视觉语义边界；不得把 image-relative 度数直通 PX4。
2. PX4 持有最终模式、健康、执行机构、退出与起飞控制权。
3. 对准扩展必须是显式、短时、低速、可撤出的 PX4 内部状态，而非外部控制器。
4. 先隔离验证执行链，再验证视觉闭环；Gazebo truth 不得成为运行/实机依赖。

### 决策驱动

1. 实际地面对准必须发生在离地前。
2. 不牺牲 PX4 控制权或 Phase 2 契约。
3. PX4 patch 应最小、版本可审计、可由 SITL 证明。

### 可行选项

| 选项 | 优点 | 缺点 | 结论 |
| --- | --- | --- | --- |
| A. PX4 内部 Ground Alignment 子状态（选择） | 保留 PX4 状态机与 wheel controller；可定义明确撤出条件；实机迁移边界清楚 | 需要维护最小 PX4 patch，并先证明安全接入点 | 采用 |
| B. virtual RC / `MANUAL_CONTROL` yaw | 实现快；可进入既有 nudge 输入面 | 自动程序模拟人工输入，非正式自主航向接口；语义和失效责任不清 | 排除 |
| C. Fixed-wing Offboard | 公开 transport 可用 | 是持续外部控制权，且非 wheel-heading API | 排除 |

## ADR

### Decision

选择 A：在当前 PX4 checkout 中新增一个最小、受状态机监管的 Ground Alignment 子状态/接口。`px4_interface` 只产生经过语义转换和时效约束的 Ground Alignment Request；PX4 决定接受、执行、撤出和交接。

### Drivers

实际低速对准；PX4 最终控制权；冻结的 Phase 2 语义；实机迁移可审计性。

### Alternatives considered

virtual RC 和 Offboard，如上表；均不满足正式架构约束。

### Why chosen

本地源码已证明 PX4 拥有 runway-control 到 wheel-controller 的控制链；最小内部扩展可在其上定义新的、受限的预对准状态，而不把视觉角度伪装成摇杆或直接执行器命令。

### Consequences

必须维护并验证 PX4 patch；在写实现前必须确认状态机挂接点、uORB 请求类型/仲裁、前轮模型参数、arm/mode/health 退出语义。任何发现若要求替换低层控制器，则停止并回到架构决策。

### Follow-ups

QGC 任务启动与任务恢复后续单独规格化；不作为本 Phase 3 的完成条件。

## 冻结的状态机与通信形状

### PX4 状态机

在 `RunwayTakeoff::THROTTLE_RAMP` 之前加入受 `FixedWingModeManager/RunwayTakeoff` 唯一拥有的 `ALIGNMENT_DISABLED -> ALIGNMENT_WAIT -> ALIGNMENT_ACTIVE -> ALIGNMENT_ABORTED` 子阶段。只有 PX4 可从 `ALIGNMENT_ACTIVE` 原子转换到 `THROTTLE_RAMP`；这是唯一正向交接。进入需同时满足：PX4 本地授权闸门已显式开启、on-ground、低速、健康、可转向前轮能力已验证、请求新鲜。该本地闸门默认关闭，可被 PX4 参数/状态立即撤销；request 的 `requested_authorization` 仅是意图，绝不是授权来源。

`ALIGNMENT_WAIT` 强制中性 wheel target 与配置的零/安全油门，且不消费可执行目标。`ALIGNMENT_ACTIVE` 只在低于配置速度上限时消费已接受 request，输出受配置油门上限和现有 PX4 wheel path 限制的目标。任何 timeout、health/mode/local-gate 丢失、operator takeover、速度越界或拒绝均立即清除内部 target、恢复中性输出，并退出到 PX4 定义的安全状态，绝不进入 `THROTTLE_RAMP`。

`px4_interface` 可以在请求中报告 visual-aligned candidate 和证据；PX4 仍以自身 freshness、ground、speed、health、授权及稳定计数决定 aligned 转换。它不能由 ROS 一侧单独宣布完成。

### 请求与状态 transport

选择 **项目自定义 MAVLink dialect 的高层 request/status 对 + PX4 uORB 内部主题** 作为唯一实施候选：ROS1 `px4_interface` 通过专用 MAVLink client/dialect 发送 `GROUND_ALIGNMENT_REQUEST`，PX4 MAVLink receiver 把它转为仅由内部 Ground Alignment 模块消费的 uORB request；PX4 以 `GROUND_ALIGNMENT_STATUS` 回传 ACK/reject、状态和撤出原因。不得将该路径实现为 MAVROS 通用 setpoint、virtual RC 或 actuator 消息。

PX4 在本地授权闸门开启后先发布每次 boot 唯一的 `px4_boot_nonce` 与其 `vehicle_heading_rad_ned`、PX4 hrt timestamp；bridge 必须经 status handshake 取得该 nonce，所有 request 都回显它。每个新 `sender_session_id` 必须先注册；PX4 每次 boot 只接受一个 active sender session，替换它需要显式 local-gate cycle，且会清除 target/replay window。active session 的 sequence 必须严格大于 high-watermark，任何相等、倒退或旧 session request 都拒绝。

请求最少字段：schema/version、px4_boot_nonce、sender_session_id、sequence、relative_ttl、requested_authorization、semantic reference/sign declaration、PX4 heading status timestamp、**`target_ground_heading_rad_ned`**、visual-aligned candidate、risk level、diagnostic reason。它不得携带 `visual_correction_deg` 或 `heading_error_deg` 原始字段。Semantic Adapter 只在同一 nonce 的 PX4 heading status 未超过配置最大年龄时计算 `target_ground_heading_rad_ned = wrap_pi(psi_px4_ned + sigma * deg2rad(visual_correction_deg))`；`sigma` 是由已验证 camera-to-body yaw installation 与 PX4 NED yaw convention 得出的校准 `+1/-1`，未验证即 fail-closed。结果规范化到 `(-pi, pi]`；PX4 同时验证回显 heading timestamp 的新鲜度。正负、零和 Phase 2 最大限幅边界必须有固定测试向量。

`relative_ttl` 从 PX4 收到 request 时按自身 `hrt` 起算，绝不比较 ROS 与 PX4 的独立单调时钟。PX4 必须拒绝 nonce 不匹配、未知版本、已见 session/sequence、跨 session replay、无/过小 TTL、未开启本地授权闸门或不兼容语义。PX4 reboot 会生成新 nonce 并清空 replay window；bridge 收到新 nonce 后必须重新 handshake、生成新 sender session，旧 nonce 的任何捕获 request 都拒绝。状态最少字段：ack/reject、PX4 timestamp、px4_boot_nonce、state、reason、accepted session/sequence、handoff eligibility。实现前应先在当前 PX4 MAVLink dialect/receiver 代码中验证消息生成、路由和 uORB owner；若该 checkout 不支持安全的自定义 dialect 路径，停止而非退化。

### 高边缘风险真值表

本节的原始 high-risk 规则已由第 165–172 行的用户批准修订替代：只有稳定、有符号的视觉语义证明 correction 指向跑道中心时，high 才可产生新 request；否则只可在短超时内保留最后有效 request。`none/caution/unknown` 可产生请求，但仍需普通可用性与 PX4 接受条件。此规则只消费 Phase 2 上下文，不修改 correction 的值、符号、目标或可用性。

### 可测试状态转换表

| 事件/状态 | 目的状态 | wheel 输出 | throttle 输出 | target | 是否允许 `THROTTLE_RAMP` | 操作者恢复 |
| --- | --- | --- | --- | --- | --- |
| local gate disabled | `ALIGNMENT_DISABLED` | 中性 | 安全零值 | 清除 | 否 | 明确开启 PX4 local gate 后转 WAIT |
| `ALIGNMENT_WAIT` | `ALIGNMENT_WAIT` | 中性 | 安全零值 | 清除 | 否 | 提供新鲜、已握手 request 且本地条件满足才进 ACTIVE |
| `ALIGNMENT_ACTIVE` | `ALIGNMENT_ACTIVE` | 仅既有 PX4 wheel path，受 heading/速率限制 | 不超过配置上限 | 仅接受的 adapted target | 否 | operator takeover 转 ABORTED |
| request timeout/reject/速度越界 | `ALIGNMENT_ABORTED` | 中性 | 安全零值 | 清除 | 否 | local-gate cycle 后回 WAIT |
| health/mode/local-gate loss 或 operator takeover | `ALIGNMENT_DISABLED` | 中性 | 安全零值 | 清除 | 否 | 恢复 PX4 预飞条件后显式重新开启 local gate |
| PX4 accepted aligned | `THROTTLE_RAMP` | 交给原生路径 | 交给原生路径 | 清除视觉 target | 是，唯一正向转换 | 不在 Phase 3 范围内 |

## 实施计划

1. **冻结基线与硬前置勘测。** 记录 PX4 checkout SHA、vehicle model、`RWTO_TKOFF`/`FW_W_EN` 和当前 launch；追踪 `FixedWingModeManager -> fixed_wing_runway_control -> FixedwingAttitudeControl -> landing_gear_wheel` 的全部发布/订阅与飞控状态前置条件。新建、仅供 Phase 3 使用的 `ros_ws/src/fixedwing_sim/models/phase3_steerable_plane/` SDF/model config（包含命名的 `front_steer_joint`）和 `PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/` 中对应 Phase 3 airframe/mixer mapping，使 `landing_gear_wheel.normalized_wheel_setpoint` 可测地驱动该 joint；更新仅限 Phase 3 launch 选用它。现有 `models/plane/plane.sdf`、baseline model 和 motion helper 不可改作替代。输出“可接入/不可接入”结论。若现有链无法在起飞前安全容纳子状态或模型不能由 PX4 转向，停止实施并产生重新规划证据。
2. **定义跨边界请求契约。** 在 `px4_interface` 中定义 Semantic Adapter 的纯模型及 `PX4GroundAlignmentRequest`：版本、available、请求有效期、方向/参考声明、限制、诊断和撤出原因。明确 `visual_correction_deg` 为输入，`heading_error_deg` 仅审计；不得变更 Phase 2 JSON schema。
3. **实现 PX4 最小内部状态机与 transport。** 以第 1 步证明的接入点为准，添加 `ALIGNMENT_WAIT/ACTIVE`、Ground Alignment uORB request/status 和 MAVLink dialect/receiver 映射；复用 PX4 既有 wheel/execution/safety路径，不添加外部 actuator 或 virtual-RC 路径。只有 PX4 可在所有状态条件满足后从 ACTIVE 原子进入 `THROTTLE_RAMP`；定义 reject、timeout、mode/health loss、operator takeover 和 aligned 的退出转换。
4. **实现 ROS 侧桥接与配置。** 扩展 `ros_ws/src/px4_interface`（当前占位）来订阅 Phase 2 command、执行 Semantic Adapter、限时缓存、高风险真值表和授权意图预检；用冻结的 custom MAVLink request/status 对提交/观测，发布可观测状态，不选择或修改 Phase 2 topic 语义。PX4 本地授权闸门仍是唯一授权权威。
5. **接线与统一 SITL bringup。** 新增单一 Phase 3 launch/script，启动既有视觉/Phase 2、PX4 SITL、通信桥和 `px4_interface`；保留 `align_baseline.launch` 与 `phase2_takeoff_heading_guidance.launch` 不变，避免重复 vision ownership。
6. **Ground-truth 控制链验证。** 用 Gazebo ground truth 仅在测试中量化机体与跑道航向差；证明 PX4 内部状态实际引起地面对准、达到可配置容差/稳定时长，并由 PX4 接受后进入原生 `THROTTLE_RAMP` 入口。拒绝是独立负向场景，不得算成功。不得将 ground truth 接入运行控制请求或测试原生起飞完成。
7. **完整视觉闭环与失效验证。** 使用真实 `Camera -> runway_vision -> GuidanceCommand` 输入，证明不经 `steer_cmd`/adapter；覆盖无效、过期、短时最后建议、超时、high-risk 冲突、PX4 拒绝和接管。
8. **回归与发布证据。** 运行 Phase 2 contract/separation tests、Phase 1 manifest、PX4 build/target tests、ROS build、launch smoke 与 diff checks；记录 patch SHA、参数、日志/rosbag 和明确的实机迁移限制。

## 完成标准

所有 test-spec 验收项通过；Phase 1/2 基线保持；PX4 内部接入点已由源码和 SITL 证明；视觉语义从未直通 PX4；QGC 相关功能未被暗中纳入。

## 风险与缓解

| 风险 | 缓解 |
| --- | --- |
| 现有 runway 状态机只能在起飞后工作 | 第 1 步为强制 stop gate；不以虚拟 RC 兜底 |
| 图像符号/参考映射反向 | Semantic Adapter 纯单元测试、正负场景与地面真值观测 |
| 视觉失效导致历史命令持续 | 可配置短超时；超时发布撤出请求并由 PX4 决定安全状态 |
| 工作区脏导致回归污染 | 不重置用户变更；新增 Phase 3 变更单独审计，复跑 manifest/contract |

## 后续执行建议

### Available-Agent-Types Roster

- `architect`（高）：PX4 状态机、协议边界和 stop-gate 审查。
- `executor`（中）：PX4 内部模块/消息、ROS bridge、SITL launch 的受限实现。
- `test-engineer`（中）：unit/integration/SITL harness、真值 oracle 和失效场景。
- `verifier`（高）：独立复核协议、基线隔离、构建和现场证据。
- `code-reviewer`（高）：最终跨 PX4/ROS/SDF review。
- `researcher`（高）：仅在 PX4 版本/API 未确定时核对上游资料。

### Follow-up Staffing Guidance

默认用 `$ultragoal` 将以上八步转为耐久目标；前 1-3 步强依赖且应顺序执行。之后可用 `$team` 配合 `$ultragoal`：一条 PX4 内部状态机/MAVLink/uORB lane（executor，中，受 architect 高审查），一条 ROS Semantic Adapter lane（executor，中），一条 steerable-model/SITL/test lane（test-engineer，中）；verifier（高）收集 checkpoint 证据。`$ralph` 仅在用户明确需要单 owner 持续修复时作为备选。

### Team Launch Hints and Verification Path

```text
$ultragoal create-goals --brief-file .omx/plans/prd-phase3-fixedwing-guidance.md
$team .omx/plans/prd-phase3-fixedwing-guidance.md
```

Team 结束前必须证明：第 1 步 stop-gate、custom MAVLink 到 uORB trace、Phase3 wheel 到 `front_steer_joint` trace、状态表逐行测试、truth-unavailable 测试、Phase 1 manifest 与 Phase 2 contract/separation 回归。Ultragoal 只在 verifier 收齐这些证据后把故事 checkpoint 为完成。

### Goal-Mode Follow-up Suggestions

- `$ultragoal`：默认耐久执行与顺序检查点。
- `$team` + `$ultragoal`：模型、PX4、ROS 和测试可安全并行时的推荐组合。
- `$autoresearch-goal`：不适用；本任务是实施计划，不是研究交付。
- `$performance-goal`：不适用；没有性能优化 evaluator。
- `$ralph`：仅显式选择的单 owner 持续验证/修复备选。

## Ralplan 改进记录

- Architect 第一轮要求冻结 pre-`THROTTLE_RAMP` 状态、真实 transport、前轮前置、正负交接和 high-risk 规则；已吸收。
- Architect 第二轮要求 PX4 本地授权、相对 TTL 与中性输出不变量；已吸收。
- Critic 要求 boot nonce/重放防护、明确 Phase 3 steerable plane/mapping、转换表、无原始视觉角度 schema 和 truth-unavailable 负测；已吸收。
- 最终 Architect APPROVE，最终 Critic APPROVE。

## 实施修订（2026-07-23，用户明确批准）

高边缘风险表改为方向性安全门：只有视觉语义已证明 correction 指向跑道中心时，
才可生成新的 high-risk request；否则保留原短超时缓存/撤出规则。为避免把原始
横向视觉量传入 PX4，Phase 2 只增加布尔 `edge_recovery_authorized`，Semantic
Adapter 将其随风险枚举传给 PX4，PX4 state machine 再次拒绝 high 且未授权的
request。该修订不改变 correction 的值、符号、目标或可用性，也不引入 Gazebo
ground truth、RC、Offboard 或外部执行器路径。
