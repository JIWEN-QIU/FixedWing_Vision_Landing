# Phase 3：Fixed-Wing GuidanceCommand 执行集成规格

## 元数据

| 字段 | 值 |
| --- | --- |
| 访谈档位 | standard |
| 上下文 | brownfield |
| 轮次 | 7 |
| 最终歧义 | 7%（阈值 20%） |
| 上下文快照 | `.omx/context/phase3-fixedwing-guidancecommand-px4-integration-20260719T112332Z.md` |
| 访谈记录 | `.omx/interviews/phase3-fixedwing-guidancecommand-px4-integration-20260719T124513Z.md` |

## 意图与目标

在不改变已冻结 Phase 2 视觉引导契约的前提下，让固定翼飞机在离地前、低速地面阶段实际完成跑道航向对准。对准完成后，视觉辅助必须退出，并把后续流程交给 PX4 原生自动起飞。

Phase 3 的责任在完成安全交接时结束。实机自动起飞的完整执行由原生 PX4-Autopilot 负责；本阶段不重新设计、调参、调试或验收其自动起飞控制逻辑。

目标链路：

```text
Camera -> runway_vision -> RunwayState -> Takeoff Heading Guidance
       -> GuidanceCommand -> px4_interface / Semantic Adapter
       -> PX4 Ground Alignment Request -> PX4 Ground Alignment
       -> aligned -> visual disengage -> PX4 native autonomous takeoff
```

## 范围

- 新增 `px4_interface`：消费冻结的 `/phase2/takeoff_heading_guidance/guidance_command`，解析和验证 `GuidanceCommand`，实施已批准的可用性、短超时、授权与撤出规则。
- `px4_interface` 内的 **Semantic Adapter** 负责将已验证的 image/runway-relative `GuidanceCommand` 转换为独立的 `PX4 Ground Alignment Request`；它必须定义并测试单位、符号、坐标/跑道参考、车辆朝向与限制。该转换不得修改或反向解释 Phase 2 contract，也不得把视觉角度数值直接当作 PX4 命令。
- `visual_correction_deg` 是语义转换的主要输入；`heading_error_deg` 仅用于诊断、审计和一致性检查，不能绕过 Phase 2 已批准的限幅与平滑。
- 在 PX4 中设计最小、受 PX4 状态机监管的固定翼地面对准扩展。它仅在地面、低速、已授权且未超时的对准子阶段工作；PX4 保持健康检查、状态管理、执行机构、轮控、退出和起飞流程的控制权。
- 对准准备就绪由 `px4_interface` 评估；PX4 对交接到原生自动起飞具有最终接受或拒绝权。
- 建立完整但可维护的 Phase 3 SITL bringup；保留 Phase 1 baseline 和 Phase 2 isolated launch 的独立用途。

## 明确非目标

- 不修改 `runway_vision`、`RunwayState`、Takeoff Heading Guidance 或 `GuidanceCommand` contract。
- 不将 `steer_cmd`、`runway_ground_motion_assist` 或 Gazebo motion adapter 放入 Phase 3 主执行路径。
- 不输出 PWM、直接舵面命令、RC channel override，或自定义/替换 PX4 的低层固定翼控制器。
- 不将虚拟 RC / `MANUAL_CONTROL` 作为正式自主架构。
- 不做 landing alignment、flare 或 touchdown。
- 不重新设计、调参或调试 PX4 原生自动起飞；仅验证对准完成后交接请求是否被 PX4 安全接受或拒绝。
- 不预先固定 MAVROS topic、PX4 mode、setpoint 类型或坐标变换；这些必须由后续 PX4 版本与控制链分析确定。

## 决策边界

- OMX/后续计划可决定 PX4 内部扩展的最小接入点、内部消息与参数、精确状态机实现、MAVROS 传输细节、容差/稳定时长/短超时的初始标定和 launch 结构，但必须满足本规格的边界。
- PX4 最终裁决模式、健康、解锁、起飞条件和任何退出；`px4_interface` 不得强制 PX4 转换状态。
- 当 `GuidanceCommand` 不可用、过期或有 `high` 边缘风险冲突时，允许在可配置短超时内继续使用最后一次有效建议；超时后必须停止对准并等待或中止。不得无限期缓存。
- 高边缘风险与向外建议的仲裁在 Phase 3，不反向改变 Phase 2 `GuidanceCommand` 的内容或可用性。

## 可验证验收标准

### 1. Ground-truth alignment validation（SITL 控制链隔离）

- 在飞机未离地时，使用 Gazebo ground truth 测得的机体航向与跑道方向夹角，验证 PX4 Ground Alignment 的实际转向效果。
- 角度容差与连续稳定时长必须配置化，并由 SITL 标定；达到条件后视觉撤出，PX4 允许/接受交接并完成原生自动起飞。
- 该 ground truth 仅用于 SITL 控制链、状态转换和安全退化的验收，不得成为运行时或实机依赖。

### 2. Vision-guided alignment validation（完整闭环）

- 输入必须来自 `Camera -> runway_vision -> GuidanceCommand`；`px4_interface` 必须经 Semantic Adapter 把 `visual_correction_deg` 转换为独立的 PX4 Ground Alignment Request，严禁将 image-relative degree 数值直接送入 PX4。
- 验证飞机在离地前实际对准；确认 `GuidanceCommand` 不通过 `steer_cmd` 或 Gazebo adapter 执行。
- 验证短暂失效时的最后建议短超时、超时撤出、PX4 拒绝交接、操作/模式接管和高边缘风险冲突行为。

### 3. Real-deployment readiness（架构证据）

- 运行链不得依赖 Gazebo truth；对准输入只可来自视觉估计。
- 文档化 PX4 版本/patch 边界、消息语义、坐标/符号映射、车辆前轮能力假设、参数、失效策略和操作者接管。
- 此项是迁移就绪证据，不宣称在 Phase 3 已完成实机飞行验证。

## Brownfield 事实与术语

- Phase 2 合同将 `GuidanceCommand` 定义为 image/runway-relative、带符号 degrees 的视觉建议，不是 body/world/PX4/MAVROS/actuator command。`lateral_edge_risk` 是下游仲裁上下文。
- 当前 `px4_interface` 只是占位包，尚无执行代码或 MAVROS launch。
- Phase 1 是 manifest-backed regression baseline；现有工作区包含用户的未提交 Phase 1/2 变更和生成物，规划/实现不得重置或误纳入 Phase 3 diff。
- PX4 v1.17 官方文档显示原生 runway takeoff 假设已对准；固定翼 Offboard 与 virtual joystick 都不是被选定的正式路线。后续计划必须在本 checkout 对应的 PX4 版本/源码上重新验证所选内部接入点。

## 风险与待规划项

- 内部 PX4 扩展的版本维护成本与上游兼容性。
- 车辆模型是否具备能被 PX4 runway-takeoff 控制的转向前轮及必需参数。
- 图像相对 correction 到 PX4 所需语义的精确变换，必须在 Phase 3 定义并测试，不能追溯修改 Phase 2。
- 统一启动入口的进程管理、PX4 SITL/MAVROS 启动顺序及失败清理。

## 实施修订（2026-07-23，用户明确批准）

原先“`high` 一律不得产生新请求”的前提被现场安全需求取代：风险门的目的
是阻止飞机在跑道边缘继续向外转向，而不是阻止它从边缘向跑道中心恢复。
`GuidanceCommand` 保持原有 image-relative correction 的数值、可用性和符号，
仅新增 fail-closed 的布尔语义 `edge_recovery_authorized`。它只在有新鲜、稳定、
有符号的横向视觉证据，且该 correction 指向跑道中心时为真。无证据、零值、
错误类型或向外 correction 均为假；高风险且为假时仍只可在短超时内保留最后
一次完全相同的有效请求。跨越 PX4 边界的仍是 `target_ground_heading_rad_ned`、
风险枚举和该布尔授权；不传递横向误差、`visual_correction_deg` 或
`heading_error_deg`。PX4 对该授权再次执行本地拒绝。

## 压力测试结论

短暂视觉失效不能导致无限期执行历史建议；因此采用短时缓存和超时撤出。外部研究还确认没有可直接复用的公开 PX4 高层地面航向目标接口；用户明确选择最小 PX4 内部扩展，以满足“实际对准”而不把虚拟 RC 升格为正式架构。

## 推荐执行桥

推荐 `$ralplan`：该任务需要针对 PX4 内部接入点、状态机边界、SITL 验证和真实迁移风险做架构/测试形状审查。通过后使用 `$ultragoal` 建立耐久的分阶段实施与验证目标。此规格不授权直接实现。
