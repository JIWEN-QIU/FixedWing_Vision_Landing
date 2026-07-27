# Phase 4 执行交接

**项目**：FixedWing_Vision_Landing
**阶段**：Phase 4——Phase 3 视觉地面航向对准向 PX4 原生固定翼起飞的无缝交接
**当前状态**：规划已完成并通过新 Architect 与新 Critic 的独立审批；尚未开始 Phase 4 源代码实现。
**下一工作流**：先执行 `$ultragoal`，再按该目标图使用 `$team` 实施。

## 1. 新对话的首要动作

新对话必须把本文件作为入口，并按下列顺序阅读权威文件。不要重新开展 Deep Interview 或 Ralplan；需求已经澄清、计划已经批准。

1. [Phase 4 权威需求规格](../.omx/specs/deep-interview-phase4-native-handoff-heading.md)
2. [Phase 4 最终 Ralplan 共识与依赖顺序](../.omx/plans/ralplan-consensus-phase4-native-handoff-recovery.md)
3. [Phase 4 PRD / 可实施技术计划](../.omx/plans/prd-phase4-native-handoff-recovery.md)
4. [Phase 4 测试规格](../.omx/plans/test-spec-phase4-native-handoff-recovery.md)
5. [RALPLAN-DR 决策过程](../.omx/drafts/ralplan-phase4-native-handoff-recovery-v1.md)
6. [Phase 3 完成交接](phase3_completion_handoff.md)
7. [SIMULATION_RUNBOOK.md：精确复现基线标准](../SIMULATION_RUNBOOK.md)
8. [现有目标与审计账本](../.omx/ultragoal/goals.json) 及 [ledger](../.omx/ultragoal/ledger.jsonl)

随后启动 `$ultragoal`，将 P4-0 至 P4-3 写成带依赖和停门的目标。只有在目标图获得确认后才启动 `$team`。不得跳过 P4-0 直接实现航向优先级。

## 2. 唯一有效的 Phase 4 计划集

以下是当前唯一可执行的 Phase 4 文件集，统一使用 **`phase4-native-handoff-recovery`** 名称：

| 用途 | 权威文件 |
| --- | --- |
| 需求边界与验收语义 | `.omx/specs/deep-interview-phase4-native-handoff-heading.md` |
| 执行顺序、停门、角色分工 | `.omx/plans/ralplan-consensus-phase4-native-handoff-recovery.md` |
| 技术实施细节 | `.omx/plans/prd-phase4-native-handoff-recovery.md` |
| 单元、集成、SITL 验证 | `.omx/plans/test-spec-phase4-native-handoff-recovery.md` |
| 决策理由、备选方案与预演 | `.omx/drafts/ralplan-phase4-native-handoff-recovery-v1.md` |

本节列出的文件是完整且唯一的 Phase 4 权威计划集；不要以任何其他 Phase 4 规划文件替代它们。

## 3. 项目背景：Phase 1–3 已完成什么

- **Phase 1/2**：建立了冻结的视觉语义与 fail-closed 合同。它们不是 Phase 4 的修改面。
- **Phase 3**：完成地面视觉航向对准到 PX4 接管的安全交接。视觉输出经语义 Adapter、MAVLink Ground Alignment Request，进入 PX4-owned `GroundAlignment` 状态机和现有前轮控制路径。
- Phase 3 的接受边界是 PX4 已拥有 `THROTTLE_RAMP`；视觉与 bridge 在此后不再继续提供控制。Phase 3 不是“已验证原生起飞、航点或降落”。
- 已有 Phase 3 非零初始偏航 SITL 证据：初始误差约 `0.3487 rad`，交接前最终误差约 `0.0397 rad`，满足 `<= 0.046 rad`，并已确认 PX4 handoff state/eligible 与全程 landed。

Phase 4 发现的现象是：Phase 3 交接成功后，视频中的飞机没有按预期进入 PX4 原生固定翼地面滑跑，而是表现为原地垂直“蹦起”。这还没有归因，不能假定它只是一条航向问题。

## 4. Phase 4 的真正目的

Phase 4 的中心不是广泛重新认证 PX4 原生能力，而是修复并证明 **Phase 3 -> PX4 原生能力的交接**：

1. 先复现并明确“原地蹦起”的根因；
2. 用最小修复消除已归因的异常；
3. 对一个有效且已完成的 Phase 3 交接 session，让 PX4 原生 runway takeoff 在其自身起飞阶段使用最终交接航向；
4. PX4 继续自己的原生状态机和 Mission 流程，到最后一个普通 waypoint 作为连续性证据。

如果 QGC `TAKEOFF` waypoint 的几何方位与最终交接航向冲突，必须按**最终交接航向**起飞。该优先级只持续到 PX4 原生 clearance-altitude 边界；其后同一个 PX4 控制周期就恢复 stock Mission bearing/path。

## 5. 绝对边界

- `THROTTLE_RAMP` 之前的视觉对准是已验收 Phase 3，不修改、不重开。
- 交接后 PX4 是唯一飞控所有者。不得让视觉、ROS observer、Gazebo 或其他外部组件继续控制航向、油门、姿态、任务或模式。
- 禁止 Offboard、MAVROS 控制、virtual RC、`MANUAL_CONTROL`、PWM/RC override、Gazebo 真值控制、自动 QGC 上传/Arm/Mission 操作。
- QGC 仅为人工 SITL 夹具：操作者手动 Arm 和切 Mission；失败后操作者手动 Hold。
- 不改变无有效 Phase 3 completed-handoff session 时的普通 PX4 AUTO_MISSION 行为：TAKEOFF 几何方位仍优先，当前 yaw 仍为 fallback。
- `LAND` 可以位于 QGC Mission 内，但最后普通 waypoint 达成后立即停止 Phase 4 计分；降落、触地、视觉辅助降落均不属于本阶段。
- 保持 Phase 1/2 合同和 Phase 3 已接受边界；保护既有未提交工作区修改和审计历史。

## 6. 精确复现基线

新对话在任何 P4-0 操作前，必须先阅读并遵循 [SIMULATION_RUNBOOK.md](../SIMULATION_RUNBOOK.md)。该文件是 Phase 3 SITL 启动、QGC 人工夹具、oracle、正常停止方式和故障处置的**基线标准**；本交接文档不取代它。

P4-0 必须使用其中的下列固定启动命令，不能换成其他 launch 或省略非零 yaw 参数：

```bash
roslaunch --wait bringup phase3_ground_alignment_sitl.launch \
  gui:=true \
  calibrated_yaw_sign:=-1 \
  spawn_x:=0.0 \
  spawn_y:=1.0 \
  spawn_z:=0.2 \
  spawn_yaw_rad:=0.35
```

相关隔离基线为：`phase3_steerable_plane`、PX4 airframe `22000_gazebo-classic_phase3_steerable_plane`、world `phase3_grass_runway_3m.world`。使用现有只读 Phase 3 oracle 确认 valid `THROTTLE_RAMP` handoff；QGC 操作必须保持人工。

## 7. 已批准的实施顺序与硬停门

### P4-0：复现、采证与根因归类

先加入并验证纯诊断、无控制作用的证据链：

- `MavlinkInterface` 对每条 HIL actuator 消息，在单一锁内保存不可变 `ActuatorSnapshot {hrt_us, receive_seq, armed, raw_controls}`；禁止把不同消息的 armed 与 controls 混配。
- `GazeboMavlinkInterface` 对新 sequence 去重，记录同一消息的 PX4 HRT、Gazebo `World::SimTime`、应用分支和真实 `SetForce`/`SetPosition` 值；另发仅诊断的已应用 sequence transport trace。
- 被动 `phase3_execution_trace` 插件只订阅上述诊断 topic，在 `WorldUpdateEnd` / post-physics 读取实际关节和机体运动；它不订阅控制命令、不写 joint。
- ULog 需有明确 20 ms 注册的 `ground_alignment_status`、`actuator_outputs_sim`、Phase 4 bearing diagnostic、`fixed_wing_runway_control` 等。required topics 必须 >=50 Hz，handoff 窗口内 gap 不得超过 40 ms。
- 同一 run、同一 PX4 boot/Gazebo model 下，先采集至少三个同一消息的 PX4-HRT/Gazebo-sim 双时钟锚点，校准 `sim=a*hrt+b`；不合格即 `insufficient_evidence`。

允许的归因类别：`handoff_lifecycle`、`native_longitudinal_or_parameter`、`native_lateral_heading`、`actuator_application_or_execution`、`sim_physics_or_model`、`insufficient_evidence`。只有完整的 “PX4 output -> applied command -> post-physics execution -> base motion” 校准链才能归因 `sim_physics_or_model`。

**硬停门**：若 P4-0 结果是 `insufficient_evidence`，只能补最小的只读可观测性并重跑。禁止开始 P4-1 行为修复或 P4-2 航向优先级。

### P4-1：只修复已归因的异常

根因决定唯一最小修复面：handoff lifecycle、PX4 native setup/parameter、lateral heading、actuator mapping/application/control-type，或隔离模型物理。以同一 fixture 证明 bounce signature 消失，且实际离地前已有持续原生前向地面运动。不能用 P4-2 航向优先级来掩盖未修好的 bounce。

### P4-2：PX4 内部交接航向优先级

只有 P4-1 通过后才做：

- 在 PX4 `GroundAlignment` 的稳定 `Active -> ThrottleRamp` transition，验证后只写一次 completed-handoff latch：实际 `vehicle_heading_rad_ned`、boot nonce、accepted sender session ID、sequence 与 PX4 timestamp。不是已被清除的视觉 target。
- 所有真实 reset entry 都必须清空 latch：arming edge、两个 disarmed auto-takeoff path、非 auto-takeoff control cycle。
- **仅**在 `FixedWingModeManager::control_auto_takeoff()` 中调用 `RunwayTakeoff::update()` 后执行 bearing selector；不要修改 `control_auto_takeoff_no_nav()`。
- post-update state 为 `THROTTLE_RAMP`、`CLAMPED_TO_RUNWAY`、`CLIMBOUT`（0/1/2）且 latch 有效时，选择 latch 的 handoff yaw；否则保留现有 stock AUTO_MISSION 几何 bearing/yaw fallback。
- `update()` 第一次产生 `FLYING`（3）时，同一控制周期恢复 stock Mission bearing/path。
- 增加只观察、PX4-only 的 versioned uORB/ULog diagnostic，记录 selected bearing/source、post-update state、latch validity/identity/timestamp；它绝不可影响控制路径。

### P4-3：回归和最终验收

执行 no-handoff、matching TAKEOFF、conflicting TAKEOFF 三种 fixture。有效交接且 TAKEOFF 冲突时，直到 clearance altitude 前实测航向与 handoff yaw 差值 `<= 0.046 rad`；状态顺序正常；第一个 `FLYING` 诊断样本证明 stock source。随后仅验证 `MissionResult.seq_reached` 到最后普通 waypoint；此后 LAND 全部忽略。

## 8. 推荐的 Ultragoal / Team 划分

`$ultragoal` 应建立以下依赖：

1. G-P4-0A：冻结复现 fixture、manifest、bounce signature 与 recorder/reducer；
2. G-P4-0B：PX4/Gazebo 诊断、logger、构建与无控制边验证；
3. G-P4-0C：运行、时钟标定、归类报告；此项为 P4-1 的硬依赖；
4. G-P4-1：仅按 P4-0 类别做最小修复和同 fixture 回归；
5. G-P4-2：latch、post-update selector、uORB diagnostic、编译型 PX4 component tests；
6. G-P4-3：完整回归、SITL evidence、Phase 1–3 non-regression；
7. G-P4-review：code-reviewer + fresh architect 终审。

进入 `$team` 后可将 P4-0 的 recorder/reducer 与诊断实现准备分给不重叠 lanes，但不得并行实施 P4-1/P4-2。严格依赖：`P4-0 -> P4-1 -> P4-2 -> P4-3 -> review`。

## 9. 新对话可直接使用的启动提示

```text
请从 docs/phase4_execution_handoff.md 开始继续 FixedWing_Vision_Landing 的 Phase 4。
先完整阅读该交接文档列出的现行 phase4-native-handoff-recovery 权威文件；在执行任何 SITL 前，必须阅读并遵循 SIMULATION_RUNBOOK.md，它是精确复现基线标准。
只使用交接文档列出的完整权威文件集；不要以任何其他 Phase 4 规划文件替代它们。
当前下一步是 $ultragoal：将 P4-0 -> P4-1 -> P4-2 -> P4-3 -> review 建成带硬停门的目标图；之后才用 $team 实施。
保持 Phase 3 冻结边界、精确 Phase3 launch、人工 QGC fixture，以及所有禁止外部控制的约束。
```

## 10. 当前交接结论

当前计划不是“先假定 PX4 原生能力正常，再调航向”。它先解释并修复真实交接异常，再以最小的 PX4 内部 session-scoped bearing 选择确保原生起飞线延续 Phase 3 最终航向。该次计划已经完成 fresh Architect -> fresh Critic 审批；下一个对话应执行，不应重新规划。
