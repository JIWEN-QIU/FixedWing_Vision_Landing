# Phase 4 运行时交接（2026-07-27 更新）

> 这是 `docs/phase4_execution_handoff.md` 的运行时补充 v2，取代早前版本。记录已执行的实际状态、根因迭代路径、当前 SDF 改动集合和下一步。

## 给新对话的启动约束

1. 仅使用 `$ultragoal`；禁止 `$team`、`omx team`、tmux Team preflight、`omx --madmax`；除非用户明确允许，勿启动子智能体。
2. 先完整阅读 `docs/phase4_execution_handoff.md` 列出的现行 `phase4-native-handoff-recovery` 权威文件。**绝不**读取或引用已删除的 `phase4-native-mission-continuity` 计划。
3. `.omx/ultragoal/goals.json` 与 `.omx/ultragoal/ledger.jsonl` 是唯一 durable 执行图。先对账。
4. 若要执行任何 SITL，必须先完整阅读并严格遵循 `SIMULATION_RUNBOOK.md`。**用户人工启动仿真、上传 Mission、Arm、切 Mission，并在失败后手动 Hold；Codex 只分析日志/轨迹。**
5. 保持 Phase 3 冻结边界：控制止于 PX4-owned `THROTTLE_RAMP`。禁止 Offboard、MAVROS 控制、虚拟 RC、`MANUAL_CONTROL`、PWM/RC override、Gazebo truth control、自动 QGC 操作。

## 宏观目标与验收边界

Phase 4 要修复并证明 Phase 3 视觉地面航向对准到 PX4 原生固定翼起飞的连续交接：

- 已完成的 Phase 3 交接后，PX4 原生起飞必须正常沿地面滑跑、离地。
- 在有效 completed-handoff session 且 TAKEOFF 几何方位冲突时，PX4 在 `THROTTLE_RAMP`/`CLAMPED_TO_RUNWAY`/`CLIMBOUT`（0/1/2）使用实际交接 yaw；首次 `FLYING` cycle 恢复 stock Mission bearing。
- P4-3 最终需完成 no-handoff、matching-TAKEOFF、conflicting-TAKEOFF fixture，离地前航向误差 `<= 0.046 rad`，并仅验收到最后一个普通 waypoint 的 `MissionResult.seq_reached`。`LAND`/touchdown 不计入 Phase 4。

## 当前 durable 状态（必须以文件实时复核）

| Goal | 状态 | 说明 |
| --- | --- | --- |
| G001 P4-0A | complete | fixture/read-only evidence |
| G002 P4-0B | complete | PX4/Gazebo diagnostic chain |
| G003 P4-0C | complete | 已完成校准分类 |
| G004 P4-1 | complete | handoff wheel_steering_neutral 修复 |
| G005 P4-2 | complete | PX4 内部 session-scoped handoff bearing |
| G006 P4-3 | **failed** | 回归验收未通过 |
| G007 review | pending | 仅能在 G006 complete 后进入 |

## 根因排查迭代路径

### 原始现象
Phase 3 交接成功后 ~1.25s，后轮离地、前轮变支点、飞机前翻。

### 排查过程（按时间顺序）

1. **CG 后移 (-0.05) + 小轮**：CG 对齐机翼 CP→消除翼升力俯仰力矩。Phase 3 对准破坏（CG 后移导致前轮载荷不足），放弃。
2. **CG 前移 (+0.05) + 小轮**：增加前轮抗俯仰力矩。无效，因为气动力矩远超轮子静态抵抗力。
3. **升降舵 authority 减半 (cj2cl: -4→-2)**：降低升降舵 nose-down 力矩。仅将倾覆从 1.4s 延迟到 1.5s。
4. **升降舵零力调谐 (a0=-1.06)**：地面滑跑时 elevator 完全不产生气动力。结合机翼 CP 对齐→所有气动俯仰力矩消除。仍倾覆，且发现加速极慢。
5. **轮子 damping 降低 (0.1→0.02)**：小轮径导致滚动阻力 4x→加速极慢。降低阻尼恢复加速能力。
6. **最终根因**：即使所有气动俯仰力矩消除，**后轮在气动力可忽略时已离地**。螺旋桨推力作用在 x=+0.30, z≈0.175 处，绕后轮支点产生 nose-down 力矩。推力约 25N 即可抬起后轮——纯力学杠杆效应，非气动。
7. **螺旋桨降低 (z: 0→-0.05)**：推力力臂从 0.175m 缩至 0.125m，临界推力从 25N 提升至 35N (+40%)。**当前待验证。**

## 当前 SDF 改动集合（相对上游 plane 模型）

所有改动在 `PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/phase3_steerable_plane/` 的三个文件中（.sdf.jinja, .sdf, .sdf.last_generated 同步）：

| 文件区域 | 原始值 | 当前值 | 原因 |
|---------|--------|--------|------|
| 三轮 collision/visual 半径 | 0.08 | **0.04** | 降低 CG 高度 |
| 三轮 link pose z | -0.142 | **-0.135** | 机身离地 50mm |
| 三轮 roll joint damping | 0.1 | **0.02** | 补偿小轮径滚动阻力 |
| base_link inertial pose x | 0 | **0** (不变) | 保持 Phase 3 对准 |
| 机翼/襟翼 LiftDrag CP x | -0.05 | **0** | 对齐 CG，零翼升俯仰力矩 |
| 升降舵 LiftDrag a0 | -0.2 | **-1.06** | 地面滑跑 elevator 零力 |
| 升降舵 LiftDrag cj2cl | -4.0 | **-2.0** | 降低 authority + 零力调谐 |
| 螺旋桨 rotor_puller z | 0.0 | **-0.05** | 降低推力力臂 -29% |
| trace plugin wheelRadius | 0.08 | **0.04** | clearance 计算一致 |
| 三轮接触 max_contacts | 1 | **8** | 接触稳定性（更早期改动） |
| 三轮接触 min_depth | 0.005 | **0.001** | 接触稳定性（更早期改动） |

**重要**：三轮 x 位置保持原始值 (front=0.30, rear=-0.30)。轴距 0.60m 不变。CG x=0 不变。

## Oracle 参数变更

`ros_ws/src/bringup/scripts/phase3_alignment_oracle.py` 中 `--landed-z-m` 默认值从 0.222 → **0.174**（匹配新轮子几何的着地高度）。

## 精确 Runbook 启动命令（不变）

```bash
roscore
```
```bash
cd ~/FixedWing_Vision_Landing
source /opt/ros/noetic/setup.bash
source ros_ws/devel/setup.bash
roslaunch --wait bringup phase3_ground_alignment_sitl.launch \
  gui:=true \
  calibrated_yaw_sign:=-1 \
  spawn_x:=0.0 \
  spawn_y:=1.0 \
  spawn_z:=0.2 \
  spawn_yaw_rad:=0.35
```

Oracle（超时适当延长）：
```bash
rosrun bringup phase3_alignment_oracle.py \
  --require-nonzero-initial-yaw \
  --timeout-seconds 300 \
  --output /tmp/phase4-p0-run-001/phase3_oracle.json
```

## 证据文件位置

- **ULog**：`PX4-Autopilot/build/px4_sitl_mavlink-dev/rootfs/log/2026-07-27/`
- **Gazebo trace**：`/tmp/phase4_execution_trace_<pid>.jsonl`
- **Oracle JSON**：`/tmp/phase4-p0-run-001/phase3_oracle.json`
- **捕获摘要**：`/tmp/phase4-p0-run-001/capture_summary.json`

## 已尝试并撤销/放弃的方向（禁止无新证据重做）

- 前轮 `input_scaling` 改负 → 破坏 Phase 3
- 升降舵 `control_joint_rad_to_cl` 改 +4 → 破坏爬升
- Elevator `upward` 方向翻转 → 破坏爬升
- CG 前移 (+0.05) → 不影响结果
- CG 后移 (-0.05) → 破坏 Phase 3 对准
- 前轮/后轮 x 位置内移（缩短轴距）→ 地面不稳定
- 后轮后移 → 数学上不改变推力俯仰力矩（力臂 = CG 高度，与轴距无关）

## 下一步

1. 用户运行当前 SDF 配置（螺旋桨 z=-0.05）的 SITL。
2. 如仍倾覆，进一步降低螺旋桨（z=-0.08）或考虑增加后轮载荷（CG 微前移? 但前已证明 CG 改变效果有限）。
3. 如倾覆消除，推进 G006 三 fixture 验收和 G007 review。
