# Phase 3 完成验收与 Phase 4 规划交接

**项目**：FixedWing_Vision_Landing  
**阶段**：Phase 3——视觉地面航向对准到 PX4 原生起飞流程的安全交接  
**验收结论**：已完成既定 Phase 3 目标；验收边界止于 PX4 已拥有的 `THROTTLE_RAMP`。  
**规划交接状态**：可以据此启动 Phase 4 需求澄清与规划，但不得把 Phase 3 的验收范围追溯扩大为完整自动起飞或任务自动化。

## 1. Phase 3 的问题与边界

Phase 3 解决的是固定翼在地面、尚未离地时的航向对准问题。视觉系统给出安全且新鲜的 `GuidanceCommand` 后，系统将其转换为一个北东地（NED）目标地面航向；PX4 在自己的状态机中使用前轮完成低速对准，达到稳定条件后自行进入既有的原生 `THROTTLE_RAMP`。

固定的数据与控制链为：

```text
Phase 2 GuidanceCommand
  -> px4_interface Semantic Adapter
  -> target_ground_heading_rad_ned
  -> custom MAVLink Ground Alignment Request
  -> PX4 uORB / PX4-owned GroundAlignment state machine
  -> existing PX4 wheel-control path
  -> native PX4 THROTTLE_RAMP
```

以下内容明确不属于 Phase 3，且不能因本文件而被视为已完成：

- 原生 PX4 自动起飞后的爬升、姿态、航迹或任务完成；
- QGC 航线上传、任务启动、拦截或恢复的自动化；
- Offboard、virtual RC、`MANUAL_CONTROL`、PWM/RC override；
- 将 Gazebo 真值接入运行时控制链；
- 改变 Phase 1 基线或 Phase 2 `GuidanceCommand` 合同。

QGC 在本阶段仅是人工 SITL 夹具：操作者手动创建含原生 `TAKEOFF` 的任务，并手动 Arm 与切换 Mission。它不是 QGC 航线自动化。

## 2. 已完成的交付物

| 目标 | 已交付结果 | 验收重点 |
| --- | --- | --- |
| G001 | 隔离的 `phase3_steerable_plane`、专用 PX4 airframe 与前轮映射 | `PWM_MAIN_FUNC10=440 -> input_index=9 -> front_steer_joint`；未改动原 plane 基线 |
| G002 | 自定义 MAVLink Ground Alignment Request/Status 与 PX4 uORB 合同 | 只传递语义后的 `target_ground_heading_rad_ned`，不直通 `visual_correction_deg` 或 `heading_error_deg` |
| G003 | PX4-owned `Disabled / Wait / Active / Aborted / ThrottleRamp` 对准状态机 | nonce/session/序列与重放保护、PX4 接收时间 TTL、风险/新鲜度/有限值检查、安全退出与稳定后交接 |
| G004 | `px4_interface` Semantic Adapter 与 raw-UDP MAVLink bridge | Phase 2 输入 fail-closed；`lateral_edge_risk=high` 不产生新建议，仅可短时复用最后有效建议 |
| G005 | 独立的 Phase 3 ROS + Gazebo Classic + PX4 SITL 启动链 | 单一视觉节点、单一 Phase 2 state/guidance owner、单一 bridge、单一隔离 PX4 SITL；无 MAVROS 或真值控制 |
| G006 | 静态、构建、SITL 与独立审查安全证据 | 非零初始偏航、全程 landed、稳定对准后 PX4 报告 `THROTTLE_RAMP` |

相关完成状态及不可覆盖的审计历史位于 [`.omx/ultragoal/goals.json`](../.omx/ultragoal/goals.json) 与 [`.omx/ultragoal/ledger.jsonl`](../.omx/ultragoal/ledger.jsonl)。六个目标均为 `complete`。

## 3. 已通过的端到端验收

最终 G006 的只读验收 oracle 记录为接受：

- 初始偏航误差：`0.3486871808 rad`（非零场景）；
- 最终偏航误差：`0.0396820400 rad`，满足 `<= 0.046 rad`；
- 稳定驻留：`0.501292447 s`，满足 `0.5 s`；
- 全部采样保持 landed；
- PX4 状态：`px4_handoff_state=4` 且 `px4_handoff_eligible=true`；
- 结论：已进入 PX4-owned `THROTTLE_RAMP`。

同时已完成以下验证：

- Phase 3 wiring 测试 23/23；
- PX4 Ground Alignment 状态测试 19/19；
- PX4 `make px4_sitl_mavlink-dev`；
- ROS `catkin_make --pkg bringup`；
- 根仓库与 PX4 子仓库的 `git diff --check`；
- 独立 `code-reviewer` 的 `APPROVE` 与 `architect` 的 `CLEAR`。

详细验收条件和人工复现实验步骤见 [phase3_nonzero_yaw_sitl_acceptance.md](phase3_nonzero_yaw_sitl_acceptance.md)。正常运行流程见 [SIMULATION_RUNBOOK.md](../SIMULATION_RUNBOOK.md)。

## 4. 安全行为与故障处理原则

Phase 3 的默认策略是 fail-closed：缺失、过期、风险过高或语义不合法的视觉信息不会生成新的 PX4 请求；PX4 也会自行拒绝超时、重放、会话错误、符号/坐标系错误及不稳定的请求。

Gazebo `/gazebo/model_states` 只由 `phase3_alignment_oracle.py` 读取，用于验收 yaw、落地状态与稳定时间；它不向视觉、bridge、MAVLink 或 PX4 发布控制数据。

当前 Phase 3 SITL launch 还固定在视觉节点之前设置 `/use_sim_time=true`。这是因为相机图像使用 Gazebo 仿真时间戳；若节点先以墙钟启动，画面会被误判为过期，系统将按设计停留在安全等待状态。该修复的静态回归与 `bringup` 构建已通过；下一次完整 SITL 重启时应复跑一次 G006 oracle，作为当前工作树的运行时复核。

## 5. 可复现运行入口

完整命令、QGC 人工夹具步骤、oracle 以及正常停止方式以 [SIMULATION_RUNBOOK.md](../SIMULATION_RUNBOOK.md) 为准。关键启动入口是：

```bash
roslaunch --wait bringup phase3_ground_alignment_sitl.launch \
  gui:=true \
  calibrated_yaw_sign:=-1 \
  spawn_x:=0.0 \
  spawn_y:=1.0 \
  spawn_z:=0.2 \
  spawn_yaw_rad:=0.35
```

验收只读 oracle：

```bash
rosrun bringup phase3_alignment_oracle.py \
  --require-nonzero-initial-yaw \
  --timeout-seconds 60 \
  --output /tmp/phase3-g006-final-0p5s.json
```

只有输出 JSON 中 `result` 为 `accepted`，且同时有 `px4_handoff_state=4`、`px4_handoff_eligible=true`、`all_samples_landed=true` 时，才构成一次通过的 Phase 3 运行证据。

## 6. 新规划者必须先阅读的材料

按以下顺序阅读即可恢复 Phase 3 的设计与证据：

1. [本交接文档](phase3_completion_handoff.md)；
2. [Phase 3 原始规格](../.omx/specs/deep-interview-phase3-fixedwing-guidancecommand-px4-integration.md)；
3. [产品需求与边界](../.omx/plans/prd-phase3-fixedwing-guidance.md)；
4. [测试规格](../.omx/plans/test-spec-phase3-fixedwing-guidance.md)；
5. [Ralplan 共识](../.omx/plans/ralplan-consensus-phase3-fixedwing-guidance.md)；
6. [目标状态](../.omx/ultragoal/goals.json) 与 [审计账本](../.omx/ultragoal/ledger.jsonl)；
7. [SITL 验收规范](phase3_nonzero_yaw_sitl_acceptance.md) 与 [运行手册](../SIMULATION_RUNBOOK.md)。

在开始 Phase 4 前，先确认当前 checkout 的 PX4 子模块仍指向干净上游基线之上的 Phase 3 提交，并对本机重启后的运行结果重新采集一份 oracle JSON。这样 Phase 4 将从可复现的、已验收的 Phase 3 基线开始。
