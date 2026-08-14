# Native PX4 SDF Recovery：交接文档（更新至 2026-07-31）

## 背景

用单目视觉辅助固定翼飞机在起飞前完成低速地面航向对准（Phase 3 已完成）。Phase 4 目标是修复项目模型 `phase3_steerable_plane` 的原生 PX4 起飞异常。

**关键认知**：经过多轮迭代发现，异常不是单一的 SDF 几何问题，而是**多重根因叠加**——前轮控制通道缺失、转向符号反转、轮轴阻尼数值爆炸。每一层修复后下一层才暴露。

## 当前模型状态

**damping-0.0001 + implicit_spring_damper 配置**（所有已确认修复已累积）：

| 层 | 变更 | 来源 | 状态 |
|----|------|------|------|
| G2 | `front_wheel_roll_joint.use_parent_model_frame=true→false` | SDF 假设组 | 保留（改善加速） |
| G3 | mu:1.0→0.5, slip1/slip2:0.0→0.01 | SDF 假设组 | 保留 |
| G4 | r:0.08→0.04, link_z:-0.142→-0.135, clearance:50mm | SDF 假设组 | **最佳几何基线** |
| steering | `input_scaling: 0.60→-0.60` | ChatGPT 分析 | **修复前轮符号反转** |
| airframe | `PWM_MAIN_FUNC10: 0→440` | ChatGPT 分析 | **启用前轮控制通道** |
| damping | `damping: 0.1→0.0001` + `implicit_spring_damper:1` | ChatGPT 分析 | **修复轮速数值爆炸** |

### 当前 triad SHA-256

三文件在 `PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/phase3_steerable_plane/`：

| 文件 | SHA-256 |
|------|---------|
| `phase3_steerable_plane.sdf.jinja` | `0548c16f53878eeba8f4b6cd4980f9037d9ad7aff7f15b588f789ccdb8c8c8f7` |
| `phase3_steerable_plane.sdf` | `0548c16f53878eeba8f4b6cd4980f9037d9ad7aff7f15b588f789ccdb8c8c8f7` |
| `phase3_steerable_plane.sdf.last_generated` | `0548c16f53878eeba8f4b6cd4980f9037d9ad7aff7f15b588f789ccdb8c8c8f7` |

**Triad combined**: `67f31bb734f4868e0ec41069be93819817dfe7282b317b074958e017af0feb68`

### airframe init 修改

`PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/1030_gazebo-classic_plane` 中添加：
```sh
param set-default PWM_MAIN_FUNC10 440
```

## 已发现的根因链

### 1. PWM_MAIN_FUNC10 未分配（ChatGPT 发现）
- PX4 内部控制算法正常计算 steering 命令（`landing_gear_wheel.normalized_wheel_setpoint` 可达 ±1.0）
- 但 `actuator_outputs_sim[9]` 全程为 0——输出未映射到物理通道
- 修复：`param set-default PWM_MAIN_FUNC10 440`
- 参考 run：`project-v2-claude-20260730T140608Z`

### 2. 前轮转向符号反转（ChatGPT 发现）
- PX4 约定：负值=左转，正值=右转
- 模型 `input_scaling=0.60`：PX4 output × 0.60 → 关节角度
- 正向 output 使飞机左转而非右转——**正反馈导致 yaw 发散**
- 证据：G4 run `project-v2-claude-20260730T071223Z` ULog 中 yaw 从 90° 在 2 秒内发散至 177°，每次 PX4 命令负值时 yaw 反向增大
- 修复：`input_scaling: 0.60→-0.60`
- 参考 run：`project-v2-claude-20260730T154928Z`

### 3. 后轮轮轴阻尼数值爆炸（ChatGPT 发现）
- 阻尼 `0.1 N·m·s/rad` + 惯量 `0.0002 kg·m²` + 仿真步长 `0.004s`
- 时间常数 τ=I/c=0.002s = 0.5×Δt——恰好落在符号每步翻转的数值稳定边界
- 证据：`project-v2-claude-20260730T154928Z` Gazebo trace 中后轮角速度从 ±500 rad/s 在 3 秒内爆炸到 ±17800 rad/s，正负交替指数增长
- 修复：`damping: 0.1→0.0`（验证根因），再 `damping: 0.0→0.0001` + `implicit_spring_damper:1`（稳定配置）
- 参考 run：`project-v2-claude-20260731T130116Z`（damping=0.0）、`project-v2-claude-20260731T133615Z`（damping=0.0001+implicit）

### 副作用（未解决）
- damping=0 后轮速仅达预期的 28%（36.7 rad/s vs 133 rad/s @5.3m/s）——轮子滑移而非滚动
- damping=0.0001+implicit 轮速仅达预期的 2%——更严重
- 两版飞机都只能地面加速到 ~55m，转速不足导致无法获得起飞所需的地面速度
- **这可能是接触模型问题（cylinder-plane 单接触点/摩擦方向），不是阻尼问题**

## 当前 Ultragoal 状态

| Goal | 状态 | 说明 |
|------|------|------|
| G0 | complete | 冻结 triad 恢复并核验 |
| G1 | complete | fail-closed conductor + fixtures |
| G2 | complete | 静态和 fake-integration 门通过 (185 tests) |
| G3 | complete | stock `plane.sdf` 参考运行完成 |
| G4 | complete | 冻结项目基线分类 |
| G5 (H1) | blocked | H1 静态几何门失败，reservation 永久消耗 |
| G6 | **in_progress** | 多根因修复迭代中 |

SDF 假设组已消耗：1(H1), 2(roll_frame), 3(friction), 4(small_wheels)。剩余可用：5, 6。

## 新对话必须读取的权威文件

1. 本交接文档
2. `.omx/native-sdf-recovery-ultragoal/goals.json` 和 `ledger.jsonl`
3. `.omx/evidence/native-sdf-recovery/iteration-ledger/group-01-h1-*.json` (H1 terminal)
4. `.omx/evidence/native-sdf-recovery/iteration-ledger/group-02-*.json` 到 `group-04-*.json`
5. `docs/phase4_runtime_handoff_2026-07-27.md`
6. `SIMULATION_RUNBOOK.md`
7. 本 workspace 的 `CLAUDE.md`
8. 桌面证据包：`g4-evidence-20260730.tar.gz`、`pwm-fix-evidence-20260730.tar.gz`、`steering-sign-fix-evidence-20260730T161053Z.tar.gz`、`damping-zero-evidence-20260731.tar.gz`、`damping-0.0001-implicit-evidence-20260731T135133Z.tar.gz`

## 新对话启动指令

**最重要：先不要做任何修改。等待 ChatGPT 对最新证据链（桌面上的 damping-0.0001-implicit 包）进行新一轮分析。**

ChatGPT 应被告知：
1. 当前模型状态（上表）
2. damping=0 和 damping=0.0001+implicit 的实验结果（轮速爆炸已消除，但轮子严重滑移）
3. 已知未解决问题（轮子滚动效率低，接触摩擦疑似错配）
4. ChatGPT 之前建议的 fdir1 方向修正尚未实施

## 仿真口令

### 静态门（每次运行前必须通过）
```bash
cd /home/raychill/FixedWing_Vision_Landing

python3 -m unittest discover -s scripts/tests -p 'test_*.py'
# 预期：Ran 185 tests in ... OK

python3 -m py_compile scripts/native_sdf_recovery_run.py

git diff --check

# 核验 triad：
python3 -c "
import hashlib; from pathlib import Path
B=Path('PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/phase3_steerable_plane')
obs=[]
for n in ['phase3_steerable_plane.sdf.jinja','phase3_steerable_plane.sdf','phase3_steerable_plane.sdf.last_generated']:
    h=hashlib.sha256((B/n).read_bytes()).hexdigest(); obs.append(h)
combined=hashlib.sha256(('\n'.join(obs)+'\n').encode('ascii')).hexdigest()
assert combined=='67f31bb734f4868e0ec41069be93819817dfe7282b317b074958e017af0feb68','TRIAD MISMATCH'
print('TRIAD OK')
"

# 无残留进程：
ps aux | grep -E '[p]x4|[g]zserver|[g]zclient|[r]oscore' || echo "CLEAN"
```

### 项目模型 SITL
```bash
cd /home/raychill/FixedWing_Vision_Landing

run_id="project-v2-NEWAGENT-$(date -u +%Y%m%dT%H%M%SZ)"
evidence_dir="/home/raychill/FixedWing_Vision_Landing/.omx/evidence/native-sdf-recovery/${run_id}"

python3 scripts/native_sdf_recovery_run.py \
  --execute-live \
  --fixture /home/raychill/FixedWing_Vision_Landing/scripts/fixtures/native_takeoff_automation_1.plan \
  --evidence-dir "${evidence_dir}" \
  --run-id "${run_id}" \
  --run-kind project \
  --triad-sha256 67f31bb734f4868e0ec41069be93819817dfe7282b317b074958e017af0feb68 \
  --launch-cwd /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot \
  --px4-rootfs /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot/build/px4_sitl_default/rootfs \
  --rootfs-journal "${evidence_dir}/rootfs.journal.json" \
  --run-rootfs-archive "${evidence_dir}/rootfs.archive" \
  --px4-sys-autostart 1030 \
  --px4-sim-model gazebo-classic_phase3_steerable_plane \
  --mission-manifest /home/raychill/FixedWing_Vision_Landing/scripts/fixtures/native_takeoff_automation_1.manifest.json \
  --evidence-config /home/raychill/FixedWing_Vision_Landing/scripts/fixtures/native_sdf_recovery_evidence_budget.json \
  --monitor-config /home/raychill/FixedWing_Vision_Landing/scripts/fixtures/native_sdf_recovery_monitor_budget.json \
  --mavlink-endpoint udpin:127.0.0.1:14550 \
  --expanded-sha256 48c417bd28fd18c3878e2ff25900e5c4f9d174d06e5b87b2c41abfc8f904722d \
  --repository-id /home/raychill/FixedWing_Vision_Landing \
  --gzserver /usr/bin/gzserver \
  --ros-api-plugin /opt/ros/noetic/lib/libgazebo_ros_api_plugin.so \
  --roscore /opt/ros/noetic/bin/roscore \
  --observer-python /usr/bin/python3 \
  --observer-max-wall-seconds 150 \
  --launch-shim-dir "${evidence_dir}/run-owned-shim" \
  --px4-command make px4_sitl gazebo-classic_phase3_steerable_plane
```

### 运行后打包
```bash
# 只有 pass 时自动打包到桌面。手动打包：
./scripts/package_evidence.sh "${evidence_dir}" "run-label"
```

### 运行后验证流程
1. 确认 SEALED、triad hash
2. 若 `pass`→自动打包；若 `insufficient_evidence`→若用户明确要求，则手动打包
3. **检查后轮角速度是否爆炸**（Gazebo trace → link_state_batch → rear_wheel angular_velocity_xyz[1]）
4. **检查 PX4 yaw vs wheel setpoint 符号是否一致**
5. 不管 conductor verdict，直接读 Gazebo trace + ULog 判断飞行行为
6. **向 ChatGPT 提供完整证据链（桌面 tar.gz）+ 当前 SDF 状态，等待分析后再修改**
7. 每个新 SDF hypothesis group 必须先在 iteration-ledger 中 exclusive-create reservation
8. SDF 修改后必须 `.sdf == .sdf.last_generated` 且同步 hash

## 已知问题

1. **Clock calibration 频繁失败**：PX4 groundtruth ↔ Gazebo 坐标关联残差超 20ms 阈值。这是基础设施问题，不影响手动审计（ULog 内部时钟自洽，Gazebo trace 内部时钟自洽）。G4 仅一次跑通 pass。
2. **Wheel rolling efficiency**：damping=0 消除爆炸但轮子严重滑移（28% 预期转速）。可能是接触摩擦方向（fdir1）或碰撞几何问题。**ChatGPT 建议将 fdir1 从 `0 0 1` 改为 `1 0 0`，尚未实施。**
3. **velocity limit=100**：SDFormat 标记为未实现，但建议同步清理为 1000。

## Conductor 修复（必须保留）

`scripts/native_sdf_recovery/runtime_observer.py` 和 `runtime_evidence.py` 中的修复（`.bak` 为冻结备份）：

1. Pre-Arm 重试集合扩展：canonical replay mismatch 为可重试
2. 回放性能优化：max_sources=1 支持
3. Shutdown artifact 容错：最后 capture 的 partial records 不作为 replay 错误
4. 多通道 applied 解析：ch 2-9 全捕获
5. 非冻结 triad 验证：`_verify_current_triad` 支持 SDF 假设组
6. Pass-only 自动打包：`_seal_live` 中 ARCHIVED 路径调用 `_package_evidence()`
