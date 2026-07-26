# Phase 3 完整仿真运行手册

本手册适用于电脑重启后的 Phase 3 复现实验。目标仅为：单目视觉在飞机离地前完成低速地面航向对准，随后由 PX4 自己进入 `THROTTLE_RAMP`。到达该状态即结束验收；不调试、不宣称验证原生自动起飞后续飞行。

运行控制链固定为：

`相机图像 -> RunwayState -> GuidanceCommand -> Semantic Adapter -> target_ground_heading_rad_ned -> MAVLink Ground Alignment Request -> PX4`

Gazebo 位姿只被独立 oracle 订阅用于验收，绝不参与上述控制链。

## 启动前约束

- 在虚拟机的桌面图形会话中启动本流程。仅通过 SSH 终端启动会缺少可见的 Gazebo 窗口。
- QGC 必须在后台保持打开。bridge 不伪造 GCS heartbeat，正常 GCS 权限由 QGC 提供。
- 不使用 virtual RC、MANUAL_CONTROL、Offboard、RC override、PWM 或 Gazebo motion helper。
- 本流程的非零初始航向为 `0.35 rad`，用于验证实际转向；不要把它改成已对准的零航向。

## 一次性构建检查

重启本身不要求重编译；只有源码、生成 SDF 或 PX4 改动后才运行以下检查。

```bash
cd ~/FixedWing_Vision_Landing
source /opt/ros/noetic/setup.bash
source ros_ws/devel/setup.bash
cd ros_ws
catkin_make --pkg bringup
cd ../PX4-Autopilot
make px4_sitl_mavlink-dev
```

## 终端一：启动完整 Phase 3 SITL 与 Gazebo

在虚拟机桌面终端执行。该终端必须保持运行；Gazebo 窗口会由此出现。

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

启动完成后应看到 Gazebo 中的 `phase3_steerable_plane`。初始位置是 `(0.0, 1.0, 0.2)`，初始偏航是 `0.35 rad`。它应位于跑道附近但尚未对准跑道方向。

在 Gazebo 中人工确认以下事项：

1. 飞机模型、机轮和前视相机可见。
2. 飞机没有自行前进或离地。
3. 画面不是黑屏；若没有 Gazebo 窗口，先停止本次启动，确认是在虚拟机桌面会话而不是纯 SSH 环境中重新启动。

## QGC：建立原生起飞任务夹具

等待 QGC 自动连接 SITL，随后在 QGC 中创建并上传一个有效 Mission。该 Mission 必须包含原生 `TAKEOFF` 项；可按需要附加航点，但本 Phase 3 不验收后续航线、任务拦截或恢复。

在开始前确认：

- QGC 显示已连接且有有效 Mission。
- 飞机仍处于地面且未 ARM。
- 不发送手动转向、遥控杆、Offboard 或其它外部控制指令。

## 终端二：启动只读验收 oracle

在 QGC 执行 Arm/Mission 之前启动。它不会向飞机发送控制命令；只会在 `/tmp` 写入结果 JSON。

```bash
cd ~/FixedWing_Vision_Landing
source /opt/ros/noetic/setup.bash
source ros_ws/devel/setup.bash
rosrun bringup phase3_alignment_oracle.py \
  --require-nonzero-initial-yaw \
  --timeout-seconds 60 \
  --output /tmp/phase3-g006-final-0p5s.json
```

oracle 正常成功时不会打印 `accepted`，而是安静地回到 shell 提示符并以退出码 `0` 结束。

## QGC：触发一次验收运行

在 oracle 已运行后，依次在 QGC 中：

1. Arm。
2. 切换为 Mission。

随后只观察，不要再人为施加方向控制。预期过程如下：

1. 视觉节点从前视相机估计跑道方向。
2. GuidanceCommand 经过 Semantic Adapter 生成 PX4-NED 目标地面航向。
3. PX4 在地面低速调整前轮，使飞机逐渐对准跑道。
4. 当 PX4 自己满足 `P3A_STB=0.5 s` 的稳定条件时，进入 `THROTTLE_RAMP`。
5. oracle 在该停点接受；之后的加速、离地、飞行或中止都不属于本验收。

人工观察重点是：飞机在离地前应先朝跑道方向转正。视觉风险门只阻止会继续向跑道外侧发展的新建议；当飞机位于边缘但转向会回到跑道中心时，它不应阻止该回正动作。

## 读取验收结果

oracle 返回提示符后执行：

```bash
python3 -m json.tool /tmp/phase3-g006-final-0p5s.json
```

成功的关键字段必须同时满足：

```json
{
  "result": "accepted",
  "all_samples_landed": true,
  "stable_seconds": 0.5,
  "px4_handoff_state": 4,
  "px4_handoff_eligible": true
}
```

其中 `px4_handoff_state: 4` 与 `px4_handoff_eligible: true` 共同证明 PX4 已拥有交接并进入 `THROTTLE_RAMP`。初始偏航误差应大于 `0.046 rad`，最终误差应不大于 `0.046 rad`。

如果 oracle 失败，不要用 Gazebo 真值、手动转向或外部控制“修正”结果。保存 JSON 和终端输出，再从失败原因排查。

## 正常停止

一旦 oracle 已接受，本次 Phase 3 验收即完成。不要把后续原生起飞表现计入结果。

1. 在 QGC 中切换到 Hold，确认不再继续 Mission。
2. 飞机落地且允许时 Disarm。
3. 在终端一按 `Ctrl-C`，等待 ROS、PX4 与 Gazebo 一并退出。

终端二已结束时无需额外停止。保留 `/tmp/phase3-g006-final-0p5s.json` 作为该次运行的验收证据。

## 常见现象

| 现象 | 含义与处理 |
|---|---|
| oracle 没有打印文字就返回提示符 | 先读取 JSON；这通常是正常成功路径。 |
| QGC 显示没有有效任务 | 在 QGC 上传包含 `TAKEOFF` 的 Mission 后再 Arm/Mission。 |
| QGC 无法 ARM，提示没有全局位置或航向不稳定 | 等待 SITL 初始化、GPS/home position 与 QGC 连接恢复；不要绕过飞控检查。 |
| Gazebo 没有窗口或黑屏 | 从虚拟机图形桌面重新启动终端一，确认显示会话可用。 |
| 飞机已对准但 oracle 失败 | 以 JSON 的 `failure_reason` 为准；不要把肉眼观察替代 PX4 `state=4` 和 `handoff_eligible=true`。 |
