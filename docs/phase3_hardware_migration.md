# Phase 3 地面视觉航向对准实机迁移

## 1. 范围与当前结论

本迁移只覆盖：

```text
实机相机图像
  -> Phase 2 RunwayState / GuidanceCommand
  -> Phase 3 Semantic Adapter
  -> GROUND_ALIGNMENT_REQUEST
  -> PX4-owned GroundAlignment
  -> 实机前轮转向
  -> PX4 原生 THROTTLE_RAMP
```

不包含自动进近、着陆轨迹、MAVROS/Offboard、RC/PWM override、任务上传或自动 Arm/模式切换。`THROTTLE_RAMP` 仍是本阶段的终点，不代表实机自动起飞全流程已经验收。

当前仓库已增加独立入口 `bringup/phase3_ground_alignment_real.launch`。它不启动 PX4、Gazebo 或相机驱动；默认 `request_tx_enabled:=false`，只允许接收和诊断 PX4 状态。真正发送 Phase 3 请求必须显式开启。

## 2. 必须冻结的固件基线

不要直接从当前脏的 `PX4-Autopilot` 工作树构建并刷写实机。严格的 Phase 3-only 固件源应从已验收的 PX4 提交 `655c776` 恢复，并递归检出它记录的子模块版本；其中 MAVLink 子模块为 `b72b9e85c1d81a1aef0adea55cd4593fbedaae97`，包含 `GROUND_ALIGNMENT_REQUEST/STATUS`。

固件目标必须换成实际飞控板的 PX4 build target。板型未确定前，不生成、刷写或宣称任何实机固件已通过。固件和伴随计算机使用的 `development.xml` 必须来自同一冻结源树，否则自定义消息 CRC 可能不一致。

## 3. 实机接口合同

### 相机

- 相机驱动先于本 launch 启动，并发布 `sensor_msgs/Image`；默认 topic 为 `/front_camera/image_raw`，可用 `image_topic:=...` 覆盖。
- 实机固定 `/use_sim_time=false`。图像 `header.stamp` 必须与伴随计算机 ROS 墙钟同步，不能沿用 Gazebo 仿真时间。
- 必须用实机采样重新确认完整 image-to-result 延迟；当前 `0.75 s` 只是 SITL 基线，不是实机验收结果。
- `calibrated_yaw_sign` 没有默认值，必须用实机相机安装方向标定为 `+1` 或 `-1`。传 `0` 只能安全拒绝请求，不能作为完成配置。

### 飞控链路

现有 transport 保持 raw UDP。实机串口或 Ethernet 应由独立 MAVLink router 转成一对明确的本机 UDP 端点：

- `mavlink_rx_endpoint`：bridge 本地 bind 地址；router 把 PX4 状态发送到这里；
- `mavlink_tx_endpoint`：router 的监听地址；bridge 把请求发送到这里；
- 两个端点不能由其他进程占用，且不能依赖 SITL 的 `14580/14540` 约定；
- QGC 继续负责正常 GCS 链路，本 launch 不默认伪装 GCS heartbeat。

PX4 官方建议伴随计算机使用可用串口或 Ethernet；TELEM2 通常采用 Onboard MAVLink profile，端口实例、波特率和转发由 `MAV_X_CONFIG/MODE/RATE/FORWARD` 与对应 `SER_*_BAUD` 配置。具体实例编号没有固定含义，必须按实际板卡和端口核对。

## 4. PX4 参数与执行器边界

以下只是必须逐项核验的参数族，不是可直接导入所有飞机的参数文件：

- `RWTO_TKOFF=1`：启用 PX4 原生跑道起飞；
- `FW_W_EN=1`：启用前轮控制器；
- `G3_ALIGN_EN=1`：仅在前置 bench gate 通过后打开 Phase 3 本地授权门；
- `G3_ALIGN_THR`：实机必须从 `0` 开始验证，再按飞机的低能量滑跑试验批准值单变量增加；
- `P3A_TOL`、`P3A_STB`、`P3A_GSPD`：必须以实机传感器噪声、转弯能力和安全速度重新验收；
- 实际前轮输出通道必须映射为 actuator function `Landing_Gear_Wheel (440)`。SITL 的 `PWM_MAIN_FUNC10=440` 只是模型映射，不能直接复制到未知实机通道。

PX4 原生跑道起飞参数（如 `RWTO_RAMP_TIME`、`RWTO_ROT_AIRSPD`、`FW_TKO_AIRSPD`）仍由机体原有飞行验收负责，本迁移不替代它们的调参与验证。

## 5. 分级验收门

每一级都要保留参数快照、固件 hash、ROS 日志和 ULog；失败时停止在本级，不进入下一级。

1. **H0 静态基线**：记录飞控板型、PX4 build target、Phase 3-only 源 commit/submodule hash、相机型号/安装姿态、伴随计算机、MAVLink 物理端口和 router 配置。
2. **H1 断能视觉**：电机与螺旋桨保持物理断能；启动相机和 receive-only launch。验证图像时间戳、推理连续性、`pipeline_latency_ms`、GuidanceCommand 新鲜度和符号标定。不得发送请求。
3. **H2 双向协议**：刷入 Phase 3-only 固件后仍保持 `request_tx_enabled:=false`。必须观察到新鲜 `GROUND_ALIGNMENT_STATUS`、正确 boot nonce/system/component；`last_sequence=0`，PX4 accepted sequence 不增长。
4. **H3 执行器台架**：螺旋桨拆除，确认 RC kill/失控保护可用；核对 `440` 只驱动前轮、方向正确、限位不过载，其他舵面和油门不被视觉链直接控制。先保持 `G3_ALIGN_EN=0`、`G3_ALIGN_THR=0`。
5. **H4 低能量地面试验**：在封闭场地和人工终止链下，先用 `G3_ALIGN_THR=0` 验证 WAIT/拒绝/超时/重启，再以一次一个参数的方式批准极低滑跑能量。验证缺图、旧图、高边缘风险、链路中断和 PX4 重启均 fail-closed。
6. **H5 对准与交接**：只有 H0-H4 完整接受后才设置 `request_tx_enabled:=true`。成功证据是实机 ULog/bridge 同一时间线中的稳定对准、全程 landed、PX4 `handoff_eligible=true` 和 `STATE_THROTTLE_RAMP`。到此立即停止本迁移验收；后续起飞和飞行仍是独立范围。

## 6. 启动方式

先启动相机驱动和 MAVLink router，再在 receive-only 模式启动：

```bash
roslaunch --wait bringup phase3_ground_alignment_real.launch \
  image_topic:=/front_camera/image_raw \
  mavlink_rx_endpoint:=udp://127.0.0.1:<BRIDGE_RX_PORT> \
  mavlink_tx_endpoint:=udp://127.0.0.1:<ROUTER_RX_PORT> \
  calibrated_yaw_sign:=<1_OR_MINUS_1> \
  dialect_xml:=<PHASE3_ONLY_PX4_TREE>/src/modules/mavlink/mavlink/message_definitions/v1.0/development.xml \
  target_system:=<PX4_SYSTEM_ID> \
  target_component:=<PX4_AUTOPILOT_COMPONENT_ID>
```

只有 H0-H4 已接受时，才在同一命令追加：

```bash
request_tx_enabled:=true
```

启动后至少检查：

```bash
rostopic echo -n 1 /phase3_ground_alignment_bridge/status
rostopic hz /front_camera/image_raw
rostopic echo /runway_vision/pipeline_latency_ms
rostopic echo -n 1 /phase2/takeoff_heading_guidance/guidance_command
```

receive-only 的预期状态是 `request_tx_enabled=false`、存在来自指定 system/component 的 PX4 status、`last_sequence=0`。任何端点占用、dialect 不匹配、MAVLink 源身份不匹配、时间戳过期、符号未标定或 PX4 status 缺失都应保持无请求。

## 7. 尚未关闭的硬件输入

在生成实机固件和参数快照前，还需要确定：飞控板型号/build target、固定翼机型与前轮执行器通道、伴随计算机、相机与驱动 topic、TELEM/Ethernet 连接、router 实际端口、RC kill/失控策略及允许的地面试验场地。缺少这些信息不阻碍 receive-only 软件验收，但阻止刷写、驱动执行器和滑跑。
