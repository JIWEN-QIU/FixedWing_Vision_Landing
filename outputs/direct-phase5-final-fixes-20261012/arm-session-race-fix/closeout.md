# 解锁会话发布竞争修复

成功日志08_39_50：Arm 47496000us，会话47500000us，Navigator47508000us读到Armed，进入TAKEOFF。失败日志08_47_14：Navigator41516000us先激活，会话41528000us才发布；08_49_24：Navigator21560000us先激活，会话21576000us才发布。Idle记录不公开内部预解锁捕获，因此上一版误拒绝。这两次不是由 spawn 位置改变直接造成。

修复：仅初始TAKEOFF、地面、Phase3和跑道起飞已启用、新鲜未终止Idle记录、Commander实际armed时，等待Arm会话发布最多500ms；等待期所有位置目标无效，不结束任务；每个活动周期重查。真实Armed捕获到达才进入原有Phase3；缺失捕获、终止状态和超时仍拒绝。几何及Commander真正起飞放行门不改。退出模式重置等待。

验证：实际Navigator331检查全部通过，新增16ms迟到恢复、500ms等待超时和Armed缺失捕获。实际固件 make px4_sitl_mavlink-dev -j2 exit0，27步后重链bin/px4。git diff --check通过。未启动仿真，未解锁。保留run.sh spawn_x=0、spawn_y=0、spawn_z=.2、yaw=-0.0的用户编辑。
