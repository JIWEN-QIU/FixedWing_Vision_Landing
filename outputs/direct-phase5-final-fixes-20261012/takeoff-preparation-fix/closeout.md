# 起飞对准与降落计划循环等待修复

实际 ULog：解锁成功，Navigator 随即以 session_invalid 结束任务；会话已冻结 pre_arm 位置，但 boot nonce=0、handoff=false。Phase3 对准尚未获得 TAKEOFF 入口。

修改 mission.cpp / mission.h：仅允许首个 TAKEOFF 在地面、有效新鲜 pre_arm/原点记录、未完成 handoff、会话 Idle/Armed 且无终止原因、Phase3 和跑道起飞均启用时进入原有对准。该阶段撤掉全部 lookahead，不发布上传降落目标；Manager 原有几何门与 Commander 接纳门不改。

真实 Navigator 回归：263 checks / 0 failures（10 个启动/拒绝场景，及原有降落拒绝和 gate 拒绝）。固件 make px4_sitl_mavlink-dev -j2 exit 0，实际 bin/px4 已链接。未启动仿真，未解锁，未修改正在运行的参数。

先前正向夹具失败是盘旋点与降落点重合导致原生任务拒绝；错误输出保留，修正为有效几何后通过。人工复飞仿真效果尚未验证。
