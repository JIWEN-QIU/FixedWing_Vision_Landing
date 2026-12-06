# Phase5 直接修复：当前要求与终审问题对应（2026-10-12）

本轮由用户授权 Codex 直接修改，不恢复 Bridge、不派 Claude、不改原父 Program 或七个完成任务状态。原 PRD、handoff 和旧批准字节保留；后续批准不能被误写成原 PRD 已逐字满足。

## 既有决定证据

下列条目来自只读账本导出，完整问题、决定、摘要和新计划确认事件见 approved-decision-ledger.json。内容选择与计划确认分别保留，不能互相替代。

- request `3ba76e33-f545-46b4-b963-d2624a9353fd`，task `5ddd7441-99dc-4946-b2f4-f7a14e4ce1af`，选项 `not_authorized_plan_candidate`，决定时间 `2026-10-03T05:54:37.256Z`，决定摘要 `f9fd774439af75a59ff8cceee8935f5f743d00c28382af621806b5f464808dba`。
- request `da16f503-c3ee-4309-9da4-bc7c83b88e18`，task `5ddd7441-99dc-4946-b2f4-f7a14e4ce1af`，选项 `other-authority`，决定时间 `2026-10-07T17:48:18.236Z`，决定摘要 `4bdf33f5df4b31df9ba5eab1e47b937cf7dc5f893dd1c1e959e7fb0c101cbe60`。
- request `e39421bf-0fb8-4533-ac98-1575f6415f02`，task `5ddd7441-99dc-4946-b2f4-f7a14e4ce1af`，选项 `operator-specifies-other`，决定时间 `2026-10-09T12:55:04.468Z`，决定摘要 `1ad3e8d1abb4f0846a0f5c3ec3653869f63eee1bc9ecb2f5c1bbf6c30d1e34f2`。
- request `05674225-f26a-4cb4-8231-ee1b336fbb30`，task `5ddd7441-99dc-4946-b2f4-f7a14e4ce1af`，选项 `authorise-new-test-surface`，决定时间 `2026-10-09T14:18:34.231Z`，决定摘要 `b3fbabaf631625494ff178e4966027924f202a49e0eae47cc1b9dcec537ae8c0`。
- request `8898daec-f41e-4537-8698-0bd9f163dba4`，task `5ddd7441-99dc-4946-b2f4-f7a14e4ce1af`，选项 `A`，决定时间 `2026-10-09T17:35:14.734Z`，决定摘要 `35a62cbc92b88ccb16ddc79b12d36bc7c4464a653107cced5879adf6f6ac7ca2`。
- request `d3507a0e-c0f0-497b-913f-896e197306e8`，task `5ddd7441-99dc-4946-b2f4-f7a14e4ce1af`，选项 `admit-driver-to-guard`，决定时间 `2026-10-09T18:56:34.911Z`，决定摘要 `0fe543db76f0f6a9e335d5955b1476e67943eefb6cf13ee13766d055e7ca9e9f`。
- request `255fbbea-2582-4e85-8e4e-c5ce649430fc`，task `5ddd7441-99dc-4946-b2f4-f7a14e4ce1af`，选项 `accept-documented-loss`，决定时间 `2026-10-10T04:29:10.364Z`，决定摘要 `9ce759bf063b28ddbac7fa0d8eb21ba6f57820313a455a45f7060c167db29419`。
- request `baa4bced-5459-4ed5-979f-d50277933a7f`，task `301e2351-50d6-4893-9ae7-d131fb524363`，选项 `amend_criterion_local_lifecycle`，决定时间 `2026-10-11T09:24:49.173Z`，决定摘要 `9cacf8ec8e7c59435abadbf3c4a89198cb840657c51123d960c017c4ad2bae26`。
- request `79837f38-ebcd-4c0b-9c64-b10b71184513`，task `f9688559-af56-49ad-a6d3-b28f75ba4ca6`，选项 `narrow-phase3-guard`，决定时间 `2026-10-11T12:18:36.470Z`，决定摘要 `c13710fcc0409f0e99c7becfefbdff3443802952def0f7ff18c4d0ce57181642`。

## 终审问题的准确处置

|问题|分类与本轮处置|
|---|---|
|G004 拉平后自动复飞重试|实际缺陷：策略永久锁存拉平关闭发布，另在消费者拒绝延迟到达的 Phase5 内部标记请求；不影响外部/未标记操作者原生复飞。首次跨拉平阈值尚未锁存的瞬时顺序不冒称完整物理仿真证明。|
|G004 watchdog 未测|确实未测量；用户本轮明确希望正常仿真启动不受仅异常安全配置阻断，确认后将保持 0 的未确定含义与告警，不能记录为已测量/已认证。|
|G006 session mismatch 不清|原条款已被 request baa4bced-5459-4ed5-979f-d50277933a7f 明确修订：无本地结束证据继续 hold/alarm；不是取消保护或声称原条件逐字满足。|
|G005 单 neutral 周期/冻结消费者冲突|用户后续批准有限清理窗口和最小 Phase5 专属消费者增量入口，要求原 Phase3 视觉失效/保持/到期/恢复行为保留。按修订要求审查既有实现；不能仅拿旧冻结文字判定当前范围违规。本轮不再改既有 Phase3 视觉算法或控制失效处理。|
|G007 Phase3 文本守卫修改|request 79837f38-ebcd-4c0b-9c64-b10b71184513 精确批准完整字段名守卫；不是扩大 G001 三签名豁免。|
|G005 视觉实例不关闭|实际缺陷：新增 Phase5-only 生命周期包装器，复用原视觉类；凭新鲜、身份绑定的 PX4 实际解锁记录和独立车辆状态释放模型，不能仅凭请求/过期/空身份关闭。|
|G006 Commander mission 完成順序证据|实际测试缺口：新增真实 Commander 输入及真实 AUTO_MISSION 两种结束顺序、stale-stop、原生无会话场景；未改健康门或生产 Commander 行为。完整 Navigator→Manager→Commander 飞行仍不在宿主测试证明范围。|
|G007 原点缺失|实际遥测缺口：新增只出方向消息42007，保留原捕获及刷新原点身份，不改旧消息布局或把它用于控制。|
|G007 混用会话、无几何也成功|实际重建缺陷：所有权威流按非零boot/session匹配；几何目标为必需，活动声明不能无身份；保留原生空身份的非活动解释。|
|实际启动链|新增完整wrapper→原Phase3 launch+独立Phase5实例；run.sh切到完整入口，--phase3-only保留原入口。世界参数可追溯提取，实际未运行ROS/PX4/Gazebo。|

## 本轮不改变的核心约束

Phase5 不发布 ground_alignment_request、不调用 GroundAlignment::acceptRequest、不复用固定油门；转向权仍需本次起飞后再次 landed=true；TTL、新鲜度、启动/飞行身份、视觉有效性及 PX4 最终发布权限继续校验。零附加余量的正常仿真配置不是实机配置或飞行安全证明。

## 审计限制

直接修复不更新 Bridge 原账本的 final verdict，不能把原 blocked 状态自动改为完成。旧返工产物/缺失日志/反向补丁边界保持历史事实；本轮新修改有独立改前备份和验证目录，但不宣称恢复了历史缺失基线。测试通过不等于用户手工 Phase3-only 或 Phase5 完整仿真验收。
