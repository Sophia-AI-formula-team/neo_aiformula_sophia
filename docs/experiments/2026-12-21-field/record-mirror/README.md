
## 2026-12-21 Concept 自动录包与控制话题冲突（JST）

- 13:34:07 启动的窗口加载此前的连续输出补丁。13:35:03.102 手柄释放后，继续自动仍出现四次 no_clear_view，涉及相机过期和重新确认画面。13:35:06.612 恢复自动。详见[上一轮复盘](../failures/03-auto-drop/recheck.md)。
- 13:35:13 创建录包。13:35:15.757 门控因 graph_conflict 关闭，当时手柄和车身状态新鲜。回读 9.8 MB 包，13:35:15.827 录到首条最终参考帧，13:35:15.860 已记录门控关闭。原包有 53 条参考帧，各 JPEG 流各 109 帧，覆盖检查未缺项。
- 13:36:29 隔离域复查 Foxy 录包节点名称为 /_ros2cli_rosbag2，旧门控已放行该名称。时间接近，旧日志缺少具体冲突端点，无法认定录包节点是唯一原因。
- 13:36–13:39 将车端最终参考帧另发到 /concept/record/reference_signal，面板录包和覆盖检查改用该话题，移除对 /aiformula_control/motor_controller/reference_signal 的直接录制。副本使用 best effort，高负载下仍可能丢帧。保留原有发布者、发送器及订阅者检查，702 组模拟组合放行结果一致。记录冲突读者、发送器或发布者数量与期望值，以及副本发布异常。未改 motor、手柄优先级、重放话题。
- 13:38:18 另一次暂停记录 joy_timeout，UDP 桥超时，心跳恢复后仍暂停。与录包冲突分列。
- 13:39:06 暂存目录编译 5 包及预检完成，8+8 项测试通过。13:39:26 隔离 ROS 域 CLI 录包测试 25/25。
- 13:39:31 车端备份至 ~/Downloads/field-20261221/bagfix/before，替换 /home/conceptws 下 node.py、recorder.py、audit.py 的源码、build、install 并校验清单。SHA256SUMS 摘要 74fb187dea3114491ee960ccef45c69f53c091ff36920cd1a409dc0d03d52cde。13:39:42 正式目录预检和隔离录制再次通过。
- 13:39:53–13:39:59 使用面板 BagRecorder 与原 QoS 复测，localhost 域 87，控制端用内存接收器，未向车辆发指令。SQLite 回读 25/25 时间戳、ID、载荷一致，真实控制话题零订阅。测试只生成参考帧，缺少实车其他流，整体覆盖状态 partial。异常订阅者与重复发布者模拟均被拒绝。
- 未重启正在运行的窗口。停车退出后重新启动 Concept，确认 UDP 接管可用，再检查真实全话题录制时是否仍报冲突。若复发读取 gate 日志中 graph_conflict 的时间及端点。

[车端补丁](bagfix.patch) · [隔离测试](test_record.py)
