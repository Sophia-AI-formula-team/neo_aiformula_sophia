# 连接 UDP 手柄

电脑连接 DualShock 4，打开 Jetson 桌面的「连接 UDP 手柄」。本机桌面也可发起连接，需要输入 SSH 密码。接入实车后操作可能驱动车辆，关闭提示或监测窗口不会停用控制。

快捷方式启动独立的 af-pad-ros 服务。手柄松开所有按键并回中 0.75 秒后，直接在 /aiformula_control/joy_node/joy 发布 sensor_msgs/msg/Joy。无需指定 PID、启动文件或下游节点，不改按键映射。原厂 joy_node 空闲且未连接本地手柄时可保留。不要同时接入两只手柄。

手柄或 UDP 断开时沿用原来的车型处理。Concept 的手动非中立输入会补发中立帧。MapAssist 继续使用原车手动超时逻辑，避免误交给自动控制。桥接不代替实体急停。

如果 OA 已在接收和发布，快捷方式会提示已有发布者，不会抢占端口。OA 自带的发布者随 OA 退出。在 OA 退出后点一次快捷方式即可独立发布。

本机查看数据可打开「AIFormula DS4 手柄监测」。车端可用以下命令查看原话题。

```bash
source /opt/ros/foxy/setup.bash
ros2 topic echo /aiformula_control/joy_node/joy
```

停车并关闭输出后，可在 Jetson 使用 `systemctl --user stop af-pad-ros` 停止独立发布服务。这条命令不会关闭 OA 自带的发布者。
