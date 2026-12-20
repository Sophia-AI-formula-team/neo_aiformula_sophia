# 录包与回读

每场单独建包。沿用现场录制器时核对 [record.sh](record.sh) 的话题，避免重复录制。以下为使用 Foxy rosbag2 的备选方式。与感知在同一个 ROS_DOMAIN_ID，单独开终端。在包目录运行，先检查磁盘与实际控制话题，若现场更名则将实际话题作为附加参数传入。按场次只执行对应一行。

```bash
bash record.sh a3 "$HOME/bags/1221-A01"
bash record.sh shadow "$HOME/bags/1221-S01"
bash record.sh new "$HOME/bags/1221-B01"
```

先启动感知，在静止时开始录制。核对相机、掩码、检测、控制状态和实际运动话题有消息再开始短段。影子与正式模式互斥。新版另查 /a3_shadow/experiment 或 /vectornav/experiment。A3 无新版身份消息，记录启动日志和权重 SHA-256。若输出目录的上级不存在，先建立上级。

结束时停车退出控制，Ctrl-C 关闭录制器，等元数据落盘。保留整个目录，在关闭后的副本上检查。下面用 B01 举例。

```bash
ros2 bag info "$HOME/bags/1221-B01"
python3 -B bag_report.py "$HOME/bags/1221-B01" --out B01-check.json
```

核对 topics、models、exact_stamp_links、missing_sequences。话题存在不能证明消息有效。检查录制时间覆盖、QoS、精确时间戳匹配和序号缺口。控制链与运动话题另以 bag info 和现场实际名称核实。报告 JSON 使用未占用的输出文件名。原图、人员信息和录包在团队内保存，公开资料不包含这些文件。
