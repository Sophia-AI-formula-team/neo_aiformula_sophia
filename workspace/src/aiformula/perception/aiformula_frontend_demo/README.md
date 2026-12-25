# 单帧相机语义与 Opti OA 实验

三个独立的 ROS 2 可执行入口都位于 perception 下的 aiformula_frontend_demo 包。

| 入口 | 输入 | 输出 |
| --- | --- | --- |
| semantic | 前视图像、CameraInfo、车身到相机的 TF | 当帧车身坐标下的路面、标线、障碍与通行掩码 |
| geometric_hash | 语义观测、里程计 | 局部几何哈希与点到曲线配准的诊断结果 |
| opti_oa | 当帧语义观测 | 通过整带检查的局部路径、通行带和状态 |

默认 replay.launch.py 运行 semantic 与 opti_oa。规划逐帧检查可行带。直道证据可靠时缩短预瞄并复用通过当帧校验的路径。geometric_hash 可独立启动，用于诊断局部配准。独立节点的结果发布在 /front_demo 下。

斑马线和横向标记发布通行标记。已经确认的斑马线保留可见漆面，近端条纹被画幅裁短时使用整组形状维持识别。双白实线、绿地、路外和障碍物参加整带的逐像素禁行检查。

识别到可靠的纵向虚线时，优先在自车所在一侧规划。主路受已识别障碍阻塞且同侧通行带不足时，再评估跨线通行带。规划按带宽、道路净空、路径长度、曲率和近端转向评分。纵向虚线与单实线的留距作为软代价，默认目标为通行带边缘距漆边 0.25 m，可通过 launch 参数 `line_clearance_m` 调整。

## 回放

准备 ROS 2、NumPy、OpenCV 和相机标定。语义从 RGB、标定、地面颜色和几何规则得到，障碍专项检测覆盖本试验的锥桶。依赖的 optimization_oa 包来自 PR #52。以下命令从仓库根目录运行。

```
colcon build --base-paths workspace/src --symlink-install --packages-up-to aiformula_frontend_demo
source install/setup.bash
ros2 launch aiformula_frontend_demo replay.launch.py
```

根据录包调整 image_topic、image_kind、info_topic、body_frame 和车宽等参数。输入 Bag 需要相机图像、标定和相机 TF。独立查看几何配准时可运行以下命令，里程计话题和车身坐标系按实际录包设置。

```
ros2 run aiformula_frontend_demo geometric_hash --ros-args -p odom_topic:=/odom -p body_frame:=base_link
```

## 当前进度

分岔处先确认当前车道的延续方向，再使用这条车道的白线曲率作为参考。只有标线证据和当前整车宽度带都支持通行时，才降低侧向分支的转向参考权重。白漆净距仍参与评分。可靠直道采用短预瞄，通过当前帧校验的路径可继续复用。

本版在纯摄像头规则语义下完成 Unity 内道整圈。直道速度指令上限为 2.0 m/s。279.37 m 用时 120.98 s，静态和移动锥桶均通过且无接触。662 个处理帧中 649 帧有有效控制。移动锥附近最长连续缺失 13 帧，随后恢复。里程 267.5–271.2 m 的分岔中，前方 3.5 m 的最大左偏从 0.764 m 降至 0.295 m。

- [本版 Unity 整圈两倍速视频](evidence/unity_camera_rules_branch_2x.mp4)
- [本版 Unity 试验结果](evidence/unity_camera_rules_branch_result.json)
- [早期静态锥桶试验](evidence/unity_inner_cones_result.json)

## 后续优化

- 继续验证复杂分岔、移动障碍和更高速度下的路径连续性。
- 补充红灯触发、借道通行和回归主路的逻辑，并进行闭环复测。

## Neo 实车并行工作区

在车端独立工作区内运行：

```bash
source /opt/ros/foxy/setup.bash
source /home/control/optimization_oa_ws/install/setup.bash
ros2 launch aiformula_frontend_demo vehicle.launch.py
```

此入口使用现有 ZED 左目原图、CameraInfo、相机 TF 和 gyro odometry。启动 semantic 与 opti_oa，通过 `enable_geometry:=true` 可同时启动几何配准诊断。相机及 TF 发布器由现有传感器启动流程提供。输出位于 `/front_demo`。

车宽初值 0.70 m 来自车端轮距 0.60 m 和轮胎模型宽度 0.10 m。两侧余量各为 0.10 m。原图分析宽 640 px，ROI 0.5，普通预瞄 4.5 m，直道预瞄 3.5 m。实测车宽、车道宽和投影精度需现场校核。这些数值均可通过 launch 参数调整。

启用红灯路线诊断时加 `red_detour_enabled:=true`，并根据实测灯高和布局设置 `red_signal_height_m`、`red_detour_layout`、`red_detour_trigger_m`。实车入口预置 A2 的 `red_keep_corridor`、`red_track_exit`、`red_track_exit_connectivity` 参数。普通规划使用该历史 profile 的路径连续性相关权重。红灯绕行默认关闭。

在 RViz 中以 `base_footprint` 为固定坐标系查看 `/front_demo/opti_oa/path`，在 rqt_image_view 查看 `/front_demo/opti_oa/band`，状态见 `/front_demo/opti_oa/status`。本入口仅发布诊断路径和掩码。

## Unity red-signal bypass baseline

The selected profile is A2 with connected-pavement exit validation, saved as [crossing_exit_connectivity.json](evidence/crossing_exit_connectivity.json). It uses the camera rules, the original vehicle-width settings, and the simulator's 1.65 m/s base and 2.0 m/s straight speed caps.

- The archived East run passed all four checkpoints and continued 3.019 m under ordinary planning after the correct North outlet handoff. [Result](evidence/unity_exit_connectivity_east.json)
- The archived West run passed all four checkpoints and verified its South outlet handoff and at least 3 m of ordinary travel. [Result](evidence/unity_exit_connectivity_west.json)
- The archived North-East and South trials of this profile did not complete. The saved profile leaves recovery, semantic outlet ranking, rolling corridor and independent direction experiments disabled. Each archived East and West result is a single run.

The evidence is from the local Unity harness. The current shared frontend source and historical trial profile are included here. Hardware validation remains pending.
