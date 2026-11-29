# 单帧相机语义与 Opti OA 实验

三个独立的 ROS 2 可执行入口都位于 perception 下的 aiformula_frontend_demo 包。

| 入口 | 输入 | 输出 |
| --- | --- | --- |
| semantic | 前视图像、CameraInfo、车身到相机的 TF | 当帧车身坐标下的路面、标线、障碍与通行掩码 |
| geometric_hash | 语义观测、里程计 | 局部几何哈希与点到曲线配准的诊断结果 |
| opti_oa | 当帧语义观测 | 通过整带检查的局部路径、通行带和状态 |

默认 replay.launch.py 运行 semantic 与 opti_oa。通行带和中心线每帧重新计算。geometric_hash 可独立启动，用于诊断局部配准。独立节点的结果发布在 /front_demo 下。

斑马线和横向标记发布通行标记。已经确认的斑马线保留可见漆面，近端条纹被画幅裁短时使用整组形状维持识别。双白实线、绿地、路外和障碍物参加整带的逐像素禁行检查。

识别到可靠的纵向虚线时，优先在自车所在一侧规划。主路受已识别障碍阻塞且同侧通行带不足时，再评估跨线通行带。规划按带宽、道路净空、路径长度、曲率和近端转向评分。纵向虚线与单实线的留距作为软代价，默认目标为通行带边缘距漆边 0.25 m，可通过 launch 参数 `line_clearance_m` 调整。

## 回放

准备 ROS 2、NumPy、OpenCV、ONNX Runtime、相机标定和匹配的 YOLOP 640×640 ONNX 权重。依赖的 optimization_oa 包来自 PR #52。以下命令从仓库根目录运行。

```
colcon build --base-paths workspace/src --symlink-install --packages-up-to aiformula_frontend_demo
source install/setup.bash
ros2 launch aiformula_frontend_demo replay.launch.py model:=/absolute/path/yolop-640-640.onnx
```

根据录包调整 image_topic、image_kind、info_topic、body_frame 和车宽等参数。输入 Bag 需要相机图像、标定和相机 TF。inference_provider 默认 auto，可选 cpu 或 dml。dml 需要安装支持 DirectML 的 ONNX Runtime。独立查看几何配准时可运行以下命令，里程计话题和车身坐标系按实际录包设置。

```
ros2 run aiformula_frontend_demo geometric_hash --ros-args -p odom_topic:=/odom -p body_frame:=base_link
```

## 当前进度

前视相机语义、通行带规划和现有 LYA 跟踪的闭环在 Unity 中已基本跑通。相同的内道起点与前方 9 m、17 m 两个锥桶配置完成一圈。赛道参考圈长 279.35 m，仿真用时 157.33 s。两个锥桶均通过，无碰撞，三个车轮全程留在柏油上。825 帧中有 814 帧生成可供 LYA 跟踪的路径，最长连续缺失为 2 帧。

- [Unity 整圈两倍速视频（80.1 秒）](evidence/unity_inner_cones_2x.mp4)
- [Unity 试验结果](evidence/unity_inner_cones_result.json)

## 后续优化

- **路径最优化**。继续优化候选选择、近端转向和曲率连续性，并减少复杂边界下的短暂无路径。
- **红灯绕行**。补充红灯触发、借道通行和回归主路的完整逻辑，并进行闭环复测。
