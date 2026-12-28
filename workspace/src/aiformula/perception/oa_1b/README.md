# 主线车端部署 · OA 1B 0.1.3

`mapassist_b` 是第三个终端的可选入口。它使用主线的 MapAssist 启动文件，启动 OA 2.1 和独立的 `oa_1b` 灯态复核节点。安装范围是 OA 1B 专用发行目录、一个用户命令和一个桌面图标。

## 四个终端

| 顺序 | 命令 |
|---|---|
| 1 | `allnodes` |
| 2 | `yolop`，原菜单可选 `1`（A3 V14）、`2`（A4）或 `3`（A4L） |
| 3 | 旧版用 `mapassist`。实验外圈用 `mapassist_b outer`，内圈用 `mapassist_b inner` |
| 4 | `lya` |

等第三个终端显示 `OA1B_CAMERA_READY`、已选的车道点前缀和 MapAssist 启动信息，再开 LYA。桌面图标 **1121 MapAssist B** 默认外圈，右键 **Inner** 选内圈。实验的停车位置起测阈值是 **50 个去重红像素**，可用 `mapassist_b inner 50` 显式指定。内、外圈最小转弯半径是 6.0 m、5.5 m。[1120 旧版部署说明](../../../../../docs/experiments/2026-11-20-mapassist/AV314_DEPLOY.md)

对分开启动的 MapAssist 车端链路，现有 `allnodes` 快捷方式应关闭内置 YOLOP，并将电机输入设为 MapAssist 的最终控制话题。直接使用主线的 Allnodes launch 时，在已加载车端 ROS 环境的第一个终端执行以下等价入口，然后在第二个终端照常开 `yolop`。

```bash
ros2 launch launchers allnodes.launch.py launch_yolop_a3:=false \
  motor_cmd_topic:=/semantic_drive/map_assist_045/diagnostic_cmd_vel
```

在第三个终端按 Ctrl+C 或关闭窗口，会结束本次 MapAssist、OA、选择器、停车仲裁和 OA 1B 节点。Allnodes、YOLOP、LYA 继续由各自终端管理，整车结束时在各自终端退出。在相同车机用户、ROS 域和 `XDG_RUNTIME_DIR` 下，两个第三步入口共用一把原启动锁。切回旧版时先退出 `mapassist_b`，再开 `mapassist`。

## 部署 agent 安装

用原车用户从干净的主线检出安装。OA 1B 使用 ROS Foxy、系统 Python、OpenCV 和 NumPy，由原 `yolop` 入口决定模型与运行环境。参数是车端用同一主线源码构建的 ROS `setup.bash`。安装器比对两个已安装的 MapAssist launch 与 Git 提交内容，记录该环境和文件摘要，并检查系统 Python 能导入 OA 1B。环境或摘要不一致时，先核对对应的车端安装。未传参数时使用 `/home/workspace/install/setup.bash`。

```bash
git clone --filter=blob:none --sparse --branch main \
  https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia.git ~/neo-mapassist-b
cd ~/neo-mapassist-b
git sparse-checkout set workspace/src/aiformula/perception/oa_1b
git log -1 --format='%H %s'
bash workspace/src/aiformula/perception/oa_1b/scripts/install.sh /home/workspace/install/setup.bash
type -a allnodes yolop mapassist mapassist_b lya
```

安装器只构建 `oa_1b` 到 `~/aiformula_runtime/mapassist-b/<完整 Git 提交>`。若 `~/.local/bin` 不在 PATH，用 `~/.local/bin/mapassist_b`。升级或撤下时先退出第三步，核对 `readlink ~/.local/bin/mapassist_b` 指向已有 OA 1B 发行目录，并核对 `1121-mapassist_b.desktop` 的 `Exec`，再移除这两个实验入口。升级时随后运行新版安装脚本。安装脚本遇到同名自定义入口会停止。

## 接线与现场核对

| 方向 | 话题 |
|---|---|
| 原版供给 OA 1B | `/aiformula_sensing/zed_node/left_image/undistorted` 和 `/aiformula_perception/yolop_a3/detections`，按相同源时间戳和相机坐标系配对。里程计及 MapAssist 状态用于确认车停稳 |
| OA 1B 到原 MapAssist | `/oa_1b/traffic_light/state`（String）与 `/oa_1b/flag_stop`（Bool）。仅本实验启动实例改订阅路径。逐帧来源、原灯态和原／去重像素见 `/oa_1b/detections` |
| 原选点、避障和 LYA | 启动器从 ROS 图选择唯一一组同节点发布的 A/B/C。主线 Allnodes 用 `/processed_point_{a,b,c}`，旧车端用 `/original_processed_point_{a,b,c}`。OA 2.1 的 `/semantic_drive/map_assist_045/oa_triplet` 接选择器和 LYA |
| 到电机 | LYA 的 `/semantic_drive/map_assist_045/lya_cmd_vel` → MapAssist 的 `/semantic_drive/map_assist_045/diagnostic_cmd_vel` → 原电机仲裁和 CAN |

整条链只有原 `yolop` 执行模型推理。OA 1B 在 CPU 上对检测框内的红像素去重。红灯已确认且车停稳时，记录原检测框中的红色亮区。原检测暂报 `unknown` 时，只在同一区域检查当前红色连通区域的面积、宽高比、填充率和重叠。连续两帧满足才补红，检测到绿灯会立即取消关联。复核输出标明 `oa_1b_red_region`。现场应记录同戳原输出、实验输出、首次达阈值的距离以及停稳后灯牌可见性。台架数据见 [验证记录](VALIDATION.md)。
