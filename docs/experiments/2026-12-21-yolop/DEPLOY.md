# 1221 YOLOP 车机部署与交接

## 安装前

在 Jetson 的 control 账户操作，不用 sudo。先停止旧 YOLOP 和录包，车辆保持静止、控制输出禁用。核实 `type -a yolop yolop-launch`，确认没有用 alias 或其他路径截获命令。检查 11 月已装的 ROS 2 Foxy、`/home/workspace/install`、原车 Python 3.8 运行时和 NVIDIA Torch，保持现用 ROS_DOMAIN_ID。无需重建工作区。不可把整个历史分支覆盖到车端。

[新版必需文件](https://drive.google.com/file/d/11hdYbgpVTfRI3zHTpyVXEk3Wj3qRtB8c/view?usp=drivesdk) 保留文件名。原车 A3 已存在时不用再次下载。[A3 V14 备用文件](https://drive.google.com/file/d/1ES7NiQh6cVjQYFBW0bw7cTxIkZoErQul/view?usp=drivesdk) 仅用于核对或恢复原件。二者校验值见 [weights.sha256](weights.sha256)。将 ZIP、同名校验文件和新版权重放入 ~/Downloads。仅在可信工作目录解包。

```bash
cd ~/Downloads
sha256sum -c YOLOP-20261221-deploy.zip.sha256
unzip -q YOLOP-20261221-deploy.zip
cd YOLOP-20261221
sha256sum -c SHA256SUMS
bash prepare.sh "$HOME/Downloads/YOLOP-20261221-Threeway-37.pth"
```

逐行执行，任何校验失败均停止。使用仓库源码时直接进入本目录执行最后两行。要复装请使用已核对的干净解压目录。

## 覆盖行为

- 用系统实际安装的 launchers 前缀检查 yolop_a3.launch.py、allnodes.launch.py 及存在的 allnodes_2.launch.py。要求车上两份 allnodes 的 launch_yolop_a3 默认值仍为 false。分支里的历史默认值可能不同。若发现漂移，先与 [11 月车机差异](https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia/blob/9d8e4db2d5430c371df2b27b44c751edc6096821/docs/experiments/2026-11-19-yolop-selection/local-defaults.diff) 核对，禁止重复拉起感知。
- 保留 `~/aiformula_runtime/yolop_a3_v14_20261012`。安装程序先核对两套权重、运行时代码和启动器摘要，在临时目录顺序做两款模型 CUDA 预热与对照，不启动 ROS 节点。摘要、样例或互斥检查失败时不切换入口。
- 新目录为 `~/aiformula_runtime/yolop-20261221`。覆盖 `~/.local/bin/yolop`、`~/.local/bin/yolop-launch`、`$(xdg-user-dir DESKTOP)/YOLOP.desktop` 和 `~/.local/share/applications/aiformula-yolop.desktop`。若 GNOME 提示未信任，核对 Exec 后右键允许启动。
- 四个入口复核成功才清除 11 月 19 日旧选择器、A4/A4Light 运行包、独立环境、源码副本、包缓存和旧入口备份。已知旧路径下其他现场记录保留。未知来源的快捷方式、改过的旧选择器、被占用的锁会阻止覆盖。不要整目录删除 aiformula_runtime。
- 原部署路径和其他控制程序保持不变。新版复用 V14 编码器，只替换车道头，不并行运行两套网络。不可把 Threeway 的 pth 覆盖原车 shared_best.pth。

## 验收与使用

```bash
hash -r
type -a yolop yolop-launch
readlink -f ~/.local/bin/yolop
grep '^Exec=' "$(xdg-user-dir DESKTOP)/YOLOP.desktop" ~/.local/share/applications/aiformula-yolop.desktop
yolop --check
yolop --warmup
```

期望终点为 `/home/control/aiformula_runtime/yolop-20261221/yolop.launch`，两份桌面入口均执行 `/home/control/.local/bin/yolop-launch`。核对旧目录的 yolop.launch、bundles、foxy-env 已消失。分别从终端、桌面和应用菜单打开，仅见 1、2。逐个退出再试下一个。

1. 用车上原 allnodes 启动相机和原有下游，确认仅一个左相机源、没有已运行的感知。另开终端按[录包说明](BAGS.md)准备。
2. `yolop` 选 1 或 `yolop a3`。确认 A3 V14 和七个正式话题。先记录基线。切换前 Ctrl-C，确认原感知发布者退出。
3. `yolop --shadow` 仅供静态检查。观察 /a3_shadow/lane_mask 与 /a3_shadow/experiment，检查实际帧率、端到端延迟、分支与灯色。不要启用控制。完成后 Ctrl-C。
4. 团队确认短段条件、接管和停车准备到位后，`yolop` 选 2，输入 `READY` 才发布至正式感知话题。确认 /vectornav/experiment 中 profile=threeway_37、mode=vehicle、摘要符合清单。确认每个正式话题只有一个发布者，沿用原 MapAssist 或 MapAssist B 与 LYA 流程。此入口不启动控制器。
5. 异常时按团队停车流程先停止车辆、退出控制，再 Ctrl-C 停止感知。确认发布者退出后 `yolop a3` 回到原版。若选择器本身不可用，先核对 A3 原件和无重复发布者，再从原 Foxy 终端执行下方兜底命令。记录异常场次，不删除失败数据。

```bash
source /opt/ros/foxy/setup.bash
source /home/workspace/install/local_setup.bash
ros2 launch launchers yolop_a3.launch.py deployment_root:="$HOME/aiformula_runtime/yolop_a3_v14_20261012" start_camera:=false start_lane_publisher:=false shadow:=false
```
