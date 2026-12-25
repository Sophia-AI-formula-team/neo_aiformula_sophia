# Concept 1121 + Opti OA 实验

独立分支为 `experiment/20261221-concept-opti-oa`。Concept 的完整源码和配套文件取自
`6793a13c0a1a22c127accb452ef65a206d6f415d`，OA 取自 PR #60 的 `39c3491`。
这份分支的 ROS 入口仍是 **`ros2 run concept live`**，沿用 Concept 的控制器选择和原驾驶面板。

## 接线

1. Concept B1.4 按原流程输出同步的 640×360 图像、道路、标线和检测框。适配层在已有的
   校准参考画面上生成 OA 的可通行区、路面禁区和障碍层，使用 ROI 0.5 和 Concept 的
   0.76 m 车身宽度。相机、检测模型、阈值文件和 ROS launch 参数沿用原版。
2. OA 在相机画面里搜索检查过宽度的通行带，再把中心线转换到车身坐标。Concept 的
   Pure Pursuit 或 LYA 使用这条中心线，沿用原控制器参数、速度上限和电机约束。
   每条非零指令都在与原道路观测相交的通行范围内执行 Concept 的制动检查。
   路径不足或制动检查失败的有效输入帧发零。缺少同步车况时停止发布新指令，
   由原门控按新鲜度超时归零。原采集和指令新鲜度时限均为 0.5 s。
3. 原 `/concept/gate` 仍负责唯一的电机输出、手柄优先、暂停、恢复和急停，驱动节点
   仍发布 `/concept/auto_cmd`。原候选搜索和 H12 排序退出这条运行链路，H12 文件留在
   完整副本内供历史重放。B1.4 权重继续由原路径加载并校验。
4. GUI 的相机图使用 OA 通行带、中心线和障碍叠图，录包保存同一帧的压缩图。
   黄色预览只用于观察。RViz 局部图显示已检查的 OA 中心线，累计地图和 GUI 操作沿用
   Concept。没有完成同步规划的帧时，面板显示最近的 OA 图及其时间状态。

| 数据 | 实验中使用的话题 |
| --- | --- |
| 原 B1.4 帧 | `/concept/perception/frame` 或原车内进程传输 |
| 规划与控制判定 | `/concept/decision` |
| OA 相机叠图 | `/concept/view/camera` |
| 录包叠图 | `/concept/view/camera/compressed` |
| OA 局部中心线 | `/concept/view/local` |
| 原门控状态 | `/concept/gate/status` |

## 车机独立构建和验证

以下供后续明确安排实测时使用。将本分支签出的完整源码放在
`~/src/neo-concept-opti-oa`。车机原 Concept 1121 环境继续提供 Foxy、底层设备包、
本机校准、Qt/Torch 依赖和核验过的 B1.4 权重。实验构建写入独立目录。

```bash
repo="$HOME/src/neo-concept-opti-oa"
original="$HOME/concept_1121_ws"
experiment="$HOME/concept_opti_oa_ws"
source "$original/activate_concept.bash" --base-for-build
mkdir -p "$experiment"
cd "$experiment"
perception="$repo/workspace/src/aiformula/perception"
colcon build --base-paths "$repo/vehicle_concept/src" \
  "$perception/optimization_oa" "$perception/aiformula_frontend_demo" --parallel-workers 2
```

在干净 Bash 中加载原设备环境与实验 overlay。首次运行前复制原 Concept 保存的配置，
之后面板写入实验副本。模型仍读同一数据路径。

```bash
repo="$HOME/src/neo-concept-opti-oa"
original="$HOME/concept_1121_ws"
experiment="$HOME/concept_opti_oa_ws"
source "$original/activate_concept.bash"
source "$experiment/install/local_setup.bash"
python3 "$repo/vehicle_concept/checks/check_overlay.py" "$experiment"
ros2 pkg prefix concept_drive
ros2 pkg prefix aiformula_frontend_demo
ros2 pkg prefix optimization_oa
original_config="${XDG_CONFIG_HOME:-$HOME/.config}/concept"
if [[ -d "$original_config" && ! -e "$experiment/config/concept" ]]; then
  mkdir -p "$experiment/config"
  cp -a -- "$original_config" "$experiment/config/concept"
fi
export XDG_CONFIG_HOME="$experiment/config"
ros2 run concept live
```

三个包的前缀应指向实验安装目录。启动后仍按原 Concept 流程进入 GUI，原电机门默认
暂停并禁用输出。用历史时钟回放时，可运行
`ros2 run concept live mode:=replay device:=cpu use_sim_time:=true`，同时提供原 Concept
需要的 `/clock`、图像、相机信息、轮速和陀螺。

## 离线验证

在 Windows 上编译了 Concept 的串行原生模块，用随仓的 5 帧 `moving-lap-start`
检测和车况记录运行完整的驱动决策流程。两种原控制器均收到 5 条完整 OA 通行带。
Pure Pursuit 有 4 帧通过制动检查并生成非零请求，LYA 有 3 帧。其余帧按检查结果给零。
同步叠图随每帧生成。冷启动帧的计算时间超过 0.5 s，不能根据本机回放推断实车时延。

当前交付是本机分支实验，车机尚未部署或启动。实机的计算延迟、近距绕行、手柄接管和
停车结果要在授权后的同车复测中确认。
