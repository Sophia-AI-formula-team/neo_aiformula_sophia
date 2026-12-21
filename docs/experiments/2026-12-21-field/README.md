# 2026-12-21 车辆实验日志

收录至 10:05:08 JST 的配置、部署和静态验证。车端为 Jetson Orin。车辆行驶、真实相机识别及闭环控制待单独记录。

| 记录 | 版本和结果 |
|---|---|
| [AX3000 无线互通](wireless/README.md) | 5 GHz 专网独立于上网链路。两轮 SSH 复核和部署传输通过 |
| [YOLOP 准备包](../2026-12-21-yolop/DEPLOY.md) | Neo 准备提交 ffdf2624907411fc508c032adb5d244f27112fce。保留 A3 V14，增加 Threeway 37。两款各 60 次 CUDA 测量，中位数 311.64 和 324.62 ms。[原始数据](vehicle/yolop-isolated.log) |
| [Concept 计划](../2026-12-21-concept/README.md) | Field 2.19.2，提交 c98c214e0996a5f6c44d9366f484c70f406a99e0。5 包构建通过，D19R 合成图中位数 41.03 ms。[核验](vehicle/audit.log) |
| [现场改动](vehicle/selector.patch) | 选项 2 直接进入正式感知发布模式，相机未就绪时等待。已检查模拟相机等待和最终启动参数。[参数回执](vehicle/selector-final.log) |

## 复盘要点

- Threeway 分段计时使用 road0 样例、5 次预热和 12 次 CUDA 事件测量。车道解码 265.81 ms 是耗时最大的阶段。分段统计与两款 60 次预热分开测量，不能推算整车实时频率。整圈仿真曾越界，现场范围见[评估](../2026-12-21-yolop/ASSESSMENT.md)。
- 现场 A3 已在主工作区。部署时恢复清单要求的启动文件并将旧布局链接到现有权重、Python 环境和 ROS 安装。保留旧入口备份。原版安装包与现场选择器清单不同，现场四个文件位于 [selector](vehicle/selector/)。
- Concept 首次计划检查发现六个未跟踪编译产物，单独归档后通过。首次切换因缺少 .field-underlay 退出，按实际底层补写后通过。车载 SSD 保存旧安装和独立扩展备份。
- 初次菜单模拟用 echo 替换 exec，选 1 后模拟脚本继续执行了后续分支。最终用 exec echo 保持退出语义，两次选择各生成一条正式启动命令。原始日志中相机序列号已隐去。

[完整操作时间线](journal/README.md) · [现场回执目录](vehicle/) · [快捷方式](vehicle/desktop-check.log)

[车辆 AX3000 无线连接标准配置](../../vehicle/AX3000.md) · [主分支文档 PR #59](https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia/pull/59)

## 10:33 Threeway 37 加速切换

[上游脚本说明](https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia/blob/7f48ada0923217062aa2d5fd0e4e042ee73727ab/docs/experiments/2026-12-21-yolop/LATENCY.md) · [现场适配](latency/field.patch) · [四种方案和独立复测](latency/fast.log) · [入口核对](latency/fast-entry.log)

| 车端预测 | 帧数 | P50 ms | P95 ms |
|---|---:|---:|---:|
| 原版 Threeway | 20 | 316.62 | 319.64 |
| FP16 NHWC | 20 | 52.17 | 54.01 |
| FP16 NCHW | 20 | 49.70 | 51.64 |
| FP16 Graph NHWC | 20 | 50.12 | 51.34 |
| FP16 Graph NCHW | 20 | 47.28 | 50.48 |
| 选定 Graph NCHW 独立复测 | 60 | 46.49 | 57.10 |

按 20 帧 P95 排序，复测通过后已切换。四张合成图最小 IoU 为 0.99898，非车道输出摘要一致。真实相机到发布的延迟和行驶效果待测。现场入口保留两项菜单、先启感知等待相机的逻辑。回退使用同目录 field_fast.py 的 --rollback，须先停车退出控制和感知。

### Concept 2.19.2 手柄测量画面与录包 · JST

- 10:44:52–10:45:21 读取 10:39 场次的快照。5,274 条规划记录均为手柄测量模式，未保存原始框，无法从这份日志判定是否漏检。
- 10:47:20–10:47:48 核对正在运行的面板、驱动、录制话题、模型输出和文件清单。测量模式在跟踪前返回，原叠图依赖跟踪和几何复核。保留该返回逻辑，在独立副本构建，未关现场进程。
- 10:48:10 在控制发布后仅对 measure_only 读取同帧模型输出，保留模型自身后处理，不增加置信度阈值。有效框写入 /concept/decision 的 raw_detections 数组，每项为 class_id、score、xyxy（640×360 输入像素，左上和右下），空帧为 []。预览线程用同一数组绘制 RAW 标签。/concept/view/camera/compressed 为叠图，/concept/view/input/compressed 保留原图。沿用 GUI 录制列表。
- 10:49:00 五包构建、预检和两组各 8 项测试通过。Foxy 缺少 rosbag2_py，使用 ros2 bag record 和 SQLite 反序列化。
- 10:49:11 独立副本首次通过合成帧录包回读。10:49:30 备份车端原文件到 ~/Downloads/field-20261221/bbox1047/before，替换 src、build、install 的 drive.py 与 overlay.py，核对三处一致并更新清单与版本标记。新清单 SHA256 为 1047a72e0a10f39623e7b79a6d4d6f099526db20f908172b302e55173557bf9f。
- 10:49:40 正式安装目录预检与隔离录包回读通过。四个合成目标含 0.21 置信度样例，类别、像素坐标、分数、叠图边框、三路时间戳与原图 JPEG 均符合预期。测量请求仅在内存检查，保持零速零转向，未发布车辆指令。没有重启现场会话或实车试跑，真实相机画面待下次打开确认。

[手柄测量补丁](concept-bbox/bbox.patch) · [隔离录包测试](concept-bbox/smoke.py)

- 10:50:00–10:50:50 JST 补丁和测试推送 4281baa。旧会话收到 SIGINT 后 field_drive 退出码 -11，遗留等待管道的子进程，首次安装检查受阻。10:50:22 确认主进程已退出后仅终止该孤儿进程。再次 deploy.py audit 完成，终端、桌面和应用菜单入口均通过，D19R CUDA 合成 30 帧 P50/P95 为 41.64/50.45 ms。旧会话退出异常原因未定位。

### 手柄测量改用车辆障碍物跟踪结果 · JST

- 10:53:04–10:53:21 回读 10:51:30 手柄会话第 1276–1375 帧，7868 个原始框中 5608 个低于 0.20，仅 4 个达到 0.50。上一版把模型候选框全部画到了预览上。
- 10:54:49–10:55:14 核对 admission.json、Objects.update、race27.control_step 和 GUI。单独按 0.50 筛选会丢失已跟踪目标的低分续跟，故沿用车端建轨 0.50、关联续跟 0.30、时序记忆和地面复核。
- 10:55:36–10:56:25 修改 drive.py 和 overlay.py，独立构建五包，通过 16 项既有测试。手柄模式在指令发布后用独立历史运行 Objects.update，使用现有轮速与陀螺观测，未运行规划器。自动模式使用原控制结果。/concept/decision 中 objects 与 tracking.occupancy 记录处理后目标，raw_detections 仅供离线诊断。记忆目标不画旧框，轮廓与遮挡只标位置。手柄测量没有自动路线冲突判定。
- 10:56:23 隔离测试锥桶 0.39 不建轨、0.81 建轨、0.39 续跟、0.11 仅有记忆，间隔超过 300 ms 重置。合成录包回读核对同帧图像、分数、框、测量零指令和原图。
- 10:56:43–10:56:55 备份旧版至 ~/Downloads/field-20261221/bbox1047/before-tracked，核对 src、build、install 与清单 90d80ed6bec9be41c36ea1cae33f528630c88bcb9238b5319b1180d7b40d645a。正式目录预检与隔离录包测试通过。
- 10:57:16–10:57:22 只读配对旧会话 4561–4600 帧 JPEG 和决策，在正式目录回放。3067 个候选，行人/车/锥桶最高分 0.486/0.428/0.469，独立冷启动跟踪无输出。跟踪耗时中位数 4.96 ms，P95 7.90 ms。压缩图无原始分割掩码，时延以请求时间近似，不能等同完整实车实测。未重启旧会话。

[替代前版的完整补丁（基于原始 2.19.2）](concept-tracked/tracked.patch) · [跟踪与录包测试](concept-tracked/tracked_test.py)

### F01 · 11:09 正前方锥桶实时跟踪中断

[同帧原图、GUI 和逐帧数据](failures/01-cone-memory/README.md)。连续 45 帧都有锥桶候选，均未重新达到强确认分数，只剩位置记忆。

### F02 · 手柄接管时关闭输出

[8 次失联的门控、轮速与下限测量复盘](failures/02-manual-link/README.md)。

### 13:06 Concept 主动测量

[Vmin 操作、构建与测试记录](concept-vmin/README.md)

### 13:13 Concept 手柄

[UDP 接入和控制门心跳验证](udp-concept/README.md)

### 13:21 Vmin 手动设置

[双轮起转错时拒收与修复](vmin-override/README.md)

### 13:26 自动驾驶中断

[按钮闪烁、UDP 超时和短时归零统计](failures/03-auto-drop/README.md)

### 13:29 Concept 连续输出

[就绪条件、最新帧处理与手柄心跳恢复](continuity/README.md)

### 13:39 Concept 自动录包

[冲突时间线、独立录制话题、装车与隔离复测](record-mirror/README.md)

### 13:47–13:56 Concept 实时地图与延迟

[实车回放、UDP 和车端补丁、分阶段延迟及同帧对比](live-map/README.md)

### 13:57–14:01 ZED X

[发布前延迟、SDK 直接取帧与限频对照](zed-latency/README.md)

### 14:03–14:07 原生 60 Hz

[实测 ZED X → ROS → D19R，原配置与去限频对照](zed-latency/hz60/README.md)

### 14:08–14:11 原生取帧与隔帧发布

[60 Hz 取帧、30 Hz 发布三组对照](zed-latency/hz6030/README.md)

### 14:13 Concept 正式部署

[60/60 驱动、启动接线及安装后实测](zed-latency/deploy60/README.md)

### 14:14–14:17 首圈闭合复盘

[实车轨迹、复位时间、观测缺口与离线求解](loop-review/README.md)

### 14:48–15:01 Concept 设备冲突与地图显示

[故障日志、实测、补丁与首圈回放](gui1456/README.md)

### 15:14–15:22 Concept 设备释放和首圈闭合

[占用记录、闭合修复、回放数据与验证结果](close1516/README.md)

### 15:24–15:28 自动控制间断复盘

[指令有效期、软件输出和本场轨迹](run1524/README.md)

### 15:34–15:48 低速控制和规划延迟

[故障定位、补丁、Jetson 回放与录包索引](ctrl1534/README.md)

### 15:52 实车控制与建图

[四段自动、转向、UDP 中断及建图截面](run1552/README.md)

## 16:19 数据回收与无线配置更新

[全部录包和日志索引](archive/README.md) · [Drive 当日原始数据](https://drive.google.com/drive/folders/17wmD7X8MIXvSsMQt2HJ4HgrkRiO7Poy9) · [AX3000、共享上网和 UDP 手柄时间线](wireless/README.md) · [操作日志](journal/README.md) · [Drive 回读](archive/checks/drive.tsv)

实车录包共三份。01 为 13:35 话题冲突，02 为 15:27 控制基线，03 为 15:55 复测。04 为当天原始日志与相关附件。05 覆盖 04 中仍在写入的 13 份文件，已收齐 15:52 场次至 16:18:29.740 的关闭记录。分卷还原与各场次时间详见索引。
