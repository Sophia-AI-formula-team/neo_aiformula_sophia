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
