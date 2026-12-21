# 2026-12-21 现场实验记录

日本时间 JST。本机准备、安装和复核按执行时间记录。

- 09:45:16 查询团队 GitHub 仓库、分支和发布记录。定位 Neo 的 experiment/vehicle-prep-20261221，提交 ffdf2624907411fc508c032adb5d244f27112fce。
- 09:45 读取 AGENTS.md、当日 Concept 计划和两个部署说明。确认 Concept 独立使用 feat/concept-v626-live 的 c98c214e0996a5f6c44d9366f484c70f406a99e0，Field 2.19.2。YOLOP 只更新独立选择器和对应运行包，保留 A3 V14。Threeway 37 整圈仿真曾越界，交接限定先静态再短段。
- 09:46:10 核对 Drive 的两个权重文件和 GitHub 的校验清单。复用本机已有 A3 V14 原件，下载 Threeway 37。
- 09:46 旧本地浅仓库无法作为 Git 共享对象源，全仓下载会包含历次实验资料。改为按部署目录稀疏克隆两条分支，停掉重复全仓传输。
- 09:46:44 校验 YOLOP 源目录 31 条 SHA-256、ZIP 摘要和压缩完整性、两份权重，全部通过。离线文件置于 field-20261221/yolop/。
- 09:47 逐项读取 YOLOP ZIP 内部清单并验证文件摘要，全部通过。准备分支工作树干净。
- 09:48:53 Concept 稀疏克隆完成，提交与交接固定值一致。vehicle_concept 内 182 条文件和 13 条模型摘要全部通过。五个 ROS 包包含独立 motor_controller。VALIDATION.md 属于 2.19.1，车机环境、实车接线及 2.19.2 运行表现待现场核验。本阶段仅本机下载与校验。

[YOLOP 交接](../../2026-12-21-yolop/DEPLOY.md) · [Concept 现场计划](../../2026-12-21-concept/README.md) · [Concept 安装说明](https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia/blob/c98c214e0996a5f6c44d9366f484c70f406a99e0/vehicle_concept/DEPLOY.md)

## AX3000 专网复核

- 09:51:26 读取「配置 AX3000 无线互通」交接，确认本机 AIFormula-Link 在 enp1s0，地址 192.168.30.2。PicoCELA 使用 wlp2s0。
- 09:51:40 严格校验已知 SSH 主机密钥并登录 control@192.168.30.3，车端为 control-desktop。SSH_CONNECTION 和双向路由确认使用本机 enp1s0 和车端 USB eth1。
- 09:51:59 正向 ICMP 60/60，均值 1.559 ms，最大 2.113 ms。车端反向 10/10，均值 1.567 ms。第二次 SSH 登录按默认路由建立，跳过一次预热，50 次回显全部一致，中位 1.759 ms，P95 2.444 ms，最大 2.558 ms。仅短时连接测试。

## 车端部署 · AX3000

- 09:52:31 通过专网登录，剩余 32 GB。发现已有 MapAssist allnodes、相机、手柄、motor_controller 和 CAN 发送器。OrinSSD2000 当时未挂载。
- 09:52–09:53 传输两套材料，共 344 个文件 195,896,635 字节，位于车端 ~/Downloads/field-20261221。复核主工作区中两个 allnodes 的 launch_yolop_a3 均为 false。11 月整合已将 A3 迁入主工作区，旧选择器改成 vehicle-command。
- 09:53:18–09:53:21 被动读取 CAN，前两秒 200 条 0x210 和 20 条 0x711 全零，再检查一秒后向既有 launch 7061 发送 SIGINT，复核驱动进程退出。车端 ZIP、权重及两个源清单通过。首次 Concept plan 因旧仓库存在六个未跟踪编译文件而退出。
- 09:53:41 挂载车载 OrinSSD2000 到 /mnt/aiformula-wrapup-orin，建立独立归档 field-20261221 和空目标 /home/conceptws。核对旧仓库只有主工作树，备份六个 .so 并用 tar 比对，移入归档，移除空的 Git worktrees 子目录。
- 09:53:51 第二次 plan 识别 10 个旧目录及 3 个入口，启动 Concept 安装。迁移旧环境，使用原 /home/workspace/install/setup.bash。
- 09:54:18 备份旧 YOLOP 的启动文件、入口和缓存到 SSD。恢复清单要求的 yolop_a3.launch.py（ef0ad809），使用符号链接接回现有 V14 权重、节点和 Python 环境。两款模型顺序执行 GPU 离线样例。未修改 allnodes 或主工作区电机代码。
- 09:54:58 Concept 首次 finish 因上游安装器未写 .field-underlay 而中断。确认 base.sh 实际解析到底层 /home/workspace/install/setup.bash，写入同一路径后重新执行原版 finish。
- 09:55:24 YOLOP 离线预热、样例与目录检查通过，旧 1120 桌面入口移到 SSD，终端及菜单选项改为 A3 V14 和 Threeway 37。
- 09:55:15 重新开始 finish。原版安装器校验 SSD 归档后移走旧目录，在旧目录不可用时复测，再切换入口。旧安装备份 /mnt/aiformula-wrapup-orin/field-20261221/old-concept-1797814536450228885.tar。
- 09:55:39–09:55:44 复核交互终端命令、YOLOP 两项菜单、V14 Python 导入和 ros2 launch --show-args。菜单以 EOF 退出。
- 09:56:46 完成 Concept 旧版清退和入口切换。09:56:49 核对两套桌面、应用菜单的名称、命令、可执行位、脚本语法和 GNOME 信任标志，刷新菜单缓存。
- 09:57:06 Concept audit 通过，调用了 concept-live --verify-install。5 包构建 9.66 秒，8 项门控测试和 8 项分段测试通过。D19R 合成画面 CUDA p50/p95 分别 41.03/42.32 ms。构建时有关闭 Python 字节码编译和 PyTorch TypedStorage 弃用提示。
- 09:57:13 未见车辆 launch、电机、CAN 发送器、相机、感知或 Concept 窗口进程。未发现已保存的 session219.json。初次 YOLOP 预热与 Concept 复核部分重叠，单独复测记录见车端回执。
- 09:57:20–09:58:15 通过已装入口执行 yolop --warmup，CUDA 离线样例通过。每款 60 次，A3 V14 p50/p95 为 311.64/330.97 ms，Threeway 37 为 324.62/332.43 ms。独立复测仍较慢。未进行实车或相机测试。SSH 回读部署与测试记录到本机。[YOLOP 独立复测](../vehicle/yolop-isolated.log) · [Concept 审计](../vehicle/audit.log) · [入口检查](../vehicle/desktop-check.log)

## 选择器工作流与性能复核

- 10:03:26 检查实装选择器、allnodes 和 MapAssist 接线。原包要求二次输入 READY，且相机尚未发布时 Threeway 会退出。allnodes 启动底层，相机及电机接口通过 mapassist_allnodes，原自动链仍使用独立 MapAssist 和 LYA。
- 10:03–10:04 车端 Orin CUDA 事件拆分，road0 原图 640×360，网络输入 1152×640。预热 5 次、统计 12 次。解码车道中位 265.81 ms，共享主干 29.91 ms，FPN/RPN/ROI 合计约 15.60 ms。详见 [分段回执](../vehicle/threeway-profile.log)。
- 10:04:06 生成车端选择器改动，选 2 直接走正式感知话题，相机未起则等候。同步更新本机部署清单。10:04:37 确认旧版菜单进程仍停在终端输入并占锁，退出该菜单。
- 10:04:54–10:05:08 备份旧入口到车端 Downloads/field-20261221/selector-original，切换并核对文件摘要。模拟相机延迟出现通过。使用 exec echo 替换最终启动做参数核对，两项均为 shadow:=false。allnodes 仅解析启动参数，未启动车辆。[最终入口检查](../vehicle/selector-final.log) · [差异](../vehicle/selector.patch)
## GitHub 归档

- 10:06:29–10:07:04 核对 Neo 公开仓库 ID、推送地址、准备分支与主分支。回读两端网络配置和 AX3000 对话。专网凭据保留在现场电脑，设备序列号在公开日志中隐去。
- 10:08:01 汇总部署、短时网络验证、远程桌面、性能及选择器证据。首次提交缺 Git 身份，按上次实验的 GitHub noreply 身份配置两个本机克隆。
- 10:08:26 实验分支首次推送 9dd1c6d，含 32 个文件。
- 10:09:22 独立文档分支推送 14e81db，建立 [标准配置 PR #59](https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia/pull/59)。实验分支同步收录配置全文。
- 10:24:39–10:25:13 JST 核对 Neo 的准备分支、实验分支、标签、发行版及 PR，并查可访问 Drive、本机和车端下载目录。当前可定位的当日选择器补丁为 selector.patch，变更二次确认与等待相机逻辑。未定位额外的新修复包，未改车。
- 10:30:23–10:31 JST 新发现 experiment/yolop-1221-latency 的 7f48ada，下载 LATENCY.md、yolop_fast.py 并核对 Git 对象。只读 SSH 回读现用清单为 4c657099，脚本要求原始 45a6bc41，在基准测试前即会退出。此轮仅检查，未切换或启动。
- 10:32:09–10:32:23 核对车端无运行中控制或感知进程。确认现场选择器 4 个文件摘要一致，适配 7f48ada 的输入清单并保留车端菜单选项，原有验证阈值不变。
- 10:32:23–10:33:01 Jetson Orin 进行四种车道解码加速筛选，20 帧基线 P50/P95 为 316.62/319.64 ms。按 P95 选择 half_graph_nchw，新进程 60 帧复测 46.49/57.10 ms。四张合成图最小 IoU 0.99898，物体和信号输出摘要一致。激活 yolop-1221-fast-1669a57e1d57。
- 10:33:11–10:33:14 核对终端与两个桌面文件指向同一入口。模拟最终参数确认 1 为原 A3，2 为加速 Threeway，选完即进入正式话题且保留等待相机逻辑。本轮没有启动 ROS、相机或车辆控制。
