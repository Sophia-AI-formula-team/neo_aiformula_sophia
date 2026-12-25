# Concept Field 2.19.2 ｜ 12 月 21 日现场交接

本包是候选版。已做本机软件测试，需在 Jetson 上确认传感器、相机时延和电机响应。安装、核验都不启动驱动，动车由现场负责人决定。

2.19.2 只修正跨圈分段计时。用相机采集时间差累计实际秒数，跨段按两帧间的行程分摊。停车等待计入用时，重复帧不计。首圈闭合后的后台计算时间归下一圈。随包的 VALIDATION.md 为 2.19.1 历史回放，不能当作新版实车结果。构建和核验会执行 tools/test_segment_time.py。

## 代码位置

团队仓库 https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia 的 feat/concept-v626-live 分支。进 vehicle_concept，不在仓库根目录构建。离线包解压后进入同名目录。确认版本为 2.19.2，11 月的安装器、快捷方式与启动菜单不适用。不要执行历史 checks 下的脚本。

~~~bash
git clone --depth 1 --filter=blob:none --sparse -b feat/concept-v626-live https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia.git neo-concept-2192
cd neo-concept-2192
git sparse-checkout set vehicle_concept
git rev-parse HEAD
cd vehicle_concept
~~~

## 准备

- 进入本版交付目录（含 deploy.py、MODELS.sha256 和 SHA256SUMS）。D19R、试车和选路模型全部随包提供，不再从旧车或其他仓库寻找权重。
- 使用实际桌面用户。Ubuntu 20.04、Foxy、Python 3.8。保留 /home/workspace 及其 install/setup.bash、原车 init 和车机已有 Jetson CUDA、PyTorch、torchvision NMS、OpenCV、cv_bridge、NumPy、Qt、rosbag2 SQLite 环境。需要原车 common_python、vehicle、launchers、odometry_publisher、ZED、VectorNav、joy、ros2_socketcan 和状态发布器。不在车上临时换驱动或重装系统包。
- 确认车已固定、驱动隔离、急停可用。停止旧自动驾驶与相机、CAN、手柄相关启动组。先保存未归档日志。使用干净终端，不能继承旧 overlay。在原车目录外解包，进入包含本说明的部署目录。磁盘路径与归档位置须按实物确认。

~~~bash
set -eo pipefail
test -f /home/workspace/install/setup.bash
sha256sum --quiet -c SHA256SUMS
python3 -B deploy.py plan
~~~

plan 仅列出目标、旧目录和桌面入口。实际安装到 /home/conceptws，与 /home/workspace 同级。若目标已经非空，先核对属主、源码改动、录包、挂载和软链。仅在确认它是旧 Concept 且完整异盘备份校验无误后，将旧目录整体移出车机，保留原配置供查阅。不要覆盖非空目录、不要删除 /home/workspace。若依赖位于旧版 .venv，移走之前先核对新环境能导入上述模块。没有目标目录且桌面用户无权在 /home 下创建时，由管理员提供桌面用户拥有的空目录。

## 全新构建与替换

~~~bash
python3 -B deploy.py install
# ARCHIVE 指向已挂载、可写、位于 HOME 与工作区以外的外部归档目录
test -d "${ARCHIVE:?请设置外部归档目录}"
python3 -B deploy.py finish --archive "$ARCHIVE"
python3 -B /home/conceptws/deploy.py audit
~/.local/bin/concept-live --verify-install
~~~

install 从清单复制代码和核验过的模型，在空目录构建五包，检查安装来源、设备依赖，执行零输出状态机测试和合成画面推理。可复用识别出的 11 月旧环境 Python 库。失败时保留旧入口，先排除依赖问题，不使用未构建的目录。finish 对 plan 列出的历史 Concept 目录、启动脚本和快捷方式做外部 tar 归档并核对哈希，清退确认归属的旧版并核对新入口。未知文件、其他工作树、本地修改、挂载或审核失败时不要强删或跳过检查。若需回退，停止所有 Concept 进程，按归档恢复对应路径、入口并核验版本，不能让两套同时运行。

命令 ~/.local/bin/concept-live、菜单和桌面 Concept.desktop 都打开 /home/conceptws/Concept。首次执行若 GNOME 提示，确认指向上述路径后允许启动。保留 ~/concept-field 下历史数据。旧场次的 session219.json 设置须现场复核，测试用起步值不可照抄。

## 上机顺序

1. 清空试验区域，核对现场手动急停和手柄。独立窗口默认关闭输出。不要另启 allnodes、原车 LYA、独立 YOLOP、第二个 CAN 发送器。先看状态和画面，点录制，确认已开始。Qt 面板只用于实时操作。
2. 看首圈与飞驰上限。首次无起步和维持值时仅允许手柄测量。经现场许可、确保有停车空间后开启输出，按手柄直行分档测两轮起转和维持下限，松开，在调参中读取实测并应用。确认两值、首圈、飞驰上限依次不减。不能用猜测的下限替代试车。
3. 直控优先。车况、视野、手柄与转换器就绪后，由操作员点启动自动。先短段，确认当前决策、两路目标和轮速反馈匹配。手柄接管后自动锁住，松开后只可人工继续。切换控制器或改参数会暂停自动。LYA 用选中轨迹的三点和当拍速度算转向，默认上限 ±0.40。两种自动模式都限制内轮反转。独立急停不能由面板替代。
4. 短缺帧或轮速和陀螺短时错开会先归零。只等有效新指令，旧指令不续期。有效请求中断超过 500 ms 需人工继续。连续零指令默认 3 秒锁自动，停稳起 5 秒内新通路可自动恢复。手柄、急停、通信故障和无轮速响应等需排除原因后人工恢复。出现持续高延迟、反复掉零、两轮未响应或误判时停测，保存现场记录，禁止绕过保护。
5. 结束先关闭输出，再停录并等保存结果。检查 ~/concept-field/bags 最新场次的 coverage.json 及 ~/concept-field/logs、terminals。记录起步两路目标、实测转速、首个归零时间和原因、手柄接管与急停结果。缺失话题的 partial 单列。未经许可不要上传录包。

## 接线和定位

ZED 左图 /aiformula_sensing/zed_node/left_image/undistorted 配套 left/camera_info，按车机固定安装和配置处理。D19R 单次推理后进入选路，再经直控或本地 LYA 输出 /concept/auto_cmd。轮速来自 /aiformula_sensing/vehicle_info 的 0x711，VectorNav 来自 /aiformula_sensing/vectornav/imu，里程计为 /aiformula_sensing/gyro_odometry_publisher/odom。手柄经 joy_node 与 L2 映射。唯一门控通过 /concept/internal/motor_cmd、motor_can 和 /aiformula_control/motor_controller/reference_signal 将 0x210 送给唯一发送器。录包保存处理后的压缩输入和叠图，不录原分辨率相机。对照 /concept/decision 的 dt_ms、/concept/gate/status 的 clock_trace 和最终输出区分画面迟到、规划主动发零、门控等待和电机无响应。