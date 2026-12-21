# 12 月 21 日 Threeway 37 车端延迟复测

面向原车已装的 1221 套件，入口为 ~/aiformula_runtime/yolop-20261221/yolop.launch。只需下载本目录的 [yolop_fast.py](yolop_fast.py)。不需要重新下载权重、改 ROS 工作区或安装依赖。

## 操作

先停车、退出控制，停止 YOLOP。使用 control 账户，保持原车电源、散热和负载条件，打开原 Foxy 终端，在脚本目录执行。请勿用 sudo。

```bash
source /opt/ros/foxy/setup.bash
source /home/workspace/install/local_setup.bash
set -o pipefail
python3 -B yolop_fast.py --apply 2>&1 | tee "$HOME/yolop-fast-$(date +%Y%m%d-%H%M%S).log"
```

不带 --apply 只测量。只有末尾出现 Activated 才表示切换成功。脚本不启动 ROS 节点。保留原菜单和权重，在旁边建运行目录并切换 yolop-launch 软链接。选项 1 仍为原车 A3 V14，选项 2 为加速后的 Threeway 37。原车 A3 也有高延迟，不用于解决本次延迟问题。

- 保留 640×360 相机输入和原模型预处理。只改车道解码，比较 FP16 的 NCHW、NHWC 及各自 CUDA Graph 版本。每帧一次共享编码，保留原检测和信号路径。
- 以 4 张合成启动图与同机原版比较，逐图检查车道掩码 IoU 至少 0.985，非车道输出摘要一致。逐项测 20 帧，取合格者中 P95 最低的一项，另起进程再测 60 帧。两个阶段均要求预测 P50 比同机原版低至少 20%，P95 低于原版且不超过 100 ms。可用 --p95-ms 收紧。100 ms 为本次筛选目标，不代表允许接控制的时延预算。
- 若未通过或报错，保留测量日志并停止本次切换。不要降低验证要求。若通过，先在静止状态下打开原相机，单独运行 yolop --shadow，核对实际帧率、分支、信号灯、锥桶、时间戳和端到端延迟。/a3_shadow/experiment 新增 lane_mode 和 predict_ms，每 30 帧打印一次。比较 source_to_start_ms、callback_ms 和 source_to_publish_ms。静态检查后 Ctrl-C 停止。
- 仍须由现场团队判断是否试短段。原版整圈仿真出现越界，本次无实车闭环验收。不要用合成图速度推断闭环安全或把加速版与原版合并统计。
- 回退时先停车，退出控制和 YOLOP，再执行 `python3 -B yolop_fast.py --rollback`。回退只恢复原 1221 选择器，延迟也会恢复。

## 依据与验证边界

[原车记录](https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia/blob/82723a62c8eb05fb5a8892c9d324562d17d2de1e/docs/experiments/2026-12-21-field/vehicle/yolop-isolated.log) 中 A3 和 Threeway 的 60 帧预测 P50 分别为 311.64 和 324.62 ms。[另一次分段测量](https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia/blob/82723a62c8eb05fb5a8892c9d324562d17d2de1e/docs/experiments/2026-12-21-field/vehicle/threeway-profile.log) 车道解码为 265.81 ms。

本地 RTX 4070 Ti 上 18 张历史图和 4 张合成图的加速候选与原版车道掩码总体 IoU 约 0.9995，非车道输出摘要一致。该机的一次完整筛选未达到 P50 改善 20% 的要求，正常拒绝切换。隔离 Foxy 使用模拟推理测试激活、两条发布路径及回退。Orin 的实际收益须由现场记录确认。
