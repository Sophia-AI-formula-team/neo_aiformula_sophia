# 2026 年 12 月 21 日实车实验 · YOLOP

[车机部署与交接](DEPLOY.md) · [实验顺序](TEST_INDEX.md) · [录包](BAGS.md) · [离线对照](ASSESSMENT.md) · [问题与边界](ISSUES.md) · [时间线](TIMELINE.md) · [现场总结](CLOSEOUT.md)

按日本时间记录。此为实验前交接，尚未装车。沿用 [11 月 19 日选择器](https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia/blob/9d8e4db2d5430c371df2b27b44c751edc6096821/docs/experiments/2026-11-19-yolop-selection/README.md) 的入口与 [11 月 21 日报告](https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia/blob/9d8e4db2d5430c371df2b27b44c751edc6096821/docs/experiments/2026-11-21-field/README.md) 的记录方式。部署分支 `experiment/vehicle-prep-20261221`，基线 `9d8e4db2d5430c371df2b27b44c751edc6096821`。本次只部署这个目录，保留车机原工作区及 A3 环境。

| 选项 | 权重下载 | 已验证 | 到场确认 |
|---|---|---|---|
| 1 · A3 V14 | [Drive · A3-V14](https://drive.google.com/file/d/1ES7NiQh6cVjQYFBW0bw7cTxIkZoErQul/view?usp=drivesdk) | 11 月原车基线，按 SHA-256 核对，保留原入口程序 | 相机、话题、控制链、对照录包 |
| 2 · VectorNav Threeway 37 | [Drive · Threeway-37](https://drive.google.com/file/d/11hdYbgpVTfRI3zHTpyVXEk3Wj3qRtB8c/view?usp=drivesdk) | 本机 CPU/CUDA 回归、隔离 Foxy 消息与录包测试 | 先影子复核，再由现场团队决定是否做限定短段 |

**新版整圈仿真出现越界，不用于整圈。** 控制器、底盘和相机配置均不随本包更新。每次只启一款感知模型。11 月的 A4 和 A4Light 不再提供入口。

在 GitHub 本目录下载 `YOLOP-20261221-deploy.zip` 和同名 `.sha256` 文件，或直接使用本目录源码。权重单独从上表取得。[文件校验表](SHA256SUMS) · [权重校验表](weights.sha256) · [逐次记录表](runs.csv)
