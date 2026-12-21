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
