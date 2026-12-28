# OA 1B 主线移植验证

主线基线为 `3660cc1b398ccee8f43a3b2602d4e5095ce73afc`。本次只新增 `oa_1b` 软件包。Foxy 容器从该基线重新构建 MapAssist、launchers、OA、LYA、车道点和电机的软件包。台架使用回放相机帧、静态里程计和 ROS CAN 软件出口。

- A3 V14、A4、A4L 分别用各自原来的检测进程。每次实际 DDS 图只有一个公共检测发布者。运行中的 OA 1B 进程没有加载 Torch 或 CUDA 库。
- 台架先启动 OA 1B 观察节点并给它相机与检测。在电机尚未订阅控制话题时，MapAssist 不发布最终控制。接入电机后，使用主线车道点进程实际验证 `/processed_point_*`，使用旧车端车道点进程验证 `/original_processed_point_*`。MapAssist 订阅实验灯色和距离标志，原 LYA、MapAssist 和电机仲裁的速度与 ROS CAN 对齐。
- 实际测试 Ctrl+C、关闭第三终端对应的 SIGHUP，以及与旧 `mapassist` 的互斥。停止第三步后，原 YOLOP 和 LYA 仍在运行。完整结束后 DDS 图为空。台架最后结束 Allnodes 侧的旧 C++ LLP 时，进程仍报历史退出码 245。
- 8 项单测通过。没有 GPU 的容器重放 420 帧 A3 V14 记录，再次亮红时识别从 41/50 帧提高到 47/50，82 个熄灯帧零新增判红。CPU 像素处理的中位数为 0.115 ms，计时从已解码图像开始。
- 台架用预提交构建测试实际 `mapassist_b` 入口。生产安装器要求干净的 Git 提交。车端安装、带轮驾驶和停车距离标定留待现场验收。

旧实验的原始记录见 [OA 1B 0.1.2 历史验证](https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia/blob/dc8d540278137ddc608f9b87bcfb1149913a7e12/workspace/src/aiformula/perception/oa_1b/VALIDATION.md)。
