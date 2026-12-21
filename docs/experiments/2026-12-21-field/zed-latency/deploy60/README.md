## 2026-12-21 Concept 正式启用 ZED X 60/60（JST）

- 14:11:57–14:12:04 确认相机空闲，核对 Concept 2.19.2 默认参数、快捷方式入口和源文件清单。原清单摘要 86e68c79ef9e7487fbf518e03fa4d0d0807d52ecd9b189fd5322c0ac534e36a6。
- 14:12:27–14:12:48 在暂存区设置 HD1080 60 Hz 采集和 60 Hz 发布，保留缩放 3 倍。沿用[实测 60/60 驱动补丁](../hz60/test-only.patch)生成的 Release 库，SHA256 600922982a8f2c30b6301ed3642901547b4a067c2a518b82330a45e3d12668c6。将库放在 src/concept_field/config 下，由包安装到 install/share/concept_field/config。仅 Concept 的 60/60 相机进程通过 additional_env 优先加载该库，未改共享 ZED、其他节点、motor 或规划器。5 包构建、预检以及 8+8 项测试通过。
- 14:13:16 旧配置与清单备份到 ~/Downloads/field-20261221/zedprobe/deploy60/before。已部署源码和安装目录的两个 launch 文件及专用库，并核对 SHA256SUMS、install/.field-version、.prepared2192。新清单摘要 6c9cc6bd43917c8193a982da6528a219c639d6257f90415d3c7e829d41866e47。
- 14:13:16–14:13:37 从正式安装目录读取 launch 参数，隔离域 87 只执行 zed_actions，未启动驾驶。日志确认采集与发布均为 60 Hz，进程映射确认实际加载 /home/conceptws/install/share/concept_field/config/libzed_camera_component.so。独立探针去掉头 10 帧后，左图实收 58.66 Hz，CameraInfo 59.97 Hz，收到左图时图龄中位 45.78 ms、P95 47.35 ms。14:13:31–36 正式目录预检和模型校验通过。14:13:37 确认 ZED 已退出。未测行驶时控制延迟。
- 配置差异见 concept60.patch，复测脚本 camera_only.py。驱动库仅保留车端，重建需先按上述补丁构建 zed_components，再将 libzed_camera_component.so 放入包的 config，更新清单、构建及部署版本标记。原车端用户入口保持不变。
