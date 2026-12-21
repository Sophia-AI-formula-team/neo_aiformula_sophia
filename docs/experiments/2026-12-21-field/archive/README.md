# 2026-12-21 实验录包与原始日志索引

日本时间，车端 AX3000 → 本机。三份原始 ROS 2 录包、十一份实车 JSONL、十四份启动终端及汇总 launcher.log。11 份实车日志不等于 11 份录包。两份 gui1456/demo 为离线演示，mapfix 中的同名数据库为分析副本，未重复计数。

[Drive 当日目录](https://drive.google.com/drive/folders/17wmD7X8MIXvSsMQt2HJ4HgrkRiO7Poy9) · [GitHub 当日记录](https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia/tree/experiment/field-20261221/docs/experiments/2026-12-21-field) · [无线和手柄变动](https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia/blob/experiment/field-20261221/docs/experiments/2026-12-21-field/wireless/README.md)

16:25 已清理车端已归档的 Concept 实验记录。原始数据保留在本机和本 Drive 目录。本机目录为 integration/field-20261221/archive/vehicle/ 。车端 concept-field 在本机同名目录，其余车端路径按原目录保存。已逐文件校验 1921 个源文件，合计 2,943,051,922 字节。另导出两端手柄服务日志。最后一场 16:18:29.740 已写入 close。04 是 16:14:17 的在写快照，05 是退出后的 13 份完整替换文件。请按 04、05 顺序还原。最终一场最后自动记录为 15:57:33.003。

## 01–03 录包

### 01 · 自动录包冲突与相机时延

2026-12-21 JST 13:35:14.104–13:35:23.764，时长 9.66 秒，9173 条消息。ROS 2 SQLite3 数据库 quick_check 通过。

短包仅覆盖故障窗口的一部分。相邻事件日志显示 13:35:15.757 因 graph_conflict 禁用。CameraInfo 与图像回调可按采集时间戳对齐。

- 原始输入压缩图 106 张，界面叠图 109 张。
- 决策 109 条，自动请求 106 条。话题条数不能代表电机输出。
- [对应实验复盘](https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia/blob/experiment/field-20261221/docs/experiments/2026-12-21-field/failures/03-auto-drop/recheck.md)
- 解压后保留 concept_20261221_133513_a78e9ffa657541c2af7b28f6e8a12c16 目录。进入该目录可执行 sha256sum -c ../SHA256SUMS 核验。使用 ros2 bag info 查看，回放时隔离实车控制网络。

### 02 · 低速转向、等帧切零和规划耗时基线

2026-12-21 JST 15:27:51.251–15:31:16.203，时长 204.95 秒，277982 条消息。ROS 2 SQLite3 数据库 quick_check 通过。

首圈设定 1.5 m/s。首段自动 72 秒，936 条接收，72 次等帧切零，38 条因图像超时被拒收。用于原生几何加速及低速候选重选回放。

- 原始输入压缩图 2976 张，界面叠图 2975 张。
- 决策 2978 条，自动请求 2978 条。话题条数不能代表电机输出。
- [对应实验复盘](https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia/blob/experiment/field-20261221/docs/experiments/2026-12-21-field/ctrl1534/README.md)
- 解压后保留 concept_20261221_152749_f9f0bb966e36401890e5f218c10f7197 目录。进入该目录可执行 sha256sum -c ../SHA256SUMS 核验。使用 ros2 bag info 查看，回放时隔离实车控制网络。

### 03 · 原生几何、转向、UDP 手柄和建图复查

2026-12-21 JST 15:55:31.454–15:58:43.318，时长 191.86 秒，346444 条消息。ROS 2 SQLite3 数据库 quick_check 通过。

首圈设定 2.0 m/s，四段自动共 88.48 秒。等帧切零 31 次，手柄超时暂停 2 次。累计建图未闭合。

- 原始输入压缩图 2895 张，界面叠图 2895 张。
- 决策 2895 条，自动请求 2895 条。话题条数不能代表电机输出。
- [对应实验复盘](https://github.com/Sophia-AI-formula-team/neo_aiformula_sophia/blob/experiment/field-20261221/docs/experiments/2026-12-21-field/run1552/README.md)
- 解压后保留 concept_20261221_155530_da1ed03a5bc2437599b905cc764bcace 目录。进入该目录可执行 sha256sum -c ../SHA256SUMS 核验。使用 ros2 bag info 查看，回放时隔离实车控制网络。

## 04 车端日志与手柄证据

原始日志与实验附件按原路径打包，包含 ROS、ZED、构建、部署检查、OA 现场捕获及验证、相机试验、手柄和终端记录。04 不含 01–03 的数据库。表内为事件日志的时间范围，自动秒数按门控模式采样近似估算。单一事件场次可包括多段自动。

| JSONL | 时间范围 | 规划记录 | 自动秒数 | 最后自动 | 字节 |
|---|---|---:|---:|---|---:|
| 20261221-103913-C-vehicle-e8399b.jsonl | 10:39:13.199 – 10:49:36.019 | 9362 | 0 | — | 22255946 |
| 20261221-105130-C-vehicle-66e51a.jsonl | 10:51:30.658 – 11:07:38.193 | 13205 | 0 | — | 157342626 |
| 20261221-110805-C-vehicle-82e9ee.jsonl | 11:08:05.382 – 12:55:32.871 | 80240 | 0 | — | 1091348154 |
| 20261221-131038-C-vehicle-cecc4e.jsonl | 13:10:38.397 – 13:21:54.183 | 7908 | 8.8 | 13:21:00.918 | 104065694 |
| 20261221-132218-C-vehicle-d164d2.jsonl | 13:22:18.393 – 13:33:33.438 | 5878 | 15.2 | 13:23:56.416 | 111662219 |
| 20261221-133408-C-vehicle-c9c3de.jsonl | 13:34:08.945 – 13:40:47.432 | 5422 | 194.3 | 13:39:11.559 | 95800754 |
| 20261221-141631-C-vehicle-87f83e.jsonl | 14:16:31.517 – 14:18:05.891 | 1268 | 0 | — | 2942543 |
| 20261221-145540-C-vehicle-862837.jsonl | 14:55:40.683 – 14:56:52.742 | 469 | 0 | — | 2141624 |
| 20261221-151638-C-vehicle-687767.jsonl | 15:16:38.683 – 15:25:29.758 | 7848 | 58.2 | 15:21:35.075 | 121673473 |
| 20261221-152551-C-vehicle-5a9c9e.jsonl | 15:25:51.976 – 15:38:35.047 | 11338 | 85.0 | 15:29:32.912 | 134881323 |
| 20261221-155247-C-vehicle-5a35a6.jsonl | 15:52:47.213 – 16:18:29.740 | 24168 | 88.5 | 15:57:33.003 | 254990046 |

## 05 收车更新

15:52 场次退出后，最终 JSONL 为 254990046 字节。04 之后的 988 条门控状态均为 disabled。16:18:30.045 CAN 接收节点收到 SIGINT，16:18:30.329 报退出码 −6。主程序、电机节点和控制门均正常结束。异常发生在退出阶段，不能解释行驶时的停顿。05 已含最终整份场次日志、终端、ROS 和手柄变动文件。覆盖解包后已在本机校验全部 1907 份日志及附件。

## 下载和还原

每个编号可单独下载。01 是完整 ZIP，02、03 各三卷，04 五卷。05 是单个 tar.zst 文件。下载同组全部分卷，放进同一目录。逐卷比对下方 SHA-256，按编号顺序拼接，再比对完整文件。以下命令在 Linux 终端执行，解包后按各包内 README 操作。不要在连接实车控制网络时回放。

~~~bash
cat 02_Concept_20261221_152749.zip.00[123] > 02_Concept_20261221_152749.zip
cat 03_Concept_20261221_155530.zip.00[123] > 03_Concept_20261221_155530.zip
cat 04_Logs_20261221.tar.zst.00[12345] > 04_Logs_20261221.tar.zst
unzip 01_Concept_20261221_133513.zip -d bag01
unzip 02_Concept_20261221_152749.zip -d bag02
unzip 03_Concept_20261221_155530.zip -d bag03
mkdir -p logs
tar --zstd -xf 04_Logs_20261221.tar.zst -C logs
(cd logs/vehicle && sha256sum -c ../logs.sha256)
tar --zstd -xf 05_Final_20261221.tar.zst -C logs
(cd logs/vehicle && sha256sum -c ../final-logs.sha256)
~~~

## Drive 回读

| 文件 | 字节 | SHA-256 与本机 |
|---|---:|---|
| [01_Concept_20261221_133513.zip](https://drive.google.com/file/d/1dp3QbV-ySWqCFJKBLTzdGnZ1jG_tEuSj/view?usp=drivesdk) | 6337097 | 一致 |
| [02_Concept_20261221_152749.zip.001](https://drive.google.com/file/d/1t2UzNYcS9FN30efZC2EC3Y26sw5dp2bt/view?usp=drivesdk) | 98566144 | 一致 |
| [02_Concept_20261221_152749.zip.002](https://drive.google.com/file/d/1AeN0h7aHk81mdePi9j0ofweAOclvh8Vf/view?usp=drivesdk) | 98566144 | 一致 |
| [02_Concept_20261221_152749.zip.003](https://drive.google.com/file/d/1KfQWpqy9ni6fAW3wNycmxnNQ2I4zVIOl/view?usp=drivesdk) | 42240002 | 一致 |
| [03_Concept_20261221_155530.zip.001](https://drive.google.com/file/d/1lQQNvAjnQmXgi58HhzgzEB_-b46dETmj/view?usp=drivesdk) | 98566144 | 一致 |
| [03_Concept_20261221_155530.zip.002](https://drive.google.com/file/d/1MWHCADsm0LeFvK8ezKIeBR51m0C_M117/view?usp=drivesdk) | 98566144 | 一致 |
| [03_Concept_20261221_155530.zip.003](https://drive.google.com/file/d/1Pt8JatJAJZ2r92XEojHClMRERUgD6eML/view?usp=drivesdk) | 14256567 | 一致 |
| [04_Logs_20261221.tar.zst.001](https://drive.google.com/file/d/1gXNYYwWvpgeEkQOuo7XMnQoV3FWKak-r/view?usp=drivesdk) | 98566144 | 一致 |
| [04_Logs_20261221.tar.zst.002](https://drive.google.com/file/d/1lOFG2PPRm0ptItcsGcR07voG51awptgI/view?usp=drivesdk) | 98566144 | 一致 |
| [04_Logs_20261221.tar.zst.003](https://drive.google.com/file/d/1fdoDNfapIxbQKEaHsrrUUk9Jmc3d4Bbi/view?usp=drivesdk) | 98566144 | 一致 |
| [04_Logs_20261221.tar.zst.004](https://drive.google.com/file/d/1ADUGILf_i5tC52KoDnLS_qEmA_zJ2qSZ/view?usp=drivesdk) | 98566144 | 一致 |
| [04_Logs_20261221.tar.zst.005](https://drive.google.com/file/d/1AoABKfp_NB5V7EWIUmuBZjn7pAoYr1CA/view?usp=drivesdk) | 11262235 | 一致 |
| [05_Final_20261221.tar.zst](https://drive.google.com/file/d/1US3rGTSio-oopLqdzlrsGsH28GlJ4Ds9/view?usp=drivesdk) | 23826343 | 一致 |

### 各下载文件 SHA-256

~~~
85d826df25d0cf0d287e447f84d8a251e1663820df87ade106b9b848df061b78  01_Concept_20261221_133513.zip
70126ff94c606d91495cd2858153bcfbf2c7f2cca4028d49f6fe09dc41a11321  02_Concept_20261221_152749.zip.001
1cb9bdfc661933b23330a41e0740e786308306ff811f380ed9dd17ed50fba25c  02_Concept_20261221_152749.zip.002
259d2ed0ea451b7320cd179f64daceccf309ab666e36d1374ac9505171e2257e  02_Concept_20261221_152749.zip.003
ea06fc67408ea110b1c76753ff41425d1b467cc47f42d7ec67246529fde2374f  03_Concept_20261221_155530.zip.001
192cd4d3b2ce9fe6598b99deea810255c8ba2ab6ee215dc84adcbf0cae6365f8  03_Concept_20261221_155530.zip.002
e625d208d50b7053bb278bab92263cbfd40c8c0d03af68f391ca9f1f67c10069  03_Concept_20261221_155530.zip.003
959494412fd4be8fa847fe3d6300f6a6ba4d7ea01349454d41fbaabb30db7006  04_Logs_20261221.tar.zst.001
20e4dc4ec75a2a8502e4b45d581126bad4638e5f0b59544ba7612d270dfd2280  04_Logs_20261221.tar.zst.002
4565cfab190b704e331999ef63ded6fdc2aa93f840688aaee415776b8d46d92f  04_Logs_20261221.tar.zst.003
bb0427041cf14de818fab13e586e079760fa0b04a929d8240e6a6b2b33e93bb5  04_Logs_20261221.tar.zst.004
4e3b2de099463e30a31ac040867a1432587c68fd22fa5632dae6e819a8ba1351  04_Logs_20261221.tar.zst.005
3f22bb511daa34144a8d3fb05e0d9f49a8bbb9f63fd2a0548aa7b3c3e23ce602  05_Final_20261221.tar.zst
~~~

### 拼接后 SHA-256

~~~
7f8df25c8ffe95c0f340b80a418230bca91cd16366c41f5d23fa784aea3c918b  02_Concept_20261221_152749.zip
02f66015e898d579e1d80b07671a0d07b523aca61933fd7232e489284146ccaa  03_Concept_20261221_155530.zip
6d232be1b7079af8a826182bc7f86bea122decdc10e7a92620c54a8e4ca26dc5  04_Logs_20261221.tar.zst
~~~

## 本目录附件

- [源文件清单](checks/local.sha256)及 [04 日志解包清单](checks/logs.sha256)，在对应 vehicle 目录内使用 sha256sum -c 校验。local.sha256 对应 04 时点含录包的快照。最终版见[全部源文件](checks/final-source.sha256)及[04 + 05 日志合并清单](checks/final-logs.sha256)。
- [终端日志](terminals/)保留失败启动，GitHub 副本隐去设备序列号。原始版在 04。
- [OA 实拍和诊断](oa/)仅为当天捕获。10:46:18、10:49:06、11:06:55 三组分别匹配 53、50、56 帧，状态均为 insufficient_visible_band。第三组有 56 帧提前绕行预览，实际采纳 0 帧。视频仅作现场证据。
- [手柄服务、版本和时间线](../wireless/README.md)与[当日操作日志](../journal/README.md)。

[车端清理回执](checks/removed.tsv) · [现场复查](checks/post.log)
