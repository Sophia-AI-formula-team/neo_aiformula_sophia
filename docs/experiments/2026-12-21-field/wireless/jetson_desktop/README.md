# AIFormula Jetson 远程桌面

在应用菜单搜索 **AIFormula Jetson 远程桌面**，输入车载电脑 control 用户的 SSH 密码。也可运行 `/usr/bin/python3 ./desktop.py`。移动目录后需更新 ~/.local/share/applications/aiformula-jetson.desktop 的 Exec 路径。

- F11 切换全屏，F12 切换操作和仅观看。关闭窗口即结束会话。系统保留的快捷键可能由本机处理。
- 本机 192.168.30.2 经专用无线链路访问 Jetson 192.168.30.3。登录后按需启动采集，不安装常驻服务。登录密码不写入文件。
- 共享 control 已登录的 X11 :0 桌面。需要有效的显示输出。尚未测试拔掉显示器后的行为。使用物理键码，输入布局由 Jetson 决定。
- Jetson 需要 XTest、Python 3、GStreamer ximagesrc、nvvidconv、nvv4l2h264enc 和 gdppay。本机需要 sshpass、系统 Python 3、GTK 3、PyGObject、Cairo、GStreamer gdpdepay 和 avdec_h264。
- 视频经 SSH 回传，H.264 目标 8 Mbps，60 fps，无 B 帧。丢包时 TCP 重传可能增加延迟。断流时停止接受输入，远端收不到心跳时释放按键。
- 静态近距离测试中关闭 Jetson Wi-Fi，双向 ping 通过。1024×768 下测试窗口响应鼠标移动至本机收到解码画面变化，40 次中位数 26.95 ms，范围 17.3–33.4 ms。未包含物理输入设备与显示器刷新。未测试车辆运动和远距离。
- 仅用于操作桌面与查看遥测。遥测数据建议独立通过专网传送，用时间戳、序号记录延迟和丢包。车辆实时控制和急停应使用独立链路或车端机制。
