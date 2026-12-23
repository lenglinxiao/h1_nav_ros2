# PC4 部署操作

## 外接 AIC8800

2026-12-22 21:31 CST 验收一次正常联网。PC4 的 `journalctl -k -b` 显示 21:29:25 匹配 a69c:5721 的 quirk，随后出现 2357:0147 与 aic8800_fdrv。NetworkManager 于 21:29:33 激活外接接口。上位机 `ping -I wlp0s20f3 -c 16 192.168.8.11` 全部收到回复，SSH 成功，8765 首页返回 HTTP 200。上次 syslog 在 20:19:54 后中断，未见无线断开原因，不能据此断定断电或驱动故障。

2026-12-21，PC4 的 USB 口 `1-1.1` 在 AIC 存储模式 `a69c:5721` 弹出后未再次枚举。此前 12 月 19 日成功切换为 `2357:0147`，接口为 `wlxf8ce21a128bf`。板载 `wlo1` 与此无关。仅凭 eject 报错不能判断失败，两次都有类似报错。

本次 `journalctl -k -b` 和 `/proc/{171,175,441}/stack` 显示 USB 移除卡在 del_gendisk，udev 在 sd_release 中调用 scsi_set_medium_removal，阻塞于 blk_queue_enter。PC4 的 `/usr/src/linux-6.5.2` 中 usb.c、scsiglue.c 和 scsi_ioctl.c 确认小写 l 会对该设备跳过此命令。已在 `/etc/modprobe.d/pc4-aic8800.conf` 设置 `options usb_storage quirks=a69c:5721:l`，保留原 eject 规则。运行时参数已写入，只对新探测生效。

完整重建会引入其他网卡规则变更，故保留原启动镜像前段，在主 cpio 归档追加单个配置并用 zstd 重新压缩。用 unmkinitramfs 和 diff -qr 比较解包内容，仅增加该文件。modprobe -C 读取镜像配置通过，cmp 确认落盘一致。PC4 的 `/root/aic8800-20261221-172100-q9mO/` 保存原 initrd、aic.rules 和 SHA256SUMS。回退时核对当前镜像哈希，仍匹配时恢复原同名镜像并移除新增配置，保留后续其他改动。

部署当时用户要求暂不重启。复查命令包括 `cat /sys/module/usb_storage/parameters/quirks`、`journalctl -k -b`、`lsmod | grep aic` 和 `nmcli dev`。确认出现 2357:0147、aic8800_fdrv 和外接接口，无相应线程阻塞，再核对 Jarvis 连接与有线路由。本次启动验收见本节开头。见[任务](../tasks/20261221-pc4-aic8800.md)。

## 其他部署记录

2026-11-28：Livox 启动报 CycloneDDS 无法打开 `cyclonedds_pc4.xm`。PC4 `~/.bashrc:124` 的文件名缺少末尾 `l`，已修正为现存的 `cyclonedds_pc4.xml`，原文件备份至 `/home/unitree/.bashrc.before_cyclonedds_20261128_161337_347020`。远端 diff 确认仅该行变化；`bash -n` 通过，XML 可解析且绑定 `eth0`，当时该接口 UP。未 source 完整 `.bashrc` 或启动 Livox，实际话题发布未验证；已经打开的终端需手动更新变量或新开终端。

PC4 的网络地址和接口可能随现场连接变化，启动前用 `ip -brief address` 确认实际活跃接口。当前部署检查中只有 `eth0` 活跃（`192.168.123.164`），原配置绑定的 WiFi 接口已不存在，导致 Cyclone DDS 无法创建 ROS 节点；`config/cyclonedds_pc4.xml` 当前绑定 `eth0`。Web 使用 `8765`，心跳使用 `8766`；不要仅凭历史 IP 假设 WiFi 仍连接。现场启动 Livox 驱动后，`/livox/lidar` 与 `/livox/imu` 曾有持续数据；这说明当时话题链路可用，不作为当前状态保证。

2026-12-21 处理 11 月曾出现的 AX211 重启后消失问题。PC4 内核为 `6.5.2-rt8`，PCI 能枚举 `8086:51f1`，但按 PCI 别名运行 `modprobe -n -v -b` 时，黑名单阻止了自动加载。已备份至 PC4 的 `/root/ax211-20261221-171545-qRqI/blacklist.conf`，仅注释 `/etc/modprobe.d/blacklist.conf` 第 58 行的 `blacklist iwlwifi`。用 `unmkinitramfs` 检查当前启动镜像，未包含该屏蔽项，无需重建。

修改后同一模拟加载命令列出驱动，执行 `modprobe iwlwifi` 后 PCI 已绑定，`nmcli` 显示 `wlo1` 可扫描到 H1_2068，等待认证。未扫到 Jarvis，其两份连接配置均绑定其他接口。上位机管理路由仍走 eth0。未改变连接配置，未重启，待下次正常开机用 `lspci -nnk -s 00:14.3` 和 `nmcli dev` 确认自动加载及连接。

PC4 用户的 `~/.bashrc` 还会加载旧 Go2 工作区，并将 `CYCLONEDDS_URI` 指向 `/home/unitree/slam_config/cyclone_go2_B2_ws/cyclonedds.xml`；该文件绑定已经不存在的 `wlxf8ce21a12bfe`。启动 H1-2 所用的 Livox 驱动时，仅为本进程覆盖 DDS 配置，使用 PC4 当前活动的 `eth0`：

```bash
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 CYCLONEDDS_URI=file:///home/unitree/h1_nav2_ros2_ws/config/cyclonedds_pc4.xml ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

此写法不会更改用户全局 shell 配置；不要在没有确认 Go2 工作区用途前替换其 `.bashrc` DDS 设置。2026-11-16 已在 PC4 用相同环境运行 `ros2 launch ... --show-args`，解析成功；尚需在驱动进程正常启动后检查 `/livox/lidar` 与 `/livox/imu` 是否持续发布。

在已加载 ROS 环境的交互终端查询 PC4 ROS 图时，也要对单条命令覆盖旧 Go2 DDS 配置：

```bash
env RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 \
  CYCLONEDDS_URI=file:///home/unitree/h1_nav2_ros2_ws/config/cyclonedds_pc4.xml \
  ros2 topic list
```

2026-11-20 PC4 验证：不带覆盖的 `ros2 topic list` 因 `~/.bashrc` 指向失效接口 `wlxf8ce21a12bfe` 而无法创建节点；按上面的环境运行后 ROS 图查询成功。加载 `install/setup.bash` 仍报告 `h1_2_loco_bridge/local_setup.bash` 缺失，原因是该环境钩子的符号链接指向开发机 `/home/llx/.../build`；`ros2 pkg executables h1_2_loco_bridge` 因此找不到包。应先在 PC4 source Humble 与 Unitree ROS 工作区后，在 PC4 本机重建该包，再 source 当前 workspace；不要把开发机的 symlink-install 产物复制到 PC4。

首次部署前，确认依赖安装和 SDK/Unitree ROS 工作区已经准备好。以 PC4 用户运行：

```bash
cd /home/unitree/h1_nav2_ros2_ws
mkdir -p ~/.config/h1-2
cp config/pc4.env.example ~/.config/h1-2/pc4.env
```

编辑 `~/.config/h1-2/pc4.env`，确认 `UNITREE_ROS_SETUP`、`UNITREE_SDK2_ROOT`、`H1_2_WORKSPACE`、`H1_2_NAV_WS` 和 DDS 配置路径。部署源码时运行 `scripts/pc4_deploy.sh`（默认目标 `unitree@192.168.8.6`）；它传输源码、配置及远端尚不存在的地图文件，排除可重建的 `build/`、`install/`、`log/`，不会覆盖远端既有地图或任务。之后在 PC4 执行：

```bash
cd /home/unitree/h1_nav2_ros2_ws
scripts/pc4_build.sh
```

`pc4_build.sh` 会先执行 rosdep 再 colcon（最多两个 worker）；仅在已完成依赖安装后才能显式设置 `H1_2_SKIP_ROSDEP=1`。PC4 当前 rosdep 尚未初始化。尝试初始化/更新时，rosdep 所需的 GitHub 索引受网络连接限制，完整 `rosdep check` 尚未完成；本次迁移已安装实际缺少的 APT 依赖，并在 PC4 原生构建及运行中验证。网络恢复后仍应按以下步骤补做 rosdep 检查。先 source Humble 与 Unitree ROS2，保证 `unitree_go` 从现有工作区解析；`nav2_recoveries` 已按 Humble 元数据更正为 `nav2_behaviors`：

```bash
source /opt/ros/humble/setup.bash
source /home/unitree/unitree_ros2/install/setup.bash
sudo rosdep init  # 仅在尚未初始化时执行
rosdep update
rosdep check --from-paths src --ignore-src --rosdistro humble
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
```

若 rosdep 输出的 APT 包尚未安装，按它的输出以管理员权限执行对应 `sudo apt install ...`，然后重新运行 `rosdep check`；不得静默忽略失败。首次安装 Web 用户服务并固定监听端口 8765：

```bash
scripts/pc4_install_web_service.sh
systemctl --user status h1-2-web.service
```

PC4 已确认可由当前用户执行 `loginctl enable-linger unitree` 并已是 `Linger=yes`。若以后状态变为 `no`，先直接执行该命令；仅在权限被拒绝时请管理员代为执行。手动启停和日志查看：

```bash
systemctl --user restart h1-2-web.service
systemctl --user stop h1-2-web.service
journalctl --user -u h1-2-web.service -f
```

远程操作前，让 AI PC 与 PC4 接入同一 WiFi。浏览器打开 `http://192.168.8.6:8765`。Web 页面负责启动/停止 PC4 上的 SLAM 与导航；在线导航期间保持页面打开，以维持控制心跳。

当前 Linux AI PC 已注册本地 RViz 启动器。刷新 Web 后点击“打开本机 RViz”即可自动配置 ROS 与 DDS 并打开窗口；首次点击需要允许浏览器打开 `H1 Local RViz`。模式可选在线、离线或跟随运行模式；重复点击会尝试将已有 RViz 窗口切到前台，不会切换已有窗口的模式，切换模式前先关闭已有窗口。当前窗口激活已在 X11 桌面验证。其他 Linux 上位机需先在本地工程运行 `bash scripts/ai_pc_install_rviz_handler.sh`，并调整 `config/cyclonedds_ai_pc.xml` 的网卡名称。Windows 尚未配置该启动器。

#### RViz 自动选择有线或 Wi-Fi

「打开本机 RViz」及 `scripts/ai_pc_start_rviz.sh` 都按上位机到 PC4 的接口和路由选择 DDS 配置。有线可用时走 `enp43s0` 到 PC4 `192.168.123.164`，否则在可用时走 `wlp0s20f3` 到 PC4 `192.168.8.11`。运行中选中的接口变化时，上位机启动器重新启动自己的 RViz 窗口。切换期间地图显示会短暂中断。

PC4 的 `config/cyclonedds_pc4.xml` 保留 `eth0`，并将 PC4 的 `wlxf8ce21a128bf` 加为可选接口。PC4 保持原 `H1_2_DDS_CONFIG` 路径，下次正常启动相关 ROS 2 进程时读取新版 XML。当前上位机与 PC4 无线地址分别为 `192.168.8.5` 和 `192.168.8.11`，更换无线地址时，须同步对应的发现 peer、Fast DDS 白名单和启动器的链路目标。配置和验收见 [RViz 网络切换计划](h1_2-rviz-network/plan.md)。

也可以在 AI PC 终端直接运行以下命令，使用同一自动选择逻辑：

```bash
cd ~/h1_nav2_ros2_ws
bash scripts/ai_pc_start_rviz.sh online unitree
```

当前 Web 运控入口修复已部署，用户可按以下步骤验证挥手动作：

1. 确认机器人周围安全并由现场人员看护；打开 `http://192.168.8.6:8765` 并刷新。选择运行模式，关闭自动执行路线，然后点击“启动当前模式”，等待运控服务就绪；该操作会初始化运控。
2. 使用 Web 的“测试挥手”手动入口触发一次测试，观察机器人响应和页面返回的真实 `sdk_ret`。测试动作会调用运控接口，需在现场具备安全条件时执行。
3. 如需查看在线状态，可按上面的 AI PC 命令启动 RViz；该命令只启动 AI PC 上的 RViz。在线配置会自动选择 `camera_init`，无需设置离线初始位姿。
4. 保持浏览器页面打开以维持 heartbeat。导航、任务执行、行走停车和断网安全行为不在本轮用户指定测试范围内；不要仅凭挥手接口返回推断这些功能已验收。

当前验收记录（2026-10-09）：Web 用户服务已启用，`Linger=yes`，服务启动不会自动启动运控。手动 gesture 与任务 `gesture_route` 入口修复已部署，相机、语音和视觉入口仍关闭，heartbeat 机制保留。在线模式自动选择 `camera_init` 参数；三份 Nav2 参数 YAML 的 inflation radius 已调整为 `0.40`。局域网 HTTP 页面创建任务时的 UUID 兼容问题、浮窗错误提示与点位请求乱序覆盖问题已修复并部署。新任务创建后需要点击“保存更改”。

当前心跳由所有浏览器共享，尚未实现独占控制权；实际操作者掉线可能被其他在线浏览器的心跳掩盖，多用户控制权限需要后续完善。

2026-10-10 心跳优化：Web HTTP 端口保持 `8765`，新增 WebSocket 心跳端口 `8766`（HTTP 端口加一），两者都需要允许上位机访问。服务端每 0.5 秒发送协议 Ping，仅收到浏览器自动返回的 Pong 才更新心跳；页面启动等待首个 Pong，旧 HTTP `/api/heartbeat` 不再刷新安全看门狗。浏览器后台 JavaScript 定时器降频不会再直接造成心跳丢失。需要 Python `websockets` 依赖（package.xml 已声明 `python3-websockets`，PC4 已安装）。

真实断网、浏览器关闭或操作系统挂起导致超过 2 秒没有 Pong 时，仍会停止导航。连接恢复后只恢复心跳，不自动恢复任务，需要操作者重新启动。更新后强制刷新浏览器以加载新页面。ROS 工具节点也改为安全处理外部关闭，避免正常停止后出现重复 shutdown 的异常堆栈。

本次修复已在 PC4 原生构建并重启 Web 服务，远程检查确认 HTTP 配置报告心跳端口 8766，首次 Pong 后返回 ready，客户端不发送业务消息超过 2 秒后连接仍存活，旧 HTTP 心跳被拒绝，导航保持未启动。相关离线及回环测试 85 项通过；未进行机器人运动测试。

同日 17:41:39 仍出现一次看门狗超时（距上次 Pong 2.17 秒），完整 Web 日志确认由心跳保护触发，服务自身未重启。用户报告页面一直在前台；因此后台定时器不能解释此次故障。当前停机状态下 30 次 ping 无丢包、延迟 1.6–90.8 ms，尚未复现运行时中断。PC4 使用 Jarvis 的 2.4 GHz 信道 10；网络拥塞、浏览器连接和运行时调度仍需进一步区分，不能将 WiFi 认定为已证实根因。新增连接地址、断开异常类型、最近 Pong 时间及延迟日志，保留 2 秒停车保护；未宣称现场故障已彻底修复。

后续 17:51:29、18:01:20 再次触发心跳保护，成功 Pong 的 RTT 曾达 1.327 秒。修正心跳发送时序：每 0.5 秒独立排程 Ping，避免旧实现等待 Pong 后再额外等 0.5 秒；仅真实成功 Pong 回调刷新心跳，连接超时按最后成功 Pong 计算，与看门狗使用同一时间基准。未完成 Ping 数量有上限，退出取消相关任务；默认 2 秒停车阈值不变。网页日志改为单个在途请求、序号去重、批量更新及 200000 字符上限。两处修复已部署并重启 PC4 Web，91 项相关测试通过（含延迟 Pong 下发送节拍、无回应超时、网页日志并发与长度上限）。现场长时间导航稳定性仍需用户验收，真实连续 2 秒无回应仍会停车。

18:10:42 的再次停机仍由两个浏览器连接同时无 Pong 触发。用户当时导航待机并使用 RViz。检查发现在线 RViz 订阅完整 `/map`，在线启动配置为 1600×1600、3 Hz，仅栅格数据理论上限约 61.44 Mb/s，PC4 当前 WiFi 协商速率为 65 Mb/s。导航停止后四分钟接口平均 TX 约 0.207 Mb/s、RX 约 0.185 Mb/s，心跳恢复正常；这些证据提示地图传输压力，但尚无运行时 A/B 对照来证明全部断开均由网络拥塞造成。

已为在线 RViz 部署独立 `/map_preview`：800×800、0.10 m 分辨率、最高 0.5 Hz，栅格数据约 2.56 Mb/s，为原配置上限的 1/24。PC4 内部 `/map` 仍为 1600×1600、0.05 m、3 Hz。预览使用相同坐标系和原点，任意 occupied 子格会保留为 occupied，未知区域保守处理；只有预览订阅者存在时才构造、发布。离线导航配置未改。地图显示每约 2 秒更新一次，存点和目标坐标仍用原坐标系。

升级后必须关闭此前打开的在线 RViz 窗口，再由 Web 的“打开本机 RViz”重新打开。新窗口的 Map 话题应为 `/map_preview`；旧窗口继续订阅 `/map` 会继续产生原有 WiFi 压力。不要用降低 RViz 渲染帧率代替切换话题，因为那不会限制 DDS 接收的数据率。2 秒心跳停车保护保留，实际导航稳定性和运动效果仍由用户现场验收。

2026-10-12 收尾核对：PC4 的源代码、安装目录中的启动文件和 RViz 配置与上位机一致，Web 服务 active，导航未启动。39 项相关测试通过；上位机及 PC4 均完成域 187、仅回环接口的合成地图收发检查。PC4 实收原图 14 条（1600×1600、0.05 m、每图 2560000 个栅格），预览 3 条（800×800、0.10 m），预览间隔约 2.318/2.002 秒；原图数据保持一致，障碍保留，两话题 QoS 均为 reliable、transient_local、depth 1。检查仅使用合成数据，未启动机器人导航或运动，未据此宣称现场长期稳定性已验收。

同日 14:56:10 仍出现新一次心跳停机（Pong age 2.001 秒，看门狗 age 2.11 秒），此前 SLAM 地图持续更新。运行态已确认上位机 RViz 订阅 `/map_preview`，没有订阅 `/map`、`/Laser_map` 或 `/cloud_registered`，因此不能把此事件解释为旧 RViz 配置未加载。停机后 CPU 空闲约 97.8%、心跳 TCP RTT 约 30 ms；WiFi 当时报告速率 135–150 Mb/s（协商速率会变化）。内核 AICWF `status=9` 记录在 14:54:57，未与 14:56:10 同时发生，也未见同段重置或断连记录。无线驱动、浏览器响应和服务运行时调度仍需同步采样区分；低带宽预览已落实，但反复断开的根因尚未确认。

采集复现证据可在 PC4 运行 `python3 scripts/pc4_capture_web_disconnect.py --duration 900`。工具每秒将网卡累计收发计数、CPU 计数、Web 进程 CPU、心跳端口 TCP 状态和增量心跳/启停日志保存为 `/tmp/pc4_web_disconnect_<时间>.jsonl`（权限 0600）。它只读取 proc、ss 和本机 HTTP 日志，不建立 WebSocket、不刷新安全心跳、不启动导航或动作；默认 15 分钟结束。通过停机前的 `bytes_sent`、`bytes_received`、`bytes_retrans` 和 CPU 变化辅助区分服务发送停顿、网络重传或客户端未回应。网络端口和原有日志不足以直接断言是哪一种故障，需检查采样窗口中的实际复现事件。

Livox 驱动运行时连续 8 秒收到 `/livox/lidar` 约 80 条（10.11 Hz，每条约 19,872–20,160 点）及 `/livox/imu` 约 1,296 条（162.82 Hz）。此前无运动检查中 Nav2 controller、planner、BT navigator 生命周期均为 active，地图为 1600×1600、分辨率 0.05 m，`/slam_odom` 和 `camera_init -> body` TF 持续更新。为满足运行依赖已安装 Nav2 等 APT 包，并升级 `diagnostic_updater` 修复缺失共享库。FAST-LIO2 的空日志文件指针关闭问题已修复，修复后的程序已部署到 PC4 并在 2026-10-08 20:01 完成编译；尚未通过退出运行复验。

机器人现场运动测试由用户执行。实际导航行走、任务路线、运动停车、FAST-LIO2 退出稳定性及断网行为尚未有完整验收记录；已有无运动话题检查和 SDK 初始化成功不能替代现场验收。

回滚仅停止和禁用本次新增的 Web 用户服务，不操作现有 `unitree_slam.service`：

```bash
systemctl --user disable --now h1-2-web.service
rm -f ~/.config/systemd/user/h1-2-web.service
systemctl --user daemon-reload
```

### 2026-11-28 在线建图时保存地图被拒绝

- PC4 8765 的 GET 状态显示 Web 自己启动的 Unitree 在线导航正在运行，`external=false`，巡航空闲。真实 launch PID 15457 与导航 PID 标记一致。保存 2D/3D 的按钮同样请求 `/api/navigation/start`，旧代码在区分保存模式前误把有效 PID 标记当成外部导航，导致拒绝。
- 本地将保存分支移到重复启动检查之前。真实导航启动先查 Web 自己的子进程，再查外部 PID。模拟测试确认 2D/3D 保存可启动，两个重复导航检查继续拒绝；40 项相关静态检查通过。全跑时另外两项历史 README 文案断言失败，本次未改 README。
- 未重启 PC4 Web、未部署修复、未写现场地图。在线建图保持运行；如需当前地图，可以从 PC4 运行 `./run_ai_slam_nav.sh mode=save_map map_prefix=maps/<新文件名前缀>`，保存脚本在导航互斥锁之前处理。下一次安全停机后再发布 Web 修复。

2026-11-28 16:44 CST 用户要求切新版。PC4 已暂存仅含地图保存分支顺序修复的 `releases/web-map-save-fix-20261128/h1_2_nav_web_gui.py`，SHA256 `7d8147d964fcb66ea4b58c7557a98e4077ad99806553dc20dd43e2a1f3ef416d`。在 PC4 用模拟进程验证 2D/3D 保存均走各自分支，重复导航仍拒绝。8765 仍在运行 Unitree 在线建图，巡航 idle、实机点动关闭，可见现有 arm_sdk 写入端为 1。当前 Web unit 使用 `KillMode=control-group`，重启会结束正在建图的进程。未替换现有文件，待确认结束建图或观测到自然停止后再备份、原子替换 Web 文件、重启并 GET 验收。

2026-11-28 16:50 CST 用户确认可结束当前建图。复核 Unitree 在线、巡航 idle、无点动或 Policy 后，`./stop_ai_slam_nav.sh` 成功退出，8765 状态确认导航已停且可见 arm_sdk 写入端归零。将原 Web 模块备份到 `releases/web-map-save-fix-20261128/h1_2_nav_web_gui.before.py`，安装暂存版本并重启 `h1-2-web.service`。主服务 active，PID 18156，首页 HTTP 200，任务「伸手开门」仍可读取。安装文件哈希与暂存一致。未重新启动导航或触发实际保存。回退时确认无活动控制和导航，恢复备份模块并重启 Web。

### 2026-11-28 离线导航启动异常与导航锁

日志首错 `name 'false' is not defined`。板端 Nav2 Humble 对传入的 `use_composition` 求值 `not <value>`，离线启动传入的小写 `false` 导致异常。launch 退出后，现场在同一会话 25652 中仍有状态发布、定位适配及 lifecycle 子进程。子进程继承了导航锁的 fd 9，再次启动因此被拒。修复范围为向 Nav2 传入规范布尔值、启动器在 launch 退出后清理自己会话中的残留节点并释放锁。验证使用离线表达式求值和模拟异常子进程，板端操作仅清理这次已失败的会话。

- 17:19 CST 已在 PC4 清理失败会话 25652 的 10 个确认身份的子进程，仅处理该进程组；未发现 Unitree 控制 daemon、Policy 或 arm_sdk 写入端。导航锁实取成功，旧 backend 标记已移除。
- 下载前备份在 `releases/offline-launch-fix-20261128/before/`。启动脚本 SHA256 `4f7fd71b7ffd952e0e62cfa96ad6d4896171900b1a01f75c1963d4b89aae6d20`，离线 launch SHA256 `5ecaff2939c5182a5530b31544bf06a2f23fc3c7a2556336bdafa4e99ea45cb5`。板端 Humble 直接求值复现小写失败、标准值成功，部署后 `ros2 launch ... --show-args` 通过。本机 50 项定向检查、模拟异常 launch 有活子进程时的清理与释放锁通过。
- 当前任务 `kaimen.json` 实查为 `camera_init`，点位为 A、B 和小写 start。离线导航仍需与所选地图匹配的 `map` 点位。未启动真机导航、未修改点位/地图、未发动作，离线运行待现场验收。
