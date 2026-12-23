# 会话交接入口

- 2026-12-22 21:31 [PC4 外接 AIC8800](tasks/20261221-pc4-aic8800.md) 本次开机自动连接 Jarvis，SSH 和 Web 已通。此前失联原因未确定。

- 2026-12-22 21:44 巡航第一次到 B 的挥手开门已完成并转身；第二次到 B 因 2 秒内未连续站稳 0.5 秒失败，路线 blocked。驱动仍在。见[计划](docs/wave-door-arrival/plan.md)。
- 2026-12-22 21:41 灵巧手驱动已在 PC4 启动，左手通道 `(0, 1, 1)`。自启服务已 enable；重启验收未做。见[任务](tasks/20261222-dex5-autostart.md)。
- 2026-12-22 20:24 用户要求直接安装灵巧手驱动开机自启。PC4 无线和有线当时都不可达，安装未执行。见[任务](tasks/20261222-dex5-autostart.md)和[计划](docs/dex5-autostart/plan.md)。
- 2026-12-22 20:02 驱动未开：`dex5_anemone` 不随导航启动；PC4 18:32 重启后未再手动拉起，USB 节点仍是 root。见[计划](docs/wave-door-arrival/plan.md)。
- 2026-12-22 19:55 巡航已到 B，左手动作预检失败：`dex5_anemone` 未运行，左手通道为 `(0, 0, 0)`。路线 blocked，导航仍在。见[计划](docs/wave-door-arrival/plan.md)。
- 2026-12-22 19:51 「开始巡航」被禁用：导航加载时 B 点无动作，当前编排已改为挥手开门（灵巧手）。需重新启动导航。见[计划](docs/wave-door-arrival/plan.md)。
- 2026-12-22 19:02 上位机讯飞已合成 15 条热词，并在机器人音箱上播放完成。听感待确认。见[现场记录](docs/pc4-m260c-audio.md)。
- 2026-12-22 17:47 上位机已按合成音量 80 遍历播放热词 15 条，均 completed。听感待确认。见[计划](docs/h1_2-voice/plan.md)。
- 2026-12-22 [M260C 语音迁移](tasks/20261222-m260c-voice.md) 见[计划](docs/h1_2-voice/plan.md)。
- 2026-12-22 「挥手开门（灵巧手）」v2 手动任务已加回起始点，PC4 保存和离线检查通过。见[任务](tasks/20261120-dex5-finger-control.md)。

- 2026-12-22 「挥手开门（灵巧手）」巡航动作接口已部署，PC4 预检和列表通过。见[计划](docs/wave-door-arrival/plan.md)。

- 2026-12-22 「挥手开门（灵巧手）」两次完整演示均已交还，另一次在起姿复核阶段停止。见[任务](tasks/20261120-dex5-finger-control.md)。

- 2026-12-22 Web 左手握拳预设已部署 PC4，离线通过，拳形待现场验收。见[任务](tasks/20261120-dex5-finger-control.md)。

- 2026-12-22 PC4 已另存「挥手开门（灵巧手）」，仅离线检查和回读，见[任务](tasks/20261120-dex5-finger-control.md)。

- 2026-12-22 左臂点动按钮灰色，已修复选臂交接并部署 PC4，离线通过，未做真机动作。见[计划](docs/web-dex5/plan.md)及[任务](tasks/20261120-dex5-finger-control.md)。

- 2026-12-21 20:50 PC4 网页已支持左右臂示教和每点双手手型。页面与离线流程已验证，未做真机动作。见[计划](docs/web-dex5/plan.md)和[任务](tasks/20261120-dex5-finger-control.md)。

- 2026-12-21 20:28 左手低位五段通过，已交还，开始 [Web 灵巧手](docs/web-dex5/plan.md)。见[任务](tasks/20261120-dex5-finger-control.md)。

- 2026-12-21 20:12 站立后左臂已能前伸，方向偏差超限。仅改左肘并完成离线验证，PC4 不可达，未部署新配置。见[任务](tasks/20261120-dex5-finger-control.md)。

- 2026-12-21 17:54 双手 USB 恢复，左臂低位动作一次跟踪中止，手令 0 帧，事后 FSM=0。授权已用完。见[任务](tasks/20261120-dex5-finger-control.md)。

- 2026-12-21 17:38 PC4 左手低位版已部署。驱动 USB 超时，左手复位后无法枚举，未执行真机动作。见[任务](tasks/20261120-dex5-finger-control.md)。

- 2026-12-21 [PC4 外接 AIC8800](tasks/20261221-pc4-aic8800.md) 已部署，用户要求暂不重启，待下次开机验证。

- 2026-12-21 改为低位屈肘竖掌，参考「伸手开门」第 2 点腕高。离线验证通过。PC4 不可达，未部署或实测。见[任务](tasks/20261120-dex5-finger-control.md)。

- 2026-12-19 19:04 左手停止手势完成一次并交还，但肘关节实测约 `-0.173 rad`，手臂弯曲。用户要求手臂伸直、手掌做停止动作。直臂目标已离线改完，真机未再动。上次授权已用完。见[任务](tasks/20261120-dex5-finger-control.md)和[计划](docs/dex5-reach-close/plan.md)。

- 2026-12-19 18:51 PC4 完成一次纯右臂前伸、掌心向下保持 2 秒、主动收回并交还。右手命令 0 帧。此次授权已用完。新目标为竖掌握拳，中指反馈仍异常。见[任务](tasks/20261120-dex5-finger-control.md)。

- 2026-12-19 18:44 右前臂水平、掌心朝下已现场确认。中指位置反馈冻结，单次驱动重启未恢复。动作和重启次数已用完。见[任务](tasks/20261120-dex5-finger-control.md)。

- 2026-12-19 右手抓握并收回已部署 PC4。一次空手测试在张开时因三轴误差超限中止，已交还，未执行握合和主动收臂。授权已用完。见[任务](tasks/20261120-dex5-finger-control.md)和[计划](docs/dex5-reach-close/plan.md)。

- 2026-12-19 增加右手开合最小 demo `scripts/dex5_hand_demo.py`。默认只读状态，离线检查 2 项通过。未做真机开合。见[计划](docs/dex5-hand-open-close/plan.md)。

- 2026-12-19 16:40 PC4 上 `dex5_anemone` 已打开两只手。右手摆动约 5 秒，pitch 反馈约 0.009 到 1.540 rad，停止后回到约 0.009 rad。服务 PID 28581 仍在运行。见[任务](tasks/20261120-dex5-finger-control.md#2026-12-19-1640-右手短摆动)。

- 2026-12-19 16:39 按上位机包在 PC4 启动 `dex5_anemone`。程序检测到两只手，但 USB 节点是 `root:root`，`unitree` 写打开被拒绝，服务退出。未发手部命令。见[任务](tasks/20261120-dex5-finger-control.md#2026-12-19-1639-按上位机包启动-dex5_anemone)。

- 2026-12-19 16:33 双手 USB 已在 PC4 枚举到 `27db:1010` 和 `27db:1011`，但没有进程读取，只听状态仍是 0 条。见[任务](tasks/20261120-dex5-finger-control.md#2026-12-19-1633-双手-usb-已接到-pc4)。

- 2026-12-19 16:28 用户要求尝试灵巧手控制。PC4 能发现 Dex5 端点，但官方只读监听约 10 秒左右手状态仍是 0 条，因此没有下发手部命令。见[任务](tasks/20261120-dex5-finger-control.md#2026-12-19-尝试控制前的只读检查)。

- 2026-12-15 RViz 已实现有线优先、无线回退，自动重开上位机窗口。无线桌面打开、模拟切换和隔离 DDS 样本通过。PC4 XML 已更新，当前建图导航未重启，待下次正常启动验收实际收图。见[任务](tasks/20261215-rviz-network-auto.md)。

- 2026-12-15 音响完全装好后的 MID-360 点云按同一规则复测。167 帧平均 10,245 有效点/帧，比 12 月 7 日装音响样本少 14.05%，跨日场景未核对一致。见[对比记录](docs/h1_2-lidar-speaker-density.md#2026-12-15-音响完全装好后复测)。

- 2026-12-10 11:39 PC4 上 `dex5_test_urdf_motion` PID 3442 已在传感器监听模式运行，左右手状态仍是 0 条，没有切到摆动。见[任务](tasks/20261120-dex5-finger-control.md)。

- 2026-12-10 10:06 APP 开启 Dex5 后数据会停。只读时本体仍约 500 Hz，左右手状态端点还在但 4 秒 0 条；`dex5_service` 为 `protect=0/status=1`。导航机没有该进程，`.161` 日志未读到。3–5 分钟的具体定时器未证实。见[任务](tasks/20261120-dex5-finger-control.md)。

- 2026-12-08 21:25 离线仍匹配不上：21:21 和 21:24 的 `START` 各只发 5 次，里程计没赶上，`map` 没建立。用户看到的退出日志是停止过程。21:27 那次接受了初始位姿（score=0），随后定位又不稳定。见[离线重定位](docs/h1_2-offline-relocalization.md)。

- 2026-12-08 21:17 `map`/`camera_init` 拦截又出现，是因为 8765 仍加载 11 月 27 日网页，在线保存会把文件标签改回 `camera_init`。已把正在运行的网页和路线读取改成同一套坐标，并把 `数字钥匙.json` 标签改回 `map`，坐标未改。8765 已重启。见[录点计划](docs/h1_2-online-point-recording/plan.md)。

- 2026-12-08 举手后继续接受巡航速度的守护进程已在 PC4 编译并换上。哈希 `28be4c8da5d47882d072c6d446d34a7dff86bb9151e5e50abafee0c8e0755527`，启动脚本校验已更新。当时没有导航和运控进程，8765 未重启。下一次启动导航才加载新进程。未做举手或巡航。见[计划](docs/h1_2-onnx-armhold-pose/plan.md)。

- 2026-12-08 已安装交互式代码导读 Skill `$interactive-code-walkthrough`。本地 HTML 示例通过源码双向定位和多路径播放验收。见[任务](tasks/20261208-interactive-code-walkthrough.md)和[计划](docs/interactive-code-walkthrough/plan.md)。

- 2026-12-07 `onnx_armhold` 改为抬到位后持续保持，直到放下。新守护进程哈希 `8996e5336edab4ef94e0a31a592f2ae86d37b4a54706255d106a2342b7ed45d9` 已放入发布目录。当时宇树在线导航仍在跑，没有停，运行中的仍是会交还手臂的旧进程。见[计划](docs/h1_2-onnx-armhold-pose/plan.md)。

- 2026-12-07 完成 MID-360 音响装拆点云对比。每帧有效点从 11,919 增至 14,621（+22.67%），约 94.5% 的增量来自 3 m 内。见[对比记录](docs/h1_2-lidar-speaker-density.md)和[任务](tasks/20261207-lidar-speaker-density.md)。

- 2026-11-30 21:55 离线重定位失败是因为 `map` 从未发布。`lanya.json` 的 START 只发了 5 次，当时 `/slam_odom` 还没到重定位节点；FAST-LIO 建局部地图的那一帧不发里程计。不是配准分数失败。见[离线重定位](docs/h1_2-offline-relocalization.md)。

- 2026-11-30 21:40 已按用户要求清除左腕保护锁存：撤权后发布停止且写入计数不变，重新授权回到 Passive、未触发、状态有效。保护限值未改，未进入站立或 ArmHold。见[故障记录](docs/h1_2-policy-troubleshooting.md)。

- 2026-11-30 任务点位保存改为一律写入 `frame_id=map`。在线 `camera_init` 与离线 `map` 视为同一套坐标，已有 `camera_init` 文件不再因此挡住离线巡航或下一次保存。本地相关 pytest 100 项通过。8765 未切换。PC4 `open door.json` 仅把标签改为 `map`，坐标未改。见[在线录点计划](docs/h1_2-online-point-recording/plan.md)。

- 2026-11-30 8765 已切到站稳后不再因腿速中止播放的版本 `arm-task-after-settle-20261130`。板端 CTest 3/3。切换前无手臂、导航、Policy，可见 writer=0；切换后同样未运行。未发动作，真机播放待复测。见[动作任务计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-28 接管暂停包已在 PC4 `releases/arm-task-pause-20261128` 构建，CTest 3/3。阻塞中的 B 点导航已停止。有线链路随后断开，8765 仍指向旧守护进程，未重启。未发手臂动作。见[动作任务计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-28 PC4 已部署到点动作的停稳等待修复。板端构建与 CTest 通过，结束原 B 点阻塞巡航并重启 Web。新版包路径已核验，待现场到点试用。见[动作任务计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-28 PC4 8765 已部署同会话保存 2D、3D 后自动导出 `map` 点位。已核对服务和板端模拟，切换前停止空闲离线导航，未触发实际保存或动作。见[发布记录](docs/h1_2-online-point-recording/plan.md#离线点位自动导出发布)。

- 2026-11-28 PC4 8765 已部署在线新任务录点修复。板端模拟录点和新页面验收通过，导航已按用户指示结束，待用户启动 Unitree 在线导航验证。见[部署记录](docs/h1_2-online-point-recording/plan.md)。

- 2026-11-28 PC4 主 Web 已切换地图保存修复。用户确认后结束在线建图，8765 重启验证通过，动作列表仍可读。板端模拟覆盖 2D/3D 保存和重复启动检查，待下一次建图实际保存验证。见[部署记录](docs/pc4-migration.md#2026-11-28-在线建图时保存地图被拒绝)。

- 2026-11-27 17:41 交还后已将 8765 切至到点动作发布。下拉接口列出已保存任务「伸手开门」。切换后再查无手臂、导航、Policy，可见 writer=0。未发动作。见[功能计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-27 Unitree 到点动作已在本地接入保存任务，沿用 `/h1_2_loco/execute_gesture`，默认关闭。模拟验证成功、碰撞拒绝、超时不推进及 UDP 迟到包隔离。PC4 主服务未切换，真机待验。见[功能计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-27 手臂会话已交还后将 8765 Web 切至 edit 版。「更新选中点」「删除选中点」已上线，主任务和臂控程序未替换。HTTP 和脚本 hash 通过，未发动作或删除用户任务。见[部署记录](docs/h1_2-arm-action-tasks/plan.md)。
- 2026-11-27 标记选中点后可「更新选中点」「删除选中点」，变更在保存任务后写入。50 项定向检查和模拟到点/调整/保存回归通过；已暂存 PC4 独立 Web 包。8765 手臂会话仍启用、可见 writer=1，本次未切换或重启，也未操作手臂。见[功能计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-27 8765 已部署点动手动开闭：正常结束继续接管，可连续执行，手动关闭或异常仍交还；同步带入「到此点」。板端构建、定向 CTest/pytest 和 Chrome 模拟通过。切换前后未发现运行的手臂/导航/Policy、可见 writer=0；不曾发动作。见[功能计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-27 用户明确要求完成合入。8765 已撤掉临时锁并启用执行入口，绑定当前 PC4 测试发布的控制二进制；主工作区、任务数据及导航配置沿用。切换前后只读显示手臂、导航、Policy 未运行，可见 `/arm_sdk` writer=0。无动作请求，未独立复验现场动作。见[功能计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-27 用户报告真机验收并要求合入 8765。主 Web 已用独立 drop-in 恢复，加载已部署的手臂动作界面和模型，测试目录中的 1 份任务按原 ID 复制到主工作区。8765/8766 在线，未启动手臂或发送动作。真机执行及手臂启用暂锁，待核对用户验收的控制二进制；8786 原离线服务保留。见[功能计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-27 PC4 14:36 重启后临时 Web 退出，现已恢复 [8786 界面测试](http://192.168.123.164:8786/)，UI-only，手臂进程未启动。板上最后一次变更不仅移除启动偏差门槛，也取消执行中跟踪偏差中止，且将保持目标直接赋为实测。暂不恢复该版本的真机入口，需先验证连续起步与动态保护。无动作请求。见[功能计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-26 21:03 按用户要求去掉实测与指令的到位比较。播放按保存点的时间走完，不再因跟踪差等待或中止。关节限位、状态过期和 60 秒上限保留。8786 已重启，示教未运行。见[功能计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-26 20:29 只读确认手臂任务执行预检的当前阻拦：1/4/7 轴实测与目标持续超差，跟踪偏差原因未确认。提示细分已本地测试，尚未部署；未发送控制或动作、未重启。下一步先调查偏差，现场状态需重新核对。见[任务](tasks/20261125-arm-recording-redesign.md)和[功能计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-26 PC4 19:28 重启后，原临时服务已退出。用户要自行实测，已恢复 [8786 真机测试 Web](http://192.168.123.164:8786/)，8787 心跳，执行入口开放。只读状态为手臂进程未启动、可见 writer=0、导航/Policy 未运行。未发送读取、启用、点动或执行请求，无真机验收结果。见[功能计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-26 手臂动作任务已部署至 [PC4 独立 8786](http://192.168.123.164:8786/)，UI-only，真机执行关闭。PC4 两包构建和离线路径检查、跨有线 Chrome 回归通过。8775 原有启用的手臂会话保持运行，无运控请求。发布 hash 和回退见[功能计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-26 用户明确要真机执行保存的动作。手动执行入口、后端 URDF 局部碰撞检查、同一臂控进程逐段到位与交还已接入，默认关闭。构建、CTest 2 项、pytest 60 项、模拟浏览器验收通过；未部署 PC4，未操作机器人，导航调用待做。见[功能计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-26 手臂动作任务首版已本地实现保存、重开和 3D 播放。试用 `http://127.0.0.1:18767/`，动作存入工作区 `config/arm_action_tasks/`。构建、54 项定向检查和 Chrome 保存/重开/播放验收通过；尚未部署 PC4，未做真机播放或到点调用。见[功能计划](docs/h1_2-arm-action-tasks/plan.md)。

- 2026-11-26 16:27 浏览器心跳中断后，8775 拒绝「读取实机」并提示重新启动导航。用户要求按该提示处理。导航本来没在跑，没有启动导航。只重启 `h1-2-arm-sync-20261126.service`，`heartbeat_expired=false`，示教未运行，`/arm_sdk` 发布者为 0。刷新 `http://192.168.123.164:8775/` 后再点读取。见[实时同步计划](docs/h1_2-arm-action-sync/plan.md)。
- 2026-11-26 「手臂动作 → 新建任务」离线 3D 版已部署至 [PC4 独立预览](http://192.168.123.164:8775/)，跨有线 Chrome 验收通过。预览 UI-only 并拒绝所有 POST，点位暂存。8765 主服务部署前已自动重启失败，未更动；没有发送机器人控制。见[验收和回退记录](docs/h1_2-arm-action-preview/plan.md)与[任务](tasks/20261125-arm-recording-redesign.md)。

- 2026-11-23 具名动作录制面板已恢复在PC4独立8775供用户试用：本地和PC4 h1_2_nav_tools构建通过，页面显示动作录制区；API状态显示记录目录`/home/unitree/h1_nav2_ros2_ws/config/taught_actions`、Nav/Policy/示教停止、`/arm_sdk` writer=0。PC4系统Python `/usr/bin/python3.10` 的dpkg校验不符且简单运行段错误，DNS超时，未改系统Python；临时复制同版本已校验Python至`/tmp/python3.10-good`，用8765 ROS环境启动8775。API smoke测试新建文件及未启用示教时拒绝记录，通过后删除测试文件、重启8775清理瞬时状态。8765保持HTTP200。无示教进程和机器人动作；临时解释器可能在重启/清理后消失。详情见[计划](docs/h1_2-arm-teaching-tool/plan.md)、[任务](tasks/20261121-arm-teaching-tool.md)。
- 2026-11-23 查明 Web 示教仍 exit -6 的实际原因：`8775` 服务进程继承 ROS Humble `LD_LIBRARY_PATH`，其 `grab_pull_demo` 子进程因此混载 Unitree SDK `libddscxx.so.0` 与 ROS `libddsc.so.0`，`ldd` 已直接确认；纯SSH环境启动正常。为 Web arm-teach 子进程清除 `LD_LIBRARY_PATH`，使用可执行文件 RUNPATH 中匹配的 Unitree DDS 库；此前显式关闭 DDS endpoints 的生命周期修复也保留。PC4重建 `h1_2_nav_tools` 并只重启8775；通过真实Web API执行只读start→select chest→save→show→quit，退出码0，`/arm_sdk` writer=[]。Nav/Policy停止，8775/8765均HTTP200。没有点击输出启用或发送关节命令；arm_sdk输出仍未验证。详情见[计划](docs/h1_2-arm-teaching-tool/plan.md)和[任务](tasks/20261121-arm-teaching-tool.md)。
- 2026-11-23 对第二次崩溃最初怀疑 SDK callback 析构顺序并加入显式 channel shutdown；这项清理保留，但单独并未修复 Web 路径。实际根因随后确认为 Web 子进程继承 ROS 的 `LD_LIBRARY_PATH` 后混载 Unitree/ROS CycloneDDS 动态库；修复与验证见上一条及[示教任务](tasks/20261121-arm-teaching-tool.md)。
- 2026-11-23 arm-teach 启用崩溃修复已部署到 PC4 独立 8775 预览服务：用户日志显示只读进程收到 `enable` 后，动态创建 `/arm_sdk` publisher 并在 DDS/IOX 输出阶段 abort（`free(): invalid pointer`/Cyclone assertion，exit -6）；底层库根因未证实。Web 启用现在退出只读 DDS 进程，等待正常退出并重新查询 writer，再启动从 DDS 初始化时就创建 arm publisher 的新进程，延迟3秒后输出。post-exit writer check 使用新鲜 ROS graph 查询。PC4 两包构建、loco CTest2/2；仅重启独立 8775 服务，8775/8765均HTTP200。API为nav=false、policy=false、arm-teaching=false、`/arm_sdk` publishers=0。未重试启用、未发送关节命令，硬件输出修复尚未验证。详情见[示教计划](docs/h1_2-arm-teaching-tool/plan.md)和[任务](tasks/20261121-arm-teaching-tool.md)。
- 2026-11-23 PC4 实时手臂示教页面已部署在独立 `http://192.168.123.164:8775/`（WS 8776）供查看和后续使用；原 8765 Web 服务未重启。PC4 本地重建 `h1_2_loco_bridge` 与 `h1_2_nav_tools` 通过，loco CTest 2/2。页面 HTTP200、WebSocket ready；API 只读状态为 nav=false、policy=false、arm_teaching=false、`/arm_sdk` publishers=0。没有启动示教进程、没有启用输出、没有发送关节命令。操作说明见[示教计划](docs/h1_2-arm-teaching-tool/plan.md)和[任务](tasks/20261121-arm-teaching-tool.md)。

- 2026-11-22 手臂示教已扩展到 Web GUI：[功能计划/使用说明](docs/h1_2-arm-teaching-tool/plan.md)、[任务](tasks/20261121-arm-teaching-tool.md)。右栏新增只读启动、独占与支撑确认、显式 arm_sdk 启用、单步关节点动、姿势选择/保存、实时目标与LowState显示及退出交还。服务端启动/启用前检查导航、Policy、语音/示教巡航与可见 `/arm_sdk` writer；示教期间拒绝新的导航、巡航、语音和手势动作；页面心跳丢失时请求平滑退出。两包本地构建成功、loco CTest 2/2、Python和嵌入JS语法检查通过。当前容器缺 `rclpy`，未跑 Web 后端集成测试；未部署PC4或发送机器人动作。

- 2026-11-21 本地完成手臂终端示教工具：[计划/使用说明](docs/h1_2-arm-teaching-tool/plan.md)、[任务](tasks/20261121-arm-teaching-tool.md)。新增 `grab_pull_demo --teach`：启动只读，显式 `enable` 后才持续发布 `/rt/arm_sdk`；仅右臂逐关节0.05rad点动，按配置速度限幅，`select/show/save` 写入独立 YAML 姿势片段；示教模式不初始化 Dex5 publisher；`quit`/SIGINT降权重并维持最后目标。未部署PC4或运行机器人；PC4本机构建后再考虑现场验证。

- 2026-11-21 自定义 `grab_pull` 手臂行程问题已定位：[任务](tasks/20261120-dex5-finger-control.md)、[问题记录](docs/grab_pull_dex5_integration.md)。`chest/ready/pull_back` 三姿势关节目标相同，故只有当前姿势到胸前的举臂；handback 保持 `current_right` 仅降权重，不会收臂。daemon 预建的 `return_seg` 未设置目标且未加入序列。静态代码解释用户观测；实际关节位移没有采样。尚未改轨迹或重跑。

- 2026-11-20 PC4 无 WiFi 接口原因已确认：Intel `8086:51f1` 被 PCI 枚举，`iwlwifi` 模块/固件存在；`/etc/modprobe.d/blacklist.conf` 的 `blacklist iwlwifi`（注释 `#disable ax211`）阻止驱动加载。未解除 blacklist 或加载驱动；H1 DDS 当前继续绑定 `eth0`。详见[PC4 迁移记录](docs/pc4-migration.md)。

- 2026-11-20 PC4 回滚备份清理：按用户要求删除 `/home/unitree/h1_nav2_ros2_ws/` 根目录全部 23 个 `backup_*` 文件夹；删除前 `du -sh` 合计约 62 MB。复核根目录无残留 `backup_*`，`staging_policy_switch_20261105_5IcSXL`、`install/`、`releases/` 仍存在。没有删除源码、当前安装、release 或 staging 内容。

- 2026-11-20 用户自定义 `grab_pull` 单次执行成功：PC4 `grab_pull_demo` 收到 LowState、轨迹程序返回 success，elapsed 10.3804 s、exit 0。执行后进程退出，`/arm_sdk` publisher=0、原厂订阅端仍在；无 Policy/Nav2/daemon。没有读取动作前后关节角，物理位移未确认；当前 `ready`、`pull_back` 配置与 `chest` 相同，无额外前伸行程。Dex5 DDS topic/state 可发现，但没有手指命令 publisher，手指物理响应仍未验证。详见[任务](tasks/20261120-dex5-finger-control.md)与[问题记录](docs/grab_pull_dex5_integration.md)。

- 2026-11-18 当前现场异常：网页日志 12:18:43 授权、12:19:31 FixStand、12:20:30 ArmHoldStand、12:21:34 ArmHold 请求均 success；12:22:33 只读状态却为 `Passive/authorized=true/publisher_present=true/state_valid=true/navigation_ready=false`，bridge PID12189仍运行，Nav2未运行。该状态与训练 guard 退回 Passive 的已知表现相符，但本次 guard 原因/关节/数值尚未取得；网页 status 丢弃 `trained_guard_*` 字段。之后本机有线 `enp43s0` 为 NO-CARRIER、SSH 路由误走 Wi-Fi 并超时，暂时无法继续读日志。未发送控制/重启/撤权/重授权。现场保持支撑，勿重复 ArmHold 或重授权；恢复有线后先只读取 bridge 原始 status 和 ROS 日志。详见[故障记录](docs/h1_2-policy-troubleshooting.md)与[任务](tasks/20261107-onnx-navigation-development.md)。
- 2026-11-18 当前接续：Policy 与物理遥控器速度共存已部署 PC4 主工作区 `/home/unitree/h1_nav2_ros2_ws`。两包构建成功，bridge CTest（排除 node_integration）7/7通过；Web active、8765 HTTP 200、页面已显示共存选项且 API 默认 true。部署备份及 Policy 二进制 hash、现场边界见[共存计划](docs/h1_2-policy-remote-arbitration/plan.md)和[任务](tasks/20261107-onnx-navigation-development.md)。未启动 Policy/Nav2、未授权或发运动命令；摇杆方向、FSM交接及物理安全仍未验证。

- 2026-11-17 当前接续：[ONNX 导航停止/RViz/速度修复](tasks/20261107-onnx-navigation-development.md)。PC4 stop/RViz Web 部署通过；最新只读 Policy 状态发现训练 guard 因 SDK index 2 `left_hip_roll_joint` 速度 `3.9108 rad/s > 2.5` 锁存，当前 `Passive/authorized=true/publisher=true/native_damping=true/navigation_ready=false`；网页 FixStand 被拒。未撤权/重授权。不要清锁存或继续控制；保留 LowState/Policy 证据，摔倒审查前保持物理支撑。目标延迟分析与遥控器边界见[故障记录](docs/h1_2-policy-troubleshooting.md)。

- 2026-11-16 真机摔倒事故：用户报告摔倒；仅远程只读查证，未发控制/停止/撤权/复位。PC4 Policy PID4134 在21:21:18报 `Policy fault: state invalid before write`，随即代码 `inhibit()` 撤权并关闭 LowCmd publisher；随后状态 `Fault/authorized=false/publisher=false`。旧 bridge 启动参数仍为0.12m/s，因此本地未部署的0.20调整不是本次原因。状态门槛具体哪项失效及摔倒唯一物理因果未确认；输出中断导致position-PD关节失去支撑是强相关机制。21:28网页心跳超时后停止脚本无法确认ArmHold，导航栈仍运行。暂停所有真机控制，现场急停/支撑，先保全故障前LowState/LowCmd/ROS日志并确认人员安全。详见[事故记录](docs/h1_2-policy-troubleshooting.md)和[任务](tasks/20261107-onnx-navigation-development.md)。
- 21:36 网页已启动新 Policy bridge PID2570；21:37 只读状态为 `Passive/authorized=false/publisher=false/write_count=0/state=valid`，无Nav2/route runner。当前无 LowCmd 输出；这不是摔倒后的物理复位许可。禁止继续网页准备/授权，等待现场安全确认及故障审查。详见事故记录和当前任务。
- 后续日志显示21:47再授权到ArmHold并启动在线SLAM/Nav2；`camera_init` TF缺失、点位frame仍为`map`，目标被拒。21:49停止成功；21:51只读进程核验确认无SLAM/Nav2/Livox/route runner，Policy仍ArmHold/authorized且`policy_cmd=0/navigation_ready=false`。RViz持有旧地图显示不证明SLAM仍运行。摔倒事故仍未解决，禁止继续下发目标。
- 21:55新日志：SIGINT后FAST-LIO/Nav2均退出；planner_server仅在context关闭阶段异常，launch和stop均exit 0。21:56当前只读进程清单仅有Policy bridge，无SLAM/Nav2/Livox/route runner。RViz独立缓存旧地图。事故后继续禁发目标。

- 2026-11-16 ONNX 导航给目标后原地踏步：附件日志显示 `(1.90,0)` 规划多次失败；`(1.64,-0.63)` 接受后 controller 每约10秒 `Failed to make progress`，20:54:58 TF 陈旧约2.52秒却报到达。运行上限为 DWB `0.2 m/s`、Policy bridge `0.12 m/s`/`0.10 rad/s`；日志无动作时的实际 `/cmd_vel_final` 与 `policy_cmd`，不能认定速度配置就是根因。20:56 只读现场 route idle、Policy ArmHold、`policy_cmd=0`；当前不复测/不提速。下一步在安全监护下同步记录 Nav2 cmd、bridge输入/状态、`/slam_odom` 与 TF 及物理位移。详见[故障记录](docs/h1_2-policy-troubleshooting.md)。

- 2026-11-16 修复 DDS 错误通告 Wi-Fi 地址：PC4 Livox 的 Cyclone 日志曾指向上位机 Wi-Fi `192.168.8.5:7410/7411`。上位机 Policy RViz 原先 Fast DDS 自动选多网卡；现在 `config/fastdds_ai_pc_policy.xml` 白名单限定有线 `192.168.123.99`，启动脚本已加载此 profile，Unitree/Cyclone 分支不变。本机 RViz 已重启，UDP sockets 仅绑定 `192.168.123.99`；PC4 新 Cyclone graph 查询可发现话题且无该错误，Livox `/livox/lidar` 暖机后约10Hz。雷达数据链保持 PC4 `br0` → `192.168.124.164`，雷达 `192.168.124.20`；到 Wi-Fi 地址无路由。当前 `/map_preview` publisher count=0，地图层需在线建图/导航运行后再验。详见[故障记录](docs/h1_2-policy-troubleshooting.md)。

- 2026-11-16 Livox新日志：H1-2 Cyclone配置后能创建节点、连接雷达`192.168.124.20`并切Normal/启IMU；DDS反复向`192.168.8.5:7410/7411`发包失败。PC4路由确认该旧AI PC地址`Network is unreachable`，而MID360数据目的`192.168.124.164`经br0可达；这是不可达DDS peer告警，不代表雷达握手失败。用户Ctrl-C后SDK deinit，进程exit -7；退出异常原因未知。没有实际`/livox/lidar`、`/livox/imu`频率证据，当前Livox已退出。下一次运行时先从Cyclone侧查话题hz，再查Fast DDS/FAST-LIO是否收到点云；勿改MID360原始地址处理DDS警告。详见[故障记录](docs/h1_2-policy-troubleshooting.md)。

- 2026-11-16 在线Nav2报 `camera_init` frame不存在：20:05会话中FAST-LIO进程初始化，但没有该会话动态栅格输出；Nav2持续等 `body→camera_init` TF。launch带 `start_livox_driver=false`，须外部Livox先运行；旧Go2 DDS XML绑定失效WiFi网卡是Livox未供数的最可能原因，20:05瞬时Livox状态未保留，待下次只读验证。另“数字钥匙.json”是`frame_id=map`（2026-10-12），memory_point_manager拒绝它用于在线`camera_init`；20:05:43 goal被拒绝。20:05:57停止后Nav2/FAST-LIO/route runner退出，Policy仍ArmHold。下一次先正确配置Livox并验证点云/TF/动态地图，再重录camera_init任务点；不复用旧map坐标。详见[故障记录](docs/h1_2-policy-troubleshooting.md)。

- 2026-11-16 网页“停止全部”无效已修复并执行：日志原因是停止脚本 `set -u` 下 source ROS Humble setup 时 `AMENT_TRACE_SETUP_FILES` 未定义，导致查询 Policy/停止 launch 前退出码1。停止脚本在加载ROS环境时临时 `set +u` 后恢复 `set -u`，PC4备份 `/home/unitree/h1_nav2_ros2_ws/backup_stop_all_nounset_20261116/`，脚本hash `c424265f5bb5141b7d1ddf9737efaccaef268f8f6545c0ca444ed05737a67939`。已重新执行并确认 Nav2/FAST-LIO/route runner退出、PID标记清理；Policy 保持 `ArmHold/authorized=true/policy_cmd=0/navigation_ready=false`，符合停止边界，没有撤权。定向部署测试7 passed。Web状态 API 停止后超时12s，直接 Fast DDS status成功。详见[策略问题记录](docs/h1_2-policy-troubleshooting.md)。

- 2026-11-16 Livox launch 失败原因已确认：PC4 `~/.bashrc` 设置的旧 Go2 Cyclone 配置绑定不存在的 `wlxf8ce21a12bfe`；当前接口为 `eth0`，H1-2 Cyclone 配置 `/home/unitree/h1_nav2_ros2_ws/config/cyclonedds_pc4.xml` 绑定eth0。无需改全局 `.bashrc`，对 Livox 进程设置 `CYCLONEDDS_URI=file:///home/unitree/h1_nav2_ros2_ws/config/cyclonedds_pc4.xml`，并指定Cyclone RMW/domain 0后启动。PC4相同环境 `--show-args` 已验证；尚未启动驱动或验证话题频率。详见[PC4部署操作](docs/pc4-migration.md)。

- 2026-11-16 Web Policy控制请求被心跳门控已修复：`8775` 页面配置被保存的旧端口 `8766` 覆盖，而当前实例 WebSocket 实际监听 `8776`，浏览器因此连错服务。配置读取后强制使用运行时端口。新增回归测试复现旧值覆盖；相关测试80 passed，Python compile与diff check通过。PC4构建成功，备份 `/home/unitree/h1_nav2_ros2_ws/backup_policy_nav_split_20261116/heartbeat-port-before/`；PC4重启后transient `8775/8776`服务消失，现已独立恢复，原 `8765` 服务未重启。配置API返回8776，WebSocket握手返回 `{"type":"ready"}`。当前只读API显示导航和Policy bridge均未运行；未发控制命令。强刷 `http://192.168.123.164:8775/`。板端GUI SHA256 `5be55acf050f78636652a4c2ce8c42e3677acc7eef091e657922bb59987d0434`。见[计划](docs/h1-2-policy-web-activation/plan.md)与[任务](tasks/20261107-onnx-navigation-development.md)。

- 2026-11-16 `8775` 页面“网页心跳曾超时”已查明并修复：独立 Web 初次启动时尚未收到浏览器 heartbeat，watchdog 将 age=`infinity` 错误锁存。改为首次 heartbeat 到达后才启用超时；真实断连保护保持。78 项定向测试通过，PC4重建包并只重启 transient `h1-2-web-policy-split.service`，原 `8765` 服务及 Policy/Nav2 cgroup 未重启。新 `8775` HTTP 200，API可读 Policy `Passive/authorized=true/publisher_present=true` 和 route idle，未执行FSM/路线动作。刷新 `http://192.168.123.164:8775/`。GUI hash `8cdaef895fbcafa2824d179dc633add50560dd28b0f752b0cc83442d65ab80a8`。见[计划](docs/h1-2-policy-web-activation/plan.md)与[任务](tasks/20261107-onnx-navigation-development.md)。

- 2026-11-16 ONNX 分离流程已部署供实机网页查看，未发控制命令：PC4 备份目录 `/home/unitree/h1_nav2_ros2_ws/backup_policy_nav_split_20261116/`；`h1_2_nav_tools` 构建成功，新版 GUI 以独立 transient user service `h1-2-web-policy-split.service` 运行在 `http://192.168.123.164:8775/`（WS 8776）。原 `h1-2-web.service` 8765/8766 未重启，仍 active。只读 API 已读到在线 Policy 导航栈、Policy `Passive / authorized=true / publisher_present=true / navigation_ready=false`、路线 idle；新服务状态 API Fast DDS 查询验证通过。没有调用 Policy/FSM/路线命令。因为 bridge 已授权，勿重复授权；ArmHold/导航启动/巡航均未验证。详情见[计划](docs/h1-2-policy-web-activation/plan.md)与[任务](tasks/20261107-onnx-navigation-development.md)。

- 2026-11-16 ONNX 控制/导航流程本地拆分完成，未部署：用户明确希望先启动 ONNX Policy 控制桥并完成 ArmHold，再单独启动导航栈，最后单独开始巡航。脚本新增 `mode=policy_bridge_only`；Web 独立展示 bridge，ArmHold 控制准备不再依赖 Nav2，导航启动 API 检查 `control_ready` 并复用 bridge；Policy 自动首点/自动路线均禁用。75 项定向测试、Python/shell/JS 语法和 scoped diff 检查通过。没有连接或操作真机；SESSION 既有记录显示活动 bridge 曾处于已授权状态，部署前必须重新读取现场状态并安排安全窗口。详情见[计划](docs/h1-2-policy-web-activation/plan.md)与[任务](tasks/20261107-onnx-navigation-development.md)。

- 2026-11-16 最新现场 ONNX 状态：网页仍显示旧 `/h1_2_policy_node/status is not available`，但新鲜 Fast DDS/API 查询成功。Policy `Passive`、`authorized=true`、`publisher_present=true`、`write_count=16180`、`policy_cmd=0`、`navigation_ready=false`；路线 idle，Nav2/Policy 均运行。启动命令含 `start_at_first_route_point=true`。桥已在 Passive 下向 LowCmd 写入，但未进 FixStand/ArmHold、未启动路线；授权来源不明。不要再点 FSM/路线，不做网页重启/取消；现场确认支撑、急停和控制权后再处理。见[策略问题记录](docs/h1_2-policy-troubleshooting.md)和[任务](tasks/20261107-onnx-navigation-development.md)。

- 2026-11-16 ONNX 卡住恢复控件已部署：向导新增“重试状态”和严格门控的“取消未授权启动”（仅 status 可用、Passive、未授权、无 LowCmd publisher、有效 LowState、无转场、route idle、且 Nav2/Policy 专属进程组身份匹配时允许 SIGINT；不调用 FSM）。34 项 GUI 测试、Python/JS 语法及 diff 检查通过，PC4 包构建成功、Web active、8765 HTTP 200。新 GUI SHA256 `1f755093e2d2218fc32d0f715b2c8cb3cf24714a5aa7464a6b3e9bff69b508ba`，备份 `/home/unitree/h1_nav2_ros2_ws/backup_onnx_reset_20261116/`。重启前 bridge Passive/未授权/无 publisher、route idle；Web restart 后 systemd cgroup 停掉了 Nav2/Policy，陈旧标记清理；当前控制栈已停止。取消接口未对活动硬件栈做端到端触发验证。详见[功能计划](docs/h1-2-policy-web-activation/plan.md)和[任务](tasks/20261107-onnx-navigation-development.md)。

- 2026-11-16 ONNX 网页状态误报核查：PC4 上 Policy/Nav2/route runner 在运行；Fast DDS CLI 查 status 成功，bridge 为 `Passive`、`authorized=false`、无 LowCmd publisher，route 为 `idle`。网页首查 unavailable，网页 helper 仅等待 ROS service 0.6 秒；helper 单独运行后 API 又能显示 available，说明冷发现时序是主要原因判断。页面总状态刷新约7.6–8.5秒。启动命令带 `start_at_first_route_point=true`，当前 route idle，后续需核对。未授权或发送任何控制；未重启运行中的服务。记录见[策略问题记录](docs/h1_2-policy-troubleshooting.md)和[任务](tasks/20261107-onnx-navigation-development.md)。

- 2026-11-16 ONNX 控制栏已部署 PC4：右栏整理为导航/Policy 桥接、运动控制、巡航三段状态，顶部为唯一启动入口；准备向导按现场确认与步骤进度组织。远端仅替换 GUI 文件，备份 `/home/unitree/h1_nav2_ros2_ws/backup_onnx_ui_20261116/`，`h1_2_nav_tools` build 成功，`h1-2-web.service` active，8765/8766 监听，HTTP 200。远端 GUI SHA256 `e51f0841f8793fb09365c619463fcc4b3faa005eea4420fdbef090a0f0f5a454`。部署前后无导航/Policy/route runner，未授权或发目标。静态测试34 passed；窄屏需真实浏览器复核。详见[功能计划](docs/h1-2-policy-web-activation/plan.md)与[任务](tasks/20261107-onnx-navigation-development.md)。

- 2026-11-16 原导航网页栏内滚动：设置、任务、控制三栏及中间任务内容增加独立可拖动滚动条；路线表保留横向滚动，窄屏也保留栏内滚动。静态测试34 passed，Python/JS语法及diff检查通过。1440×700、1100×700本机预览已重启且HTTP 200，可刷新 `http://127.0.0.1:8765/` 查看；页面状态为模拟。PC4未部署。详情见[计划](docs/h1-2-nav-web-scroll/plan.md)与[当前任务](tasks/20261107-onnx-navigation-development.md)。

- 2026-11-16 原导航网页 ONNX UX 本地完成：明确“启动 ONNX 模式”按钮与实时状态向导，弹窗内集中现场确认并逐步授权/FixStand/ArmHoldStand/ArmHold；Policy 启动强制 `auto_start_route=false`，进入 ArmHold 不自动巡航。相关测试70 passed，Python/JS语法与diff检查通过。PC4 SSH `192.168.123.164:22` 超时，未部署，板端仍旧版；连接恢复后按功能计划备份并只更新 GUI 包。未启动 Policy/Nav2、未授权输出或发目标。详见[功能计划](docs/h1-2-policy-web-activation/plan.md)和[当前任务](tasks/20261107-onnx-navigation-development.md)。

- 2026-11-14 原导航网页已加入并部署 Policy 准备面板：分步授权/FixStand/ArmHoldStand/ArmHold，服务端检查 Policy backend、实时 bridge 状态、路线 idle、心跳和操作员现场确认；Policy 模式 ROS 请求通过独立 Fast DDS 客户端，Unitree Cyclone 路径不变。PC4 `h1-2-web.service` active、8765 HTTP 200。部署时无 Policy/Nav2/route runner，未调用控制服务或发运动。当前 LowCmd writer 来源/控制权和 Livox 状态未复查；授权前必须现场核验 writer 与支撑/急停准入。浏览器强制刷新后可看到新面板。详见[功能计划](docs/h1-2-policy-web-activation/plan.md)和[当前任务](tasks/20261107-onnx-navigation-development.md)。

- 2026-11-14 Web 心跳事件：在线实例由 SSH 终端启动，Web 再次点启动时正确识别为 external 并拒绝重复；页面 WebSocket 均因浏览器关闭码1001断开，2秒看门狗记了 stop 请求，但外部进程不会由当前 GUI `nav_process` 所有权路径停止。15:05只读确认 Nav2/Policy/route runner仍在，地图持续更新且路线idle。外部实例目前无 attach，不能将 stop 日志当作已停。保持单实例/心跳，不做路线动作。详见[任务记录](tasks/20261107-onnx-navigation-development.md)。

- 2026-11-14 在线模式已按用户请求启动：PC4 Livox→FAST-LIO→动态占据栅格工作，`/map_preview` 发布，路线 runner idle，自动开始关闭，未发送 goal。Policy status Fast DDS 服务请求超时；Policy 与 route runner 有 RTPS reader history `24>11 bytes` 错误，当前 bridge readiness/授权无法确认，勿开始巡航。RViz 尚未订阅 `/map_preview`。详见[当前任务](tasks/20261107-onnx-navigation-development.md)及[硬件清单](docs/h1_2-onnx-navigation/hardware-validation-checklist.md)。

- 2026-11-14 原导航 Web 平台已部署到 PC4 主工作区：SSH `unitree@192.168.123.164`；同步源码后板端 12 包构建成功，原 `h1-2-web.service` 已恢复运行，8765/8766 监听且 HTTP 200，页面包含 Policy/ONNX 选项。启动故障原因为 `cyclonedds_pc4.xml` 绑定不存在的 WiFi 网卡；当前板端仅 eth0 活跃，已将配置切至 eth0。构建期间旧 `build/` 和 `install/` 改名保留为 `build.pre_20261114_web_update`、`install.pre_20261114_web_update`。无 Nav2/Policy 控制进程，未授权、未发目标或动作。在线测试请刷新网页、选 online+policy、新建任务并重录 camera_init 点位；动作测试前仍须核验当前 LowCmd writer 和现场控制权。详见[当前任务](tasks/20261107-onnx-navigation-development.md)、[PC4迁移说明](docs/pc4-migration.md)。

- 2026-11-13 更正 Web 控制入口：用户明确要把现有 ONNX 导航控制接入原导航开发平台 `h1_2_nav_web_gui.py`，不是 `8781` 手动测试页，也不采用新开的 `8770` GUI。源码本地已将在线点位/路线/网页准入统一到 `camera_init`，Policy route 按只读 bridge status 验证授权、ArmHold、LowState 与 navigation readiness；离线 map/ICP 不变。定向测试85 passed，隔离构建2包通过。尚未部署或发目标；现有 `map` 点位在在线模式需新任务重录。详见[当前任务](tasks/20261107-onnx-navigation-development.md)和[功能计划](docs/h1_2-onnx-navigation/plan.md)。

- 2026-11-12 用户要求通过 Web 控制导航。release 版 Nav GUI 已启动在 PC4 loopback `8770`（心跳 `8771`），可用 SSH 隧道访问并识别外部 online Policy stack；原 8765/8781 服务不变。当前 Policy 为 `authorized=false / Passive`，未发送 goal。在线 Nav2 frame=`camera_init`，而 route points 固定为 `map`，定位门控等待 ICP，故 Web route 尚不可用；先补在线目标/点位坐标链路和 readiness。详见[当前任务](tasks/20261107-onnx-navigation-development.md)与[核对清单](docs/h1_2-onnx-navigation/hardware-validation-checklist.md)。

- 2026-11-12 启动 release 首次报缺 `config/cyclonedds_auto.xml`；文件已补到正确子目录且 SHA256 与本地一致。脚本当时提前退出，没有启动控制栈。此前发现的 LowCmd writer 控制权未明仍阻塞闭环测试。详见[当前任务](tasks/20261107-onnx-navigation-development.md)。

- 2026-11-12 闭环测试准入未通过：新鲜5秒只读 monitor 在PC4观察到唯一活跃 LowCmd writer `01105c981ac532473b7c2d3200000203`（2488 samples），来源/PID/控制权未知；ROS图有既有Unitree与`sport_switch`，无Policy/Nav2。未启动 bridge/Nav2、未授权输出、未发运动命令，未合并隔离 release。下一步由现场管理员核实 writer/控制权，并确认急停、支撑、debug/独占状态与当次短测范围后重新准入。证据见[当前任务](tasks/20261107-onnx-navigation-development.md)和[核对清单](docs/h1_2-onnx-navigation/hardware-validation-checklist.md)。

- 2026-11-12 简化 ONNX 导航框架已部署到 PC4 独立 release `onnx-navigation-20261112-simplified-rc1`；板端构建 9 包、Policy bridge CTest 7/7、在线/离线 launch 参数展示通过。原 8765 GUI 和主工作区未切换；当前无 Policy/Nav2 启动或动作。真机闭环前需新鲜只读核验 writer/控制权和当次准入。详情见[当前任务](tasks/20261107-onnx-navigation-development.md)与[核对清单](docs/h1_2-onnx-navigation/hardware-validation-checklist.md)。

- 2026-11-12 用户要求 ONNX 导航按核心链路简化。代码已收敛为标准 Nav2 + smoother + 独立 Policy bridge `/cmd_vel_final`，启动时 Unitree/Policy 二选一；Owner/coordinator/session/action proxy/claim 删除；授权、训练保护、LowState、0.4秒超时归零、支持撤权流程保留。本地隔离构建和定向测试通过；未部署或操作机器人。验证和后续目标机准入见[开发任务](tasks/20261107-onnx-navigation-development.md)与[功能计划](docs/h1_2-onnx-navigation/plan.md)。

- 2026-11-12 网页手动测试日志核查：前次受保护会话PID7470/7499已REVOKE并落summary；更正：该次 `[+0.12,0,0]`、0.5s前进有非零输出观测，但没有ArmHold归零观测，完整窗口未证实，不能称“未发脉冲”。当前新会话 runner PID15730、Policy PID15755，网页 `ready_next/active`，当前UI选项左转0.1rad/s、3s。node.log报告policy joint10(右踝pitch) PD torque projection：raw_q0.384703→projected_q0.142301、sample_tau40；trace该关节速度峰值6.4673rad/s，低于其训练profile SDK10限值8。前进/后退符号映射在代码中为+vx/-vx；完整repeat summary待会话结束，尚不能将投影/峰值对应到特定方向。已只读检查，现场暂不提交新动作；支撑后由操作者REVOKE以落盘日志。见[网页计划](docs/h1_2-policy-manual-test-web/plan.md)。
- 2026-11-12 网页重复测试已部署 RC2：单次成功后在同一个runner/Policy会话归零并可点击“执行下一次”换方向/速度/时长；撤权仅结束整场会话，故障后禁止继续。PC4 release `onnx-manual-test-20261112-rc2`，网页 PID6092 loopback 8781、HTTP200、API idle；无硬件动作。fake workflow 96 passed。细节/hash见[功能计划](docs/h1_2-policy-manual-test-web/plan.md)及[开发任务](tasks/20261107-onnx-navigation-development.md)。
- 2026-11-12 手动测试网页恢复：PC4有线SSH恢复后重启独立release服务，PID `7450` 监听 `127.0.0.1:8781`，页面HTTP200、API idle。Owner inactive、无Policy/coordinator/Nav2/action；7秒只读monitor为3490 state、3486 LowCmd、CRC0、age 1.14ms、`policy_commands=0`/`unknown_commands=3486`，使用的monitor未提供writer GUID列表，当前writer/控制权未知。网页可访问，不能据此确认可安全开始动作测试；没有启动runner/授权输出/发运动命令。见[网页计划](docs/h1_2-policy-manual-test-web/plan.md)。
- 最新软件工具（2026-11-11）：完成 ONNX 人工短测 localhost 网页 `tools/h1_2_policy_hardware/manual_test_web.py`，复用原 runner，支持前/后/左/右、速度与0.5–3秒时长；速度限值0.12m/s及0.1rad/s，版本/URDF自动记录和解析。89项相关测试通过；未部署PC4或执行动作。见[功能计划](docs/h1_2-policy-manual-test-web/plan.md)和[开发任务](tasks/20261107-onnx-navigation-development.md)。
- 最新处理方向（2026-11-11）：用户指出此前 ONNX policy bridge 已通过人工速度实机行走；记录有0.12 m/s直行3秒及+0.1 rad/s左转3秒。Nav2 session/coordinator 将速度送入同一 ONNX bridge，再发布LowCmd。`.161` discovery源是后续空闲快照，不否定已验证能力，也不意味着 ONNX 要依赖原厂运动接口。当前PC4 Owner inactive、Nav2未启动；下一步聚焦 RC5 部署/运行及补齐右转/负yaw速度包络，motion-switcher 仅作可选诊断。见[故障记录](docs/h1_2-policy-troubleshooting.md)和[任务](tasks/20261107-onnx-navigation-development.md)。

- 最新开发续接（2026-11-11）：用户优先在线camera_init建图，ONNX只替代Unitree运控、上下游保持不变。PC4独立RC5短时实测：用户已有Livox driver约8Hz点云/200Hz IMU；Policy backend camera-init启动后FAST-LIO收点云，动态栅格至少发布45帧`/map`。测试节点已停止；`/slam_odom`、TF和长稳未核验。Owner未就绪，没有Nav2 session/Policy输出。现有GUI未切换；LowCmd writer身份未知。详见[任务](tasks/20261107-onnx-navigation-development.md)、[RC5记录](docs/h1_2-onnx-navigation/rc5-online-mapping-delivery.md)与[现场清单](docs/h1_2-onnx-navigation/hardware-validation-checklist.md)。

- 最新行走短测准入（2026-11-11）：RTPS发现头已将当前LowCmd participant定位到`192.168.123.161`；host key校验匹配但SSH认证被拒，具体PID/控制权未知。历史记录暗示其为humanoid来源，不能代替当前PID核验。Owner inactive、Nav2 action无、右转/双向yaw速度包络未验收；未发Nav2 goal。详见[当前任务](tasks/20261107-onnx-navigation-development.md)及[RC5记录](docs/h1_2-onnx-navigation/rc5-online-mapping-delivery.md)。
- Writer来源定位（2026-11-11）：用户授权sudo后，PC4 eth0仅对UDP/7400发现流量做35秒、snaplen64只读抓取；participant GUID前缀匹配到RTPS源IP `192.168.123.161`。PC4已登记host key匹配，但`.161` SSH认证被拒，PID/控制程序及控制权未确认。Owner未启动；短测仍需管理员核实进程控制权和完成速度包络。详见[RC5记录](docs/h1_2-onnx-navigation/rc5-online-mapping-delivery.md)。

- 最新开发调整（2026-11-10）：用户聚焦在线 camera_init 建图，要求ONNX仅替代运控接口，保留SLAM/动态占据栅格/Nav2上游。本地已接入在线Policy launch及GUI/shell选择，相关测试和隔离构建通过；PC4 RC4不含更新，GUI仍旧版。当前有线口NO-CARRIER、SSH超时，无法制备/部署新release；现场writer来源及速度envelope未确认，未启动控制栈。详见[开发任务](tasks/20261107-onnx-navigation-development.md)及[开发计划](docs/h1_2-onnx-navigation/development-plan.md)。

- 最新续接（2026-11-10）：用户恢复连接后RC4只读检查成功，SHA256SUMS通过；PC4图仍只有Unitree/WebGUI，action空，Owner inactive，8765 GUI仍从主工作区运行。6秒monitor最新唯一GUID `0110dd0b58ac41ca67ae942a00000203`，2987 samples、CRC0、age0.000072428秒、mode6/PR0，但host/PID未映射；地图hash与此前一致。未启动控制节点，真机动作准入仍关闭。详见[当前任务](tasks/20261107-onnx-navigation-development.md)和[核对清单](docs/h1_2-onnx-navigation/hardware-validation-checklist.md)。

- 当前活动任务：[20261107-onnx-navigation-development](tasks/20261107-onnx-navigation-development.md)，PC4 RC4已构建但未安装到主工作区或启用；历史writer/map快照不能代表当前，writer GUID `01109970b33f1c7fcc2df0e400000203` 的host/PID映射及地图 PGM/PCD差异未决。Owner未启动，无批准 envelope；历史现场记录见 [20261106-trained-policy-guard](tasks/20261106-trained-policy-guard.md)。
- 功能计划：[H1-2 ONNX 运动与导航](docs/h1_2-onnx-navigation/plan.md)；[六项开发任务](docs/h1_2-onnx-navigation/development-plan.md)。Owner 和 Nav2 session fake ROS 生命周期分别验证；真机准入仍被writer身份、地图版本、envelope阻塞，详细步骤见[核对清单](docs/h1_2-onnx-navigation/hardware-validation-checklist.md)。
- 关联待验收：[20261106-policy-walk-gates](tasks/20261106-policy-walk-gates.md)。
- 最近完成：[20261106-session-handoff](tasks/20261106-session-handoff.md)。
- 新建任务和状态约定：[tasks/README.md](tasks/README.md)；机制说明：[docs/session-handoff.md](docs/session-handoff.md)。
- 长期结论和历史证据：[CONTEXT.MD](CONTEXT.MD)。历史记录不构成新的动作授权。
