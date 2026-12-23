# 任务：20261120-dex5-finger-control

- 状态：Web 左右臂示教和灵巧手页面已部署 PC4，待真机验收。右中指待排查。
- 更新时间：2026-12-21 20:50（Asia/Shanghai）
- 负责人 / 认领：当前会话；文件范围：Dex5 控制链及相关交接文档

## 目标

查明 `grab_pull` 灵巧手指令已发布但 Dex5 手指没有动作的原因。完成右臂前伸、右手张开、握合和收臂的本地开发。在现场动作链获准前不进行手部控制测试。

## 已确认

- ONNX Policy bridge 的 `LowCmd` 只输出 SDK 0–26 腿、躯干、双臂/腕关节，没有 Dex5 `HandCmd_` publisher；如果用户指的是 Policy 导航/ArmHold 路径，那么目前没有手指控制是设计/接入缺失。Dex5 发布仅在独立 `h1_2_loco_bridge` 的 `grab_pull` 手势路径中。
- `ArmGesturePlayer::publish_frame()` 每帧调用 `publish_hand_shape()`；默认 `grab_pull` 第 4、5 段为握拳，其余段为张开，均构造 20 个 `HandCmd_` 关节命令。
- DDS publisher 使用 `rt/dex5/right/cmd`。代码未验证匹配的 DDS reader，也没有订阅/记录 `rt/dex5/right/state`，所以轨迹服务成功不能证明命令被 Dex5 接收或执行。
- 当前代码增益为手指 `kp=10.0, kd=0.5`、拇指索引 16 `kp=20.0, kd=1.0`，与旧集成报告记录值不同；关节顺序、角度和实际硬件适配未确认。
- 现场根因未确定：话题或接收端不匹配、Dex5 服务状态、关节映射和控制参数仍需区分。
- 2026-11-20 PC4 只读检查发现右手 DDS `HandCmd` 为 0 publisher/2 subscriptions，`HandState` 为 2 publishers/0 subscriptions；未发现 `dex5_anemone` 或 `h1_2_loco_udp_daemon` 进程。话题名可发现不代表当前控制应用正在发命令。
- PC4 `install/h1_2_loco_bridge` 有断开符号链接指向开发机 `/home/llx/.../build`，因此 source workspace 有 `local_setup.bash` 缺失提示，`ros2 pkg executables` 也找不到该包。修复方向是在 PC4 本机重建 `h1_2_loco_bridge`。
- 状态 echo 未成功读取到消息样本；本轮未发送控制命令或验证手指物理响应。详见[问题核查记录](../docs/grab_pull_dex5_integration.md)。
- 用户授权范围：仅张开右手 Dex5 手指一次。该次未执行，因为 DDS 命令 publisher 为 0、ROS CLI 缺少 `unitree_hg` 类型支持，现有 `grab_pull_demo` 会额外驱动手臂；授权不自动延伸到后续动作。
- 后续用户明确将动作改为执行仓库自定义 `grab_pull` 一次。PC4 `grab_pull_demo` 收到 LowState 并报告 `Gesture completed successfully`，elapsed `10.3804 s`、exit 0。执行后程序退出，`/arm_sdk` publisher=0、原厂订阅端仍在；没有导航/Policy/gesture daemon 残留。未读取动作前后关节角，故只确认程序完成发布，不确认实际手臂位移。`ready`/`pull_back` 仍等于 `chest`，配置没有额外前伸/后拉行程。
- 2026-11-21 根据用户反馈核对手臂行程：前伸姿势没有实际关节差异；正常 handback 仅降低 arm_sdk 权重且保持 `current_right`；daemon 创建但未使用 `return_seg`，动作没有回到初始手臂姿势。静态代码足以解释“只举起”，上次没有关节状态采样，物理位移未量化。详见[问题记录](../docs/grab_pull_dex5_integration.md)。

## 2026-12-08 开机后只读复查

- PC4 `192.168.123.164` 的 `eth0` 和 CycloneDDS domain 0 可用。11:32:33 到 11:32:40，ROS 2 只读订阅收到 3001 条本体 `/lowstate`，左右手 `/dex5/{right,left}/{cmd,state}` 均未发现发布端或订阅端。另一次四路 `ros2 topic echo --once` 用正确的 `unitree_hg` 类型监听 7 秒，均未收到样本。
- 11:33:10 到 11:33:16，用同一网卡配置执行 `ddsls -i 0 -a -r 6 -j`，发现 134 条 DDS 端点记录，包含本体状态，未发现 Dex5 命令或反馈端点。PC4 进程列表未发现 `dex5_anemone`、`h1_2_loco_udp_daemon` 或 `grab_pull_demo`。
- 结论限于本轮 PC4 的 DDS 可见范围。手部供电、连接及机器人其他板端服务状态未确认。本轮无动作命令、进程切换或软件部署，无保存的 hash。
- 11:34:09 到 11:34:17，用户报告端点已出现后复测。PC4 同一 CycloneDDS 配置下，`ddsls -i 0 -a -r 8 -j` 与 ROS 图均发现左右手各有 2 个外部 `HandCmd` 接收端、0 个命令发布端和 2 个 `HandState` 发布端。8 秒只读订阅期间，四路 Dex5 样本均为 0，本体 `/lowstate` 收到 4001 条。确认端点已出现，当前窗口未观测到实际命令或状态样本。无动作请求或保存的 hash。

## 2026-12-08 动作请求前检查

- 用户请求下发灵巧手动作。PC4 上用可靠、易失的 ROS 2 订阅监听右手 `HandState` 7 秒超时。随后用临时 Unitree SDK2 程序在 `eth0`、domain 0 监听原生 `rt/dex5/{right,left}/state` 20 秒，右手 0 条、左手 0 条；程序仅创建订阅端，临时文件已清理。
- 当前无法取得手指起始位置或跟踪动作。仓库的现成 `grab_pull` 会同时驱动手臂，且其张手目标全零尚未在真机验证。本轮未下发动作，无保存的 hash。

## 2026-12-10 APP 开启后数据中断

- 用户报告：APP 开启服务后约 3–5 分钟能看到 Dex5 数据，之后没有。本轮没有赶上出数窗口，只读的是中断之后的状态。未开关服务，未发手部命令。
- 10:04 左右，PC4 Cyclone DDS domain 0：左右手 `/dex5/{left,right}/state` 各 2 个裸 DDS 发布者，服务质量为可靠、`KEEP_LAST(1)`、易失；用同一可靠策略再订 4 秒，左右状态都是 0 条。命令话题各 2 个订阅者、0 个发布者。两个参与者前缀分别是 `01.10.29.2d.f0.c1.3c.b6.bc.fb.fd.a0` 和 `01.10.d7.61.8d.3d.94.7d.c7.93.c9.de`，各自同时发布左右手状态并订阅左右手命令。
- 同一时刻 `/lowstate` 约 500 Hz。DDS 网络和本体链路还在。
- `/servicestate` 原文中 `dex5_service` 为 `protect=0`、`status=1`、`version=1.2.0.0`。`basic_service`、`master_service`、`robot_state`、`webrtc_bridge` 均为 `protect=1`、`status=0`，并且对应数据还在。SDK 头文件没有写明 `status` 的 0/1 含义；按“正在出数的服务是 0、当前没有手部样本的 dex5 是 1”对照，1 更像不在正常出数。这是推断，不是字段定义。
- 导航机 `192.168.123.164` 没有 `dex5`/`anemone` 进程。`unitree@192.168.123.161` 公钥登录被拒，机器人内部服务日志未读到。公开 Dex5 DDS 说明写的是链路正常时持续约 1000 Hz，没有 3–5 分钟的发布窗口。因此“几分钟后停止”还不能落到某一行定时器、USB 错误或 APP 收回服务上。
- 无保存的 hash。

## 2026-12-10 部署路径

- 用户给出的宇树说明分两条。本机手是出厂安装：当天早些时候 `dex5_service` 版本已是 `1.2.0.0`，满足“1.2.0.0 或以上”。USB 默认在 PC1，PC4 只运行 `dex5_test_urdf_motion`，不要在 PC4 再启动 `dex5_anemone`。
- 安装包在开发机 `/home/llx/dex5_anemone_package_x86_64`。测试程序实际文件名是 `bin/dex5_test_urdf_motion`，菜单为左手摆动、右手摆动、只听传感器、双手摆动。摆动会发 `rt/dex5/{left,right}/cmd`。
- 11:19 开发机 `enp43s0` 为 NO-CARRIER，`192.168.123.164` 与 `192.168.8.6` 都不可达，包没有拷到 PC4，测试程序没有运行。
- 11:36 有线恢复后已将安装包同步到 PC4 `/home/unitree/dex5_anemone_package_x86_64`。`dex5_test_urdf_motion` SHA256 `589a7de88ab44699812aa52fecfc3d9eec038a3f483377cb475dba967d941c77`，与开发机一致；在该目录库路径下 `ldd` 无缺失。没有启动 `dex5_anemone`。
- 11:39 在 PC4 启动 `dex5_test_urdf_motion`，PID 3442，模式为 Sensor Print，不发控制命令。约 46 秒时左右手收到的状态条数仍是 0，传感器数据为空。日志 `/tmp/dex5_demo/out.log`。没有切换到摆动模式。
- 11:58 对照 [MobiLab UDESC Dex5-1](https://mobilab.joinville.udesc.br/guides/H1/dex5-1)：手的 USB 要进 PC4，且必须由 `dex5_anemone` 读 USB 再发 DDS。当时 PC4 没有 `27db:1010` / `27db:1011`，只有新出现的沁恒集线器；`dex5_anemone` 未运行，监听仍是 0 条。没有启动 `dex5_anemone`。

## 2026-12-19 尝试控制前的只读检查

- 用户要求尝试灵巧手控制。PC4 经 Wi-Fi `192.168.8.11` 可达，有线开发机网口当时断开。PC4 无 `dex5`/`grab_pull` 进程，`lsusb` 无 `27db`。未启动 `dex5_anemone`，未运行 `grab_pull`。
- `ddsls` 在约 12 秒发现窗口内看到 `rt/dex5/{left,right}/{cmd,state}` 和 `rt/lowstate`。`192.168.123.161` 可 ping 通。
- 16:28 在 PC4 用官方 `dex5_test_urdf_motion` 选 Sensor Print，约 10 秒。左右手 `Received state messages` 一直是 0，传感器数据为空。程序随后正常退出，无残留进程。日志 `/tmp/dex5_try/listen.log`。
- 因没有手部状态样本，没有进入右手或双手摆动，也没有发布 `HandCmd`。手指是否动作未验证。
- 无保存的 hash。

## 2026-12-19 16:33 双手 USB 已接到 PC4

- 用户说灵巧手已接到 PC4。`lsusb` 看到两只手：`27db:1010` 在 `1-3.1.1.1`，`27db:1011` 在 `1-3.2.1.1`，产品名都是 `dexterous hand 002`，序列号都是 `20250203`。内核在 16:33:08 和 16:33:09 完成枚举。
- 没有进程打开这两个 USB 设备。PC4 上没有 `dex5_anemone`。
- 再次 Sensor Print 约 8 秒，左右手状态仍是 0 条。没有下发手部命令。
- 无保存的 hash。

## 2026-12-19 16:39 按上位机包启动 dex5_anemone

- 用户要求参考上位机 `dex5_anemone_package_x86_64` 尝试控制。PC4 上两只手仍是 `27db:1010`、`27db:1011`。
- 以 `unitree` 在 PC4 启动 `dex5_anemone -D -i eth0 --urdf`。DDS 和 CasADi 初始化成功，并检测到左右手，但打开 USB 失败，日志为“无法打开设备”，随后“没有检测到连接的设备”并退出。
- 设备节点 `/dev/bus/usb/001/029`、`/dev/bus/usb/001/030` 为 `root:root`、`crw-rw-r--`。`unitree` 只读打开成功，读写打开返回 Permission denied。`sudo -n` 需要密码。
- 没有发出手部控制命令。无保存的 hash。

## 2026-12-19 16:40 右手短摆动

- 用户提供了 PC4 提权方式。仅把当前两只手的 USB 节点改属主为 `unitree`，未写入密码，未改 udev。
- `dex5_anemone -D -i eth0 --urdf` 已打开两只手 USB，PID 28581，仍在运行。
- Sensor Print 约 6 秒：左手状态 573 条，右手 563 条，各 20 关节。触觉数值当时全是 0。
- 右手摆动约 5 秒后测试程序退出。右手 pitch 实测约 0.009 到 1.540 rad，mid 约 0.034 到 1.669 rad，命令 pitch 最高约 1.570 rad。停止后再听，右手回到 pitch 0.0089、mid 0.0342；左手 mid 仍约 0.133。
- 日志：`/tmp/dex5_try/anemone2.log`、`listen3.log`、`right_swing.log`、`listen4.log`。无保存的 hash。USB 属主在重新插拔后会回到系统默认。

## 2026-12-19 手指开合最小 demo

- 新增 `scripts/dex5_hand_demo.py`。默认只读 `/dex5/right/state`；`--open` 或 `--close` 才发布 `/dex5/right/cmd`。不驱动手臂。
- 离线检查 `python3 -m pytest -q test/unit/test_dex5_hand_demo.py` 为 2 项通过。
- 未在真机执行张开或关闭。无保存的 hash。
- 计划见 [docs/dex5-hand-open-close/plan.md](../docs/dex5-hand-open-close/plan.md)。

## 2026-12-19 右手抓握并收回

- 负责人为当前会话。范围为 loco_bridge、Web 手势、路线等待和测试。原三个目标相同，改为直接前伸，握合收回实测起姿。模型候选取自 docs/grasp_door.md，未实机标定。
- 本地 CMake 构建、CTest 18 项、Web 与路线相关 pytest、7 种模拟反馈场景通过。[计划](../docs/dex5-reach-close/plan.md)记录命令和证据。无保存的 hash。
- 本次仅开发，未部署、未下发真机动作。历史摆动授权不延续。

## 2026-12-19 18:27 部署与单次试验

- 用户授权 PC4 部署及一次空手测试，确认站稳、原厂运控、净空、急停。一次已用完。未再动作。
- PC4 `releases/dex5-reach-20261219-1823` 已切入 8765，原启动脚本已备份。Web PID 8495，手动启动的 dex5_anemone PID 9240，均为当时记录。USB 属主变更仅对当前节点有效，重启或插拔后需复核。
- 新版独立程序执行到张开阶段因右手索引 6、7、17 偏差超过 0.25 rad 中止，未握合、未主动收臂，实测交还后回到起姿附近。程序已退出，采集末尾两路命令均无发布者。未做 Web 动作复测。命令、哈希、数据与回退位置见[验证记录](../docs/dex5-reach-close/plan.md)。

## 18:39 水平向前掌心朝下试验

- 用户确认现场条件后授权新版单次空手动作，随后另授权重启一次手部驱动并只读检查，均已用完。现场确认水平、掌心朝下、中指未伸直。第二段 -4，已交还，无握拳和主动回程。
- PC4 独立版本 releases/dex5-level-20261219-1839。Web 仍是旧版，未切换。重启后 PID 12770 为当时记录。中指四轴反馈固定，原始状态槽 3–5 mode 和温度全零，重启未恢复。本地新增检查已离线验证，未部署。证据和哈希见[计划](../docs/dex5-reach-close/plan.md)。

## 18:51 单次纯右臂演示

- 现场确认仅允许右臂前伸、掌心朝下停 2 秒、收臂，禁止发手指命令。此次授权已用完。PC4 临时程序执行一次，目标维持 2.06 秒，主动回到启动角并交还。右手命令 0 帧，右中指位置仍无变化。未变更在线 Web 与驱动。证据见[计划](../docs/dex5-reach-close/plan.md)。
- 新要求为掌面与地面垂直并握拳。先核实方向并离线验证，单次纯臂授权不含握拳。

## 2026-12-19 19:04 左手停止手势单次试验

- 用户确认现场条件后授权一次左臂前上举、张手、握拳稍停、收臂。程序完成并交还。右臂保持，右手命令 0 帧。
- 目标肘关节 `-0.235 rad`，实测约 `-0.173 rad`。URDF 肘内角约 78°，手臂弯曲。用户指出手臂应伸直，手掌做停止动作。
- 证据：PC4 `/tmp/left-stop-20261219-1903/`，trial.jsonl SHA256 `46ec4b737b0f10d46ef23dcee7a426ad0be4fa3d84aa2a7896adb4887d9e4a73`。程序 SHA256 `c38ea4e2728ba12a5c196e9eec66a00d0d54bd1155c86bcbc208d58c8b5bb801`。
- 已改直臂目标并离线验证，见[计划](../docs/dex5-reach-close/plan.md)。真机直臂动作未做。上次授权已用完。

## 2026-12-21 左手低位停止手势

用户以「伸手开门」第 2 点的腕高为参考，优先四指朝上、掌心朝前，允许屈肘。已替换直臂目标和判据，离线预估比上次动作低约 17 cm。编译、CTest 3/3、离线配置和模型往返通过，见[计划](../docs/dex5-reach-close/plan.md)。PC4 网络不可达，未部署或发令。无新真机授权。

## 17:38 PC4 预检中止

用户确认净空及单次动作，另批准双手驱动、左手单设备驱动各启动一次，均已执行并超时退出。随后仅左手 USB 复位一次，内核最终无法枚举，未执行复位后的驱动启动。未发送演示指令。独立发布路径和验证见[计划](../docs/dex5-reach-close/plan.md)。

## 17:54 单次低位动作

用户确认现场后允许启动一次驱动、一次左手动作，随后允许改为松拳再收臂，均已执行，次数用完。PC4 双手 USB 已恢复，驱动 PID 3259 为当时记录。test1749/restore 为五段版本。首段左臂未跟随，保护中止并降权至零，手令零帧。事后只读 FSM=0。无模式切换。见[计划](../docs/dex5-reach-close/plan.md)。

## 17:57 站立试验与 20:12 离线修正

FSM=201 后用户授权的单次测试已执行。左臂实际前伸，末段方向偏差约 9.7°，超过 8°，在张手前中止，权重归零，无手指指令。新肘目标 -0.192 rad 已本地验证，见[计划](../docs/dex5-reach-close/plan.md)。20:12 重试时 Jarvis 已连接，PC4 无响应，未部署、未发动作。

## 下一步

恢复 PC4 连接后确认现场、FSM 和实际起姿，复核路径，单独部署五段版的新配置。旧测试授权已使用，不自动重跑。

## 20:28 最新进度

左手低位版已执行一次完整五段并交还，证据见[试验记录](../docs/dex5-reach-close/plan.md)。该次与纯臂演示授权均已用完。新方向为 [Web 灵巧手](../docs/web-dex5/plan.md)，不自动执行真机动作。

## 20:50 Web 左右臂与灵巧手

网页可切换左臂/右臂示教，每点可分别选择左右手不控制、张开、握拳、松开。PC4 已切到 `releases/web-dex5-20261221`。页面、旧任务读取和离线保存已验证。未启动示教，未发真机动作。真机点动和按任务开合手指仍待单独授权。见[计划](../docs/web-dex5/plan.md)。

## 2026-12-22 左臂关节按钮灰色

本地修复启用点动后丢失选臂，增加灰色原因提示。Python 68 项、C++ 1 组和浏览器模拟左臂点动均通过，命令、hash 见[计划](../docs/web-dex5/plan.md)。PC4 的 192.168.8.11 不可达，未部署本次修复，昨日现场原因未证实。恢复连接后核对日志、配套更新 Web 和控制程序。无真机动作授权。

### 12 月 22 日 10:22 后续

PC4 已恢复连接，已部署选臂修复到 `releases/web-dex5-20261222-1021`，页面、离线选臂和任务保留检查通过。昨晚日志未留存，真机点动未验证，无动作授权。命令及 hash 见[计划](../docs/web-dex5/plan.md)。

### 12 月 22 日 10:41

PC4 已另存「挥手开门（灵巧手）」v1，保留原左臂点位，张掌、握拳稍停、恢复初始手型，未增加收臂。离线检查与回读见[计划](../docs/web-dex5/plan.md)。未执行真机动作。

### 12 月 22 日 Web 左手握拳

握拳预设已改紧并部署 PC4 `releases/web-left-fist-20261222`。「挥手开门（灵巧手）」v1 自动使用新预设。模型和离线测试通过，模型存在旧版已有的拇指与掌壳重叠，实际拳形待现场验收。未启动示教或发真机动作。命令、hash 见[计划](../docs/web-dex5/plan.md)。

### 12 月 22 日 11:10 真机

已按授权启动驱动一次并执行一次「挥手开门（灵巧手）」，三个点完成，权重归零。另一次现场请求的复测在接管后因起姿复核未过而停止，未执行任务或开合手指。已交还，FSM 201，驱动继续发布反馈。现场拳形待反馈。证据和 Node 路径修复见[计划](../docs/web-dex5/plan.md)。

11:12 用户再次授权执行，命令 2 完成三点并交还。握拳保持约 0.79 秒，拇指仍有实测角差，拳形待现场反馈。证据见[计划](../docs/web-dex5/plan.md)。

### 挥手开门作为巡航动作

已部署 PC4。路点动作列表可选「挥手开门（灵巧手）」，复用原 `arm_task:<id>` 接口，末尾收臂点由预检根据实测起姿生成。原路线未改。页面和预检通过，未执行真机巡航。见[计划](../docs/wave-door-arrival/plan.md)。

11:21 只读查明仍举手出现在手动播放入口，三个点已完成但权重 1。巡航未启动。已提示现场交还。见[计划](../docs/wave-door-arrival/plan.md)。

「挥手开门（灵巧手）」按要求保存为 v2，第 4 点回到上次完整演示前实测左臂起姿。PC4 手动路径和巡航预检通过，未执行。见[计划](../docs/wave-door-arrival/plan.md)。
