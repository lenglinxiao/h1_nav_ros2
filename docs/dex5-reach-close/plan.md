# 右臂伸手与 Dex5 开合

关联 [任务](../../tasks/20261120-dex5-finger-control.md)。复用 grab_pull 和 arm_sdk，右臂直接前伸，原位张开、收拢，保持握合回到启动实测角，再交还。无需新服务、Nav2 改动或抓力控制。
- 已查明旧目标重复、手型提前下发、收臂段缺失。
- 已完成：替换固定序列，接入 HandState 插值和异常中止，保留限速和 18 秒上限。
- 离线已通过：离线验证四段顺序、实际回程、限速、无状态拒绝、普通举臂不发手令，编译调用端。
- 依赖与风险：右手驱动、最新状态、站稳和可用的 SDK 控制权。下方记录一次空手试验，握合和主动收臂尚未验证。

## 2026-12-19 实现与验证

- 入口沿用 Web → /api/gesture → /h1_2_loco/execute_gesture → UDP daemon → ArmGesturePlayer。Unitree 非 START 路线点也可选择同一动作。复用现有站稳检查、执行互斥、反馈检查及中止交还。路线等待结果，失败或超时阻断后续导航。UDP 24 秒，Web 与路线至少 26 秒。
- [配置](../../src/h1_2_loco_bridge/config/grab_pull.yaml) 仅保留有效字段。按本次四段需求，删去旧胸前和后拉占位段，直接使用 [模型水平前伸值](../grasp_door.md)。从示例起姿往返的模型检查不含真实 Dex5 和环境。无任意起姿的在线碰撞保证。
- [动作](../../src/h1_2_loco_bridge/src/grab_pull_config.hpp) 以前伸结束时的右手反馈为张开起点，再以张开后的反馈为握合起点，各 2 秒。沿用 [手指 demo](../../scripts/dex5_hand_demo.py) 初值，20 轴 kp=0.5、kd=0.02。收臂和正常交还期间维持握合指令，之后停止发布。中止时停止手令，以最后下发的臂姿降权交还，不保证自动回原位。
- [播放器](../../src/h1_2_loco_bridge/src/arm_gesture_player.hpp) 要求右手 20 轴有限反馈，状态超过 100 ms 视为失效。切换阶段时逐轴检查位置误差不超过 0.25 rad，末端保持约 0.5 秒。阈值未标定。物体挡住手指可能使动作提前中止，未做接触和抓力检测。
- 本地 ROS 2 Humble、~/unitree_sdk2 和工作区 install/h1_2_nav_msgs。使用 cmake -S src/h1_2_loco_bridge -B /tmp/dex5-build -DCMAKE_PREFIX_PATH=$PWD/install/h1_2_nav_msgs -DUNITREE_SDK2_ROOT=$HOME/unitree_sdk2 -DBUILD_TESTING=ON 配置，cmake --build /tmp/dex5-build -j4 通过。ctest --test-dir /tmp/dex5-build 共 3 组 18 项通过。grab_pull_demo --config src/h1_2_loco_bridge/config/grab_pull.yaml --no-play 输出四段，参考起姿估计 16.6 秒，不含站稳、末端确认与调度开销。
- python3 -m pytest -q 对 test/static/test_h1_2_nav_web_gui.py 首轮 35 项通过，调整等待时间后复测 grab_pull 通过。test/unit/test_memory_route_arm_task.py 与 test/unit/test_loco_migration_contract.py 合计 20 项通过。
- 临时离线通道替身 bash /tmp/dex5-mock/run 使用真实播放器和 SDK 消息类型，未连接 DDS。正常完成、缺样本、断流、取消、写失败、卡指和普通举臂 7 种场景通过。临时日志 /tmp/dex5-mock2.log。无保存的 hash。
- 以上为本地开发阶段记录。

## 2026-12-19 18:27 PC4 部署和一次空手试验

**结果为第 2 段张开未达标，已中止并交还。** [命令和反馈图](pc4-20261219-trial.png)依据板端接收时间绘制。试验仅一次，未重试。未做 Web 经 ROS 服务到 UDP 的动态验收。

### 部署

- PC4 工作区下的 `releases/dex5-reach-20261219-1823` 为本次发布目录，以下记作 `$r`。使用 scripts/pc4_env.sh，ROS Humble 与 PC4 自有 SDK2。在该目录执行 `cmake -S src/h1_2_loco_bridge -B build -DCMAKE_INSTALL_PREFIX="$r/install/h1_2_loco_bridge" -DUNITREE_SDK2_ROOT="$UNITREE_SDK2_ROOT" -DBUILD_TESTING=OFF`、`cmake --build build -j3` 和 `cmake --install build` 成功。独立程序带配置执行 --no-play 显示四段。
- 复制 PC4 当前 nav_tools 安装层，只合入 Web 手势、路线选择和返回值处理，保留在线地图逻辑。备份 8765 启动脚本为 `$r/original_start_main_web_8765.sh`，在 `releases/arm-tasks-20261126/start_main_web_8765.sh` 指向新版两个包并校验二进制和配置。旧点动入口保持不变。确认无活动任务才执行 `systemctl --user restart h1-2-web.service`，页面 GET 有新按钮，进程环境和 ROS 包路径指向本次发布。未改主工作区安装文件。回退时在空闲状态恢复原脚本并重启同一服务。
- `sha256sum -c SHA256SUMS` 通过。daemon SHA256 为 `33e62f429c6c4c7d91c14bf53e59e0e639a10393754839955a45df93e64e51ae`，独立程序为 `4b4d3d2506e6b44753bee17fd3ff9dd0c8b7b2d5c2b16ca92fb1eb14d3bb0a65`。驱动由本次手动启动，未新增开机服务。
- PC4 重启后两个 Dex5 USB 节点属主均为 root。仅将核对 VID/PID 后的两个当前节点属主改为 unitree，未改 udev。调试输出增长快，测试前将本次启动的驱动改用 `dex5_anemone -i eth0 --urdf`。初始双网卡配置监听 4 秒无样本，限定 eth0 后本体约 500 Hz、手部约 100 Hz。未覆盖导航网络配置。

### 试验与证据

- 用户确认原厂运控、站稳、空手、净空与急停。PC4 预检无 arm_sdk 和右手 cmd 发布者，均有一个读者，腿部最大速度约 0.036 rad/s，实测姿态往返通过现有右臂与躯干模型检查。该检查不含环境与实物手。无导航、Policy 或手臂任务并发。用发布目录的 `grab_pull_demo --config <该版本的 grab_pull.yaml> --network-interface eth0 --domain-id 0` 执行一次，无运控模式切换。
- `$r/dex5_passive_capture.py` 同步被动记录 29 秒。指令 445 帧 arm_sdk、101 帧右手，反馈 14,497 帧 LowState、2,900 帧 HandState。右肩 pitch 从 0.289 到约 −0.804 rad，目标 −1.000，进入张开阶段。末帧手令 20 轴全零，对应附近反馈如下，索引从零起算，单位 rad。

| 索引 | 开始张手 | 末帧附近 | 采集结束 |
| --- | ---: | ---: | ---: |
| 6 | 0.707 | 0.646 | 0.646 |
| 7 | 0.386 | 0.335 | 0.335 |
| 17 | 0.868 | 0.713 | 0.560 |

- 以上三轴超出 0.25 rad，返回 `-4 point 2: Dex5 did not reach target`。未进入握合和主动收臂。最后臂令仍为前伸姿态，权重降到 0，随后右臂七轴反馈与开始角最大差约 0.0074 rad。交还期间腿部速度绝对峰值约 0.194 rad/s，末段回落。未取得现场目视结果。
- 驱动日志在 18:26:55 启动时记录电机 14/15 非零错误码，10 ms 后归零。试验前反馈错误字段均为零。未确认瞬态记录与动作偏差相关。全零手型是否可达、关节耦合映射和跟踪能力仍需核对。暂不调整门限或增益。后续动作需新授权。
- 原始记录 `$r/trial.jsonl` SHA256 为 `66edfccab2ca417827d4f24d77d5a16f642243a0dfba45d9237d184d152df368`。同时保存 trial.log、trial-capture.log、analysis.log、preflight.log 和 TRIAL_SHA256SUMS。上位机临时副本已核验。

## 2026-12-19 水平前伸停稳后张手

- 方向调整源自用户新要求。上次虽到达关节容差带，但按 URDF 和张手期间关节反馈，假设躯干水平，前臂纵轴与腕端前向分别下倾约 17°、20°。历史采集无 IMU 姿态，不能据此直接确定对地角度。
- 目标为右臂前伸、水平停稳后再张手、收手。保留已有抓握入口和限速、超时、状态、取消及交还保护。不修改行走或切换运控模式。
- 已完成：基于右臂七轴和 IMU 估算水平程度，选取候选到位姿态，检查稳态和动作顺序。依赖与风险包括手掌安装方向、负载引起的下垂及上次三轴张开偏差。
- 验收：离线复现旧偏差，验证未水平不张手、达到条件才张开、故障中止和末段行为。真机动作以本轮明确范围为准，不复用上次授权。

现场已确认掌心自然朝大腿、右手无阻挡，目标为掌心朝下、水平稳住、张开、握拳后原位再保持片刻、回起姿。用户确认原厂运控、站稳、空手、净空及可急停，本轮只授权检查通过后试一次。保留原有 18 秒上限及 0.25 rad 误差检查。按同一厂家包参考值区分四指和拇指参数，检查中指联动和原始到位误差，不把历史残差当作已张开。先用独立程序验证，不自动替换运行中的 Web。

### 试验后新增检查计划

本次记录显示开动前右中指四个关节角已完全静止，整手 100 Hz 仍有样本。按现场包原始电机映射检测四指各自三路 mode、温度同时全零的异常组合，在接管前拒绝，播放中出现则按原保护中止。仅对 Dex5 动作生效，用离线状态替身验证，不再发动作。

### 18:39 单次水平试验和 18:43 驱动重启

- 新版以 H1-2 URDF 和躯干 IMU 计算前臂轴、腕端前向的仰角和掌心偏离向下的角度。前两者要求向前且在水平 ±5°，掌心偏差 ≤8°。候选目标见 grab_pull.yaml。水平持续 0.35 秒才发手令，张开稳定 0.20 秒才握合，握合稳定 0.70 秒才回程。切换中丢失水平即中止。四指和拇指 kp/kd 分别采用 0.10/0.001、1.0/0.02，同 PC4 dex5_test_urdf_motion 示例。按厂家联动表，握合中节 1.33 对应末节约 1.081 rad。
- PC4 发布目录 `releases/dex5-level-20261219-1839`，同上 CMake 方法独立编译。原 Web 保持 18:23 发布版本。模型检查命令和负载预估姿态往返通过。执行一次新版 grab_pull_demo，参数同前次。独立程序 SHA256 为 `c8b93d2e21a0e701f1933108470d583d60b2d55906e7fd52129babbcdd77c0ff`。trial.jsonl SHA256 为 `704a7b8164ed2c52fb8edd4a59a2d85d89d11f79b7efcdd5265c0a2d9cb74204`。
- [试验曲线](pc4-20261219-level.png)。张开期间前臂平均下倾 1.76°，腕端前向下倾 1.47°，掌心估计偏离竖直向下 4.16°。用户目视确认前臂水平、掌心朝下，但中指未伸直。126 帧手令，末帧全零。中指 6/7 约 0.644/0.334，拇指 17 约 0.442 rad，均超 0.25，返回 -4。未握拳、未主动收臂。末帧臂权重 0，结束时七轴距起姿最大约 0.016 rad。
- 上一次采集的右中指关节 4–7 有变化，本次试验前 200 帧和整段 3000 帧这四路位置分别逐值不变。PC4 的 device_mapping.json 将右手第二个电机组映射至 3–5。对比发现这些槽的 mode 和温度全零。用户另授权驱动重启一次，核实进程后仅停止本次所用驱动，原参数 dex5_anemone -i eth0 --urdf 重启，未发动作。python3 check_fingers.py 18 被动检查约 36 秒，右手 3617 帧，三路状态仍全零，中指位置变为另一组常数，左手对应组正常。整手错误码为零。尚不能区分手内通信、供电、驱动解码或硬件异常。证据在该目录 finger-history.log、feedback-compare.log、check-before.log、check-after.log。
- 本地 cmake --build /tmp/dex5-build、ctest -R test_arm_trajectory 和 bash /tmp/level-mock/run 九场景通过。重启后新增的本地检查通过 GrabPull.RejectsMissingFingerTelemetryEvenWithFiniteJointAngles 及 bash /tmp/level-mock/run dead ok，异常时手臂和手部零写入，正常模拟成功。该补丁未部署。先恢复中指状态再验证拇指及开合，两次授权均已用完。

### 18:51 纯右臂演示

- 18:49 只读检查 200 帧显示右中指状态未恢复。用户确认现场就绪，仅授权一次前伸、掌心向下停 2 秒、收臂。PC4 临时目录 `/tmp/right-arm-level-20261219-1850` 使用 18:39 的配置、eth0、域 0。通过 `python3 gate.py "$conf"` 检查后执行一次 `env -u LD_LIBRARY_PATH -u CYCLONEDDS_URI ./arm_only "$conf" checked-start.txt`。禁用手部发布器，三段均用 HandShape::None。未切换 Web 或重启驱动。
- 结果为 `0 arm task completed and handed back`。24 秒被动记录包含 708 帧臂令、12001 帧 LowState、2400 帧右手状态、0 帧右手命令。`python3 stats.py` 计算臂令首尾间隔 14.27 秒，目标保持 2.06 秒。由实测关节角和 IMU 估算，保持段前臂平均下倾 1.81°，掌心偏离向下 4.08°。回到启动目标后降权，末帧权重 0，采集末尾七轴距起姿最大 0.018 rad。右中指 4–7 仍无变化。未验证手指开合。
- 同目录 `motion.log`、`capture.log`、`result.txt` 和 `trial.sha`。trial.jsonl SHA256 为 `41c58262af0448da30b479f30f49d007faaa1b23ec774e98bb36cc0fcff6d8b0`，arm_only 为 `dfdcefb8a590d2921a7a5d1c26b28167dfd5c8ed3304df7167a80863b6c69795`。本次授权已用完。

### 竖掌握拳计划

用户将掌面目标改为垂直地面。保持前臂水平，先核对掌心和拇指方向，再调整目标和姿态判据，离线验证前伸、张开、握拳、停留、回程和异常中止。沿用 18 秒、速度、手臂及单指反馈保护。异常时不得接管抓握。真机握拳依赖右中指反馈恢复和现场确认。

### 左手停止手势

用户明确四指向上、掌心朝前，先试左手。仅独立入口 `--left-stop` 选择左手，默认仍走右侧动作。复用现有播放和保护，选择左臂限位、左手命令与状态、左拇指方向。以关节反馈和 IMU 验证朝向，再允许张开、握拳、稍停、收回。

2026-12-19 19:04 单次空手试验：程序完成并交还。左臂命令到 `[-0.79, 0.565, -0.060, -0.235, 1.140, 0.335, 0.820]`，实测肘关节约 `-0.173 rad`。按 URDF，该姿态肘内角约 78°，比下垂时的约 128° 更弯。用户随后指出手臂应伸直，手掌做停止动作。右手命令 0 帧。trial.jsonl SHA256 `46ec4b737b0f10d46ef23dcee7a426ad0be4fa3d84aa2a7896adb4887d9e4a73`。此次授权已用完。

直臂修正：左肘伸直接近 `1.35–1.70 rad`。新目标 `[-2.020, 0.350, -0.800, 1.350, 0.500, 0.200, 1.150]`，模型肘内角约 165°，负载预估约 167°，掌心朝前、四指朝上。姿态门限增加肘关节 `>= 1.20`，拒绝上次弯曲到位。直臂行程更长，左手停止上限改为 32 s，播放截止 36 s；右手仍为 18 s。本地 CTest 3/3、左手模拟 12 场景、右手模拟回归通过。真机直臂停止尚未执行，需新的现场确认和授权。

### 2026-12-21 降低左手停止姿态

用户优先保留四指朝上、掌心朝前，允许屈肘。参考之前「伸手开门」第 6 版第 2 点的腕高。用 H1-2 模型求较低且向前的姿态，并把直肘检查改为低位姿态检查。保持原角度容差、限速和手指保护，验证配置、原高位拒绝、带载预估及往返碰撞。仅离线修改，未授权新动作。

- 参考 11 月 28 日读出的 PC4 任务「伸手开门」版本 6 第 2 点「出手」。右臂七轴为 `[-0.521621, -0.177081, 0.150915, 0.461762, -1.08561, 0.0819097, 0.0599031]`。以肩 pitch 轴和腕 yaw 轴为基准，躯干直立时腕低于肩约 27.3 cm。PC4 当前文件未复核。
- [左侧配置](../../src/h1_2_loco_bridge/config/left_stop.yaml)改为低位屈肘。H1-2 URDF 配合 1.1 kg 手、腕前 14 cm 估计质心和当前增益，静态重力偏差按 1.35 倍估算，腕低于肩约 23.6 cm，较 12 月 19 日弯臂试验估算低约 17 cm。腕前伸约 31 cm。相对录制点高约 4 cm，换取竖掌和腕关节余量。实机未验证。
- [姿态检查](../../src/h1_2_loco_bridge/src/level_reach.hpp)用实测七轴和躯干 IMU 将关节偏移投影到竖直和前向，要求腕低于肩 18–30 cm、向前至少 25 cm，前臂朝前上方，指向与掌向误差各不超过 8°。只替换左手直肘条件，右侧保持原判据。
- 本地 Humble 和 SDK2，`cmake --build /tmp/dex21-build -j4` 成功，`ctest --test-dir /tmp/dex21-build --output-on-failure` 3/3 通过。独立程序 `--left-stop --config src/h1_2_loco_bridge/config/left_stop.yaml --no-play` 输出四段，参考起姿约 19.16 秒。临时 `PYTHONPATH=/tmp:src/h1_2_nav_tools python3 /tmp/left21/verify.py` 使用历史左起姿、左臂和躯干网格验证指令及 1、1.35、1.7 倍重力偏差预估往返，均无模型碰撞，三种负载下方向偏差均小于 5.1°。未覆盖实物手、腿和环境。PC4 SSH 返回 No route to host，未部署、未动作。无保存的 hash。

### 2026-12-21 17:32 PC4 低位版部署与预检

- PC4 已恢复 SSH。核实 config/arm_action_tasks 下「伸手开门」第 6 版「出手」七轴与上述参考完全一致。独立目录 `releases/left-low-20261221-1732`，原 Web 和驱动配置未变更。加载 scripts/pc4_env.sh 后在该目录执行 `cmake -S . -B build -DUNITREE_SDK2_ROOT="$UNITREE_SDK2_ROOT" -DBUILD_TESTING=OFF`、`cmake --build build --target grab_pull_demo -j2` 和 `./build/grab_pull_demo --config config/left_stop.yaml --left-stop --no-play` 通过。程序 SHA256 为 `48113812287e8770d3bef63ab64e4063b717963845b9927590ccf5c6a444934e`，配置为 `1a7d6ee0f67734fc4f15549df85427da33821690c49a722dccb2c01a73f4c8ee`。
- eth0 域 0 采集 2.5 秒，1250 帧 LowState，arm_sdk 发布者 0。以新起姿和 IMU 运行临时 `/tmp/left21/verify_pc4.py`，臂与躯干模型往返通过。两次获准的驱动启动均报 LIBUSB_ERROR_TIMEOUT 后退出。第二次明确加载 only-left.json，配置只含 27db:1010 且右节点已恢复 root 不可写，日志仍称 Right Hand Device。不能据此判定右手故障。被动 check_fingers.py 1 双手无样本。未运行真机动作。日志见发布目录 driver.log、left-driver.log 和 left-check.log。
- 仅对已核实的左手 001/016 进行一次获准的 USBDEVFS_RESET，返回 ENODEV。内核记录左手 1-3.1.1.1 描述符和地址错误。同时 1-3.6 读卡器短暂断开后重新枚举。未复位集线器或 PC4。根因未确认。
- 17:37:22 内核最终报告 unable to enumerate USB device。lsusb 仅剩右手 27db:1011，未再启动驱动。记录见发布目录 usb-reset.log。

### 17:49 重启后的起姿变化

PC4 于 17:43 重启，双手 USB 重新枚举，驱动已获准启动一次。原检查因起姿变化拒绝执行，左腕 roll 约 -1.085 rad，左肘约 1.473 rad。临时 /tmp/left21/verify1749.py 使用此起姿验证臂与躯干，往返通过。/tmp/tri1749.py 用实测腿角、H1-2 左腿与 Dex5 左手 STL、估计法兰安装位置采样检测，握拳回程靠近起点的最后约 5% 插值区间出现手腿模型相交，初始手型采样未发现相交。实物安装偏差未知。原回程暂不执行。拟在前方恢复起始手型并确认到位再回程，需用户确认、验证时长及反馈门限。

### 17:54 一次低位测试中止

- 用户确认在前方松拳，恢复实测初始手型再收臂。左侧独立入口新增 2 秒恢复段和 0.20 秒反馈确认，回程维持初始手型，右侧不变。临时构建 cmake --build /tmp/lowreturn-build -j4 和 ctest --test-dir /tmp/lowreturn-build 3/3 通过。PC4 上一发布目录下 test1749/restore 重新编译，--no-play 验证五段。程序 SHA256 为 `2b11925e246f91a9b25537a3c4827366688575ae7bd94dfa7d8965d068f2baea`。
- test1749/check_start.py 针对新验证的实测起姿限制漂移 0.005 rad。eth0 域 0，确认状态新鲜、左手所有电机反馈可用且无其它指令发布。右中指状态再次出现三槽为零。独立程序 grab_pull_demo --config config/left_stop.yaml --left-stop --network-interface eth0 --domain-id 0 执行一次。首段报 -4，左肘跟踪误差 0.589678 rad。45 秒采集 22500 帧本体状态，305 帧臂令，权重 0→1→0，实际左肘 1.47272–1.47290 rad，所有左臂轴均近乎不动。左手状态 4500 帧，左右手命令均 0 帧。程序已退出。trial.jsonl SHA256 为 `8da1efa06ef0053910bf6b3a25bf4ad368c32c45655109af50cbb5155e38d994`。
- 事后以 releases/onnx-navigation-20261111-rc5/tools/h1_2_policy_hardware/get_fsm_readonly.cpp 编译只读查询，test1749/fsm.log 返回 get_fsm_ret=0、fsm_id=0。PC4 SDK 的 h1_loco_client.hpp 中 ZeroTorque 对应 0。未记录动作期间的 FSM，不能确定唯一原因。未切换模式。后续应在预检核实原厂运控 FSM，不能只以静止和 arm_sdk 有读者判断可接管。

### 17:57 站立测试和后续目标修正

用户确认站立后单次测试，原厂 GET_FSM_ID 返回 201。test1749/restore/standing1757 中的 motion.log、capture.log、trial.jsonl 为本次记录。启动前独立查询程序在 ROS 环境中报 invalid pointer，尚未发令。清除 LD_LIBRARY_PATH 与 CYCLONEDDS_URI 后重查正常。沿用同一五段程序，仅一次实际播放。第一段姿态未达标而中止，420 帧臂令，末帧权重 0，左右手命令 0 帧，结束时臂姿距起姿最大 0.013 rad。trial.jsonl SHA256 为 8552ce2aaac026f7c831219d9b7e68b307014959ea950361f0b2c9f5c6c76b97。
末尾满权重 0.45 秒内腕低于肩 23.8 cm，朝上与朝前偏差均约 9.7°。腕 yaw 指令 1.191、反馈 1.071 rad。计划按实测偏差微调臂姿，保持腕部限位余量、8° 判据及全部保护。复核高度、往返碰撞和时间预算后再考虑单次测试。

### 20:12 离线校正

- 仅将 left_stop.yaml 的肘目标从 -0.102 调至 -0.192 rad。腕 yaw 不再增加，保留 8° 判据。重放 17:57 末段平均跟踪偏差，预计腕低于肩 21.9 cm、指向误差 5.1°、掌向误差 4.9°，实物结果待验。配置 SHA256 为 7cb413a07aa35a2bbfd5a93f15fe18dfa04beafcfe631986d96dfbe45e039713。
- 本地 cmake --build /tmp/dex21-build --target test_arm_trajectory grab_pull_demo -j3、ctest --test-dir /tmp/dex21-build -R test_arm_trajectory、左手 --no-play 通过。/tmp/left21/verify2011.py 和 /tmp/tri2011.py 基于上次站姿、左手初始手型和安装估计，臂与躯干往返及手腿采样无碰撞。未覆盖新起姿或周围环境。PC4 192.168.8.11 SSH 无路由，未部署此次修正。

### 20:19 左臂单独出手

用户要求只验证一次左臂低位竖掌，保持 2 秒后回起姿。单独构建不初始化手部通道的临时入口，沿用同一手臂播放器和位姿检查，要求实测通过后计时。先检查 FSM=201、当前起姿与路径，禁止启动手指驱动或切换运控模式。被动采集确认手令零帧和交还。

20:21 纯左臂演示通过。PC4 releases/left-low-20261221-1732/arm2019，FSM 201，arm_only 为独立程序，未启动手指驱动。反馈推算保持末两秒腕低于肩 21.57 cm，掌向偏差 3.91°、指向偏差 4.16°。840 帧臂令，末帧权重 0，左右手令均 0 帧。trial.jsonl SHA256 为 674abcae0da5ab2a2ff38cdffa65aca9bf4e44e7c0f61d7244165a07825da305。原授权已用完。

20:24 用户认为仍高，要求继续向开门腕高靠近、保留竖掌并实际张手握拳。计划以刚才实测偏差求更低的目标，沿用五段松拳回程及原有门限。复核当前起姿、手部反馈和碰撞后只试一次。

### 20:27 单次五段测试通过

PC4 发布目录 releases/left-low-20261221-1732/test2026，使用 test1749/restore/build/grab_pull_demo 和新 left_stop.yaml。左臂七轴 [-0.283,0.160,0.440,-0.235,1.332,-0.355,1.205]。配置 SHA256 c30537a3b1ed6ac9a3f3c8ddbd318b8e6b12679fcc79732324113796b90627f8。CTest test_arm_trajectory、/tmp/path2026.py 与 /tmp/leg2026.py 通过。用户确认双手净空后启动一次驱动，PID 4175 为当时记录。首次 SSH 连接未建立，查明未启动程序。随后复核 FSM 201 和起姿后仅执行一次五段动作，21.13 秒完成并交还。trial.jsonl SHA256 1a125c9b221c77b960afa08b310743ca02dfd98254ef8e352725a3aad311e885。1046 帧臂令，723 帧左手命令，右手命令零帧。末段权重归零，收臂后七轴与起姿最大差 0.016 rad。反馈推算腕低于肩 23.1 cm，掌向偏差 4.8°，握拳达标约 0.78 秒，随后恢复初始手型。授权已用完。Web 未切换。
