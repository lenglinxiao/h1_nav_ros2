# ONNX 举手姿势的 arm_sdk 复现

## 目标

用宇树 `arm_sdk` 把双臂抬到 ONNX ArmHold 的零动作目标角。腿仍由宇树运控负责。

## 非目标

- 不复现策略网络在零速下的残差，也不复现迈步时手臂的随动。
- 不在 ONNX 仍写 `rt/lowcmd` 时下发。
- 不改腰目标，腰保持下发瞬间的实测角。
- 不改开门轨迹。右臂单独动作时左臂仍停在起始角。

## 目标角

来自 `h1_policy::defaults()`。左右腕为 0，策略顺序和 SDK 电机顺序相同。顺序是肩 pitch、肩 roll、肩 yaw、肘、腕 roll、腕 pitch、腕 yaw。

- 右臂：`-0.20, -0.23, 0.90, -0.55, 0, 0, 0`
- 左臂：`0.28, 0, 0, 0.52, 0, 0, 0`

增益沿用现有 `arm_sdk` 配置（肩 120/2，肘 80/1.5，腕 50/1）。策略自己的手臂增益是 19.7/1.3 和 7.9/0.5，那套增益靠全身策略托住手臂，不能直接拿来做 `arm_sdk` 定点。

## 播放

手势名 `onnx_armhold`。开始时停一次宇树行走，用约 0.5 rad/s 把双臂抬到位，之后以约 50 Hz 持续发布同一姿势和权重 1，直到 `onnx_arm_release`。网页上是「ONNX 举手」和「放下手臂」。抬臂和保持期间都继续接受巡航速度；下一次非零速度会重新 `Start()`。其他手势播放时仍拒绝速度。Policy 桥还在运行时网页拒绝举手。

## 2026-12-08 举手时巡航被停

已确认原因：举手把 `is_playing` 置上后，速度指令被回成 `gesture in progress`，不刷新行走计时。1 秒后看门狗打印 `Control command timeout; StopMove`，并把行走状态清掉。巡航速度到不了 `SetVelocity`。

举手现在在这次 `StopMove` 之后立刻允许速度。看门狗只在速度真的不再到来时停车。`test/unit/test_loco_migration_contract.py` 4 项通过。本机模拟守护进程编译仍缺 `unitree/idl/hg/LowCmd_.hpp`，这是原有环境缺口。

2026-12-08 21:05 已部署到 PC4。板端只重建了主工作区 `h1_2_loco_bridge`，`h1_2_loco_udp_daemon` SHA256 `28be4c8da5d47882d072c6d446d34a7dff86bb9151e5e50abafee0c8e0755527`。`nm` 能看到 `armhold_accepts_velocity`。启动脚本 `releases/arm-tasks-20261126/start_main_web_8765.sh` 的守护进程校验已改成这个哈希。旧二进制在 `backup_onnx_armhold_cruise_20261208`，哈希仍是 `8996e5336edab4ef94e0a31a592f2ae86d37b4a54706255d106a2342b7ed45d9`。当时只有 Livox 在跑，没有导航、Policy 或运控守护进程，所以没有停它们，也没有重启 8765。下一次启动导航会加载新守护进程。没有点击举手，也没有开始巡航。

## 验证

- `g++ -std=c++17` 编译并运行 `test_arm_trajectory.cpp`：9 项通过。双臂末帧等于上述目标，右臂单独段落不带动左臂，总时长小于 18 秒。
- `pytest test/static/test_h1_2_nav_web_gui.py test/static/test_memory_launch_integration.py test/static/test_h1_2_nav_gui.py`：52 项通过。

## 2026-12-07 部署

8765 实际加载 `releases/arm-tasks-arrival-20261127` 的网页，运控守护进程锁在 `releases/arm-task-after-settle-20261130`。只把举手改动写进这份网页，并用新编译的守护进程替换该发布目录里的 `h1_2_loco_udp_daemon`。启动脚本里的守护进程校验改为 `293e8a31fc49cb86810c6c7d147c15fe1c09c2adc03279eaac791117f95f51ac`。替换前备份在 PC4 `backup_onnx_armhold_20261207`。

板端 `h1_2_loco_bridge` 编译通过，`test_arm_trajectory` 通过。重启后网页 HTTP 200，页面含「ONNX 举手」。当时没有导航、Policy、手臂或运控守护进程。没有点击举手，也没有下发动作。

20:48 用户反馈举手后会放下。原因是播放结束把权重降回 0。已改为抬到位后持续发布，直到 `onnx_arm_release`。新守护进程哈希 `8996e5336edab4ef94e0a31a592f2ae86d37b4a54706255d106a2342b7ed45d9` 已写入发布目录，但当时宇树在线导航仍在运行，没有停它，所以正在运行的仍是旧进程。下次停稳并重新启动导航后才会一直举着。
