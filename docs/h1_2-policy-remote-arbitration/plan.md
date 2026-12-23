# H1-2 Policy 速度与遥控器共存

## 目标

让 ONNX Policy bridge 继续作为唯一 `rt/lowcmd` writer，同时读取 H1-2 `LowState.wireless_remote`，把遥控器摇杆速度与导航速度在同一进程内仲裁。

## 范围

- 增加纯逻辑速度源仲裁：遥控器摇杆接管时优先，遥控器回中时使用新鲜导航速度，输入超时或非法输入归零。
- 使用 SDK 已有的 40 字节遥控器布局；保留当前导航限速和训练保护。
- 增加仿真/集成测试和状态日志，确认不会创建第二个 LowCmd writer。

## 非目标

- 不启动旧 Unitree Loco bridge 或第二个 `rt/lowcmd` 发布者。
- 不猜测 H1-2 固件的 FSM 按键交接语义，不自动调用未经确认的 `ReleaseMode`。
- 不在本轮直接进行真机运动或宣称遥控交接已验收。

## 步骤

1. 固定遥控器原始数据解码和速度源优先级，先写纯逻辑测试。
2. 在 Policy bridge 的 LowState 回调中保存遥控器状态，在唯一 `tick()` 中选择 ONNX 速度输入。
3. 暴露只读仲裁状态，更新 launch/README 和网页显示。
4. 运行 C++ 集成/纯逻辑测试、编译和静态检查；部署代码后只读确认 Web/launch，不自动启动控制或运动。

## 验收标准

- 新鲜遥控器摇杆覆盖导航速度；遥控器回中后导航仍受原有 readiness 和 0.4 秒 watchdog 门控。
- 遥控器没有有效输入时，导航速度仍按现有 0.4 秒 watchdog 工作。
- NaN、非法或过期输入输出零，不改变 LowCmd writer 数量。
- 所有测试在 FakeIo/仿真完成；真机动作和固件模式交接另行现场验证。

## 风险

遥控器 40 字节布局已由 SDK 确认；摇杆 yaw 符号按 SDK state-machine 示例使用 `-rx`，但仍需现场只读确认 H1-2 实机方向。H1-2 具体按钮组合未确认，因此不绑定 FSM 切换键、不自动调用 `ReleaseMode`，也不把该功能描述成遥控器模式交接。

## 2026-11-17 实现状态

- 已完成：`enable_remote_velocity` 启动参数；Policy bridge 在唯一 LowCmd writer 内解码 `LowState.wireless_remote`，非中立摇杆优先于导航速度，回中后恢复原导航门控；网页默认勾选“ONNX 与遥控器速度共存”，并显示当前速度源。
- 已完成：没有启动旧 Unitree Loco bridge 或第二个 `rt/lowcmd` writer；纯 C++ 仲裁测试覆盖解码、摇杆优先、回中回退、禁用、超时/非法输入和限速。
- 已验证：两包构建成功；remote arbitration、hardware、launch parameter、train guard、core、ONNX regression 测试通过。node integration 测试在本机 DDS 锁竞争/长时间无输出，未计为通过。
- 未验证：真机摇杆方向与速度响应、按钮/FSM 语义、遥控器模式交接和摔倒后的物理安全。当前不能用这项实现替代现场支撑、急停和撤权流程。

## 2026-11-18 PC4 代码部署

- 已部署至 `/home/unitree/h1_nav2_ros2_ws` 主工作区；板端原文件备份为 `/home/unitree/h1_nav2_ros2_ws/backup_remote_velocity_coexist_20261118/source-before.tar.gz`，SHA256 `b613ffe51053ef78e7814e753d12e046a78c8066dad463c815192cfe5db15a8c`。
- `h1_2_policy_bridge`、`h1_2_nav_tools` 在 PC4 构建成功。Policy bridge CTest（排除 node_integration）7/7 通过，包含遥控仲裁、launch 参数、训练保护、ONNX core 与回归。
- 重启了 `h1-2-web.service`；重启前确认其 cgroup 只有 Web 进程，无 Policy/Nav2/route runner。重启后 service active、HTTP 8765 返回 200，页面包含共存选项，配置 API 返回 `enable_remote_velocity=true`。安装的 Policy bridge 二进制 SHA256 `c5355598cfc88a7c9a5ae5956995d934285953ec35da1778439c6f9efc729cfd`。
- 仅部署并验证软件；未启动 Policy bridge/Nav2、未授权 LowCmd、未发送运动命令。真机摇杆方向、速度响应、FSM 按钮交接和摔倒事故安全审查仍未验证；当前部署不构成实机控制验收。

## 2026-11-30 转向迟钝与直行跑偏

### 优先处理直行

先提供一个显式选择的直行模式，便于把手柄输入与机械或状态反馈问题分开。启动参数为 `remote_straight_only:=true`，在已有遥控使能的前提下，只允许左杆向前，前进速度上限取配置值和 0.12 m/s 中较小者。原地、后推或右杆离开死区时输出零，模式内不回退到导航命令。直行向量的横移与角速度固定为零，便于和历史 0.12 m/s、零转向的短直行对照。参数默认关闭。

验收先在纯逻辑和 FakeIO 下覆盖直推、偏轴、回中、禁用和导航输入隔离。当前现场仍运行已授权旧桥，只做被动检查。实机需在独立验收窗口采集指令时序、机身航向、左右腿反馈与现场偏移，才能确认严重跑偏是否消失。

目标是让接近满推的纯转向在现有上限内达到步态相位门槛，并保存定位直行偏差所需的输入和反馈。实机复测前先核查右踝俯仰跟踪和遥杆原始输入。板端仍有授权的 ArmHold 进程，本轮实施和测试在本地，现场只采集观察数据。

- 纯转向上限为 0.10 rad/s 时，右杆绝对值超过 0.80 后做端点补偿，达到 0.95 时输出精确的 ±0.10 rad/s。低行程保留原值，混合前进与转向继续按原比例。相位门槛遵循训练部署指南，模型、增益和限速保持原值。
- 状态服务显示当前 ly/rx，并保留最近一次已成功写入的遥控样本。记录该次 LowState tick、写入计数、遥杆值、速度命令、机身 z 轴角速度和每条腿最大的目标角与实测角差。样本不是连续运动日志。
- 通过标准为本地双向边界用例和 FakeIO 节点验证，随后在独立验收窗口确认实际方向和跟踪。现场测量见[故障记录](../h1_2-policy-troubleshooting.md#2026-11-30-onnx-行走异常只读排查)。
- 本地独立 CMake 构建成功，`ctest --test-dir .codex_tmp/policy-remote-20261130-build -E '^node_integration$' --output-on-failure --timeout 15` 八项通过。新的 `remote_pd_diagnostics` 用 FakeIO 验证近满杆达到转速上限、回中后输出归零、状态仍保留上次样本。原有 `node_integration` 在支持退出场景超时；从未修改的基线 `26fe231` 独立编译并单跑，同一日志位置超时。PC4 待维护窗口部署，现场步态待验。

### 2026-11-30 速度映射

近满杆补偿只覆盖右杆 0.95 以上，解决不了中段行程和横行。本地改为：遥控 `lx` 按 Unitree 状态机示例取反写入横向速度，桥接不再把横向分量清零；横向上限 0.15 m/s，Policy 启动角速度上限 0.25 rad/s。迈步门槛、模型和增益未改。`remote_straight_only` 仍只保留向前 0.12 m/s。导航配置的横向速度仍是 0。直走跑偏没有软件修复，仍是站立时腿部角度和侧倾造成的左右踝目标差。

验证：`g++ -std=c++17` 编译并运行 `remote_arbitration_test` 通过；`test_policy_launch.py` 5 项通过；`test_run_script_still_exposes_online_and_offline_modes` 1 项通过；`bash -n run_ai_slam_nav.sh` 通过。无本次提交 hash。

### 2026-11-30 PC4 部署

源码已同步到 PC4 `/home/unitree/h1_nav2_ros2_ws`，替换前备份 `/home/unitree/h1_nav2_ros2_ws/backup_policy_velocity_20261130/source-before.tar.gz`，SHA256 `ac09a67ccde0dbd216cb76a56f7e8726d9c66bd785c43eb46f3efebbbb3d4150`。`colcon build --base-paths src --packages-select h1_2_policy_bridge --symlink-install --parallel-workers 2` 成功。板端 `remote_arbitration` 与 `launch_parameters` 2/2 通过。新节点二进制 SHA256 `4f6276e30b7b06dffd29f8a87918ff92da472cf14d4e24353ba4b628cc72ffa7`。

20:56 启动的 Policy PID 2490/2493 仍在运行，命令行仍是 `max_angular_speed:=0.10`，进程映射的是已替换前的节点文件。它位于 `h1-2-web.service` 控制组，该服务 `KillMode=control-group`。本次没有重启 Web，也没有撤权或停止 Policy。下一次启动才会加载横向 0.15 m/s 和角速度 0.25 rad/s。
