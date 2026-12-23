# RViz 自动选择网络

- 目标：现有「打开本机 RViz」入口在上位机与 PC4 之间优先选可用有线，只有 Wi-Fi 时回退到 Wi-Fi。运行中链路变化后自动重建上位机 RViz 连接。
- 范围：上位机 RViz 启动器及其 DDS 配置，PC4 的 CycloneDDS 双接口配置。浏览器连接和机器人内部 SDK 继续各用自己的现有路径。
- 步骤：接入网卡检测和 RViz 连接重建；让 PC4 的 Wi-Fi 接口可选；覆盖三种链路组合和重连/关闭行为；核验 PC4 DDS 环境与部署边界。
- 验收：仅有线、有线加 Wi-Fi、仅 Wi-Fi 时分别选择有线、有线、Wi-Fi；拔线和恢复时只重建本机 RViz；纯有线 PC4 可正常创建 DDS 节点。
- 依赖和验证边界：当前 PC4 有线 192.168.123.164，无线 192.168.8.11。当前上位机 Wi-Fi 192.168.8.5。现场导航处于使用状态时保留运行进程，部署文件仅在相关进程正常启动时读取。
- 状态：已实现并部署 PC4 配置文件，待下一次正常启动建图导航后验收实际地图。

## 实现和验证

- 上位机启动器按直连路由、源网段与接口链路判定有线可用性，有线优先。连续两次观察同一路径后，只关停并重开自身的 RViz 子进程。启动和关闭仍使用已有浏览器协议。
- PC4 保留必需的 `eth0`，无线接口 `wlxf8ce21a128bf` 可选。DDS 发现使用两端无线 peer。只改 ROS CycloneDDS XML，运控 SDK 网络参数沿用原来的 `eth0`。
- `python3 -m pytest -q test/unit/test_ai_pc_rviz_launcher.py` 20 项通过。Bash 语法检查和 `git diff --check` 通过。模拟打开/关闭桌面入口覆盖双网有线优先、仅有线保持、载波丢失后转无线、插回有线后重开、Policy 无线 profile、无路由时手动关闭。
- 实际上位机仅 Wi-Fi，通过桌面入口看到 RViz 窗口；日志为 `RViz transport=wifi`，关闭入口返回 0。隔离 DDS 域 97、98、99 分别验证 CycloneDDS 无线、PC4 `eth0` 单接口参与者与双接口参与者、Fast DDS 无线均收到测试样本。
- PC4 配置已备份并原子覆盖，实际文件 SHA256 为 `cef0d5e8cf4a82bdd0c907073a31f85c0a345a83ec5af582fd1a6a9361a4f02d`。备份为 `/home/unitree/h1_nav2_ros2_ws/config/cyclonedds_pc4.xml.before-rviz-auto-20261215-192638`。部署后 FAST-LIO PID 42238、Nav2 controller PID 42242、Web PID 1469 仍在运行。
- 待验收：现场带地图的无线 RViz、实物拔插有线自动重连。测试没有停止当前建图导航，也没有触发机器人动作。
