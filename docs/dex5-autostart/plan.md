# 灵巧手驱动开机自启

PC4 重启后自动拉起 `dex5_anemone`，让左右手 USB 在 `unitree` 下可写，并在 ROS 图中恢复 Dex5 通道。驱动只读手、发状态、接手令，本身不发手指动作。

## 目标

- 开机、USB 重新枚举后，无需再手动改属主或手动启动驱动。
- 启动参数沿用已验证组合：`dex5_anemone -i eth0 --urdf`，工作目录为厂家包的 `bin/`。
- 与 Web、导航服务分开，避免重启网页时带走手部驱动。

## 范围

- udev 规则：仅匹配 `27db:1010` 左手和 `27db:1011` 右手的 USB 节点及对应 `ttyACM`。
- 用户服务 `h1-2-dex5.service`：等待双手就绪后启动驱动，异常退出后重试。
- 安装脚本和离线检查。不改巡航预检，不自动发手令，不把驱动绑进导航启动。

## 非目标

- 不在本次做手指动作或巡航复测。
- 不把 `unitree` 加入全局 `dialout`。
- 不自动执行 `-C` 清错。

## 步骤

1. 记录计划。已完成。
2. 增加 udev 规则、启动脚本、用户服务和安装脚本。已完成。
3. 本地语法和离线检查。已完成。
4. PC4 安装需要一次管理员权限，用于写入 udev 并触发当前设备。已完成。21:40 写入 udev 并刷新当前双手 USB 节点。
5. 安装后只读确认进程、USB 权限和左手通道 `(0, 1, 1)`。已完成。重启后的自动拉起尚未再验。

## 2026-12-22 本地与 PC4 只读检查

- 本地 `bash -n scripts/pc4_start_dex5_anemone.sh`、`bash -n scripts/pc4_install_dex5_service.sh` 通过。`python3 -m pytest -q test/unit/test_dex5_autostart.py` 6 项通过；`test/unit/test_pc4_deployment.py` 8 项通过。
- 已把规则模板、服务模板和两个脚本拷到 PC4 主工作区。未安装 udev，未 enable 服务，未启动驱动。
- PC4 `bash scripts/pc4_start_dex5_anemone.sh --check` 退出 1，原因是双手 USB 仍为 `root:root`，`unitree` 不可写。无 `dex5_anemone` 进程。无保存 hash。
- 21:36 再次只读确认：本次开机 21:29；udev 规则和服务单元都不存在；`--check` 仍因 USB 不可写退出 1。21:34 巡航因此再次在 B 点预检失败。
- 21:38 用户要求部署。PC4 四个自启文件 SHA256 与本地一致。安装脚本已生成并 enable `~/.config/systemd/user/h1-2-dex5.service`。随后 `sudo install` 因需要密码失败。服务 inactive，无 `dex5_anemone`，USB 仍为 `root:root`。未发手令。
- 21:40–21:41 用户提供提权后完成安装。未把密码写入文档。`/etc/udev/rules.d/70-h1-2-dex5.rules` SHA256 `7ba914ba6c01efb5470d3f36deac21dc0eafaaf8c3c167c7dcbf927a3ca8a643`。双手 USB 节点改为 `unitree:unitree`、`0660`。`h1-2-dex5.service` active，PID 8946，命令 `dex5_anemone -i eth0 --urdf`，已打开 `/dev/bus/usb/001/016` 和 `001/019`。左手通道为 `(0, 1, 1)`，`ros2 topic echo /dex5/left/state --once` 收到 `mode: 1` 样本。`ttyACM0/3` 仍是 `root:dialout`，本次驱动走 USB 节点，未依赖这两路串口。未发手指或手臂命令，未重试巡航，未重启 PC4。

## 验收

- 重启后无需手工 `chown`，`unitree` 能打开双手 USB 节点。
- `h1-2-dex5.service` 为 active，存在唯一 `dex5_anemone`。
- `/dex5/left/cmd` 发布者/订阅者和 `/dex5/left/state` 发布者为 `(0, 1, 1)`。
- 不发送手指或手臂命令。

## 风险

- udev 和当前已插入设备的权限刷新需要 root。
- 驱动占用 USB 后，不能再并行开第二个 `dex5_anemone`。
- 开机自启只恢复反馈通道，手指是否响应仍取决于手部硬件和后续指令。
