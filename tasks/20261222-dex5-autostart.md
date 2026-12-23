# 任务：20261222-dex5-autostart

- 状态：待验收
- 更新时间：2026-12-22 21:41（Asia/Shanghai）
- 负责人 / 认领：当前会话；文件范围：`docs/dex5-autostart/`、`scripts/pc4_*dex5*`、`config/udev/`、`config/systemd/h1-2-dex5.service.in`、相关测试
- 目标：PC4 重启后自动恢复 Dex5 USB 权限并启动 `dex5_anemone`。
- 范围：udev、启动脚本、用户服务、安装脚本、离线检查。
- 非目标：手指动作、巡航复测、把驱动绑进导航启动。
- 依赖：PC4 厂家包 `/home/unitree/dex5_anemone_package_x86_64`；安装 udev 需要一次管理员权限。
- 当前摘要：PC4 已安装 udev 并启动 `h1-2-dex5.service`。左手通道 `(0, 1, 1)`，左手状态有样本。未发手令，未重试巡航。重启后自动拉起未再验。路线仍 blocked 在 B。
- 下一步：用户决定是否重新开始巡航。下次开机后只读确认服务和左手通道。
- 完成条件：本地检查通过；PC4 安装并只读确认左手通道后，再标待验收。
- 授权边界：本次只做软件和权限配置。不发手指或手臂命令。现场状态须复核。

## 验证

- 命令：`python3 -m pytest -q test/unit/test_dex5_autostart.py`；结果：6 passed；代码和环境：本地工作区；证据：无保存 hash。
- 命令：PC4 `bash scripts/pc4_start_dex5_anemone.sh --check`；结果：退出 1，USB 不可写；代码和环境：PC4 主工作区新脚本；证据：节点仍为 `root:root`。
- 命令：安装 udev 后再次 `--check`，并 `systemctl --user restart h1-2-dex5.service`；结果：`--check` 退出 0，服务 active，左手 `(0, 1, 1)`，状态有样本；代码和环境：PC4，udev SHA256 `7ba914ba6c01efb5470d3f36deac21dc0eafaaf8c3c167c7dcbf927a3ca8a643`；证据：PID 8946。

## 交接日志

- 2026-12-22 20:16：用户要求把灵巧手驱动做成自动启动。今晚预检失败时驱动未运行，原因见 `docs/wave-door-arrival/plan.md`。
- 2026-12-22 20:22：本地实现和离线检查完成。PC4 已放入脚本，安装被 sudo 密码挡住。未启动驱动，未发手令。
- 2026-12-22 20:24：用户要求直接安装开机自启。上位机有线无载波，Wi-Fi 上 `192.168.8.11` ARP 不完整，SSH 失败。未改网络，未安装，未启动驱动。
- 2026-12-22 21:36：用户问是否尚未部署。只读确认未部署。21:34 再次到 B 预检失败。未安装，未启动驱动，未重试巡航。
- 2026-12-22 21:38：用户要求部署。PC4 文件哈希与本地一致。`pc4_install_dex5_service.sh --start` 已 enable 用户服务，随后 sudo 因无终端读密码失败。udev 未写入，驱动未启动，未发手令。
- 2026-12-22 21:41：用户提供提权后完成 udev 和服务启动。左手反馈已通。未写密码，未发手令，未重试巡航。
