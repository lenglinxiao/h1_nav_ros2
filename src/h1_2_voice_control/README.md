# H1-2 M260C 在线语音

目标环境为 Ubuntu 22.04、ROS 2 Humble、x86_64、旧版 M2 的 XFM-DP-V0.0.18。保留包名和 launch 名。原 /dev/myspeech、整数指令、语音动作桥与路线 voice_code 已退出。识别结果仅发布文本，不执行导航、速度或手臂动作。Web 页面不在此次开发范围内。

## 安装

在工作区根目录执行。只播报时只需要播放声卡，串口和录音设备检查项用于可选输入。

```bash
source /opt/ros/humble/setup.bash
scripts/check_voice_env.sh
python3 third_party/wheeltec_aiui/extract_sdk.py
colcon build --base-paths src --packages-select h1_2_voice_control --symlink-install --cmake-force-configure
source install/local_setup.bash
```

- 提取脚本默认查找 ~/语音模块客户资料/ 下的 V6.0 第 3 目录 ROS2 不依赖小车版 wheeltec_mic_aiui.zip，也可传入该 ZIP 路径。只提取校验过的头文件和 x64 动态库，不读取示例凭据。SDK 的使用和分发遵循供应商许可。提取的文件由 Git 忽略，但现有 pc4_deploy.sh 会打包 third_party，传输前确认目标主机可使用该 SDK。
- 仅缺开发依赖时执行 `scripts/install_voice_deps.sh --install`。SSH 服务用户无设备访问权时，可用 `scripts/install_voice_deps.sh --configure-device` 写入 0660 的 M2 串口规则并把运行用户加入 audio、dialout。重新登录后组生效，串口规则在下次设备事件生效。脚本不会自动拔插或重启。不要将已有宽权限规则视为已修复。
- 无 SDK 也能编译，保留独立串口唤醒功能。需要在线功能时先提取，再强制重新配置构建。可用 `ldd install/h1_2_voice_control/lib/h1_2_voice_control/h1_2_voice_control | grep aiui` 确认链接。
- 从旧版迁移时，PC4 的部署脚本采用覆盖解压，目标机可能残留旧文件。需在停止相关服务的维护窗口中备份并移出旧版语音包、旧桥源码和 launch，以及三个包对应的旧 build 和 install 子目录。检查目标机无本地改动再同步新源码。重建 h1_2_voice_control、h1_2_nav_tools、h1_2_slam_bringup，验证 `ros2 pkg executables h1_2_nav_tools` 不再列出 h1_2_voice_action_bridge。不要清空整个工作区。

## 账号与参数

按厂家 AIUI ROS2 手册第 6–10 页创建应用并开通主动合成，确认测试环境 main_box 和发音人授权。创建仅当前用户可读写的文件：

```bash
mkdir -p ~/.config/h1-2
(umask 077 && touch ~/.config/h1-2/voice.env)
chmod 600 ~/.config/h1-2/voice.env
```

在本机编辑该文件，按下面格式填本人应用的值。无需引号或 export，不要将密钥放进 ROS 参数、仓库或终端历史。文件中的同名项优先于环境变量。API_SECRET 按应用要求填写。

```ini
AIUI_APPID=
AIUI_APP_KEY=
AIUI_API_SECRET=
```

默认参数在 config/voice.yaml。音量、语速和音调为 SDK 的 0–100 参数，不会调整系统硬件音量。更改后重启节点。SDK 工作目录为 ~/.local/share/h1-2/aiui/。账号仅通过进程环境交给节点，直接 ros2 run 时需自行提供环境变量。

```bash
ros2 launch h1_2_voice_control h1_2_voice_control.launch.py
# 或在启动时追加 config:=/绝对路径/voice.yaml
```

另一终端加载相同 ROS 环境，先观察状态，再发送短句。

```bash
ros2 topic echo /h1_2/voice/status --qos-durability transient_local
```

```bash
ros2 topic pub --once /h1_2/voice/speak std_msgs/msg/String "{data: '小艺，小艺'}"
ros2 topic pub --once /h1_2/voice/stop std_msgs/msg/Empty '{}'
```

## ROS2 接口与行为

所有话题前缀为 /h1_2/voice。类型来自 std_msgs/msg。

| 后缀 | 节点方向 | 类型 | 说明 |
|---|---|---|---|
| speak | 订阅 | String | UTF-8 文本，非空、至多 2048 字节。忙时拒绝，不排队 |
| stop | 订阅 | Empty | 取消合成、停止播放或录音 |
| status | 发布 | String | 最近一次事件，保留最后一条 |
| listen | 订阅 | Empty | 开启 ASR 后触发一次限时收音 |
| recognized | 发布 | String | 云端最终识别结果 |
| wakeup | 发布 | String | 串口唤醒词，硬件未提供时为空 |
| direction | 发布 | Int32 | 模块给出的角度 0–359 度，无角度不发 |

默认只启用 TTS。发送文字会将文字交给讯飞。合成完成后整段送往 ALSA，16 kHz 单声道 S16_LE，由 plughw 适配 C-Media。等待合成默认限时 30 秒，PCM 上限 120 秒。cache_enabled 开启后只在内存中保留最近一次成功合成的短句，重启清空。节点不会自动把请求转到笔记本内置声卡。

状态包括 idle、synthesizing、playing、completed、busy、stopped、listening、listen_finished 和 error:原因。idle 不保证云端鉴权，completed 表示 ALSA 已排空，现场仍需确认发声。missing_credentials 表示未配置账号。aiui_start_failed 应检查 SDK、工作目录与凭据格式。timeout 需检查网络、账号、合成参数和 SDK 的 tag 回传。声卡错误先用 scripts/check_voice_env.sh 确认权限与设备。

wakeup.enabled 仅开启串口事件。asr.enabled 允许 listen 触发收音并上传到讯飞，同时开启两者则串口唤醒也会触发。默认一次最多 6 秒，收到最终文本时提前结束。请仅在允许录音和上传的环境中启用。ROS2 话题可由同一通信域的其他节点访问，部署时限制网络访问范围。

## 离线验证

```bash
colcon test --packages-select h1_2_voice_control --return-code-on-test-failure
colcon test-result --test-result-base build/h1_2_voice_control
```

测试通过伪终端、ALSA null 和模拟云端事件运行，不需要真实凭据。现场验收见 [计划](../../docs/h1_2-voice/plan.md)。
