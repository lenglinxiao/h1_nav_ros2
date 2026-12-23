# M260C 在线语音迁移

目标为替换旧串口动作包，复用厂家 AIUI 在线合成、识别与 M2 唤醒，保留 H1 的包名和 launch 入口。只支持当前 M260C，暂不做 Web 页面、巡航播报编排、机器人动作或现场部署。

1. 进行中：核对 SDK、许可和旧引用。移除旧指令桥及失效依赖，保留导航安全机制。
2. 待办：实现 ROS2 节点、配置、播放与停止、状态、可选识别及唤醒，账号本机加载。
3. 待办：Humble 单包编译、模拟播放及异常路径、旧引用回归，记录现场验收步骤。

验收：无账号可启动并明确报告不可用，离线测试不上传录音、不发运动指令；账号和设备具备后再验证在线女声和 M2 输入。风险包括 SDK 二进制兼容与许可、PC4 声卡权限和此前无声。见[现场记录](../pc4-m260c-audio.md)、[任务](../../tasks/20261222-m260c-voice.md)。

## 2026-12-22 开发结果

上述三步已完成本地开发及离线验证。源码与使用说明见[语音包](../../src/h1_2_voice_control/README.md)。实现采用厂家 x64 SDK 与自有 C++ 适配层，避免示例中的硬编码路径、凭据、Ollama 和小车依赖。保留 ROS 包名和启动入口，改用 ament_cmake。只支持 M2。按用户要求未开发 Web 页面，后端不再启动动作桥。旧路线数字反馈忽略，速度平滑器仍支持显式优先输入，默认禁用旧语音通道。最近一句缓存可选，默认关闭。

在 ai（Ubuntu 22.04、Humble、x86_64）完成以下验证，无新提交 hash。

- rosdep check 和 colcon build 通过。libaiui.so 链接到提取的厂家库，另用独立 CMake 目录验证无 SDK 构建。
- 包内 8 个 GTest 用例通过。2 个 M2 用例验证伪终端、校验和与模拟采集；3 个语音节点用例验证缺凭据、合成、播放、停止、缓存、超时、错误恢复和识别；3 个 SDK 事件用例验证旧标签、PCM 末包和识别结果拼接。未连接云端。
- 隔离域 179 本机启动 ros2 launch，7 个语音话题可见，缺账号得到 error:missing_credentials，SIGINT 正常退出。
- 相关 Python 回归共 88 项通过，含语音包、桌面 GUI、Web 后端、路线、启动和手臂任务。重建本机 nav_tools 与 slam_bringup 后确认旧桥安装项已消失。
- scripts/check_voice_env.sh 只读核对上位机播放卡、录音卡与串口可访问。旧规则使串口权限为 0777，未改系统权限。

现场尚待验收。先在 ai 使用本人 AIUI 账号验证播报、停止和实际听感，再将同一配置与音箱迁回 PC4，确认服务用户设备权限和实际发声。若需要输入功能，在允许录音上传的环境下验证串口唤醒、角度和识别。音箱在 PC4 的历史无声问题未确认解决。

2026-12-22 18:43 音箱已装回机器人。PC4 已识别 C-Media 播放卡，但 `unitree` SSH 会话无权打开设备，未能试播。详见[现场记录](../pc4-m260c-audio.md#2026-12-22-1843-音箱装回机器人后复查)。

2026-12-22 18:55 PC4 提权短试播命令成功，音量已恢复。现场听感待确认。见[试播记录](../pc4-m260c-audio.md#2026-12-22-1855-提权短试播)。

## 上位机在线合成试播

2026-12-22，ai，Humble，ROS_LOCALHOST_ONLY=1、域 173，使用本地应用凭据及已编译节点，在 /h1_2/voice/speak 发送“小艺小艺”。首次合成后直开声卡报 ALSA Device or resource busy，fuser 确认 PulseAudio 占用。第二次仅为该进程设置 PULSE_SINK=alsa_output.usb-C-Media_Electronics_Inc._USB_Audio_Device-00.analog-stereo 并在 --params-file 后加 -p device.speaker:=pulse，重新合成，状态 synthesizing → playing → completed。pactl list short sink-inputs 确认 16 kHz 单声道流发往 C-Media sink 7。未改默认配置，未收音。实际听感待确认，PC4 未验证。

## 上位机音量

2026-12-22 17:34 用户要求调大上位机音响音量。当时 USB 声卡 `Device` 的 ALSA PCM 已是 37/37（0 dB），PulseAudio sink 为 100% 且未静音。硬件已到上限，因此把 `tts.volume` 从 50 调到 80，并把该 sink 软件音量调到 130%（+6.84 dB）。ALSA 仍保持 37/37。语音节点当时未运行，新合成音量需下次启动后生效。未试播，听感待用户确认。

2026-12-22 17:41 用户要求按 `tts.volume=80` 再播一遍。ai，Humble，`ROS_LOCALHOST_ONLY=1`、域 174，节点参数确认为 volume 80、speaker pulse，PulseAudio sink 仍为 130%。向 `/h1_2/voice/speak` 发送“小艺小艺”，状态 idle → synthesizing → playing → completed。未收音。听感待用户确认。播完后已停止该次 launch。

2026-12-22 17:47 用户要求遍历播放一遍。按 [热词表](hot_words_xiaoyi.txt) 的 15 条短语依次向 `/h1_2/voice/speak` 发送。ai，Humble，域 175，`tts.volume=80`，speaker pulse，PulseAudio 130%。每条均 synthesizing → playing → completed，共 15 条，约 61 秒。未收音，未触发导航或动作。听感待用户确认。播完后已停止该次 launch。

2026-12-22 19:02 用户要求播放热词，并确认使用上位机已配置讯飞。上位机合成 15 条 WAV 后，在 PC4 机器人音箱上依次 `aplay` 完成。账号未拷到 PC4。听感待确认。见[现场记录](../pc4-m260c-audio.md#2026-12-22-1902-上位机讯飞合成后在机器人播放热词)。
