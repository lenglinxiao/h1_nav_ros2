# PC4 一体式音箱无声排查（2026-12-22）

现场反馈双声道最大音量及左声道单独试播均无声。最大音量试播后已恢复双声道 17/37。根因未确认。

在 unitree-h1-2-pc4（6.5.2-rt8）检查结果如下。

- 普通 unitree SSH 会话无权访问 /dev/snd/pcmC1D0p，PulseAudio 仅 auto_null。此前提权直接使用 ALSA plughw:CARD=Device,DEV=0 试播绕过了这两项限制。播放命令完成不代表扬声器发声。
- 15:49 提权查 aplay -l、amixer -c 1 contents、lsusb -v -d 0d8c:0012 和 sysfs。C-Media card 1 的控制与流接口均绑定 snd-usb-audio。USB Streaming 经单个 Feature Unit 到 Speaker。ALSA 可写项只有 PCM 开关和音量，开关打开，左右各 17。独立 libusb GET_CUR 未取得接口，未解绑驱动，未能单独读回芯片状态。
- journalctl -k -b 显示 15:37 音箱从 1-1.4 换到 1-1.2，仍经 VIA 1-1。当前两级相关端口 over_current_count 均为 0，实际电压未测。1-1.2.4 麦克风短暂出现 -71 后识别成功，播放声卡 1-1.2.1 未见同类错误。
- 本机语音模块客户资料 V6.0 中 Linux_SDK.zip 的 include/PCMPlayer.h 第 10 行和 wheeltec_mic_aiui.zip 的 include/PCMPlayer.h 第 11 行指定同一 Device。两份 PCMPlayer.cpp 播放路径未见串口功放使能。M260C 智能音箱使用说明第 7 页建议直连或使用带电源的 Hub。

上位机对照结果见下节。勿拔掉 PC4 上游 Hub，无线网卡也在该 Hub。复查未改系统配置、未录音或再次试播。

## 2026-12-22 18:43 音箱装回机器人后复查

用户说明音响已装到机器人上。上位机 `ai` 的 `aplay -l` 已无 C-Media 卡，`lsusb` 也无 `0d8c:0012`。有线 `192.168.123.164` ping 不通，`enp43s0` 为 DOWN。经 Wi-Fi `unitree@192.168.8.11` SSH 成功，主机名 `unitree-h1-2-pc4`。

只读结果：

- `lsusb` 可见 `0d8c:0012` C-Media 与 `2207:0001` XFM-DP-V0.0.18。ALSA 卡 1 为 `Device`，USB 路径 `1-1.2.1`；卡 2 为麦克风，路径 `1-1.2.4`。`/proc/asound/card1/stream0` 显示播放接口空闲，格式 S16_LE、2 声道。
- 普通 `unitree` SSH 会话仍不在 `audio` 组。`audio` 组成员只有 `pulse`。`/dev/snd/pcmC1D0p` 与 `controlC1` 属主 `root:audio`，ACL 仅额外授予 `gdm`。当前会话对播放设备读写被拒绝，`aplay -l` 报 no soundcards found。PulseAudio 默认 sink 仍是 `auto_null`。
- `sudo -n` 需要密码。本次未提权，未改组，未试播，未录音。因此只能确认音箱已被 PC4 识别，不能确认扬声器已经发出声音。下午无声问题仍未复测。

下一步需要当前服务用户获得播放设备访问权后，再做一次短试播，并由现场确认听感。

## 2026-12-22 18:55 提权短试播

用户提供提权后，仅做只读复查和一次短试播，未改组，未录音，未写密码。试播前 PCM 为左右 17/37、开关打开。临时调到 32/37 后，以 root 执行 `timeout 3 speaker-test -D plughw:CARD=Device,DEV=0 -c 2 -t sine -f 1000 -r 48000`。命令打开设备成功，日志出现 Front Left。因 3 秒超时，右声道是否完整播出不确定。随后已恢复 17/37。播放接口回到 Stop。软件播放成功仍不能证明扬声器出声，现场听感待用户确认。

## 2026-12-22 19:02 上位机讯飞合成后在机器人播放热词

用户要求使用上位机已配置的讯飞。PC4 仍是旧 Python 语音脚本，没有 `voice.env` 和新 SDK，因此未把账号拷到 PC4。上位机 Humble、域 176、`tts.volume=80`，输出到临时 Pulse null sink 并录成 16 kHz 单声道 WAV。15 条热词均合成成功，峰值约 16k–24k。WAV 拷到 PC4 `/tmp/h1-hotword-wavs/` 后，以 root 用 `aplay -D plughw:CARD=Device,DEV=0` 依次播放。播放前临时把 PCM 调到 32/37，结束后恢复 17/37。15 条 `aplay` 均完成。未收音，未改组，未部署 PC4 语音包。现场听感待确认。

## 上位机 ai 试听对照

已核对上位机与 PC4 记录的 XFM 序列号，两者一致。上位机播放设备为 `hw:2,0`。用户确认能听到声音，音量偏小，在一两米处能听清。强压缩时的增益数值仅描述音频处理，现场未测声压级。PC4 无声的原因仍未确定。

2026-12-22 17:34 上位机 USB 音响 ALSA PCM 已是 37/37。按用户要求把 PulseAudio 该 sink 调到 130%，并把语音合成 `tts.volume` 调到 80。17:41 已按该音量重播“小艺小艺”，状态 completed，听感待确认。

用户反馈 eSpeak 和 Piper 听起来机械。在线 Edge 连接返回 HTTP 403。Kokoro 的 xiaobei、xiaoni 两份 WAV 文件保存在上位机 `~/音乐/小艺女声试听/`，使用 `aplay -D plughw:Device,0` 依次播放，命令均成功完成。用户尚未反馈对这两种声音的偏好。

用户已选择继续评估在线合成。复查 PC4 无声问题时，可在两台机器上用同一份 WAV 和同一根线对照，分别记录播放命令结果和现场听感。

## 在线女声与烧录的适用范围

依据上位机 `~/语音模块客户资料/语音模块客户资料V6.0_20260617/`，按目录编号查找。

- 第 1 目录《M07固件生成与烧录》第 1–6 页描述 CI-03T 在线配置发音人和命令回复后生成固件。当前 XFM-DP-V0.0.18 与 M2 系列录音设备匹配，不能据此套用 M07 固件。M2 的 R818 使用手册第 7 节是系统和算法升级，38 多唤醒词更换指南第 2 页的 res.bin 用于唤醒。播放“小艺小艺”和听到它后唤醒是两个独立需求。
- 第 5 目录 ROS2 TTS 教程使用离线资源。第 3 目录《AIUI平台语音功能使用手册_不依赖小车_ROS2》第 6–10 页才是在线方案。按文档创建 AIUI 应用，使用端侧主动合成，按所选发音人同步修改 cfg 和 Processor.cpp，凭据留在本机。
- 仅播报优先在[讯飞在线语音合成](https://www.xfyun.cn/services/online_tts)试听。固定台词可预先合成 WAV，动态台词可用[在线 WebSocket 接口](https://www.xfyun.cn/doc/tts/online_tts/API.html)。若还需语音识别和对话，再接厂家 AIUI。在线音色与应用授权需分别核实。尚未接入讯飞、烧录或部署。

源码核对使用 unzip -p 只读查看第 3 目录 ROS2 不依赖小车版 wheeltec_mic_aiui.zip。AIUI/cfg/aiui.cfg 第 52–53 行是 cloud 和 x4_lingxiaoying_em_v2，src/Processor.cpp 第 1058、1121–1125 行分别在取消和发起合成时指定这个名称。仅修改配置文件可能仍被代码里的发音人覆盖。该名称仅为 AIUI 示例值，不代表独立 Web API 支持或账号已开通。

同包 src/Processor.cpp 第 1334 行订阅 feedback_words（std_msgs/msg/String），可触发主动合成。mic_start.launch.py 第 11 行默认 NEW_M2，第 70 行 M2 分支才对应现场 XFMDPV0018。尚未启动测试。
