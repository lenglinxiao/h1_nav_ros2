# Web 灵巧手与左右臂示教

关联[任务](../../tasks/20261120-dex5-finger-control.md)。复用现有手臂动作页面、任务存储和厂家 Dex5 DDS。

## 目标

网页支持左臂、右臂分别示教和点动；每个动作点可分别选择左手、右手的不控制、张开、握拳、松开，并随任务保存。开发并部署 PC4，验证页面和离线流程，不自动做真机动作。

## 范围

- 示教页可切换左臂或右臂，点动、预览、记录只作用于当前臂，另一臂保持。
- 任务保存 `arm=left|right`。旧任务没有该字段时按右臂读取。
- 每点左右手独立选择手型。松开恢复本次执行开始时的手型。
- 单点、整段执行都在手臂到位后控制所选手。巡航拒绝带手型或左臂任务。
- 旧任务默认不发手令。仅控制被选侧，拒绝无反馈、异常、并发和未经确认的动作。保留心跳、撤权和停止。

## 非目标

- 不自动执行真机动作。
- 不改巡航协议去同时驱动双臂。
- 不在本次做真机开合或点动验收。

## 步骤

1. 任务存储兼容旧右臂任务，并保存左右臂与手型。已完成。
2. 示教进程支持选臂、按侧点动和按侧播放。已完成。
3. 页面切换左右臂预览、点动和记录，保留每点双手选择。已完成。
4. 离线测试覆盖保存、协议、拒绝巡航和页面手型。已完成。
5. 部署 PC4，只验证页面和离线流程。已完成。

## 验收

- 旧任务仍按右臂、不控制手指打开。
- 左臂任务可保存，关节按左臂限位检查。
- 页面能切换左右臂；每点可分别选左右手动作。
- 本地测试通过。PC4 页面可打开，离线保存和预览可用。
- 未发送真机手臂或手指命令。

## 进度

- 已完成：左右臂示教、每点双手手型、PC4 部署和页面/离线验收。
- 未验证：真机左右臂点动、真机按任务开合手指。

## 验证

- 命令：`python3 -m pytest -q test/unit/test_arm_action_tasks.py test/unit/test_arm_task_execution.py test/unit/test_arm_preview_sync.py test/unit/test_arm_action_collision.py test/unit/test_arm_action_route_preflight.py test/static/test_h1_2_nav_web_gui.py`；结果：93 项通过；代码和环境：本地工作区；证据：无保存 hash。
- 命令：`cmake --build /tmp/dex5-build && ctest --test-dir /tmp/dex5-build`；结果：3/3 通过；代码和环境：本地 `h1_2_loco_bridge`；证据：无保存 hash。
- 命令：本地 UI-only `18765` 上运行 `node test/browser/check_arm_preview.mjs`，以及 `H1_ARM_TASKS=1`；结果：左右臂切换、手型保存和模拟执行通过；代码和环境：本地安装版 Web；证据：无保存 hash。
- 命令：PC4 发布目录 `releases/web-dex5-20261221`，重启 `h1-2-web.service` 后检查首页、左臂网格、旧任务读取、左臂任务保存和页面切换；结果：旧任务「伸手开门」按右臂打开，左臂任务可保存，页面可切到左臂并选择手型，执行按钮保持禁用；代码和环境：PC4；证据：`grab_pull_demo` SHA256 `35bd81407869a8ffef4f5b3b1c5bb265a268b48b4c734000ec1bd5fabd11116b`，`editor.js` SHA256 `61eac460e4dd014f97c2ccaf3df890821ab15d458995ceef5e05b6cd10e32e24`。
- 部署后 `/arm_sdk` 发布者为 0，示教未启动。验收用左臂任务文件已删除。未发送真机动作。

## 2026-12-22 左臂点动按钮灰色

- 现场反馈切到左臂后调节按钮灰色。先排查启用时选臂状态交接和页面禁用条件。PC4 当前不可达，无法确认昨日具体触发条件。
- 计划让控制进程启动时继承选臂，页面显示禁用原因。验收覆盖离线左臂七轴和模拟启用、点动、错误侧拒绝。保留原有控制保护，本次不做真机动作。
- 已确认实现缺陷：启用时只读进程退出，新进程默认右臂，页面再补发选臂。若侧别未同步，页面会禁用点动。尚未取得昨天日志，不能认定为唯一现场原因。
- 本地修复：Web 启用前校验只读进程侧别，通过 `--teach-side` 传给新进程。关节调整区提示只读、正在接管、查看点位、反馈异常和选臂未同步。侧别未确认时不开放点动。
- 本地 `python3 -m pytest -q test/unit/test_arm_task_execution.py test/unit/test_arm_preview_sync.py` 33 项、`python3 -m pytest -q test/static/test_h1_2_nav_web_gui.py` 35 项通过。`ctest --test-dir /tmp/left-jog-build -R '^test_arm_teach$'` 1/1，`grab_pull_demo --no-play --teach --teach-side` 左右合法值通过，非法值退出 2。无保存 hash。
- PC4 Wi-Fi 地址 192.168.8.11 的 SSH、HTTP 8765 均不可达，有线无载波。需联网后同时更新 Web、Python 和控制程序，不能只换页面。未下发真机指令。
- 临时工作区 UI-only 127.0.0.1:18774，Chrome 19343，`H1_ARM_TASKS=1 node test/browser/check_arm_preview.mjs` 退出 0。左右臂离线七轴加减、左臂只读禁用、模拟重启重新选左、失配锁定、恢复后左肘点动和交还通过。手臂接口均模拟。editor.js SHA256 `fae74a485de7a45e4ccd7bca42d9d67e0b5a850896fbc167865390377ff38a35`。

### 12 月 22 日 PC4 恢复连接后

- 经 Wi-Fi 192.168.8.11 确认主机 unitree-h1-2-pc4。旧发布实际 editor.js 与本地修复前版本相同，日志仅留本次开机后记录。
- 发布至 `releases/web-dex5-20261222-1021`。保留上一版和新目录内的 `90-arm-tasks.conf.bak`。确认进程空闲后仅重启用户服务 h1-2-web.service。PC4 编译的 grab_pull_demo SHA256 `646b50b362ddd9e82780fbf92531bf061e125a6e1cba3cf08eef238e067e70fa`。
- PC4 `grab_pull_demo --teach --teach-side left|right --no-play` 配置检查通过，在初始化 DDS 前退出。新安装包 TeachFeedback 模拟左右臂点动通过，拒绝错侧。通过 Wi-Fi GET 首页、editor.js?v=20261222a（cmp 与上述浏览器测试版一致）、任务列表；进程环境引用新版二进制。切换前后任务列表一致，「伸手开门」版本 6。示教未启动，arm_sdk 发布者为 0。真机点动仍未验证。

### 12 月 22 日 挥手开门（灵巧手）

原「挥手开门」v1 只有一个左臂实测点。用 PC4 Web 任务保存接口新建「挥手开门（灵巧手）」v1，ID `641a87e5592045b38c9818b402aca724`。三点复用原七轴角，左手依次 open、fist、release，右手 none，名义段长 1、0.2、0.2 秒，手型执行另计。末点恢复开始手型，不含收臂。原任务回读未变。
本地 `PYTHONPATH=src/h1_2_nav_tools python3 /tmp/wave.GRdI/create.py` 通过临时存储、check_action_path 和 PC4 GET 回读比对。取上次示教退出时的历史角度作参考，仅覆盖手臂及躯干模型，不证明手指、门体或当前起姿无碰撞。无保存 hash，未执行真机动作。

### Web 左手握拳改进计划

用户反馈握拳不够彻底。仅调整 Web 左手握拳，保留原任务、手臂姿态和保护。用 Dex5-1 左手 URDF、驱动耦合表和网格检查四指距掌与拇指间隙，验证闭合、松开及原有测试。部署空闲 PC4 前保留回退版本，不自动试动。离线结果不证明实际握紧程度。
- 已实现 Web 左手握拳目标。四指 MCP/PIP/DIP 为 1.26/1.56/1.311682 rad，拇指目标为 [0.19,-1.08,0.84,0.70] rad。DIP 根据厂家 LUT，反馈门限、插值时长和电机增益沿用原值。
- 本地 Dex5-1 URDF 网格估计指尖到掌面约 11–14 mm，旧目标约 17–19 mm。拇指末节距最邻近指节约 2.9 mm。从张掌和一次历史实测手型各采样 81 点，只有旧姿态已有的拇指第二段与掌壳几何重叠，未发现新增网格相交。脚本 `/tmp/fist22/path.py` 和 `/tmp/fist22/check.mjs`。此检查只覆盖所采样的起姿和模型。
- 本地加载 ROS Humble 环境后 `ctest --test-dir /tmp/left-jog-build -R '^test_arm_trajectory$' --output-on-failure` 通过。PC4 发布 `releases/web-left-fist-20261222`，保留上版与 systemd 配置备份。二进制 SHA256 `467fbbcd6442428e838243f507da0a14ed479f2477c4628c1c60e1833328be90`。配置离线检查、Web 页面、任务内容一致及进程选择新二进制均通过。无真机动作，实际拳形待验收。

### PC4 真机演示与复测

- 现场授权一次双手驱动初始化和一次左臂全段。USB 设备节点 018/019 临时授予 unitree 权限。驱动初始化后左手反馈约 100 Hz，FSM 201。发现 Web 发布脚本 PATH 缺少 Node，复用 `releases/arm-tasks-toggle-20261127/bin`，备份在当前发布目录 `start_main_web_8765.sh.before-node-path`。空闲时重启 Web，实际起姿手臂模型预检通过。
- 11:09 第一次执行命令 1，三个点均完成，握拳目标保持 0.789 秒，四指中节反馈中位数约 1.54–1.57 rad，拇指 yaw 实测 0.046 rad、目标 0.19 rad。恢复手型时对比首尾最大偏差 0.112 rad。只写左手，右手命令 0 帧。完成后交还，权重 0，无 arm_sdk 发布者。现场拳形待反馈。证据 `/tmp/wave-live.pODzBR/trial.jsonl` SHA256 `bfaf4757d7d8e72938b792262dd791bd903dd22b9450f4540f8fe06f1cf9d995`。
- 用户要求再执行一次。11:10 起姿模型预检通过，接管建立后左肩侧摆与预检起姿差 0.03525 rad，超过本次监控脚本的 0.035 rad 复核值，未调用 execute，双手命令 0 帧，交还时权重 0，FSM 201。证据 `/tmp/wave-repeat.MPZwcY/trial.jsonl` SHA256 `0e5fc31c36f396506fc9fc8ae9cf5ec95209bf880ce6fee7e442345daeba3588`。再试前应核对接管稳定后的实际轨迹，保留现有执行校验。
- 11:12 用户再次授权一次。使用 Web 现有的接管后实测起姿路径检查，移除上次临时脚本对接管前后关节角的重复比对。命令 2 完成三点并交还，权重 0、arm_sdk 发布者为 0。握拳目标保持 0.788 秒，四指中节反馈 1.543–1.566 rad，拇指 yaw 0.057 rad 对目标 0.19 rad。右手命令 0 帧。证据 `/tmp/wave-repeat.e3NVWk/trial.jsonl` SHA256 `6341a5e916fb6fecbf91edcfc3cf88022dafb8dbf8380305079e3095b5f49414`。
