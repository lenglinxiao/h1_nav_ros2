# Dex5灵巧手集成完成报告

## 18:39 水平张手

已现场确认水平姿态。中指三路电机状态异常，驱动重启未恢复。只读记录与本地预检补丁见[计划](dex5-reach-close/plan.md)。

**集成日期**: 2026-11-19 20:46  
**状态**: 手指命令发布代码已实现；Dex5 接收和实际动作尚未验证。此前“话题已确认”和“已部署”的记录没有当前运行证据支撑。

## 2026-12-19 右手抓握并收回

原先三个目标相同，接管即张手，最后只降权。现复用手臂任务播放器，实测起姿 → 前伸 → 原位张开 → 原位握合 → 保持握合回起姿 → 交还。普通举臂不再下发手令。旧日志和下方历史增益不代表当前实现。

部署新版后，Unitree 后端可在 Web 点击“右手抓握并收回”，或在非 START 点选择同名动作。右手需要 20 轴状态。已部署到 PC4。18:27 独立程序试验中右肩前伸，张开末帧右手索引 6、7、17 超过 0.25 rad 门限，中止并降权交还。握合、主动收臂和 Web 实机链路待验证。见[计划与验证](dex5-reach-close/plan.md)。

## 2026-12-19 右手开合最小 demo

已增加 `scripts/dex5_hand_demo.py`：默认只读右手状态，显式参数才发布张开或关闭。离线检查通过，真机开合未做。见[计划](dex5-hand-open-close/plan.md)。

## 2026-12-19 右手摆动已由关节反馈确认

PC4 上 `dex5_anemone` 打开两只手 USB 后，状态样本恢复。右手摆动约 5 秒，pitch 实测从约 0.009 rad 到 1.540 rad，停止后回到约 0.009 rad。左手 mid 保持约 0.133 rad。测试程序已退出，`dex5_anemone` 仍在运行。见[任务记录](../tasks/20261120-dex5-finger-control.md#2026-12-19-1640-右手短摆动)。

## 2026-12-19 dex5_anemone 打不开 PC4 上的手部 USB

按上位机包在 PC4 启动 `dex5_anemone -i eth0 --urdf` 后，程序检测到 `27db:1010` 和 `27db:1011`，但打开失败并退出。USB 节点属主是 `root:root`，当前用户只能读、不能写。未下发手部命令。见[任务记录](../tasks/20261120-dex5-finger-control.md#2026-12-19-1639-按上位机包启动-dex5_anemone)。

## 2026-12-19 双手 USB 已在 PC4，尚无进程读取

16:33 PC4 已枚举到 `27db:1010` 和 `27db:1011`，分别挂在沁恒集线器的 `1-3.1.1.1` 和 `1-3.2.1.1`。没有进程打开这两个设备，`dex5_anemone` 未运行。只读监听仍是 0 条手部状态。见[任务记录](../tasks/20261120-dex5-finger-control.md#2026-12-19-1633-双手-usb-已接到-pc4)。

## 2026-12-19 控制前仍无手部状态样本

用户要求尝试灵巧手控制。PC4 上 DDS 能发现左右手 `cmd`/`state` 端点，但官方 `dex5_test_urdf_motion` 的 Sensor Print 运行约 10 秒，左右手状态计数保持 0，传感器数据为空。因此没有下发摆动或 `HandCmd`。未启动 `dex5_anemone`，未驱动手臂。见[任务记录](../tasks/20261120-dex5-finger-control.md#2026-12-19-尝试控制前的只读检查)。

## 2026-12-10 APP 开启后数据中断

用户报告 APP 开启服务后 Dex5 数据持续约 3–5 分钟后消失。10:04–10:06 的只读快照里，本体 `/lowstate` 仍约 500 Hz；左右手 `HandState` 各有 2 个裸 DDS 发布者，按它们自己的可靠服务质量订阅 4 秒仍是 0 条。`/servicestate` 中 `dex5_service` 为 `protect=0`、`status=1`、版本 `1.2.0.0`，而正在出数据的基础服务都是 `status=0`。导航机 `192.168.123.164` 没有 `dex5` 进程，也没有手部命令发布者。`192.168.123.161` 拒绝登录，服务日志未读到。3–5 分钟定时器、`status` 取值的官方定义，以及是 USB 停读还是服务被关掉，都还没有在这台机器人上证实。详见[任务记录](../tasks/20261120-dex5-finger-control.md#2026-12-10-app-开启后数据中断)。

## 2026-12-08 开机后 DDS 快照

PC4 在 11:32–11:33 收到本体 `/lowstate`，但 ROS 2 图和原生 DDS 发现均未见左右 Dex5 的 `cmd` 或 `state` 端点，短时订阅也未收到样本。手部供电、连接和其他板端的服务状态待核实。见[观测命令和结果](../tasks/20261120-dex5-finger-control.md#2026-12-08-开机后只读复查)。

11:34 复测已发现左右手命令接收端和状态发布端。两侧命令发布端均为 0，8 秒只读监听未收到手指命令或状态样本。

## 2026-11-20 故障核查

- ONNX Policy bridge 的 LowCmd 只填充 SDK 0–26 的本体关节（腿、躯干、双臂/腕），不发布 Dex5 的 `HandCmd_`；若当前使用的是 Policy 导航/ArmHold 控制，这是缺少手指控制的直接原因。Dex5 命令只存在于独立的 `h1_2_loco_bridge` `grab_pull` 手势路径。
- `grab_pull` 播放器会调用 `publish_hand_shape()`，默认动作第 4、5 段发送 `Fist`，其余段发送 `Open`；每个手型每帧发布 20 个关节。代码静态路径没有发现完全漏发手指命令的问题。
- 发布端使用 Unitree DDS 话题 `rt/dex5/right/cmd`。仓库文档仍标记此话题待核实；此前报告中的 ROS 话题 `/dex5/right/cmd` 不能证明 Unitree DDS 发布端与 `dex5_anemone` 的订阅端匹配。
- 播放器没有核对 DDS 接收端是否匹配，没有读取 `rt/dex5/right/state`，也没有记录手部状态。因此手势服务返回成功只表示动作轨迹播放完成，不代表 Dex5 收到或执行了手指目标。
- 当前源码增益与本报告旧记录不一致：手指为 `kp=10.0, kd=0.5`，拇指索引 16 为 `kp=20.0, kd=1.0`；旧报告记录的是 `0.10/0.001` 和 `1.0/0.02`。在核实硬件协议和实际状态前，不应以继续增大增益作为排查方式。
- 当前证据无法区分实际 DDS 话题/接收端未匹配、Dex5 服务状态异常、关节映射不符或控制参数不适配。尚未对真机做控制或状态读取。

下一步应先在 PC4 只读确认 `dex5_anemone` 进程、DDS 话题类型与订阅端；再观察一次受控抓握期间的 `HandCmd_` 目标和 `rt/dex5/right/state` 变化。只有确认命令已到达且状态不响应后，才继续定位关节映射和控制参数。

## 2026-11-20 PC4 DDS 复查

- 使用 H1-2 Cyclone 配置后，`ros2 topic list` 可发现 `/dex5/left/{cmd,state}` 与 `/dex5/right/{cmd,state}`。
- `ros2 topic info /dex5/right/cmd --verbose` 显示 `unitree_hg/msg/HandCmd`、Publisher 0、Subscription 2；`/dex5/right/state` 显示 `unitree_hg/msg/HandState`、Publisher 2、Subscription 0。DDS 端点可发现，但没有当前命令发布者。
- 进程查询没有发现 `dex5_anemone` 或 `h1_2_loco_udp_daemon`。状态 topic echo 因类型/工作区环境未能读出样本，未发送手指命令，不能据此声称实体手指已经响应。
- `install/h1_2_loco_bridge` 的 `local_setup.bash`、`package.xml` 和部分 executable 是指向开发机 `/home/llx/...` 的断开符号链接；`ros2 pkg executables h1_2_loco_bridge` 报 package not found。需要在 PC4 本机重建该包后，才可启动当前手势控制应用。
- 用户请求仅张开右手 Dex5 一次。未执行：当前 ROS CLI `ros2 interface show unitree_hg/msg/HandCmd` 返回 `Unknown package 'unitree_hg'`，DDS cmd topic 也无 publisher；现有 `grab_pull_demo` 会同时发手臂轨迹，不符合仅动手指的范围。

## 2026-11-20 用户自定义动作单次执行

- 用户明确改为执行仓库自定义 `grab_pull` 一次。PC4 执行 `install/h1_2_loco_bridge/lib/h1_2_loco_bridge/grab_pull_demo --config install/h1_2_loco_bridge/share/h1_2_loco_bridge/config/grab_pull.yaml --network-interface eth0`；程序收到 LowState，报告 `Gesture completed successfully`，elapsed `10.3804 s`，exit 0。
- 执行后 `grab_pull_demo`/daemon/Policy/Nav2 均无残留；`/arm_sdk` publisher=0、subscription=1，原厂控制端仍在订阅。
- 这证明动作程序完成了一次轨迹发布，不证明手臂实际到达目标：未取得动作前后的 LowState 关节角对比。当前 `ready` 和 `pull_back` 仍与 `chest` 目标相同，配置没有额外前伸/后拉距离。

## 2026-11-21 手臂未前伸、未收回原因

- **前伸目标没有定义**：`grab_pull.yaml` 的 `chest`、`ready` 和 `pull_back` 都是 `[-0.20,-0.23,0.90,-0.55,0,0,0]`。默认序列虽然依次引用 chest → ready → ready → ready → pull_back → pull_back，但目标关节值不变，所以从初始姿势到 chest 后没有实际前伸或后拉。这与用户观察到“只是举起来”相符。
- **收回段未实现**：`ArmGesturePlayer::play_gesture()` 收到当前右臂姿势后只遍历传入的 segments。结束时的 handback frames 将 `right_arm` 固定为 `current_right`，只把权重从 1 降到 0；这不是回到动作前姿势。
- **预留的返回段被丢弃**：UDP daemon 的 `gesture_worker_thread()` 创建了 `return_seg` 并写了“播放时设为初始姿势”的注释，但没有设置其 `target_pose`，也没有把它追加到 `segments`。实际传给播放器的仍是原始六段序列。
- 因此轨迹代码可直接解释没有前伸和收手；上一次没有采集动作前后 LowState 关节角，物理实际位移尚无测量证据。修复需要示教/确定不同的 `ready` 伸手目标，并在握拳/拉动后生成明确回到 `initial_right` 的轨迹，不能把权重交还当作收臂。

---

## ✅ 已完成的工作

### 1. 当前实现与验证边界
- 源码创建 `rt/dex5/right/cmd` 的 Unitree DDS `HandCmd_` publisher。
- PC4 当前运行服务、DDS reader 匹配和手状态反馈没有本轮证据；旧报告里的 `/dex5/right/cmd` ROS 名称不能当作 DDS endpoint 验证。

### 2. 实现手指控制
- ✅ 添加 `HandCmd_` 头文件引用
- ✅ 初始化 `hand_publisher_` 发布器
- ✅ 实现 `publish_hand_shape()` 函数
  - 支持张开手（HandShape::Open）
  - 支持握拳（HandShape::Fist）
- ✅ 集成到 `publish_frame()` 中，每帧同步发送

### 3. 手指配置
**张开手**：
- 所有20个关节角度 = 0.0 rad

**握拳**（官方行程的80%）：
```cpp
食指: [0.0, 1.25, 1.33, 1.13]
中指: [0.0, 1.25, 1.33, 1.13]
无名指: [0.0, 1.25, 1.33, 1.13]
小指: [0.0, 1.25, 1.33, 1.13]
拇指: [0.3, 1.0, 0.9, 0.8]
```

**当前源码增益**：
- 手指关节：kp=10.0, kd=0.5
- 拇指首关节：kp=20.0, kd=1.0
- 旧报告中的 `0.10/0.001` 与 `1.0/0.02` 不是当前源码值；实机适配尚未验证。

### 4. 历史构建与部署记录
- 2026-11-19 报告曾记录编译和部署成功；当前部署二进制是否包含本地源码、运行中的 reader 是否匹配，均未核验。

---

## 🎯 动作流程（含手指）

现在的完整动作序列：

1. **接管**（1秒）- 手张开
2. **抬到胸前**（1秒）- 手张开
3. **伸到门把手**（1秒）- 手张开
4. **停稳**（0.3秒）- 手张开
5. **握拳**（0.4秒）- 手指从张开→握拳 ⭐ 新增
6. **后拉**（0.8秒）- 保持握拳 ⭐
7. **松手**（0.2秒）- 手指从握拳→张开 ⭐ 新增
8. **交还**（2秒）- 手张开

**总时长**: 约9.7秒

---

## 🧪 测试建议

### 立即测试（PC4上）

```bash
cd /home/unitree/h1_nav2_ros2_ws
install/h1_2_loco_bridge/lib/h1_2_loco_bridge/grab_pull_demo \
  --config install/h1_2_loco_bridge/share/h1_2_loco_bridge/config/grab_pull.yaml \
  --network-interface eth0
```

### 观察重点

#### 手臂部分（之前已验证）✅
- 动作是否平滑
- 是否站稳
- 权重交接是否平滑

#### 手指部分（新增，需要验证）⭐
- [ ] 手指是否能张开和握拳
- [ ] 手指动作是否与手臂同步
- [ ] 握拳力度是否合适（不要太紧或太松）
- [ ] 手指响应是否及时

---

## 🔧 如果手指有问题

### 问题1：手指不动

**可能原因**：
- Dex5话题名不对
- Dex5服务未正常运行
- 手指增益太小

**排查**：
使用能发现 Unitree DDS endpoint 的工具核对 topic/type/reader，并查看 `rt/dex5/right/state`；仅运行 ROS `topic echo` 不能证明 Unitree DDS publisher 已有匹配 reader。

### 问题2：手指动作太慢或太快

**调整**：编辑配置文件增益
```yaml
# 在 grab_pull.yaml 中（未来版本）
dex5:
  finger_gains:
    kp: 0.10  # 增大=更快响应
    kd: 0.001
```

### 问题3：握拳太紧或太松

**调整**：修改握拳角度
```cpp
// 在 arm_gesture_player.hpp:288
double fist_angles[20] = {
  0.0, 1.25, 1.33, 1.13,  // 减小这些数字=握得更松
  ...
};
```

---

## 📊 技术细节

### DDS话题
- **话题名**: `dex5/right/cmd`（不带前缀 `/`）
- **消息类型**: `unitree_hg::msg::dds_::HandCmd_`
- **关节数量**: 20个
- **发布频率**: 50 Hz（与手臂同步，每20ms一帧）

### 关节顺序（推测）
- 0-3: 食指（4个关节）
- 4-7: 中指（4个关节）
- 8-11: 无名指（4个关节）
- 12-15: 小指（4个关节）
- 16-19: 拇指（4个关节）

**注意**：关节顺序是根据配置文件推测的，如果实际效果不对，可能需要调整。

---

## ⚠️ 已知限制

1. **关节顺序未实测验证**
   - 当前按照配置文件推测
   - 如果手指动作不符合预期，需要逐个关节测试

2. **增益未针对实际调优**
   - 当前使用配置文件中的建议值
   - 可能需要根据实际效果微调

3. **握拳角度未标定**
   - 当前使用"官方行程的80%"
   - 可能需要根据实际需要调整力度

---

## 🎓 与之前版本的对比

| 功能 | 之前版本 | 当前版本 |
|------|---------|---------|
| 手臂控制 | ✅ 完整实现 | ✅ 保持不变 |
| 手指控制 | ❌ 未实现（注释掉） | ✅ 已实现 |
| 张开手 | ❌ | ✅ 20个关节=0 |
| 握拳 | ❌ | ✅ 按行程80%握拳 |
| 手臂手指同步 | N/A | ✅ 每帧同步发送 |
| 文件大小 | 3.2MB | 3.4MB (+0.2MB) |

---

## 📝 下一步

1. ✅ 立即测试，观察手指是否正常工作
2. ⏳ 如果手指有问题，根据实际效果调整
3. ⏳ 验证稳定性（重复测试3-5次）
4. ⏳ 示教关键帧（到车旁调整姿势）
5. ⏳ 上车测试开门成功率

---

**集成完成时间**: 2026-11-19 20:46  
**下一步**: 测试手指动作  
**备份位置**: `/home/unitree/h1_nav2_ros2_ws/backup_grab_pull_20261119_204630`
