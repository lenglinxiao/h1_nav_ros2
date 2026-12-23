# H1-2 离线手臂姿态预览 Implementation Plan

**目标：** 在现有 Web 的手臂动作区提供独立的七轴离线编辑和 3D 预览，记录、选择、重命名及排序内存中的点位。

**架构：** 现有 Web 增加明确标识的离线预览入口及三栏弹窗；前端独立状态模块不调用现有 arm-teach API。浏览器同源加载固定清单内的 URDF、躯干/右臂 mesh 和本地 Three.js 资源，依据 URDF 的关节 origin、axis 和 limit 渲染；不使用 CDN、不复制整套 mesh。设计见[已审阅设计](2026-11-26-3d-pose-preview-design.md)。

**技术：** ROS 2 Python Web、原生 ES modules、Three.js 0.170.0 / STLLoader / OrbitControls（同版本本地静态资源，MIT 许可证）、Chrome DevTools Protocol、pytest、Node。

**状态：** 离线预览已部署并验证于 PC4 独立 8775。Web 入口为「手臂动作 → 新建任务」，浮窗只包含离线编辑，点位关闭后清空。

## 范围与文件

- 修改 `src/h1_2_nav_tools/h1_2_nav_tools/h1_2_nav_web_gui.py`：在 `arm_teach_panel` 增加独立「离线姿态预览」入口与弹窗，不重用真实 `createArmAction` 或真实点动按钮。新增 `/assets/arm_preview/` 只读固定白名单 GET 路由，禁止路径遍历与任意文件读取。
- 新建 `src/h1_2_nav_tools/assets/arm_preview/`：`editor.js`（内存数据与 UI）、`viewer.js`（模型、镜头及错误处理）、`vendor/`（Three.js 模块及对应 loader/control，保留 MIT 许可证与版本来源）。将 URDF 与下列八个 mesh 原文件通过安装配置纳入对应静态资源，保留相对结构；不可把整个 `meshes/` 目录打包。修改 `src/h1_2_nav_tools/setup.py` 为精确资源清单，保证正常安装而非仅 symlink 工作区可用，路径用安装后的 package share 查找。允许单独准备这些资源的可追溯副本，构建校验原始文件 hash 一致。
- `test/browser/check_arm_preview.mjs` 在独立 UI-only 服务上验证浏览器流程，拦截非同源 HTTP 和写请求，并记录 WebSocket 创建。安装清单、资源哈希和白名单响应通过构建产物及 HTTP 检查核对。
- 任务与计划在阶段完成时更新，生产问题记录按项目规则归档；不触及真实录制文件格式及控制逻辑。

模型资源清单：`src/h1_2_description/h1_2.urdf` 与 `meshes/torso_link.STL`、`right_shoulder_pitch_link.STL`、`right_shoulder_roll_link.STL`、`right_shoulder_yaw_link.STL`、`right_elbow_link.STL`、`right_wrist_roll_link.STL`、`right_wrist_pitch_link.STL`、`wrist_yaw_link.STL`。这八个现有 mesh 合计约 11.5 MB，完整 mesh 目录约 79 MB；包大小与实际安装内容需要构建后复核。只渲染躯干和右臂链，其他 URDF 节点保留解析上下文但不加载其 mesh。

## 步骤与验收

### 1. 资源和数据模型（已完成）

- [x] 固定本地 Three.js 0.170.0 官方发行文件 `three.module.js`、`addons/loaders/STLLoader.js`、`addons/controls/OrbitControls.js` 及其实际依赖、MIT 许可证和来源；检查模块相对导入均指向同源资源，不运行时访问 npm 或 CDN。
- [x] 实现静态白名单：只接受固定 URL 到明确文件映射，拒绝编码后的 `..`、斜杠变体、未知路径和目录，返回正确 MIME；安装资源使用 share 而非运行时依赖源码相对目录。`colcon build --packages-select h1_2_nav_tools` 后以非 symlink 安装路径核对每个文件和 hash，检查无其他 mesh 被复制。
- [x] 从原始 URDF 读取右臂七关节父子关系、origin、axis、lower/upper（右肩 pitch/roll/yaw、肘、腕 roll/pitch/yaw），不手写轴方向替代 URDF；检查与 `src/h1_2_loco_bridge/src/arm_trajectory.hpp` 的 `right_arm_defaults()` 七组限位逐项相等，不符时预览报错、停止编辑。原文件当前限位按顺序为 `[-3.14,1.57]`、`[-3.4,0.38]`、`[-3.01,2.66]`、`[-0.95,3.18]`、`[-2.75,3.01]`、`[-0.4625,0.4625]`、`[-1.27,1.27]` rad；不将其作为真实运动安全证明。
- [x] 定义内存结构 `points = [{id, name, joints: number[7]}]` 与 `current: number[7]`，使用复制避免数组共享；单步 `0.05 rad` 并按读取限位夹取，选中旧点位复制其角度进入 current；记录创建独立快照，名称可编辑，排序移动完整对象。只允许内存操作，刷新或关闭不写文件；界面明确「离线模拟，关闭后不保存」。
- [x] 通过浏览器和安装产物检查覆盖模型初始化、角度拷贝、重命名和排序后的姿态配对、静态白名单和安装资源。

### 2. 3D 窗口与隔离（已完成）

- [x] 页面右栏加入离线入口与弹窗：左点位列表（把手拖拽、名称输入）、中躯干及右臂预览（旋转/缩放）、右七轴正负按钮和记录按钮。切换旧点位仅显示模型；模型未加载、资源缺失、WebGL 不可用或 URDF 校验失败时显示明确错误并禁用记录，不伪装为有效模型。模拟点位只保留当前页面内存，不接真实保存 API。
- [x] viewer 逐层应用 URDF origin 的平移与 RPY、再绕 joint 局部 axis 转动；初始化镜头保留躯干参考，OrbitControls 只改变摄像机。分别测试七轴正负变化、其他轴不变、反向恢复、视角操作不改角度。
- [x] 将预览状态/回调与 `startArmTeach`、`enableArmTeach`、`jogArmTeach`、`createArmAction`、`recordArmActionStep`、持久化及 ROS 接口完全分离；现有真实入口保留，避免把独立离线设计误接入原有实时路径。禁止利用原 UI-only 的 `/api/config` 可写例外来存点位。
- [x] Web 模块、安装脚本及 JavaScript 语法通过；`python3 -m pytest -q test/static/test_h1_2_nav_web_gui.py` 通过 34 项。

### 3. 浏览器与交付（本地通过）

- [x] 在本机以 `--ui-only --host 127.0.0.1 --port 18765 --port-tries 1 --no-single-instance` 启动安装版 Web，用 Chrome 147 和 `node test/browser/check_arm_preview.mjs` 验证。七轴正负、肘部渲染变化、缩放、记录两个不同姿态、改名、拖拽、重新选点、阻断 URDF 后显示错误并禁用记录均通过。没有写请求、WebSocket 或非同源请求。未单独模拟 WebGL 禁用、STL 丢失及 URDF 限位不一致。
- [x] 执行 `git diff --check` 和隔离非 symlink 构建 `colcon --log-base /tmp/h1-arm-fast-log build --base-paths src/h1_2_nav_tools --packages-select h1_2_nav_tools --build-base /tmp/h1-arm-fast-build --install-base /tmp/h1-arm-fast-install`。安装资源 15 项，模型为 1 个 URDF 和 8 个 STL，与源码 SHA256 一致。有效资源返回 200，未列入清单的 mesh 和原样、编码后的上级路径返回 404。

## 自查与风险

设计中的三栏、躯干、七轴、相机、录点/选点/改名/排序、失败和隔离均有对应步骤。首版采用内存暂存：不会宣称持久化，关闭即丢失；这是离线切片的明确行为，不决定未来真实录制的关闭策略。原始 URDF 为全身文件但仅固定加载八个 mesh；STL 加载时间、WebGL 可用性、第三方文件许可证和非 symlink 安装资源路径需实施时验证。未确定真实采集、旧入口变更、IK、碰撞、回放和实机行为不在本计划内。
## 自碰撞和限位补齐（本地通过）

目标是在预览中拒绝会超出 URDF 关节限位或使躯干和右臂网格自碰撞的编辑。原版只处理七轴角度范围；URDF 姿态变换本身不会阻止网格相交。现有 URDF 未搭配 SRDF 自碰撞矩阵，直接相邻连杆按运动链安装关系处理，非相邻连杆使用 URDF 碰撞网格。右腕 yaw 无 collision 定义，补用同一 URDF 的 visual 网格。首版检查范围限于画面中的躯干和右臂。

- [x] 在 viewer 中使用本地 three-mesh-bvh 0.8.3 建立三角网格表面相交查询，按 URDF 碰撞原点和局部关节轴变换，检查非直接相邻连杆及每轴至多 0.025 rad 的插值采样。
- [x] 编辑器拒绝碰撞候选，保留上一个有效姿态并显示相交的连杆；关节停在精确 URDF 限位，录点再次检查当前姿态。
- [x] 2026-11-26 使用前述隔离构建和 `node test/browser/check_arm_preview.mjs` 验证，合规点动、躯干与右肘相交拦截、腕 pitch 停在 +0.4625 rad、点位编辑及故障状态通过，无写请求和 WebSocket。独立查看器复核肩 yaw 从 0.70 向 0.75 rad 的一步被拦截。新构建额外安装 BVH 模块及其许可证，共 17 个预览资源。仅本机验证，PC4 未部署。

模型中部分 STL 并非完全封闭。表面相交加离散采样不能保证覆盖完全包裹或采样点之间的碰撞。当前检查也不包括手指、左臂、下身与外部环境，不能用作全身轨迹或实机安全验证。

## 合并 Web 入口（2026-11-26）

上一轮离线 3D 的实现把预览按钮加在旧面板里，未采用已讨论的浮窗布局，导致点动和录点控件在主页面和浮窗重复。主页面现仅显示手臂状态和「新建任务」。浮窗默认显示离线点位列表、3D 模型和关节调整；展开「实测采集与固定姿势」时隐藏离线编辑区，顶部显示读取关节、启用点动及交还控制。实测路径沿用原有请求与保护。实测进程运行或请求处理中，关闭按钮、Esc 和折叠操作保留交还入口。

隔离安装和本机 UI-only Chrome 通过。浏览器验证主面板无旧控制组、浮窗两种操作区互斥、用模拟运行状态验证关闭及 Esc 拦截，回归离线点位编辑及碰撞限位。现有 Web 静态测试 34 项通过。测试期间无真机请求。

随后根据用户反馈复核实测入口。旧 Web 录制表单把真机关节角另写为 YAML，既不读取也不更新离线点位；固定姿势槽位只服务旧工具。当前任务编辑流程无需两者，因此移除浮窗的实测采集和固定姿势及相关前端启动逻辑。旧服务端 API、终端工具和历史文件保留。已有运行状态才显示交还控制，平时只有新建任务入口。

移除后重新隔离构建，34 项 Web 静态测试和 `node test/browser/check_arm_preview.mjs` 通过。浏览器验证原入口消失、已有会话状态下才显示交还按钮，以及七轴、点位与碰撞限位回归。

## PC4 部署和验证（2026-11-26）

- 发布目录 `/home/unitree/h1_nav2_ros2_ws/releases/arm-preview-20261126-readonly`，独立临时用户服务 `h1-2-arm-offline-preview-20261126.service` active/running，浏览器入口 `http://192.168.123.164:8775/`。运行 UI-only 并在独立启动器拒绝所有 POST。系统 Python 和所需 ROS Python 导入可运行，服务本身无 ROS 节点或控制操作。
- `preview.tar.gz` 本地和远端 SHA256 相同：`0ab669b240ec5e394ceb8a933199a7ead2358675b8837be84b0dd33189a19cb8`。正常页面、JS 和 URDF HTTP 200，空配置 POST HTTP 405。跨有线命令 `H1_ARM_PREVIEW_ORIGIN=http://192.168.123.164:8775 node test/browser/check_arm_preview.mjs` 验证七轴、录点、改名、拖拽、碰撞/限位、资源失败处理及零控制请求。
- 8765 主服务在部署前已因启动脚本 exit 1 进入反复自动重启，暂无可定位根因的日志。部署未修改或重启该服务。回退可在 PC4 执行 `systemctl --user stop h1-2-arm-offline-preview-20261126.service`，发布目录保留；预览未配置开机自启。
