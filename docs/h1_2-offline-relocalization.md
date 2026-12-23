# 离线重定位

## 2026-11-30 21:55 `map` 坐标系没有建立

现象：离线导航的全局代价地图连续报 `body` 到 `map` 超时，原因是 `map` 坐标系不存在。`auto_initial_pose` 随后只重复“初始位姿已发布，定位 TF 仍不可用”。21:56:05 人工停止，停止时 Policy 已在 ArmHold。

已确认：

- 本次加载 `maps/tasks/lanya.json` 的 `START`，地图是 `maps/h1_2_lab.pcd`（521294 点，已载入）。后端是 `global_gicp`。
- `auto_initial_pose` 在 21:55:21.530 到 21:55:23.529 向 `/initialpose` 发布了 5 次，周期 0.5 秒。发满后不再发布，只每 5 秒报警。
- `global_relocalization_node` 日志只有载入地图和结束信号，没有 `Publishing TF map -> camera_init`。`map` 只在该节点 `localized_` 为真后由定时器发布。
- 初始位姿回调在还没有 `/slam_odom` 时直接丢弃，不会建立 `map`。FAST-LIO 把里程计和 `camera_init -> body` 写在同一函数里，而建立局部地图的那一帧会提前返回，不发布里程计。该帧时间是 21:55:21.546，晚于第 1 次初始位姿。此前还有两帧 `No point, skip this scan!`。
- 第 2 到第 5 次初始位姿之后仍没有 `map`，所以重定位节点在这 5 次里都没有同时拿到里程计。成功的后续雷达帧本身不写日志，因此不能从 FAST-LIO 日志断定后面完全没有点云；能确认的是里程计没有在位姿发完前到达重定位节点。
- 离线 launch 默认不启动 Livox。当时 Livox 是 21:35 留下的进程。这次失败不是 GICP 分数差，也不是 `lanya.json` 里 `camera_init` 标签导致；重定位节点不看初始位姿的 `frame_id`。

未做：没有重启导航，没有改发布次数或坐标系。下一次离线启动前需要先看到 `/livox/lidar`、`/livox/imu` 连续有数据，再确认 `/slam_odom` 已经出现。现有逻辑不会在 5 次之后补发 `START`。

## 2026-12-08 21:21 同一现象再次出现

网页日志里 21:21 和 21:24 两次离线启动都加载 `maps/tasks/数字钥匙.json` 的 `START` 和 `maps/h1_2_lab.pcd`。`START` 各发了 5 次后停止。重定位节点只打印载入地图，没有 `Publishing TF map -> camera_init`。代价地图一直报 `map` 不存在。FAST-LIO 在第一次发布前有 `No point, skip this scan!`。用户贴出的 21:25 大段是随后的停止过程：`planner_server` 退出码 -6，以及生命周期节点在上下文已关闭后还发状态切换，都发生在停止之后。

21:27 又启动一次时，第 1 次 `START` 被接受，日志为 `Publishing TF map -> camera_init (score=0.000)`。这是直接采用初始位姿，不是点云配准分数。21:27:33 定位状态稳定 3/3，21:27:36 又变为不稳定。这次没有改发布次数。
