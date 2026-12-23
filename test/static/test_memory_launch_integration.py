from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
BRINGUP = ROOT / "src" / "h1_2_slam_bringup" / "launch"
RUNNER = ROOT / "src" / "h1_2_nav_tools" / "h1_2_nav_tools" / "memory_route_runner.py"


def read(path):
    return path.read_text(encoding="utf-8")


def test_offline_navigation_launch_starts_memory_nodes_in_map_frame():
    source = read(BRINGUP / "h1_2_nav2_navigation.launch.py")

    assert 'DeclareLaunchArgument("memory_points_file"' in source
    assert 'DeclareLaunchArgument("memory_route"' in source
    assert 'executable="memory_point_manager"' in source
    assert 'executable="memory_route_runner"' in source
    assert '"odom_topic": LaunchConfiguration("input_odom_topic")' in source
    assert '"target_frame": "map"' in source
    assert '"route_names": LaunchConfiguration("memory_route")' in source


def test_checked_in_demo_memory_points_are_in_offline_map_frame():
    points = read(ROOT / "maps" / "memory_points.json")

    assert '"frame_id": "map"' in points
    assert '"frame_id": "camera_init"' not in points



def test_online_navigation_launch_stores_memory_points_in_configured_frame():
    source = read(BRINGUP / "h1_2_nav2_camera_init_navigation.launch.py")

    assert 'DeclareLaunchArgument("memory_points_file"' in source
    assert 'DeclareLaunchArgument("memory_route"' in source
    assert 'executable="memory_point_manager"' in source
    assert 'executable="memory_route_runner"' in source
    assert '"odom_topic": LaunchConfiguration("odom_topic")' in source
    assert '"target_frame": LaunchConfiguration("global_frame")' in source
    assert '"route_names": LaunchConfiguration("memory_route")' in source
    assert "priority_cmd_topic" not in source


def test_route_runner_accepts_comma_separated_launch_route():
    source = read(RUNNER)

    assert "def parse_route_names" in source
    assert 'value.split(",")' in source
    assert "self.parse_route_names" in source


def test_offline_navigation_starts_loco_ros_shim_for_cmd_vel_nav():
    launch = (ROOT / "src" / "h1_2_slam_bringup" / "launch" / "h1_2_nav2_navigation.launch.py").read_text(encoding="utf-8")
    smoother = read(ROOT / "src" / "h1_2_nav_tools" / "h1_2_nav_tools" / "velocity_smoother_ema.py")

    assert '"raw_cmd_topic": "/cmd_vel"' in launch
    assert '"cmd_topic": "/cmd_vel_final"' in launch
    assert '"cmd_topic": "/cmd_vel_nav"' not in launch
    assert "priority_cmd_topic" not in launch
    assert "priority_cmd_topic" not in read(BRINGUP / "h1_2_nav2_slam_navigation.launch.py")
    assert 'DeclareLaunchArgument("min_linear_speed", default_value="0.0")' in launch
    assert "effective_min_linear_speed = PythonExpression" in launch
    assert "endswith('nav2_h1_2_rpp.yaml')" in launch
    assert '"min_linear_speed": ParameterValue(effective_min_linear_speed, value_type=float)' in launch
    assert '"min_linear_speed_max_angular": 0.12' in launch
    assert 'self.declare_parameter("min_linear_speed", 0.0)' in smoother
    assert 'self.declare_parameter("min_linear_speed_max_angular", 0.12)' in smoother
    assert "self.min_linear_speed = max(0.0" in smoother
    assert "abs(sw) <= self.min_linear_speed_max_angular" in smoother
    assert 'self.declare_parameter("priority_cmd_topic", "")' in smoother
    assert "if priority_topic:\n            self.create_subscription(Twist, priority_topic," in smoother
    assert "def priority_twist_callback" in smoother
    assert '"start_ros_shim": "true"' in launch
    assert '"auto_start": LaunchConfiguration("auto_start_loco")' in launch


def test_offline_navigation_requires_stable_fresh_localization_before_route_start():
    launch = read(BRINGUP / "h1_2_nav2_navigation.launch.py")
    runner = read(RUNNER)

    assert 'DeclareLaunchArgument("required_stable_samples", default_value="3")' in launch
    assert '"localization_status_topic": "/icp_localization/status"' in launch
    assert '"max_localization_score": ParameterValue(' in launch
    assert '"required_stable_samples": ParameterValue(' in launch
    assert "LocalizationStatus" in runner
    assert "def localization_status_callback" in runner
    assert "def localization_ready" in runner
    assert "required_tf_max_age_sec" in runner


def test_humble_behavior_server_does_not_fall_back_to_missing_odom_frame():
    for name in ("nav2_h1_2.yaml", "nav2_h1_2_rpp.yaml", "nav2_h1_2_camera_init.yaml"):
        params = read(ROOT / "src" / "h1_2_nav_tools" / "config" / name)

        assert "\nbehavior_server:" in params
        assert "\nrecoveries_server:" not in params
        assert 'plugin: "nav2_behaviors/Spin"' in params
        assert 'plugin: "nav2_behaviors/BackUp"' in params
        assert "global_frame: camera_init" in params


def test_humble_velocity_smoother_has_bounded_open_loop_stop_timeout():
    for name in ("nav2_h1_2.yaml", "nav2_h1_2_rpp.yaml", "nav2_h1_2_camera_init.yaml"):
        params = read(ROOT / "src" / "h1_2_nav_tools" / "config" / name)

        assert "\nvelocity_smoother:" in params
        assert 'feedback: "OPEN_LOOP"' in params
        assert "velocity_timeout: 0.3" in params


def test_offline_navigation_wires_gesture_service_to_loco_bridge():
    launch = read(BRINGUP / "h1_2_nav2_navigation.launch.py")
    bridge_launch = read(ROOT / "src" / "h1_2_loco_bridge" / "launch" / "h1_2_loco_bridge.launch.py")
    daemon = read(ROOT / "src" / "h1_2_loco_bridge" / "src" / "h1_2_loco_udp_daemon.cpp")
    cmake = read(ROOT / "src" / "h1_2_loco_bridge" / "CMakeLists.txt")

    assert 'DeclareLaunchArgument("gesture_service_name"' in launch
    assert '"gesture_service_name": LaunchConfiguration("gesture_service_name")' in launch
    assert '"shake_hand_duration": LaunchConfiguration("shake_hand_duration")' in launch
    assert 'executable="gesture_to_h1_2_loco"' in bridge_launch
    assert "--shake-hand-duration" in bridge_launch
    assert "client.WaveHand()" in daemon
    assert "client.ShakeHand(0)" in daemon
    assert "client.ShakeHand(1)" in daemon
    assert "client.LowStand()" in daemon
    assert "client.HighStand()" in daemon
    assert 'name == "reach_hand"' in daemon
    assert 'name == "onnx_armhold"' in daemon
    assert "onnx_armhold_segments" in daemon
    assert 'name == "retract_hand"' in daemon
    assert "client.SetTaskId(task_id)" in daemon
    assert "gesture_to_h1_2_loco" in cmake


def test_offline_memory_point_manager_saves_from_raw_slam_odom_not_yaw_offset_odom():
    source = read(BRINGUP / "h1_2_nav2_navigation.launch.py")

    manager_index = source.index('executable="memory_point_manager"')
    manager_block = source[manager_index: source.index('executable="memory_point_markers"')]
    assert '"odom_topic": LaunchConfiguration("input_odom_topic")' in manager_block
    assert '"odom_topic": LaunchConfiguration("output_odom_topic")' not in manager_block
