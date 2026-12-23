from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / "src" / "h1_2_nav_tools"
WEB_GUI = TOOLS / "h1_2_nav_tools" / "h1_2_nav_web_gui.py"
POLICY_WEB_CLIENT = TOOLS / "h1_2_nav_tools" / "policy_web_client.py"
CAMERA_STREAM = TOOLS / "h1_2_nav_tools" / "camera_stream.py"
RUN_SCRIPT = ROOT / "run_ai_slam_nav.sh"
CYCLONEDDS_CONFIG = ROOT / "config" / "cyclonedds_enp45s0.xml"


def test_h1_2_nav_web_gui_console_script_is_registered():
    setup = (TOOLS / "setup.py").read_text(encoding="utf-8")

    assert "h1_2_nav_web_gui = h1_2_nav_tools.h1_2_nav_web_gui:main" in setup


def test_h1_2_nav_web_gui_serves_localhost_console():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "ThreadingHTTPServer" in source
    assert "127.0.0.1" in source
    assert "8765" in source
    assert "bind_http_server" in source
    assert "EADDRINUSE" in source
    assert "--port-tries" in source
    assert "INDEX_HTML" in source


def test_h1_2_nav_web_gui_supports_ui_only_without_initializing_ros():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert 'parser.add_argument(\n        "--ui-only"' in source
    assert "class UiOnlyRosBridge:" in source
    assert "bridge_type = UiOnlyRosBridge if self.ui_only else RosServiceBridge" in source
    assert "WebGuiApp(workspace_root, ui_only=args.ui_only)" in source
    assert 'config["ui_only"] = self.ui_only' in source

    ui_only_bridge = source[source.index("class UiOnlyRosBridge:"):source.index("class ProcessManager:")]
    assert "rclpy.init" not in ui_only_bridge
    assert "Node(" not in ui_only_bridge
    assert "UI-only 模式：未连接 ROS" in ui_only_bridge


def test_h1_2_nav_web_gui_blocks_controls_in_ui_only_mode():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert 'if self.app.ui_only and parsed.path != "/api/config":' in source
    assert "blocked control request" in source
    assert "控制操作未执行" in source
    assert "UI ONLY · 未连接 ROS" in source
    assert 'document.body.classList.toggle("ui-only", config.ui_only === true)' in source


def test_h1_2_nav_web_gui_uses_yinwang_team_logo():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "引望" in source
    assert "工具装备团队" in source
    assert "logo-rule" in source
    assert "logo-sub" in source
    assert "H1-2 Navigation Console" not in source
    assert "Online/offline modes" not in source


def test_h1_2_nav_web_gui_has_robot_status_overview():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "/assets/h1_2_status.png" in source
    assert 'id="robot_status_image"' in source
    assert 'id="cruise_ready_card"' in source
    assert 'id="cruise_ready_text"' in source
    assert 'id="motion_state_card"' in source
    assert 'id="motion_state"' in source
    assert "可开始巡航" in source
    assert "不可开始巡航" in source
    assert "当前运动状态" in source
    assert "系统运行状态" in source
    assert 'id="battery_ring"' in source
    assert 'id="battery_percent"' in source
    assert 'id="battery_voltage"' in source
    assert 'id="battery_temperature"' in source
    assert 'id="battery_charge_state"' in source
    assert 'id="battery_cycles"' in source
    assert "data.battery" in source
    assert "def _send_file" in source


def test_navigation_columns_keep_visible_independent_scrollbars_on_narrow_views():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert ".left-rail, .center-stage, .right-rail" in source
    assert "overflow-y: scroll;" in source
    assert "scrollbar-gutter: stable;" in source
    assert ".left-rail > .panel > .body::-webkit-scrollbar-thumb" in source
    assert ".left-rail > .panel > .body { flex: 1 1 auto; min-height: 0; overflow-x: hidden; overflow-y: scroll; }" in source
    assert ".route-panel .body { flex: 1 1 auto; min-height: 0; overflow-x: hidden; overflow-y: scroll; }" in source
    assert ".left-rail > .panel { display: flex; flex-direction: column; height: 100%; min-height: 0; }" in source
    assert ".right-rail { display: block; }" in source
    assert ".left-rail, .center-stage { height: auto; max-height: 70vh; min-height: 0; overflow: hidden; }" in source
    assert ".right-rail { height: auto; max-height: 70vh; min-height: 0; overflow-x: hidden; overflow-y: scroll; }" in source
    assert "grid-template-rows: 108px minmax(220px, 1fr) minmax(140px, 26vh);" in source


def test_h1_2_nav_web_gui_enforces_single_instance_by_default():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "find_existing_web_gui_pids" in source
    assert "stop_existing_web_guis" in source
    assert "ancestor_pids" in source
    assert "protected_pids" in source
    assert "--no-single-instance" in source
    assert "SIGTERM" in source
    assert "SIGKILL" in source
    assert "fcntl.flock" in source


def test_h1_2_nav_web_gui_has_backend_heartbeat_and_pc4_profile_gates():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert '"/api/heartbeat"' in source
    assert "H1_2_WEB_HEARTBEAT_TIMEOUT_SEC" in source
    assert "HEARTBEAT_TIMEOUT_SEC" in source
    assert "def _watch_heartbeat(self):" in source
    assert "browser heartbeat timeout" in source
    assert "stop_process.wait(timeout=25.0)" in source
    assert 'navigation.get("motion_backend", self.motion_backend)' in source
    assert "__import__(\"time\")" not in source
    assert 'os.environ.get("H1_2_RUNTIME_PROFILE", "local")' in source
    assert "请在 AI PC 本地启动 RViz" in source
    assert "PC4 第一阶段未启用相机、语音或视觉功能" in source


def test_h1_2_nav_web_gui_manages_navigation_and_rviz_processes():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "run_ai_slam_nav.sh" in source
    assert "stop_ai_slam_nav.sh" in source
    assert "h1_2_nav2_rviz.launch.py" in source
    assert "mode:={rviz_mode}" in source
    assert "rviz_mode" in source
    assert "跟随 Run Mode" in source
    assert "点位与动作编排" in source
    assert 'id="routeBody"' in source
    assert "RViz 监控大屏" not in source
    assert 'id="rviz_embed_frame"' not in source
    assert "function loadRvizEmbed()" not in source
    assert 'id="native_rviz_button"' in source
    assert "打开原生 RViz" in source
    assert "function openNativeRviz()" in source
    assert "async function stopAll()" in source
    assert 'if (result.success) await closeNativeRviz();' in source
    assert 'window.location.href = "h1-rviz://close"' in source
    assert 'postAction("/api/rviz/open", true)' in source
    assert 'h1-rviz://close' in source
    assert 'if result.get("success"):' in source
    assert 'function closeNativeRviz()' in source
    assert "subprocess.Popen" in source
    assert "voice_process" in source
    assert "voice_bridge_process" not in source
    assert '"h1_2_voice_control", "h1_2_voice_control.launch.py"' in source
    assert "h1_2_voice_action_bridge.launch.py" not in source
    assert "voice_remote_host" in source
    assert "Voice SSH" in source
    assert "ssh" in source


def test_h1_2_nav_web_gui_exposes_startup_motion_backend_selection():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert '"motion_backend": "unitree"' in source
    assert 'id="motion_backend"' in source
    assert 'value="unitree">Unitree' in source
    assert 'value="policy">ONNX Policy' in source
    assert 'motion_backend: $("motion_backend").value' in source
    assert 'backend.disabled = mode !== "online" && mode !== "navigation"' in source
    assert 'motion_backend == "policy" and mode not in ("online", "navigation")' in source


def test_h1_2_nav_web_gui_uses_ros_services():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "StartRoute" in source
    assert "StopRoute" in source
    assert "RouteStatus" in source
    assert "ExecuteGesture" in source
    assert "start_memory_route" in source
    assert "stop_memory_route" in source
    assert "memory_route_status" in source
    assert "start_teaching_route" in source
    assert "stop_teaching_route" in source
    assert "teaching_route_status" in source
    assert "start_teaching_path_recording" in source
    assert "stop_and_save_teaching_path" in source
    assert "/h1_2_loco/execute_gesture" in source
    assert '"onnx_armhold"' in source
    assert "ONNX 举手" in source
    assert "function formatGestureResult(name, result)" in source
    assert 'Object.prototype.hasOwnProperty.call(result, "sdk_ret")' in source
    assert "sdk_ret=${result.sdk_ret}" in source


def test_grab_pull_uses_sdk_gesture_service_and_waits_for_arm_return():
    source = WEB_GUI.read_text(encoding="utf-8")
    bridge = source.split("def execute_gesture(self, name):", 1)[1].split("def configure_camera", 1)[0]
    assert '"grab_pull"' in bridge.split("unsupported gesture", 1)[0]
    assert '"grab_pull": 26.0' in bridge
    api = source.split('elif parsed.path == "/api/gesture":', 1)[1].split("elif parsed.path", 1)[0]
    assert 'gesture_name in ("grab_pull", "onnx_armhold")' in api
    assert 'get("policy_bridge", {}).get("running")' in api
    assert "gesture('grab_pull', this)" in source
    route = source.split('if (point.name !== "START" && $("motion_backend").value === "unitree")', 1)[1]
    assert 'options.push(["grab_pull"' in route.split("}", 1)[0]


def test_h1_2_nav_web_gui_exposes_expected_api_routes():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "/api/navigation/start" in source
    assert '"/api/policy/start"' in source
    assert 'elif parsed.path == "/api/policy/start"' in source
    assert '"policy_bridge": self._policy_bridge_state()' in source
    assert 'def start_policy_control(self, payload):' in source
    assert 'if not policy.get("available") or not policy.get("control_ready")' in source
    assert 'async function startPolicyNavigationStack()' in source
    assert 'id="policy_step_navigation"' in source
    assert 'id="policy_overview_cruise"' in source
    assert '"/api/policy/control"' in source
    assert 'id="start_policy_mode_button"' in source
    assert 'id="policy_overview_stack"' in source
    assert 'id="policy_overview_control"' in source
    assert 'id="policy_overview_route"' in source
    assert 'class="policy-wizard-section-title">准备进度' in source
    assert 'class="panel policy-control-panel"' in source
    assert 'id="policy_wizard_modal"' in source
    assert 'id="policy_wizard_next"' in source
    assert 'id="policy_retry_status"' in source
    assert 'id="policy_cancel_startup"' in source
    assert '"/api/policy/cancel_startup"' in source
    assert "def cancel_policy_startup(self):" in source
    assert 'policy.get("mode") != "Passive"' in source
    assert 'policy.get("authorized") is not False' in source
    assert 'policy.get("publisher_present") is not False' in source
    assert 'route.get("state") != "idle"' in source
    assert "os.killpg(pid, signal.SIGINT)" in source
    assert "self.processes.nav_process.kill()" in source
    assert "function startPolicyWizard()" in source
    assert "function policyWizardNext()" in source
    assert "function policyControlStep(step)" in source
    assert 'id="confirm_policy_writer"' in source
    assert 'id="confirm_policy_writer" type="checkbox"><span>' in source
    assert '.policy-wizard-preflight input[type="checkbox"], #confirm_upright_label input[type="checkbox"] { width: 18px; min-width: 18px; height: 18px;' in source
    assert '.policy-wizard-modal { width: calc(100vw - 24px); max-width: 520px; min-width: 0; max-height: calc(100dvh - 24px); overflow-x: hidden; overflow-y: auto;' in source
    assert 'confirm_lowcmd_handoff' in source
    assert "policy_control_command(step)" in source
    assert "选择 ONNX 只是选择后端" in source
    assert "启动 ONNX 模式" in source
    assert "启动 ONNX 只会启动控制桥" in source
    assert "完成 ArmHold 后再启动导航栈" in source
    assert "rmw_fastrtps_cpp" in source
    assert "/api/navigation/stop_all" in source
    assert "/api/rviz/open" in source
    assert "/api/rviz/close" in source
    assert "/api/route/start" in source
    assert "/api/route/stop" in source
    assert "/api/teaching_route/process/start" in source
    assert "/api/teaching_route/process/stop" in source
    assert "/api/teaching_route/start" in source
    assert "/api/teaching_route/stop" in source
    assert "/api/teaching_record/process/start" in source
    assert "/api/teaching_record/process/stop" in source
    assert "/api/teaching_record/start" in source
    assert "/api/teaching_record/stop_save" in source
    assert "/api/gesture" in source
    assert "/api/voice/start" in source
    assert "/api/voice/stop" in source
    assert "/api/logs" in source
    assert "/api/camera/status" in source
    assert "/api/camera/reconnect" in source
    assert "/api/camera/rgb.mjpg" in source
    assert "/api/camera/depth.mjpg" in source
    assert "/api/vision/status" in source
    assert "/api/vision/start" in source
    assert "/api/vision/stop" in source
    assert "/api/vision/annotated.mjpg" in source


def test_h1_2_nav_web_gui_subscribes_to_configurable_realsense_topics():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "/camera/camera/color/image_raw" in source
    assert "/camera/camera/aligned_depth_to_color/image_raw" in source
    assert "/camera/camera/color/camera_info" in source
    assert "camera_rgb_topic" in source
    assert "camera_depth_topic" in source
    assert "camera_info_topic" in source
    assert "QoSReliabilityPolicy.BEST_EFFORT" in source
    assert "QoSHistoryPolicy.KEEP_LAST" in source
    assert "depth=1" in source
    assert "create_subscription" in source
    assert "destroy_subscription" in source


def test_h1_2_nav_web_gui_keeps_camera_processing_off_until_requested():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert '"camera_preview_enabled": False' in source
    assert "self.camera_preview_enabled = False" in source
    assert "def start_camera_preview" in source
    assert "def stop_camera_preview" in source
    assert '"/api/camera/start"' in source
    assert '"/api/camera/stop"' in source
    assert 'if not self.camera_preview_enabled:' in source


def test_h1_2_nav_web_gui_has_task_editor_without_camera_panels():
    source = WEB_GUI.read_text(encoding="utf-8")
    html = source[source.index("INDEX_HTML ="):]
    for removed in ('id="camera_rgb"', 'id="camera_depth"', 'id="camera_rgb_topic"',
                    'id="vision_annotated"', 'Camera Preview', 'Camera / Vision Control',
                    'refreshCameraStatus', 'refreshVisionStatus', '/api/camera/', '/api/vision/'):
        assert removed not in html
    assert 'id="task_select"' in html
    assert html.index('class="left-rail') < html.index('>设置<') < html.index('class="center-stage')
    assert html.index('class="center-stage') < html.index('id="task_select"') < html.index('class="right-rail')
    assert html.index('class="right-rail') < html.index('>主控制<')


def test_h1_2_nav_web_gui_manages_remote_yolo_without_stopping_camera():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "vision_process" in source
    assert "vision_remote_host" in source
    assert "vision_workspace" in source
    assert "vision_ros_setup" in source
    assert "vision_annotated_topic" in source
    assert "ros2 launch h1_2_vision yolo_detector.launch.py" in source
    assert "pkill -f 'yolo_detector.launch.py|h1_2_vision/yolo_detector|h1_2_vision.*yolo_detector'" in source
    assert "realsense2_camera" not in source[source.index("def _vision_stop_command"):source.index("def open_rviz")]


def test_camera_stream_helpers_are_kept_ros_independent():
    source = CAMERA_STREAM.read_text(encoding="utf-8")

    assert "def encode_rgb_jpeg" in source
    assert "def encode_depth_jpeg" in source
    assert "class CameraFrameStore" in source
    assert "import rclpy" not in source
    assert "from sensor_msgs" not in source


def test_h1_2_nav_tools_declares_camera_preview_dependencies():
    package_xml = (TOOLS / "package.xml").read_text(encoding="utf-8")

    assert "<exec_depend>cv_bridge</exec_depend>" in package_xml
    assert "<exec_depend>python3-opencv</exec_depend>" in package_xml
    assert "<exec_depend>python3-numpy</exec_depend>" in package_xml


def test_h1_2_nav_web_gui_can_start_voice_control_on_robot_over_ssh():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "H1_2_VOICE_REMOTE" in source
    assert "H1_2_VOICE_WORKSPACE" in source
    assert "H1_2_VOICE_ROS_SETUP" in source
    assert "def normalize_ssh_target" in source
    assert "def normalize_voice_workspace" in source
    assert "def quote_remote_path" in source
    assert 'text.startswith("ssh ")' in source
    assert "def _voice_start_command" in source
    assert "def _voice_stop_command" in source
    assert "bash -lc" in source
    assert '"~/h1_nav2_ros2_ws", "/home/unitree/h1_nav2_ros2_ws"' in source
    assert '"~/ros2_ws"' in source
    assert "cd {quote_remote_path(workspace)}" in source
    assert "pkill -f 'h1_2_voice_control.launch.py|h1_2_voice_control'" in source
    assert "ros2 launch h1_2_voice_control h1_2_voice_control.launch.py" in source


def test_h1_2_nav_web_gui_filters_polling_get_requests_from_log():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert 'if source == "http":' in source
    assert "def log_message(self, fmt, *args):\n        return" in source
    assert 'if (entry.source === "http") continue;' in source


def test_h1_2_nav_web_gui_does_not_force_log_autoscroll_during_selection():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "logsAutoFollow" in source
    assert "logsSelecting" in source
    assert "logsHasSelection" in source
    assert "setupLogScrollLock" in source
    assert "followLogsIfAllowed(shouldFollow)" in source


def test_h1_2_nav_web_gui_supports_online_offline_and_save_modes():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "run_mode" in source
    assert 'value="online"' in source
    assert 'value="navigation"' in source
    assert "save_map" in source
    assert "save_pcd_map" in source
    assert "map_prefix" in source
    assert "pcd_prefix" in source


def test_h1_2_nav_web_gui_defaults_to_manual_offline_route_start():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert '"auto_start_route": False' in source
    assert "payload.get('auto_start_route', False)" in source
    assert 'config.auto_start_route === true' in source


def test_h1_2_nav_web_gui_exposes_teaching_route_controls():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert '"teaching_path_file"' in source
    assert '"teaching_events_file"' in source
    assert '"teaching_loop": True' in source
    assert '"nav2_params_file": str(' in source
    assert '"nav2_h1_2_rpp.yaml"' in source
    assert 'if not str(config.get("nav2_params_file", "")).strip()' in source
    assert 'id="nav2_params_file"' in source
    assert "params_file=" in source
    assert 'id="teaching_path_file"' in source
    assert 'id="teaching_events_file"' in source
    assert "record_teaching_path.launch.py" in source
    assert "path_topic:=/teaching_route_path" in source
    assert "interactive_console:=false" in source
    assert 'id="teaching_loop"' in source
    assert "启动示教节点" not in source
    assert "停止示教节点" not in source
    assert "startTeachingRoute" in source
    assert "def start_teaching_recording(self, payload):" in source
    assert "self.processes.start_teaching_record_runner(payload)" in source
    assert "teaching_record_service_available" in source
    assert "start_teaching_route_button" in source
    assert 'body: JSON.stringify(payload())' in source
    assert "def start_teaching_route(self, payload):" in source
    assert "self.processes.start_teaching_route_runner(payload)" in source
    assert "teaching_route_service_available" in source
    assert "start_teaching_route service" in source
    assert "teaching_route_runner.launch.py" in source
    assert "teaching_route_process" in source
    assert "processes.teaching_route" in source
    assert "data.teaching_route" in source


def test_h1_2_nav_web_gui_keeps_start_out_of_navigation_route():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "def normalize_memory_route" in source
    assert 'name != "START"' in source
    assert 'config["memory_route"] = normalize_memory_route' in source
    assert "memory_route={normalize_memory_route" in source
    assert 'check.disabled = point.name === "START"' in source
    assert 'if (name === "START") return;' in source


def test_h1_2_nav_web_gui_migrates_legacy_automatic_route_config():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert 'CONFIG_WORKFLOW_VERSION = 2' in source
    assert 'saved.get("workflow_version", 1) < CONFIG_WORKFLOW_VERSION' in source
    assert 'saved["auto_start_route"] = False' in source
    assert 'config["workflow_version"] = CONFIG_WORKFLOW_VERSION' in source


def test_h1_2_nav_web_gui_gates_route_start_on_stable_localization():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "LocalizationStatus" in source
    assert '"/icp_localization/status"' in source
    assert "LOCALIZATION_REQUIRED_STABLE_SAMPLES = 5" in source
    assert "LOCALIZATION_MAX_SCORE = 0.15" in source
    assert '"manual initial pose accepted"' in source
    assert "localization_status" in source
    assert "定位稳定，可开始巡航" in source
    assert "定位未稳定" in source
    assert 'id="cruise_ready_card"' in source
    assert 'cruiseReadyCard.className = "status-metric " + (localization.ready ? "ready" : "waiting")' in source
    assert 'id="motion_state_card"' in source
    assert '"status-metric motion "' in source
    assert 'id="start_route_button"' in source
    assert "startRoute()" in source
    assert "startButton.disabled = !localization.ready" in source
    assert "LOCALIZATION_STATUS_TIMEOUT_SEC = 10.0" in source
    assert "LOCALIZATION_TF_TARGET_FRAME = \"map\"" in source
    assert "LOCALIZATION_TF_SOURCE_FRAME = \"camera_init\"" in source
    assert "def localization_tf_available" in source
    assert "定位状态正常，但 TF 未发布" in source
    assert "TransformListener(self.tf_buffer, self.node, spin_thread=False)" in source
    assert "start_teaching_record_button" not in source
    assert "startTeachingRecordButton" not in source


def test_h1_2_nav_web_gui_uses_online_camera_init_pose_readiness_and_frame_guard():
    source = WEB_GUI.read_text(encoding="utf-8")
    policy_client = POLICY_WEB_CLIENT.read_text(encoding="utf-8")

    assert 'def localization_status(self, online_camera_init=False, *, include_pose=False)' in source
    assert 'lookup_transform(\n                    "camera_init", "body"' in source
    assert 'online_camera_init = navigation.get("running") and navigation.get("run_mode") == "online"' in source
    assert 'online_camera_init=online_camera_init' in source
    assert 'expected_frame = "camera_init" if online_camera_init else "map"' in source
    assert 'point_frame != expected_frame' in source
    assert 'data["frame_id"] = "map" if pose_frame in {"map", "camera_init"} else pose_frame' in source
    assert '{existing_frame, pose_frame} <= {"map", "camera_init"}' in source
    assert '"run_mode": self.run_mode' in source
    assert '"policy_status": "/h1_2_policy_node/status"' in policy_client
    assert '"route_start"' in policy_client
    assert '"localization"' in policy_client
    assert 'fields.get("navigation_ready") == "true"' in source
    assert 'latestStatus.policy_control?.ready === true' in source
    assert '"● ONNX 未就绪"' in source
    assert 'if (!loaded && navigation.external)' in source
    assert '可将所选任务提交到此实例' in source


def test_h1_2_nav_web_gui_uses_cli_ros_dds_environment_before_rclpy_init():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "def configure_ros_environment" in source
    assert 'os.environ["ROS_LOCALHOST_ONLY"] = "0"' in source
    assert 'os.environ.setdefault("ROS_DOMAIN_ID", "0")' in source
    assert 'os.environ.get("H1_2_RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")' in source
    assert '"rmw_cyclonedds_cpp", "rmw_fastrtps_cpp"' in source
    assert 'Node(os.environ.get("H1_2_WEB_NODE_NAME", "h1_2_nav_web_gui"))' in source
    assert '"cyclonedds_auto.xml"' in source
    assert 'os.environ["CYCLONEDDS_URI"] = f"file://{dds_config}"' in source
    assert 'os.environ.pop("CYCLONEDDS_URI", None)' in source
    assert 'os.environ.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)' in source
    assert source.index("configure_ros_environment()") < source.index("rclpy.init(args=None)")


def test_h1_2_nav_web_gui_detects_owned_external_navigation_process():
    source = WEB_GUI.read_text(encoding="utf-8")

    assert "def _external_navigation(self)" in source
    assert 'Path("/tmp/h1_2_ai_slam_nav.pid")' in source
    assert 'Path("/tmp/h1_2_ai_slam_nav.backend")' in source
    assert "replace(bytes((0,)), b\" \")" in source
    assert "os.getsid(pid) != pid or os.getpgid(pid) != pid" in source


def test_cyclonedds_config_keeps_the_interface_selectable_without_an_ip_address():
    config = (ROOT / "config" / "cyclonedds_auto.xml").read_text(encoding="utf-8")

    assert "<AllowMulticast>spdp</AllowMulticast>" in config
    assert "192.168.123.90" not in config


def test_run_script_still_exposes_online_and_offline_modes():
    script = RUN_SCRIPT.read_text(encoding="utf-8")

    assert "mode=online" in script
    assert 'motion_backend=*)' in script
    assert '"${MOTION_BACKEND}" == "policy" && "${MODE}" != "navigation" && "${MODE}" != "online"' in script
    assert '"motion_backend:=${MOTION_BACKEND}"' in script
    assert "mode=navigation" in script
    assert "mode=policy_bridge_only" in script
    assert '"start_at_first_route_point:=$( [[ "${MOTION_BACKEND}" == "policy" ]] && echo false' in script
    assert "mode=save_map" in script
    assert "mode=save_pcd_map" in script
    assert "policy_bridge.launch.py" in script
    assert 'POLICY_MODEL_PATH="${H1_2_POLICY_MODEL_PATH:-${WORKSPACE_DIR%%/releases/*}/models/h1_2_armhold/policy.onnx}"' in script
    assert 'model_path:="${POLICY_MODEL_PATH}"' in script
    assert 'Policy model is not readable:' in script
    assert "cmd_vel_topic:=/cmd_vel_final" in script
    assert "cmd_vel_topic:=/cmd_vel_final max_linear_speed:=0.20 max_lateral_speed:=0.15 max_angular_speed:=0.25" in script
    assert script.count('"max_angular_speed:=$( [[ "${MOTION_BACKEND}" == "policy" ]] && echo 0.25 || echo 0.50 )"') == 2
    assert script.count('"max_linear_speed:=$( [[ "${MOTION_BACKEND}" == "policy" ]] && echo 0.20 || echo 0.12 )"') == 2
    assert "stop_policy_bridge=true" in script
    assert "params_file=*" in script
    assert '"params_file:=${NAV2_PARAMS_FILE}"' in script
    assert 'H1_2_DDS_CONFIG:-${WORKSPACE_DIR}/config/cyclonedds_auto.xml' in script
    assert script.count('if [[ -n "${NETWORK_INTERFACE}" ]]') == 2
    assert script.count('+=("network_interface:=${NETWORK_INTERFACE}")') == 2
    assert 'export CYCLONEDDS_URI="file://${CYCLONEDDS_CONFIG}"' in script
    assert 'unset CYCLONEDDS_URI' in script


def test_h1_2_nav_web_gui_does_not_pass_launch_only_min_speed_to_script():
    source = WEB_GUI.read_text(encoding="utf-8")

    navigation_args = source[source.index("def navigation_args"):source.index("class RequestHandler")]
    assert "params_file={mode_params_path(params_file)}" in navigation_args
    assert 'path.name in ("nav2_h1_2.yaml", "nav2_h1_2_rpp.yaml")' in navigation_args
    assert 'path.with_name("nav2_h1_2_camera_init.yaml")' in navigation_args
    assert 'path.name in ("nav2_h1_2.yaml", "nav2_h1_2_camera_init.yaml")' in navigation_args
    assert 'path.with_name("nav2_h1_2_rpp.yaml")' in navigation_args
    assert "min_linear_speed=0.10" not in navigation_args
