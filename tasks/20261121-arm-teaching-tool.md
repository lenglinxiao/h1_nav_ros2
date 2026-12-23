# Task: 20261121-arm-teaching-tool

- Status: named-action recorder online on PC4 preview and API smoke-tested; arm_sdk output remains untested
- Updated: 2026-11-23 (Asia/Shanghai)
- Owner: current session; files: `src/h1_2_loco_bridge/`, `docs/h1_2-arm-teaching-tool/`, `tasks/`, `SESSION.md`, `CONTEXT.MD`
- Goal: add a terminal tool to record right-arm key poses without starting the automatic grab_pull sequence.
- Scope: explicit enable, bounded one-joint jog, continuous arm target streaming, pose fragment save, orderly weight handback, Web controls and live target/LowState display.
- Non-goals: Dex5 control, automatic config overwrite, PC4 deployment, robot operation.

## Result

- Added `grab_pull_demo --teach`. It starts read-only, requires `enable` before publishing, jogs a single right-arm joint by 0.05 rad through configured velocity-limited interpolation, streams at the configured 50 Hz period, and saves selected commanded targets to a separate YAML fragment.
- Teach mode starts without arm or Dex5 command publishers; explicit `enable` creates only the arm publisher. Startup rejects stale/out-of-limit joint state. Output file must be a new path. `quit`/SIGINT reduce arm_sdk weight while holding the last commanded target; the tool does not retract to a home pose.
- Web GUI adds process start/status/enable/jog/select/save/stop APIs and an operator panel. Starting stays read-only. The server checks stopped navigation/Policy/voice/teaching route and zero discovered `/arm_sdk` publishers before launch, then rechecks before enable and requires explicit exclusive-control and physical-support confirmations. Navigation, Policy, route, voice and gesture starts are rejected while teaching runs. Heartbeat loss sends `quit`; the teaching process performs weight handback.
- Before the later 2026-11-23 UI delivery, PC4 deployment had not been performed. Actual arm tracking, physical support handoff and hardware safety remain unverified.
- 2026-11-23 PC4 deployment: synced teaching sources and missing `arm_trajectory.hpp`, `grab_pull_config.hpp`, and `test_arm_trajectory.cpp`; built `h1_2_loco_bridge` and `h1_2_nav_tools` on PC4. Launched transient user service `h1-2-arm-teach-web-preview.service` on `0.0.0.0:8775` with WebSocket heartbeat `8776`; existing `h1-2-web.service` on 8765 was left running. HTTP page returns 200 and contains the arm-teaching panel; API reports `runtime_profile=pc4`, navigation/policy/teaching all stopped and `/arm_sdk` publishers=0. No `enable`, teach process start, or joint command was sent.
- Usage and hardware prerequisites are in [feature plan](../docs/h1_2-arm-teaching-tool/plan.md).

## Verification

- Command: `source /opt/ros/humble/setup.bash && colcon build --packages-select h1_2_loco_bridge --cmake-args -DUNITREE_SDK2_ROOT=/home/llx/unitree_sdk2`; result: pass; environment: local H1 Nav2 workspace with ROS Humble and Unitree SDK2; evidence: terminal output, no artifact hash saved.
- Command: `source /opt/ros/humble/setup.bash && ctest --test-dir build/h1_2_loco_bridge --output-on-failure`; result: 2/2 tests passed (`test_arm_trajectory`, `test_arm_teach`). Workspace-wide `colcon test-result` includes an older unrelated `h1_2_policy_bridge/node_integration` failure (`policy bridge lock unavailable`); it is not part of this package run.
- Command: `source /opt/ros/humble/setup.bash && colcon build --packages-select h1_2_loco_bridge h1_2_nav_tools --cmake-args -DUNITREE_SDK2_ROOT=/home/llx/unitree_sdk2`; result: pass.
- Command: `grab_pull_demo --help` and `grab_pull_demo --config src/h1_2_loco_bridge/config/grab_pull.yaml --no-play`; result: both passed; the latter only parsed config and did not initialize DDS.
- Command: `python3 -m py_compile src/h1_2_nav_tools/h1_2_nav_tools/h1_2_nav_web_gui.py`; result: pass. The local image lacks `rclpy`, so a live Python Web backend test could not be run.
- Command: extract the embedded `<script>` and run `node --check`; result: pass.
- Command: parse `INDEX_HTML` with `HTMLParser`; result: 116 IDs, no duplicates.
- PC4: `colcon build --base-paths src --packages-select h1_2_loco_bridge h1_2_nav_tools --symlink-install --parallel-workers 2 --cmake-args -DUNITREE_SDK2_ROOT=/home/unitree/unitree_sdk2`; result: pass. Loco tests: 2/2 passed. HTTP page/API return 200; a WebSocket handshake with same-host origin received `{\"type\":\"ready\"}`. No hash saved for installed artifacts.
- Command: `git diff --check`; result: pass.

## Handoff

- User can open `http://192.168.123.164:8775/` for the new panel. Teaching process is not started. Before output, confirm support and exclusive control in person, then start read-only teach, verify actual angles, and explicitly enable only when ready. ROS graph discovery cannot prove unobserved writers or physical support. Do not treat saved command targets as measured positions; compare LowState actual pose and review YAML before updating production config. Existing 8765 GUI remains active and unchanged.

## 2026-11-23 arm_sdk activation crash

- Symptom: after the Web command reached the read-only process (`enable` / `arm_sdk output enabled`), it aborted during DDS/IOX output with `free(): invalid pointer` or a CycloneDDS/IOX assertion, exit code `-6`. The precise native-library root cause is not confirmed.
- Code path identified: enable created the `rt/arm_sdk` publisher dynamically inside a DDS process that had already been running in read-only mode.
- Fix: the Web flow asks the read-only process to quit and waits for normal exit; it performs a fresh `/arm_sdk` publisher discovery; then it starts a new teach process with the publisher created during DDS initialization and a 3-second settling delay before output. The post-exit writer check now receives a callback so it does a fresh graph query instead of reusing the pre-exit snapshot.
- Local verification: `colcon build --packages-select h1_2_loco_bridge h1_2_nav_tools --cmake-args -DUNITREE_SDK2_ROOT=/home/llx/unitree_sdk2` passed; `source /opt/ros/humble/setup.bash && ctest --test-dir build/h1_2_loco_bridge --output-on-failure` passed 2/2; Python compile, embedded JavaScript `node --check`, and `git diff --check` passed.
- Deployment and read-only verification: PC4 built both packages; loco CTest 2/2 passed. Restarted only `h1-2-arm-teach-web-preview.service`. Both `8775` and unchanged `8765` return HTTP 200. Fresh `8775/api/status`: navigation=false, policy=false, arm_teaching=false, `/arm_sdk` publishers=0. No teaching process or joint command was started. The previous failing output path has not been retried; hardware fix remains unverified. Do not enable without current on-site support/exclusive-control checks.

## 2026-11-23 read-only exit crash

- User log: clicking enable caused the server to send `quit` to the read-only process; it printed its final state, then `free(): invalid next size (fast)` and exit `-6`. The server refused output. No evidence of an `/arm_sdk` write in this failed attempt.
- Initial hypothesis was unsafe SDK callback teardown due member destruction order. Explicit idempotent `ArmGesturePlayer::shutdown()` was added and remains useful lifecycle cleanup; however, this alone did not resolve the crash through the Web service.
- Confirmed cause: the Web process inherited ROS Humble `LD_LIBRARY_PATH`; `ldd` then resolved Unitree SDK `libddscxx.so.0` together with ROS `libddsc.so.0`, while direct shell launches without that environment resolved the SDK pair through RUNPATH. This mismatch caused the heap corruption on Web-child teardown.
- Fix: `ProcessManager._start` can now remove inherited environment variables. Both read-only and output arm-teach subprocesses unset `LD_LIBRARY_PATH`, forcing the executable's Unitree SDK RUNPATH to supply matching CycloneDDS libraries.
- PC4 verification: rebuilt `h1_2_nav_tools`, restarted only `h1-2-arm-teach-web-preview.service`, then drove the actual HTTP API through start → select chest → save → show → quit. Exit code was 0 and `/arm_sdk` writers remained empty. Navigation and Policy were stopped; both 8775 and unchanged 8765 returned HTTP 200. No output-enable command or joint command was sent.
- Boundary: Web-managed read-only save/exit now passes. The fresh-process arm_sdk output path still has not been retried; hardware output behavior is unverified.

## 2026-11-23 named action recorder

- Added a named action recording section to the arm-teach panel. Create writes `<workspace>/config/taught_actions/<name>.yaml` immediately and refuses existing filenames/path traversal.
- While arm_teach output is enabled and LowState snapshot is fresh, **记录当前步骤** captures measured 7-joint `actual` angles, step label, duration (0.1–30s), and hand (`open`/`fist`). Each append and undo atomically rewrites the file. **完成动作** closes recording while leaving its YAML in place.
- This feature records an action definition; it does not execute/play it. No arm output enable is needed for feature-level tests.
- Local checks: `h1_2_nav_tools` build, Python compilation, embedded JS syntax, `git diff --check`, and isolated manager-method behavior test for create/append/autosave/undo/finish passed.
- PC4 deployment attempt: source sync succeeded, but the remote system then showed `/usr/bin/python3 -c 'print(1)'` and `colcon build` both segfaulting. The separate 8775 transient service is currently missing/inactive; original 8765 service remains active. Feature is not deployed and no PC4 Web API test has run. No robot action was sent.
- Recovery for user trial: `dpkg -V python3.10-minimal` confirmed PC4 `/usr/bin/python3.10` did not match its package manifest and even `-c 'print(1)'` segfaulted. DNS timed out, so system Python was not replaced. A package-verified same-version Python 3.10.12 binary was copied to `/tmp/python3.10-good`; with the running 8765 process environment it imported `rclpy`, `cv_bridge`, and the GUI. Built `h1_2_nav_tools` via this interpreter and restored only the transient `h1-2-arm-teach-web-preview.service` on 8775/8776. 8775 HTML includes recorder panel; API exposes `/home/unitree/h1_nav2_ros2_ws/config/taught_actions`, reports nav/policy/teaching=false and writers=[]. Smoke-tested action create and expected refusal to record without active teaching; removed smoke YAML and restarted only 8775. 8765 remains HTTP 200. No arm-teach process or robot command was started. The temporary `/tmp` interpreter may disappear on cleanup/reboot, so this workaround is not a permanent OS repair.
