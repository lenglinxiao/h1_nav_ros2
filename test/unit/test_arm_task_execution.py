"""Exercise execution admission using a fake process; never connects to ROS."""
import ast
import contextlib
import json
import os
import pytest
import re
from pathlib import Path
import sys
import threading
import time
import types

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/h1_2_nav_tools"))
from h1_2_nav_tools.arm_action_tasks import ArmActionError, HAND_SIDES, hand_sides
from h1_2_nav_tools.arm_preview_sync import TeachFeedback, teach_launch_args


@pytest.fixture
def execution(monkeypatch):
    source = (Path(__file__).resolve().parents[2] / "src/h1_2_nav_tools/h1_2_nav_tools/h1_2_nav_web_gui.py").read_text()
    cls = next(node for node in ast.parse(source).body if isinstance(node, ast.ClassDef) and node.name == "ProcessManager")
    cls.body = [node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name in (
        "execute_arm_task", "command_arm_teaching", "_arm_teach_argv")]
    class ArmTaskTooLong(ValueError):
        pass
    def fake_write(stream, line):
        stream.write(line)
        stream.flush()
    namespace = {"re": re, "os": os, "teach_launch_args": teach_launch_args,
                 "time": time, "ArmActionError": ArmActionError,
                 "hand_sides": hand_sides, "HAND_SIDES": HAND_SIDES,
                 "ArmTaskTooLong": ArmTaskTooLong, "_write_atomic_pipe": fake_write}
    exec(compile(ast.Module(body=[cls], type_ignores=[]), "web", "exec"), namespace)
    manager = namespace["ProcessManager"]()
    manager.lock = threading.Lock()
    manager.arm_feedback = TeachFeedback()
    manager.arm_feedback.begin_generation()
    manager.arm_teaching_enabled = True
    manager.arm_task_stopping = False
    state = {"generation": 1, "enabled": True, "weight": 1, "motion": "idle", "state_age": 0,
             "actual": [0]*7, "target": [0]*7, "command_phase": ""}
    manager.arm_feedback.observe_line("TEACH_STATE " + json.dumps(state), time.monotonic())
    class Stdin:
        def write(self, line):
            self.line = line
        def flush(self):
            ack = dict(state, command_id=1, command_kind="play", command_phase="accepted", motion="moving")
            manager.arm_feedback.observe_line("TEACH_STATE " + json.dumps(ack), time.monotonic())
    process = types.SimpleNamespace(stdin=Stdin())
    manager.arm_teaching_process = process
    manager._is_running = lambda candidate: candidate is process
    manager.status = lambda: {name: {"running": False} for name in
        ("navigation", "policy_bridge", "voice", "voice_bridge", "teaching_route", "teaching_record")}
    task = {"id": "abc", "revision": 1, "points": [
        {"duration": 1, "joints": [0.1]*7},
        {"duration": 2, "joints": [0.2]*7},
        {"duration": 3, "joints": [0.3]*7},
    ]}
    store = types.SimpleNamespace(get_task=lambda _: task, _locked=contextlib.nullcontext)
    collision = types.ModuleType("h1_2_nav_tools.arm_action_collision")
    checked = []
    collision.check_action_path = lambda start, points, *, actual, arm="right": checked.append((start, points, actual))
    monkeypatch.setitem(sys.modules, collision.__name__, collision)
    payload = {"id": "abc", "revision": 1, "confirm_exclusive": True, "confirm_supported": True}
    return manager, store, payload, task, process, checked


@pytest.mark.parametrize("point_index", [None, 0, 1, 2, True, -1, 3, 1.0, "1"])
def test_execute_reserves_and_sends_only_validated_task(execution, point_index):
    manager, store, payload, task, process, checked = execution
    assert not manager.execute_arm_task(store, {**payload, "point_index": None}, lambda: True)["success"]
    assert not manager.execute_arm_task(store, {**payload, "revision": 2}, lambda: True)["success"]
    assert not checked and not hasattr(process.stdin, "line")
    if point_index is not None:
        payload["point_index"] = point_index
    result = manager.execute_arm_task(store, payload, lambda: True)
    if type(point_index) is not int and point_index is not None or point_index in (-1, 3):
        assert not result["success"]
        assert not checked and not hasattr(process.stdin, "line")
        return
    assert result["success"] and result["phase"] == "accepted"
    points = task["points"] if point_index is None else [task["points"][point_index]]
    expected = ["play", "1", str(len(points))] + ["0"]*7
    for point in points:
        expected += [format(point["duration"], ".10g")] + [format(v, ".10g") for v in point["joints"]]
    assert process.stdin.line.split() == expected
    assert checked == [((0.0,)*7, points, (0.0,)*7)]
    assert len(task["points"]) == 3
    assert not manager.execute_arm_task(store, payload, lambda: True)["success"]


@pytest.mark.parametrize("index,sides", [(None, ["left", "right"]), (0, []), (1, ["left"]), (2, ["left", "right"])])
def test_hand_command_uses_only_selected_points(execution, index, sides):
    manager, store, payload, task, process, checked = execution
    task["points"][1]["left_hand"] = "open"
    task["points"][2].update(left_hand="release", right_hand="fist")
    seen = []
    if index is not None:
        payload["point_index"] = index
    if sides:
        for value in (None, False, 1, "true"):
            payload["confirm_hands"] = value
            assert not manager.execute_arm_task(store, payload, lambda: True, seen.append)["success"]
        assert seen == [] and not checked
        payload["confirm_hands"] = True
        assert not manager.execute_arm_task(store, payload, lambda: True)["success"]
    assert manager.execute_arm_task(store, payload, lambda: True, seen.append)["success"]
    assert seen == ([sides] if sides else [])
    parts = process.stdin.line.split()
    assert parts[0] == ("play_hands" if sides else "play")
    selected = task["points"] if index is None else [task["points"][index]]
    assert int(parts[2]) == len(selected)
    assert len(parts) == 10 + len(selected) * (10 if sides else 8)
    if sides:
        for i, point in enumerate(selected):
            assert parts[18+i*10:20+i*10] == [point.get(k, "none") for k in ("left_hand", "right_hand")]


@pytest.mark.parametrize("writers,readers,sources", [(1, 1, 1), (0, 0, 1), (0, 1, 0), (0, 1, 2), (None, 1, 1)])
def test_bad_hand_channels_prevent_any_write(execution, writers, readers, sources):
    manager, store, payload, task, process, checked = execution
    task["points"][0]["right_hand"] = "open"
    payload["confirm_hands"] = True
    source = (Path(__file__).resolve().parents[2] / "src/h1_2_nav_tools/h1_2_nav_tools/h1_2_nav_web_gui.py").read_text()
    cls = next(n for n in ast.parse(source).body if isinstance(n, ast.ClassDef) and n.name == "RosServiceBridge")
    method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "check_hand_channels")
    namespace = {"ArmActionError": ArmActionError}
    exec(compile(ast.Module(body=[method], type_ignores=[]), "web", "exec"), namespace)
    calls = []
    def publishers(topic):
        calls.append(topic)
        if writers is None:
            raise RuntimeError("graph unavailable")
        return {"/dex5/right/cmd": writers, "/dex5/right/state": sources}[topic]
    node = types.SimpleNamespace(count_publishers=publishers, count_subscribers=lambda _: readers)
    def inspect(sides):
        namespace["check_hand_channels"](types.SimpleNamespace(node=node), sides)
    result = manager.execute_arm_task(store, payload, lambda: True, inspect)
    assert not result["success"] and "/dex5/right" in result["message"]
    assert calls[0] == "/dex5/right/cmd"
    assert not hasattr(process.stdin, "line")
    assert manager.arm_feedback.reserve_play(time.monotonic())["ok"]


def test_hand_duration_budget(execution):
    manager, store, payload, task, process, checked = execution
    payload["confirm_hands"] = True
    for point in task["points"]:
        point.update(left_hand="open", right_hand="fist", duration=18)
    result = manager.execute_arm_task(store, payload, lambda: True, lambda sides: None)
    assert not result["success"] and "60" in result["message"]
    assert not checked and not hasattr(process.stdin, "line")
    for point in task["points"]:
        point["duration"] = 17
    assert manager.execute_arm_task(store, payload, lambda: True, lambda sides: None)["success"]


def test_atomic_pipe_bounds_and_nonblocking_when_full():
    source = (Path(__file__).resolve().parents[2] / "src/h1_2_nav_tools/h1_2_nav_tools/h1_2_nav_web_gui.py").read_text()
    nodes = [node for node in ast.parse(source).body if getattr(node, "name", "") in
             ("ArmTaskTooLong", "_write_atomic_pipe")]
    namespace = {"os": os}
    exec(compile(ast.Module(body=nodes, type_ignores=[]), "web", "exec"), namespace)
    read_fd, write_fd = os.pipe()
    try:
        with os.fdopen(write_fd, "w") as stream:
            write = namespace["_write_atomic_pipe"]
            bound = os.fpathconf(stream.fileno(), "PC_PIPE_BUF")
            with pytest.raises(namespace["ArmTaskTooLong"]):
                write(stream, "x" * (bound + 1))
            assert os.get_blocking(stream.fileno())
            write(stream, "play 1\n")
            assert os.read(read_fd, 7) == b"play 1\n"
            os.set_blocking(stream.fileno(), False)
            try:
                while True:
                    os.write(stream.fileno(), b"x" * bound)
            except BlockingIOError:
                pass
            os.set_blocking(stream.fileno(), True)
            with pytest.raises(BlockingIOError):
                write(stream, "play 1\n")
            assert os.get_blocking(stream.fileno())
    finally:
        os.close(read_fd)


@pytest.mark.parametrize("side", ["left", "right", None, "unknown"])
def test_enable_preserves_confirmed_arm_across_restart(execution, side, tmp_path):
    manager, _, _, _, process, _ = execution
    manager.arm_teaching_enabled = False
    manager.arm_teaching_state = {"side": side, "selected_pose": "chest"}
    manager.arm_teach_command = ["/bin/teach"]
    manager.workspace_root = tmp_path
    manager.arm_teaching_output = str(tmp_path / "out.yaml")
    manager.logs = types.SimpleNamespace(add=lambda *args: None)
    process.wait = lambda timeout: None
    process.returncode = 0
    started = []
    manager._start = lambda name, argv, **kwargs: started.append(argv)
    result = manager.command_arm_teaching(
        "enable", arm_sdk_publishers=[], confirm_exclusive=True, confirm_supported=True)
    if side not in ("left", "right"):
        assert not result["success"] and not started
        assert not hasattr(process.stdin, "line")
        return
    assert result["success"] and len(started) == 1
    assert process.stdin.line == "quit\n"
    args = started[0]
    assert args[args.index("--teach-side") + 1] == side
    assert args[args.index("--teach-pose") + 1] == "chest"
