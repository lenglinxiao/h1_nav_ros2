import ast
import re
from pathlib import Path
from types import SimpleNamespace

import pytest


SOURCE = Path(__file__).resolve().parents[2] / 'src/h1_2_nav_tools/h1_2_nav_tools/memory_route_runner.py'
METHODS = {'execute_arrival_gesture', 'gesture_result_callback', 'gesture_timeout_callback',
           'fail_custom_gesture', 'start_callback', 'stop_callback'}
module = ast.parse(SOURCE.read_text())
runner_class = next(node for node in module.body if isinstance(node, ast.ClassDef) and node.name == 'MemoryRouteRunner')
runner_class.bases = []
runner_class.body = [node for node in runner_class.body if isinstance(node, ast.FunctionDef) and node.name in METHODS]
namespace = {'re': re, 'ExecuteGesture': SimpleNamespace(Request=SimpleNamespace)}
exec(compile(ast.fix_missing_locations(ast.Module(body=[runner_class], type_ignores=[])), str(SOURCE), 'exec'), namespace)
Runner = namespace['MemoryRouteRunner']
REF = 'arm_task:' + 'a' * 32


class Future:
    def __init__(self):
        self.callback = None
        self.value = None

    def add_done_callback(self, callback):
        self.callback = callback

    def result(self):
        if isinstance(self.value, Exception):
            raise self.value
        return self.value

    def complete(self, value):
        self.value = value
        self.callback(self)


class Client:
    def __init__(self, ready=True):
        self.ready = ready
        self.calls = []
        self.future = Future()

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.calls.append(request.name)
        return self.future


def make_runner(ready=True):
    runner = Runner()
    runner.gesture_client = Client(ready)
    runner.stop_requested = False
    runner.custom_gesture_unresolved = False
    runner.active_gesture_future = None
    runner.active_goal_handle = None
    runner.active_spin_goal_handle = None
    runner.state = 'running'
    runner.current_goal = 'A'
    runner.current_index = 0
    runner.pending_gestures = []
    runner.gesture_timeout_sec = 20
    runner.gesture_hold_sec = 3
    runner.last_message = ''
    runner.get_logger = lambda: SimpleNamespace(info=lambda *_: None, warn=lambda *_: None, error=lambda *_: None)
    runner.schedule_timer = lambda delay, callback: setattr(runner, 'timer', (delay, callback))
    runner.cancel_pending_timer = lambda: setattr(runner, 'timer', None)
    runner.finish_goal_arrival = lambda message: setattr(runner, 'finished', message)
    return runner


def result(success, sdk_ret=0, message='done'):
    return SimpleNamespace(success=success, sdk_ret=sdk_ret, message=message)


def test_custom_waits_for_success_before_continuing():
    runner = make_runner()
    runner.execute_arrival_gesture('A', REF)
    assert runner.timer[0] == 80
    assert not hasattr(runner, 'finished')
    runner.gesture_client.future.complete(result(True))
    assert not runner.custom_gesture_unresolved
    assert 'completed' in runner.finished


@pytest.mark.parametrize('ref,ready', [(REF, False), ('arm_task:BAD', True), ('arm_task', True)])
def test_unavailable_or_invalid_blocks_without_request(ref, ready):
    runner = make_runner(ready)
    runner.execute_arrival_gesture('A', ref)
    assert runner.state == 'blocked' and runner.current_goal == 'A'
    assert not runner.gesture_client.calls and not hasattr(runner, 'finished')


@pytest.mark.parametrize('value,unknown', [(result(False, 7, 'rejected'), False),
                                            (result(False, -1, 'bridge timeout'), True),
                                            (RuntimeError('transport'), True)])
def test_failed_or_unknown_custom_result_blocks(value, unknown):
    runner = make_runner()
    runner.execute_arrival_gesture('A', REF)
    runner.gesture_client.future.complete(value)
    assert runner.state == 'blocked' and runner.current_goal == 'A'
    assert runner.custom_gesture_unresolved == unknown
    assert not hasattr(runner, 'finished')


def test_timeout_stop_and_late_result_never_advance():
    runner = make_runner()
    runner.execute_arrival_gesture('A', REF)
    runner.timer[1]()
    reason = runner.last_message
    response = runner.stop_callback(None, SimpleNamespace())
    assert response.success and reason in runner.last_message
    assert runner.current_goal == 'A' and runner.state == 'blocked'
    response = runner.start_callback(None, SimpleNamespace())
    assert not response.success
    runner.gesture_client.future.complete(result(True))
    assert not runner.custom_gesture_unresolved
    assert runner.state == 'blocked' and runner.current_goal == 'A'
    assert not hasattr(runner, 'finished')


def test_existing_gesture_failure_still_continues():
    runner = make_runner()
    runner.execute_arrival_gesture('A', 'wave_hand')
    assert runner.timer[0] == 20
    runner.gesture_client.future.complete(result(False, 2, 'failed'))
    assert 'continuing' in runner.finished


def test_send_exception_keeps_unknown_lock_and_goal():
    runner = make_runner()
    def fail(_request):
        raise RuntimeError('send failed')
    runner.gesture_client.call_async = fail
    runner.execute_arrival_gesture('A', REF)
    assert runner.state == 'blocked' and runner.custom_gesture_unresolved
    assert runner.current_goal == 'A' and 'send failed' in runner.last_message
    assert not runner.start_callback(None, SimpleNamespace()).success


def test_stop_during_custom_task_does_not_cancel_or_advance():
    runner = make_runner()
    runner.execute_arrival_gesture('A', REF)
    runner.stop_callback(None, SimpleNamespace())
    assert runner.state == 'blocked' and runner.current_goal == 'A'
    assert runner.active_gesture_future is runner.gesture_client.future
    runner.gesture_client.future.complete(result(True))
    assert runner.state == 'blocked' and not hasattr(runner, 'finished')


@pytest.mark.parametrize("gesture,index", [(REF, 0), ("wave_hand", 1)])
def test_first_arm_task_requires_nav_arrival_even_with_initial_pose_at_first_point(gesture, index):
    runner = make_runner()
    runner.state = "idle"
    runner.route_guard = SimpleNamespace(check_peer_inactive=lambda: (True, ""))
    runner.route_names = ["A", "B"]
    runner.action_client = SimpleNamespace(wait_for_server=lambda **_: True)
    runner.server_timeout_sec = 1.0
    runner.gesture_client.wait_for_service = lambda **_: True
    runner.gesture_route = {"A": gesture}
    runner.turn_route = {}
    runner.localization_ready = lambda: (True, "")
    runner.load_points = lambda: True
    runner.points = {"A": {}, "B": {}}
    runner.start_at_first_route_point = True
    runner.return_to_start = False
    runner.send_current_goal = lambda: setattr(runner, "sent", runner.route_names[runner.current_index])

    assert runner.start_callback(None, SimpleNamespace()).success
    assert runner.sent == runner.route_names[index]


@pytest.mark.parametrize("outcome", ["ok", "failed", "timeout"])
def test_grab_pull_waits_for_handback_and_blocks_on_failure(outcome):
    runner = make_runner()
    runner.execute_arrival_gesture("A", "grab_pull")
    assert runner.gesture_client.calls == ["grab_pull"]
    assert runner.timer[0] == 26
    assert runner.custom_gesture_unresolved
    if outcome == "timeout":
        runner.timer[1]()
    else:
        runner.gesture_client.future.complete(result(outcome == "ok", 0 if outcome == "ok" else -4))
    if outcome == "ok":
        assert "completed" in runner.finished
    else:
        assert runner.state == "blocked"
        assert not hasattr(runner, "finished")
