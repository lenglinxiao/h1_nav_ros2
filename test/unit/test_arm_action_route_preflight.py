from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/h1_2_nav_tools"))

from h1_2_nav_tools import arm_action_route_preflight as preflight
from h1_2_nav_tools.arm_action_tasks import ArmActionError, ArmActionStore


def save_task(root, *durations):
    return ArmActionStore(root / "config" / "arm_action_tasks").save_task({
        "name": "取件动作",
        "points": [
            {"name": "位置", "joints": [0.0] * 7, "duration": duration, "source": "offline"}
            for duration in durations
        ],
    })


def test_preflight_returns_one_checked_snapshot(tmp_path, monkeypatch, capsys):
    task = save_task(tmp_path, 1.25, 2.5)
    actual = ["0", "0", "0", "0.05", "0", "0", "0"]
    seen = []
    monkeypatch.setattr(preflight, "check_action_path", lambda start, points: seen.append((start, points)))
    monkeypatch.setattr(sys, "argv", ["preflight", str(tmp_path), task["id"], *actual])

    assert preflight.main() == 0
    assert seen == [(list(map(float, actual)), task["points"])]
    assert capsys.readouterr().out.split() == [
        "ok", "2", "1.25", *(["0.0"] * 7), "2.5", *(["0.0"] * 7),
    ]


def test_preflight_fails_closed(tmp_path, monkeypatch):
    task = save_task(tmp_path, 1.0)
    too_long = save_task(tmp_path, 30.0, 30.0, 0.5)
    zero = [0.0] * 7

    def collision(start, points):
        raise ArmActionError("collision", 422)

    monkeypatch.setattr(preflight, "check_action_path", collision)
    with pytest.raises(ValueError, match="outside"):
        preflight.prepare_task(tmp_path, task["id"], [float("nan"), *zero[1:]])
    with pytest.raises(ArmActionError, match="不存在"):
        preflight.prepare_task(tmp_path, "f" * 32, zero)
    with pytest.raises(ValueError, match="60-second"):
        preflight.prepare_task(tmp_path, too_long["id"], zero)
    with pytest.raises(ArmActionError, match="collision"):
        preflight.prepare_task(tmp_path, task["id"], zero)
    task["points"][0]["left_hand"] = "fist"
    ArmActionStore(tmp_path / "config" / "arm_action_tasks").save_task(
        {key: task[key] for key in ("id", "revision", "name", "points")})
    with pytest.raises(ValueError, match="左灵巧手"):
        preflight.prepare_task(tmp_path, task["id"], zero)


def test_dual_arm_preflight_validates_left_path_and_returns_to_start(tmp_path, monkeypatch, capsys):
    store = ArmActionStore(tmp_path / "config" / "arm_action_tasks")
    points = [
        {"name": hand, "joints": [0, 0.5, 0, 0, 0, 0, 0], "duration": 1.0, "source": "offline",
         "left_hand": hand}
        for hand in ("open", "fist", "release")
    ]
    task = store.save_task({"name": "挥手开门", "arm": "left", "points": points})
    right = ["0"] * 7
    left = ["0", "0.75", "0", "0", "0", "0", "0"]
    seen = []
    monkeypatch.setattr(preflight, "check_action_path", lambda start, points, *, arm: seen.append((start, points, arm)))
    monkeypatch.setattr(preflight, "check_left_hand_channels", lambda: seen.append("verified"))
    monkeypatch.setattr(sys, "argv", ["preflight", str(tmp_path), task["id"], *right, *left])
    assert preflight.main() == 0
    start, checked, arm = seen[0]
    assert start == list(map(float, left)) and arm == "left"
    assert checked[:-1] == task["points"] and seen[1] == "verified"
    assert checked[-1]["joints"] == start and checked[-1]["duration"] == 1.0
    fields = capsys.readouterr().out.split()
    assert fields[:3] == ["ok", "4", "left"]
    assert fields[11::9] == ["open", "fist", "release", "none"]
    assert list(map(float, fields[-8:-1])) == start
    assert store.get_task(task["id"]) == task
    with pytest.raises(ValueError, match="measured left-arm"):
        preflight.prepare_task(tmp_path, task["id"], right)


def test_left_route_budget_includes_hand_time_and_return(tmp_path):
    store = ArmActionStore(tmp_path / "config" / "arm_action_tasks")
    task = store.save_task({"name": "超时", "arm": "left", "points": [
        {"name": hand, "joints": [0] * 7, "duration": 27.0, "source": "offline", "left_hand": hand}
        for hand in ("fist", "release")
    ]})
    with pytest.raises(ValueError, match="60-second"):
        preflight._prepare_task(tmp_path, task["id"], [0] * 7, [0] * 7)


@pytest.mark.parametrize("counts", [(0, 1, 1), (1, 1, 1), (0, 2, 1), (0, 1, 2), (0, 0, 0)])
def test_left_hand_channel_exclusivity(monkeypatch, counts):
    clock = [0.0]
    cleaned = []
    monkeypatch.setattr(preflight.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(preflight.time, "sleep", lambda seconds: clock.__setitem__(0, clock[0] + seconds))
    context = ModuleType("rclpy.context")
    context.Context = lambda: SimpleNamespace(ok=lambda: True, shutdown=lambda: cleaned.append("context"))
    ros = ModuleType("rclpy")
    ros.init = lambda **_: None
    ros.create_node = lambda *_, **__: SimpleNamespace(
        count_publishers=lambda topic: counts[0] if topic.endswith("/cmd") else counts[2],
        count_subscribers=lambda _: counts[1],
        destroy_node=lambda: cleaned.append("node"),
    )
    monkeypatch.setitem(sys.modules, "rclpy", ros)
    monkeypatch.setitem(sys.modules, "rclpy.context", context)
    if counts == (0, 1, 1):
        preflight.check_left_hand_channels()
        assert clock[0] >= 0.2
    else:
        with pytest.raises(ValueError, match="must be"):
            preflight.check_left_hand_channels()
        assert clock[0] >= 1.0
    assert cleaned == ["node", "context"]
