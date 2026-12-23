import json
import multiprocessing
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/h1_2_nav_tools"))
from h1_2_nav_tools.arm_action_tasks import ArmActionError, ArmActionStore, JOINT_ORDER


def point(name="a"):
    return {"name": name, "joints": [0.0] * 7, "duration": 1, "source": "offline"}


def save_contender(root, payload, start, queue):
    start.wait()
    try:
        queue.put(ArmActionStore(root).save_task(payload)["revision"])
    except ArmActionError as exc:
        queue.put(exc.status)


def test_save_reopen_and_reorder(tmp_path):
    store = ArmActionStore(tmp_path)
    saved = store.save_task({"name": "动作", "points": [point("一"), point("二")]})
    assert len(saved["id"]) == 32 and saved["revision"] == 1
    assert saved["joint_order"] == JOINT_ORDER
    assert saved["arm"] == "right"
    reopened = ArmActionStore(tmp_path).get_task(saved["id"])
    assert reopened == saved
    updated = store.save_task({"id": saved["id"], "revision": 1, "name": "动作",
                               "points": list(reversed(saved["points"]))})
    assert updated["revision"] == 2
    assert [x["name"] for x in store.get_task(saved["id"])["points"]] == ["二", "一"]
    assert store.list_tasks() == [{"id": saved["id"], "name": "动作", "revision": 2,
                                   "point_count": 2, "arm": "right"}]
    with pytest.raises(ArmActionError) as exc:
        store.save_task({"id": saved["id"], "revision": 1, "name": "旧", "points": [point()]})
    assert exc.value.status == 409
    assert store.get_task(saved["id"]) == updated


@pytest.mark.parametrize("bad", [
    {"name": "", "points": [point()]},
    {"name": "x", "points": []},
    {"name": "x", "points": [point()] * 65},
    {"name": "x", "points": [{**point(), "joints": [0] * 6}]},
    {"name": "x", "points": [{**point(), "joints": [float('nan')] + [0] * 6}]},
    {"name": "x", "points": [{**point(), "joints": [10 ** 400] + [0] * 6}]},
    {"name": "x", "points": [{**point(), "joints": [True] + [0] * 6}]},
    {"name": "x", "points": [{**point(), "joints": [2] + [0] * 6}]},
    {"name": "x", "points": [{**point(), "duration": True}]},
    {"name": "x", "points": [{**point(), "duration": 31}]},
    {"name": "x", "points": [{**point(), "source": "other"}]},
    {"name": "x", "points": [point()], "revision": 1},
])
def test_invalid_task_rejected(tmp_path, bad):
    with pytest.raises(ArmActionError) as exc:
        ArmActionStore(tmp_path).save_task(bad)
    assert exc.value.status == 400
    assert not list(tmp_path.glob("*.json"))


def test_left_arm_task_uses_left_limits_and_is_available_to_routes(tmp_path):
    store = ArmActionStore(tmp_path)
    left = store.save_task({"name": "左臂", "arm": "left",
                            "points": [dict(point(), joints=[0, 0.5, 0, 0, 0, 0, 0])]})
    assert left["arm"] == "left" and left["joint_order"][0].startswith("left_")
    assert [task["id"] for task in store.list_tasks(route_only=True)] == [left["id"]]
    with pytest.raises(ArmActionError):
        store.save_task({"name": "坏", "arm": "left", "points": [dict(point(), joints=[0, 3.5, 0, 0, 0, 0, 0])]})


def test_hand_actions_roundtrip_and_route_filter(tmp_path):
    store = ArmActionStore(tmp_path)
    points = [point(), dict(point(), left_hand="none")]
    plain = store.save_task({"name": "旧任务", "points": points})
    assert store.get_task(plain["id"])["points"] == points
    hands = [dict(point(), left_hand="fist", right_hand="release"), dict(point(), right_hand="open")]
    task = store.save_task({"name": "双手", "arm": "left", "points": hands})
    assert store.get_task(task["id"])["points"] == hands
    held = store.save_task({"name": "未松拳", "arm": "left", "points": [dict(point(), left_hand="fist")]})
    released = store.save_task({"name": "先松拳", "arm": "left",
                                "points": [*held["points"], dict(point(), left_hand="release")]})
    full = store.save_task({"name": "长左臂任务", "arm": "left", "points": [point()] * 64})
    right_arm_with_hand = store.save_task({"name": "右臂带手型", "points": released["points"]})
    assert {t["id"] for t in store.list_tasks()} == {
        plain["id"], task["id"], held["id"], released["id"], full["id"], right_arm_with_hand["id"],
    }
    assert {t["id"] for t in store.list_tasks(route_only=True)} == {plain["id"], released["id"]}


@pytest.mark.parametrize("action", [True, 1, "OPEN", "close", "none open", None, [], {}])
def test_invalid_hand_action(tmp_path, action):
    with pytest.raises(ArmActionError, match="灵巧手"):
        ArmActionStore(tmp_path).save_task({"name": "手型", "points": [dict(point(), left_hand=action)]})


def test_invalid_id_missing_and_corrupt_file(tmp_path):
    store = ArmActionStore(tmp_path)
    for task_id, status in [("../x", 400), ("a" * 32, 404)]:
        with pytest.raises(ArmActionError) as exc:
            store.get_task(task_id)
        assert exc.value.status == status
    saved = store.save_task({"name": "a", "points": [point()]})
    path = tmp_path / (saved["id"] + ".json")
    saved["joint_order"] = []
    path.write_text(json.dumps(saved))
    with pytest.raises(ArmActionError) as exc:
        store.get_task(saved["id"])
    assert exc.value.status == 500


def test_competing_processes_cannot_overwrite(tmp_path):
    store = ArmActionStore(tmp_path)
    saved = store.save_task({"name": "a", "points": [point()]})
    payload = {"id": saved["id"], "revision": 1, "name": "b", "points": [point()]}
    context = multiprocessing.get_context("fork")
    start, queue = context.Event(), context.Queue()
    workers = [context.Process(target=save_contender, args=(tmp_path, payload, start, queue))
               for _ in range(2)]
    for worker in workers:
        worker.start()
    start.set()
    results = sorted(queue.get(timeout=5) for _ in workers)
    for worker in workers:
        worker.join(timeout=5)
        assert worker.exitcode == 0
    assert results == [2, 409]
    assert store.get_task(saved["id"])["revision"] == 2


def test_failed_replace_preserves_prior_file(tmp_path, monkeypatch):
    store = ArmActionStore(tmp_path)
    saved = store.save_task({"name": "old", "points": [point()]})
    def fail(*args):
        raise OSError("write failed")
    monkeypatch.setattr("h1_2_nav_tools.arm_action_tasks.os.replace", fail)
    with pytest.raises(ArmActionError) as exc:
        store.save_task({"id": saved["id"], "revision": 1, "name": "new", "points": [point()]})
    assert exc.value.status == 500
    assert store.get_task(saved["id"]) == saved
    assert not list(tmp_path.glob("*.tmp"))
