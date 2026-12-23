"""Persistent, versioned left- or right-arm action tasks; does not execute actions."""

import fcntl
import json
import math
import os
from pathlib import Path
import re
import tempfile
import uuid
from contextlib import contextmanager

from .arm_preview_sync import ARM_SIDES, LEFT_ARM_LIMITS, RIGHT_ARM_LIMITS

JOINT_ORDER = [
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
]
LEFT_JOINT_ORDER = [
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
]


_ID = re.compile(r"[0-9a-f]{32}\Z")
_MAX_BYTES = 1024 * 1024
HAND_SIDES = ("left", "right")


def hand_sides(point):
    return tuple(side for side in HAND_SIDES if point.get(side + "_hand", "none") != "none")


def route_task_issue(task):
    left = task.get("arm", "right") == "left"
    hands = [point for point in task["points"] if hand_sides(point)]
    if any(hand_sides(point) != ("left",) for point in hands) or (hands and not left):
        return "路线仅支持在左臂任务中控制左灵巧手。"
    if hands and hands[-1]["left_hand"] != "release":
        return "左灵巧手的最后一个手型须设为「松开」。"
    if left and len(task["points"]) >= 64:
        return "左臂路线任务最多允许 63 个点，执行时自动添加收臂点。"
    return ""


class ArmActionError(Exception):
    def __init__(self, message, status=400):
        super().__init__(message)
        self.status = self.status_code = status


def task_arm(value):
    arm = "right" if value is None else value
    if arm not in ARM_SIDES:
        raise ArmActionError("任务手臂无效。")
    return arm


def joint_order_for(arm):
    return LEFT_JOINT_ORDER if arm == "left" else JOINT_ORDER


def limits_for(arm):
    return LEFT_ARM_LIMITS if arm == "left" else RIGHT_ARM_LIMITS


def _name(value):
    if (not isinstance(value, str) or not value.strip() or len(value) > 40
            or any(ord(c) < 32 or ord(c) == 127 or 0xD800 <= ord(c) <= 0xDFFF for c in value)):
        raise ArmActionError("名称必须为 1–40 个可见字符。")
    return value.strip()


def _number(value):
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def _points(value, arm="right"):
    if not isinstance(value, list) or not 1 <= len(value) <= 64:
        raise ArmActionError("任务必须包含 1–64 个点位。")
    result = []
    limits = limits_for(arm)
    for point in value:
        if not isinstance(point, dict) or set(point) - {"left_hand", "right_hand"} != {
                "name", "joints", "duration", "source"}:
            raise ArmActionError("点位字段无效。")
        hands = {key: point[key] for key in ("left_hand", "right_hand") if key in point}
        if any(action not in ("none", "open", "fist", "release") for action in hands.values()):
            raise ArmActionError("灵巧手动作无效。")
        name = _name(point["name"])
        joints = point["joints"]
        if (not isinstance(joints, list) or len(joints) != 7 or
                any(not _number(v) or not lo <= v <= hi
                    for v, (lo, hi) in zip(joints, limits))):
            raise ArmActionError("点位关节角无效或超出限位。")
        duration = point["duration"]
        if not _number(duration) or not 0.1 <= duration <= 30:
            raise ArmActionError("点位时长必须在 0.1–30 秒之间。")
        if point["source"] not in ("offline", "measured"):
            raise ArmActionError("点位来源无效。")
        result.append({"name": name, "joints": list(joints), "duration": duration,
                       "source": point["source"], **hands})
    return result


def _task_id(value):
    if not isinstance(value, str) or not _ID.fullmatch(value):
        raise ArmActionError("任务 ID 无效。")
    return value


def _revision(value):
    if type(value) is not int or value < 1:
        raise ArmActionError("任务版本无效。")
    return value


def _validate_record(record, expected_id):
    if not isinstance(record, dict):
        raise ArmActionError("保存的任务格式无效。")
    keys = set(record)
    required = {"id", "revision", "version", "model", "joint_order", "name", "points"}
    if keys != required and keys != required | {"arm"}:
        raise ArmActionError("保存的任务格式无效。")
    arm = task_arm(record.get("arm"))
    if (_task_id(record["id"]) != expected_id or type(record["version"]) is not int
            or record["version"] != 1 or record["model"] != "h1_2"
            or record["joint_order"] != joint_order_for(arm)):
        raise ArmActionError("保存的任务元数据无效。")
    return {"id": expected_id, "revision": _revision(record["revision"]), "version": 1,
            "model": "h1_2", "arm": arm, "joint_order": joint_order_for(arm).copy(),
            "name": _name(record["name"]), "points": _points(record["points"], arm)}


class ArmActionStore:
    def __init__(self, root: Path):
        self.root = Path(root)

    @contextmanager
    def _locked(self):
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            with (self.root / ".lock").open("a+b") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX)
                try:
                    yield
                finally:
                    fcntl.flock(lock, fcntl.LOCK_UN)
        except OSError as exc:
            raise ArmActionError("任务存储不可用。", 500) from exc

    def _read(self, task_id):
        path = self.root / (task_id + ".json")
        try:
            with path.open("rb") as stream:
                raw = stream.read(_MAX_BYTES + 1)
        except FileNotFoundError as exc:
            raise ArmActionError("任务不存在。", 404) from exc
        if len(raw) > _MAX_BYTES:
            raise ArmActionError("保存的任务过大。", 500)
        try:
            return _validate_record(json.loads(raw), task_id)
        except (ValueError, ArmActionError, TypeError, RecursionError) as exc:
            raise ArmActionError("保存的任务数据无效。", 500) from exc

    def list_tasks(self, *, route_only=False):
        records = [self._read(path.stem) for path in sorted(self.root.glob("*.json"))
                   if _ID.fullmatch(path.stem)]
        return [{"id": task["id"], "name": task["name"], "revision": task["revision"],
                 "point_count": len(task["points"]), "arm": task["arm"]} for task in records
                if not route_only or not route_task_issue(task)]

    def get_task(self, task_id):
        return self._read(_task_id(task_id))

    def save_task(self, payload):
        if not isinstance(payload, dict):
            raise ArmActionError("任务数据无效。")
        creating = "id" not in payload
        allowed = {"name", "points"} if creating else {"id", "revision", "name", "points"}
        extra = set(payload) - allowed
        if extra - {"arm"} or not allowed <= set(payload):
            raise ArmActionError("任务字段无效。")
        arm = task_arm(payload.get("arm"))
        name, points = _name(payload["name"]), _points(payload["points"], arm)
        task_id = None if creating else _task_id(payload["id"])
        revision = None if creating else _revision(payload["revision"])
        with self._locked():
            if creating:
                task_id = uuid.uuid4().hex
                while (self.root / (task_id + ".json")).exists():
                    task_id = uuid.uuid4().hex
                new_revision = 1
            else:
                current = self._read(task_id)
                if current["revision"] != revision:
                    raise ArmActionError("任务已被其他页面修改，请重新加载。", 409)
                new_revision = revision + 1
            record = {"id": task_id, "revision": new_revision, "version": 1, "model": "h1_2",
                      "arm": arm, "joint_order": joint_order_for(arm).copy(), "name": name, "points": points}
            record = _validate_record(record, task_id)
            temporary = None
            try:
                with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=self.root,
                                                 prefix=".task-", suffix=".tmp", delete=False) as out:
                    temporary = Path(out.name)
                    json.dump(record, out, ensure_ascii=False, allow_nan=False)
                    out.write("\n")
                    out.flush()
                    os.fsync(out.fileno())
                os.replace(temporary, self.root / (task_id + ".json"))
            finally:
                if temporary is not None:
                    temporary.unlink(missing_ok=True)
            return record
