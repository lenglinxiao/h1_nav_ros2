"""Decide whether one arm-preview jog may be sent to the teach process.

The browser model follows measured joint angles. A click is not motion until
the teach process accepts that command id.
"""

import json
import threading

RIGHT_ARM_LIMITS = (
    (-3.14, 1.57),
    (-3.4, 0.38),
    (-3.01, 2.66),
    (-0.95, 3.18),
    (-2.75, 3.01),
    (-0.4625, 0.4625),
    (-1.27, 1.27),
)
LEFT_ARM_LIMITS = (
    (-3.14, 1.57),
    (-0.38, 3.4),
    (-2.66, 3.01),
    (-0.95, 3.18),
    (-3.01, 2.75),
    (-0.4625, 0.4625),
    (-1.27, 1.27),
)
ARM_SIDES = ("left", "right")


def arm_limits(side):
    if side not in ARM_SIDES:
        raise ValueError("arm side must be left or right")
    return LEFT_ARM_LIMITS if side == "left" else RIGHT_ARM_LIMITS
JOG_STEP = 0.05
STATE_WALL_SEC = 1.5
STATE_AGE_SEC = 0.1
POSE_TOLERANCE = 1e-6

REJECT_MESSAGES = {
    "disabled": "输出尚未启用，点动未发送。",
    "busy": "上一步点动尚未完成，点动未发送。",
    "stale": "LowState 已陈旧，点动被拒绝。",
    "limit": "该关节已在限位，点动被拒绝。",
    "invalid": "点动被控制进程拒绝。",
}


def teach_launch_args(binary, config, interface, output, generation, enable=False, pose="ready", side="right"):
    args = [
        *binary,
        "--config", str(config),
        "--network-interface", interface,
        "--teach",
        "--teach-generation", str(generation),
        "--teach-output", output,
    ]
    if enable:
        if pose not in ("chest", "ready", "pull_back"):
            pose = "ready"
        if side not in ARM_SIDES:
            raise ValueError("arm side must be left or right")
        args.extend(["--teach-enable-on-start", "--teach-pose", pose, "--teach-side", side])
    return args


def _pose(value):
    if not isinstance(value, (list, tuple)) or len(value) != 7:
        return None
    try:
        pose = tuple(float(item) for item in value)
    except (TypeError, ValueError):
        return None
    if any(item != item or item in (float("inf"), float("-inf")) for item in pose):
        return None
    return pose


def _within_limits(pose, side="right"):
    return all(lower <= value <= upper for value, (lower, upper) in zip(pose, arm_limits(side)))


def _same_pose(left, right):
    return left is not None and right is not None and all(
        abs(a - b) <= POSE_TOLERANCE for a, b in zip(left, right)
    )


class TeachFeedback:
    def __init__(self):
        self.generation = 0
        self.command_seq = 0
        self.pending_id = None
        self.state = {}
        self.updated_at = 0.0
        self._lock = threading.Lock()

    def begin_generation(self):
        with self._lock:
            self.generation += 1
            self.pending_id = None
            self.state = {}
            self.updated_at = 0.0
            return self.generation

    def observe_line(self, line, now):
        prefix = "TEACH_STATE "
        if not isinstance(line, str) or not line.startswith(prefix):
            return None
        try:
            parsed = json.loads(line[len(prefix):])
        except (ValueError, TypeError):
            return None
        with self._lock:
            if not isinstance(parsed, dict) or parsed.get("generation") != self.generation:
                return None
            self.state = parsed
            self.updated_at = now
            return dict(parsed)

    def reserve_jog(self, joint, direction, expected_target, now, side="right"):
        with self._lock:
            return self._reserve_jog(joint, direction, expected_target, now, side)

    def _reserve_jog(self, joint, direction, expected_target, now, side="right"):
        if self.pending_id is not None:
            return _reject("上一条点动尚未确认，已停止继续发送。")
        if joint not in range(1, 8) or direction not in ("+", "-") or side not in ARM_SIDES:
            return _reject("不支持的示教命令。")
        if self.state.get("side", "right") != side:
            return _reject("当前示教臂已切换，点动未发送。")
        state = self.state
        if state.get("generation") != self.generation or now - self.updated_at > STATE_WALL_SEC:
            return _reject("实机状态已过期，点动未发送。")
        if state.get("enabled") is not True:
            return _reject("输出尚未接管，点动未发送。")
        weight = state.get("weight")
        if not isinstance(weight, (int, float)) or weight < 0.999:
            return _reject("正在接管，点动未发送。")
        if (state.get("motion") != "idle" or state.get("command_phase") == "accepted"
                or (state.get("command_kind") == "play" and state.get("command_phase") in ("fault", "cancelled"))):
            return _reject("上一步点动尚未完成，点动未发送。")
        age = state.get("state_age")
        if not isinstance(age, (int, float)) or age > STATE_AGE_SEC:
            return _reject("LowState 已陈旧，点动未发送。")
        target = _pose(state.get("target"))
        actual = _pose(state.get("actual"))
        expected = _pose(expected_target)
        if target is None or actual is None or expected is None:
            return _reject("没有有效的目标或实测关节角，点动未发送。")
        if not _same_pose(target, expected):
            return _reject("点动依据的目标已变化，未发送。")
        if not _within_limits(target, side) or not _within_limits(actual, side):
            return _reject("关节角超出限位，点动未发送。")
        index = joint - 1
        lower, upper = arm_limits(side)[index]
        delta = JOG_STEP if direction == "+" else -JOG_STEP
        nxt = min(upper, max(lower, target[index] + delta))
        if abs(nxt - target[index]) <= POSE_TOLERANCE:
            return _reject("该关节已在限位，点动未发送。")
        self.command_seq += 1
        line = f"jog {joint} {direction} {self.command_seq}"
        if side == "left":
            line = f"jog left {joint} {direction} {self.command_seq}"
        return {
            "ok": True,
            "command_id": self.command_seq,
            "line": line,
        }

    def reserve_play(self, now, side="right"):
        with self._lock:
            state = self.state
            actual = _pose(state.get("actual"))
            target = _pose(state.get("target"))
            age = state.get("state_age")
            weight = state.get("weight")
            if self.pending_id is not None:
                return _reject("上一条命令尚未确认，任务未发送。")
            if state.get("generation") != self.generation or now - self.updated_at > STATE_WALL_SEC:
                return _reject("示教状态已过期，任务未发送。")
            if state.get("enabled") is not True:
                return _reject("示教输出尚未启用，任务未发送。")
            if not isinstance(weight, (int, float)) or not 0.999 <= weight <= 1.001:
                return _reject("示教输出权重未就绪，任务未发送。")
            if (state.get("motion") != "idle" or state.get("command_phase") == "accepted"
                    or (state.get("command_kind") == "play" and state.get("command_phase") in ("fault", "cancelled"))):
                return _reject("已有动作进行中或上一任务异常，任务未发送。")
            if not isinstance(age, (int, float)) or not 0 <= age <= STATE_AGE_SEC:
                return _reject("LowState 数据陈旧或无效，任务未发送。")
            if actual is None or target is None:
                return _reject("实测或目标关节角无效，任务未发送。")
            if side not in ARM_SIDES or state.get("side", "right") != side:
                return _reject("当前示教臂与任务不一致，任务未发送。")
            if not _within_limits(actual, side) or not _within_limits(target, side):
                return _reject("实测或目标关节角超出限位，任务未发送。")
            self.command_seq += 1
            self.pending_id = self.command_seq
            return {"ok": True, "command_id": self.command_seq, "generation": self.generation,
                    "actual": actual, "target": target}

    def play_still_valid(self, reservation, now):
        with self._lock:
            state = self.state
            age = state.get("state_age")
            weight = state.get("weight")
            return (self.pending_id == reservation["command_id"]
                    and self.generation == reservation["generation"]
                    and state.get("generation") == self.generation
                    and now - self.updated_at <= STATE_WALL_SEC
                    and state.get("enabled") is True and isinstance(weight, (int, float))
                    and 0.999 <= weight <= 1.001 and state.get("motion") == "idle"
                    and state.get("command_phase") != "accepted"
                    and isinstance(age, (int, float)) and 0 <= age <= STATE_AGE_SEC
                    and _pose(state.get("actual")) is not None
                    and _pose(state.get("target")) is not None
                    and all(abs(a - b) <= 0.005 for a, b in zip(_pose(state.get("actual")), reservation["actual"]))
                    and all(abs(a - b) <= 1e-5 for a, b in zip(_pose(state.get("target")), reservation["target"])))

    def release_reservation(self, command_id):
        with self._lock:
            if self.pending_id == command_id:
                self.pending_id = None

    def ack_play(self, command_id):
        with self._lock:
            state = self.state
            if (self.pending_id != command_id or state.get("generation") != self.generation
                    or state.get("command_id") != command_id or state.get("command_kind") != "play"):
                return None
            phase = state.get("command_phase")
            if phase not in ("accepted", "complete", "rejected", "fault", "cancelled"):
                return None
            if phase not in ("fault", "cancelled"):
                self.pending_id = None
            return {"success": phase in ("accepted", "complete"), "phase": phase}

    def motion_busy(self):
        with self._lock:
            return (self.pending_id is not None or
                    (self.state.get("command_kind") == "play" and
                     self.state.get("command_phase") in ("accepted", "fault", "cancelled")))

    def mark_sent(self, command_id):
        with self._lock:
            self.pending_id = command_id

    def ack(self, command_id):
        with self._lock:
            return self._ack(command_id)

    def _ack(self, command_id):
        if self.pending_id != command_id:
            return None
        state = self.state
        if state.get("generation") != self.generation or state.get("command_id") != command_id:
            return None
        phase = state.get("command_phase")
        if phase == "accepted":
            self.pending_id = None
            return {
                "success": True,
                "phase": "accepted",
                "message": "点动已接受，手臂按这一步运动；模型会随实测角更新。",
            }
        if phase == "rejected":
            self.pending_id = None
            reason = state.get("command_reason")
            return {
                "success": False,
                "phase": "rejected",
                "message": REJECT_MESSAGES.get(reason, "点动被控制进程拒绝。"),
            }
        return None


def _reject(message):
    return {"ok": False, "message": message}
