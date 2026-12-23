"""Load and collision-check one saved task for the Unitree route daemon."""

from pathlib import Path
import sys
import time

from .arm_action_collision import check_action_path
from .arm_action_tasks import ArmActionError, ArmActionStore, hand_sides, limits_for, route_task_issue


def check_left_hand_channels():
    try:
        import rclpy
        from rclpy.context import Context
    except ImportError as exc:
        raise ValueError("Cannot check Dex5 channels: ROS Python is unavailable.") from exc
    context = Context()
    node = None
    try:
        rclpy.init(args=[], context=context)
        node = rclpy.create_node("route_dex5_preflight", context=context, enable_rosout=False)
        deadline = time.monotonic() + 1.0
        stable_since = None
        counts = None
        while time.monotonic() < deadline:
            counts = (
                node.count_publishers("/dex5/left/cmd"),
                node.count_subscribers("/dex5/left/cmd"),
                node.count_publishers("/dex5/left/state"),
            )
            now = time.monotonic()
            if counts == (0, 1, 1):
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= 0.2:
                    return
            else:
                stable_since = None
            time.sleep(0.05)
    except Exception as exc:
        raise ValueError(f"Cannot check Dex5 channels: {exc}") from exc
    finally:
        if node is not None:
            node.destroy_node()
        if context.ok():
            context.shutdown()
    raise ValueError(f"Dex5 left command publishers/subscribers and state publishers must be (0, 1, 1); found {counts}.")


def _prepare_task(workspace, task_id, actual_right, actual_left=None):
    root = Path(workspace)
    if not root.is_absolute():
        raise ValueError("The workspace path must be absolute.")
    task = ArmActionStore(root / "config" / "arm_action_tasks").get_task(task_id)
    arm = task["arm"]
    points = task["points"]
    if arm == "left" and actual_left is None:
        raise ValueError("Left-arm route playback requires a measured left-arm pose.")
    issue = route_task_issue(task)
    if issue:
        raise ValueError(issue)
    start = [float(angle) for angle in (actual_left if arm == "left" else actual_right)]
    limits = limits_for(arm)
    if len(start) != len(limits) or any(
        not low <= angle <= high for angle, (low, high) in zip(start, limits)
    ):
        raise ValueError(f"Measured {arm}-arm angles are invalid or outside the joint limits.")
    if arm == "left":
        points = [*points, {"name": "收臂", "joints": start, "duration": 1.0, "source": "measured"}]
    if sum(point["duration"] + (3.0 if hand_sides(point) else 0.0) for point in points) > 60.0:
        raise ValueError("The saved durations exceed the 60-second route action limit.")
    if arm == "left":
        check_action_path(start, points, arm=arm)
    else:
        check_action_path(start, points)
    return arm, points


def prepare_task(workspace, task_id, actual):
    """Keep the original one-arm preflight contract for legacy callers."""
    return _prepare_task(workspace, task_id, actual)[1]


def main():
    try:
        _, workspace, task_id, *actual = sys.argv
        if len(actual) not in (7, 14):
            raise ValueError("Expected 7 right-arm angles and optionally 7 left-arm angles.")
        dual_arm = len(actual) == 14
        arm, points = _prepare_task(workspace, task_id, actual[:7], actual[7:] if dual_arm else None)
        if any(map(hand_sides, points)):
            check_left_hand_channels()
    except (ArmActionError, OSError, ValueError) as exc:
        print("error", " ".join(str(exc).splitlines()), flush=True)
        return 1

    fields = ["ok", str(len(points))]
    if dual_arm:
        fields.append(arm)
    for point in points:
        fields.extend(str(value) for value in (point["duration"], *point["joints"]))
        if dual_arm:
            fields.append(point.get("left_hand", "none"))
    print(" ".join(fields), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
