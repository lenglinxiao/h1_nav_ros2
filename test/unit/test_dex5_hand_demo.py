import importlib.util
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[2] / "scripts" / "dex5_hand_demo.py"


def load_demo():
    spec = importlib.util.spec_from_file_location("dex5_hand_demo", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_open_and_close_targets_have_twenty_joints():
    demo = load_demo()
    assert demo.OPEN_Q == [0.0] * 20
    assert len(demo.CLOSE_Q) == 20
    assert demo.CLOSE_Q[1:4] == [1.25, 1.33, 1.13]
    assert demo.CLOSE_Q[16:] == [0.3, 1.0, 0.9, 0.8]


def test_lerp_starts_at_current_pose_and_ends_at_target():
    demo = load_demo()
    start = [0.2] * 20
    goal = demo.CLOSE_Q
    assert demo.lerp(start, goal, 0.0) == start
    assert demo.lerp(start, goal, 1.0) == goal
    mid = demo.lerp(start, goal, 0.5)
    assert abs(mid[1] - (0.2 + 1.25) / 2) < 1e-9
