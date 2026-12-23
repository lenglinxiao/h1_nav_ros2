"""Jog admission for the arm preview. No ROS process and no robot I/O."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/h1_2_nav_tools"))

from h1_2_nav_tools.arm_preview_sync import TeachFeedback, teach_launch_args


def _state(**overrides):
    pose = [0, 0, 0, 0, 0, 0, 0]
    state = {
        "enabled": True,
        "generation": 1,
        "seq": 1,
        "motion": "idle",
        "command_id": 0,
        "command_phase": "",
        "command_reason": "",
        "weight": 1,
        "target": pose,
        "actual": pose,
        "state_age": 0.01,
    }
    state.update(overrides)
    return state


def _ready(feedback, **overrides):
    feedback.begin_generation()
    payload = _state(generation=feedback.generation, **overrides)
    import json
    assert feedback.observe_line("TEACH_STATE " + json.dumps(payload), 10.0)["generation"] == feedback.generation
    return payload["target"]


def test_launch_args_carry_generation_for_read_and_output():
    read_only = teach_launch_args(["/bin/teach"], "grab.yaml", "eth0", "/tmp/out.yaml", 3)
    assert read_only[read_only.index("--teach-generation") + 1] == "3"
    assert "--teach-enable-on-start" not in read_only
    enabled = teach_launch_args(["/bin/teach"], "grab.yaml", "eth0", "/tmp/out.yaml", 4, True, "chest")
    assert enabled[enabled.index("--teach-generation") + 1] == "4"
    assert "--teach-enable-on-start" in enabled
    assert enabled[enabled.index("--teach-pose") + 1] == "chest"


def test_jog_requires_fresh_matching_target_and_sends_one_id():
    feedback = TeachFeedback()
    target = _ready(feedback)
    decision = feedback.reserve_jog(1, "+", target, 10.1)
    assert decision["ok"] is True
    assert decision["line"] == "jog 1 + 1"
    left_feedback = TeachFeedback()
    left_target = _ready(left_feedback, side="left")
    left = left_feedback.reserve_jog(1, "+", left_target, 10.1, "left")
    assert left["ok"] is True
    assert left["line"] == "jog left 1 + 1"
    feedback.mark_sent(decision["command_id"])
    assert feedback.reserve_jog(1, "+", target, 10.2)["ok"] is False
    assert feedback.ack(decision["command_id"]) is None

    import json
    accepted = _state(generation=1, seq=2, motion="moving", command_id=1, command_phase="accepted")
    feedback.observe_line("TEACH_STATE " + json.dumps(accepted), 10.3)
    ack = feedback.ack(1)
    assert ack["success"] is True
    assert ack["phase"] == "accepted"
    assert feedback.reserve_jog(1, "+", target, 10.4)["ok"] is False

    done = _state(generation=1, seq=3, target=[0.05, 0, 0, 0, 0, 0, 0], actual=[0.05, 0, 0, 0, 0, 0, 0],
                  command_id=1, command_phase="complete")
    feedback.observe_line("TEACH_STATE " + json.dumps(done), 10.5)
    next_target = done["target"]
    assert feedback.reserve_jog(1, "+", target, 10.6)["ok"] is False
    assert feedback.reserve_jog(1, "+", next_target, 10.6)["line"] == "jog 1 + 2"


def test_stale_limit_and_old_generation_do_not_send():
    feedback = TeachFeedback()
    target = _ready(feedback)
    assert "过期" in feedback.reserve_jog(1, "+", target, 12.0)["message"]
    feedback.observe_line("TEACH_STATE " + __import__("json").dumps(_state(generation=1, state_age=0.2)), 10.2)
    assert "陈旧" in feedback.reserve_jog(1, "+", target, 10.2)["message"]
    target = _ready(feedback, target=[1.57, 0, 0, 0, 0, 0, 0], actual=[1.57, 0, 0, 0, 0, 0, 0])
    assert "限位" in feedback.reserve_jog(1, "+", target, 10.1)["message"]
    assert feedback.observe_line("TEACH_STATE " + __import__("json").dumps(_state(generation=1)), 10.2) is None
    assert feedback.reserve_jog(1, "+", target, 10.2)["ok"] is False


def test_rejected_ack_clears_pending_and_timeout_blocks_the_next_jog():
    feedback = TeachFeedback()
    target = _ready(feedback)
    first = feedback.reserve_jog(2, "-", target, 10.0)
    feedback.mark_sent(first["command_id"])
    rejected = _state(generation=1, command_id=1, command_phase="rejected", command_reason="busy")
    feedback.observe_line("TEACH_STATE " + __import__("json").dumps(rejected), 10.1)
    assert feedback.ack(1)["success"] is False
    assert feedback.reserve_jog(2, "-", target, 10.1)["ok"] is True

    blocked = TeachFeedback()
    target = _ready(blocked)
    pending = blocked.reserve_jog(3, "+", target, 10.0)
    blocked.mark_sent(pending["command_id"])
    assert blocked.ack(pending["command_id"]) is None
    assert "尚未确认" in blocked.reserve_jog(3, "+", target, 10.2)["message"]


def test_play_reservation_blocks_jog_and_rechecks_fresh_poses():
    import json
    feedback = TeachFeedback()
    target = _ready(feedback)
    reserved = feedback.reserve_play(10.1)
    assert reserved["ok"]
    assert feedback.reserve_jog(1, "+", target, 10.1)["ok"] is False
    assert feedback.play_still_valid(reserved, 10.1)
    changed = _state(actual=[0.006, 0, 0, 0, 0, 0, 0])
    feedback.observe_line("TEACH_STATE " + json.dumps(changed), 10.2)
    assert not feedback.play_still_valid(reserved, 10.2)
    feedback.release_reservation(reserved["command_id"])
    assert feedback.reserve_jog(1, "+", target, 10.2)["ok"]


def test_play_ack_requires_kind_and_id_and_motion_stays_busy():
    import json
    feedback = TeachFeedback()
    target = _ready(feedback)
    reserved = feedback.reserve_play(10.0)
    command_id = reserved["command_id"]
    feedback.observe_line("TEACH_STATE " + json.dumps(_state(command_id=command_id,
        command_phase="accepted", command_kind="jog")), 10.1)
    assert feedback.ack_play(command_id) is None
    feedback.observe_line("TEACH_STATE " + json.dumps(_state(command_id=command_id,
        command_phase="accepted", command_kind="play", motion="moving")), 10.2)
    assert feedback.ack_play(command_id) == {"success": True, "phase": "accepted"}
    assert feedback.motion_busy()
    assert not feedback.reserve_jog(1, "+", target, 10.2)["ok"]


def test_play_accepts_recorded_pose_error_and_rejects_stale_feedback():
    feedback = TeachFeedback()
    _ready(feedback, actual=[0.50, 0, 0, 0.40, 0, 0, 0])
    assert feedback.reserve_play(10.1)["ok"]
    feedback = TeachFeedback()
    _ready(feedback)
    assert not feedback.reserve_play(11.6)["ok"]


def test_play_reports_specific_rejection_without_reserving():
    cases = [
        ({"enabled": False}, "尚未启用"),
        ({"weight": 0.5}, "权重"),
        ({"motion": "moving"}, "已有动作"),
        ({"state_age": 0.2}, "陈旧"),
        ({"actual": None}, "无效"),
        ({"actual": [2, 0, 0, 0, 0, 0, 0]}, "限位"),
    ]
    for state, message in cases:
        feedback = TeachFeedback()
        _ready(feedback, **state)
        decision = feedback.reserve_play(10.1)
        assert not decision["ok"] and message in decision["message"]
        assert feedback.pending_id is None
    feedback = TeachFeedback()
    _ready(feedback)
    assert "过期" in feedback.reserve_play(11.6)["message"]
    feedback.mark_sent(5)
    assert "尚未确认" in feedback.reserve_play(10.1)["message"]


def test_play_accepts_the_pose_that_previously_exceeded_tolerance():
    feedback = TeachFeedback()
    _ready(feedback, target=[-0.461489, -0.202247, 0.137563, 0.358841, -1.09102, 0.0627828, 0.038703],
           actual=[-0.327991, -0.181487, 0.150004, 0.489732, -1.08709, 0.0762651, 0.057806])
    decision = feedback.reserve_play(10.1)
    assert decision["ok"]
    assert feedback.pending_id == decision["command_id"]
