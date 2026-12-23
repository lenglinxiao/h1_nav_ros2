#!/usr/bin/env python3
"""Minimal right-hand open/close demo.

Default mode only reads rt/dex5/right/state.
Pass --open or --close to interpolate and publish rt/dex5/right/cmd.
This demo does not command the arm.
"""

from __future__ import annotations

import argparse
import time


JOINT_COUNT = 20
OPEN_Q = [0.0] * JOINT_COUNT
# Same unverified fist guess currently used by grab_pull. Not calibrated on this hand.
CLOSE_Q = [
    0.0, 1.25, 1.33, 1.13,
    0.0, 1.25, 1.33, 1.13,
    0.0, 1.25, 1.33, 1.13,
    0.0, 1.25, 1.33, 1.13,
    0.3, 1.0, 0.9, 0.8,
]


def lerp(start, goal, ratio):
    ratio = min(1.0, max(0.0, ratio))
    if ratio <= 0.0:
        return list(start)
    if ratio >= 1.0:
        return list(goal)
    return [s + (g - s) * ratio for s, g in zip(start, goal)]


def parse_args():
    parser = argparse.ArgumentParser(description="Read or move the right Dex5 hand only.")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--open", action="store_true", help="interpolate to the open pose")
    action.add_argument("--close", action="store_true", help="interpolate to the close pose")
    parser.add_argument("--seconds", type=float, default=2.0, help="interpolation time")
    parser.add_argument("--rate", type=float, default=50.0, help="publish rate in Hz")
    parser.add_argument("--kp", type=float, default=0.5, help="unverified starter gain")
    parser.add_argument("--kd", type=float, default=0.02, help="unverified starter gain")
    parser.add_argument("--timeout", type=float, default=5.0, help="seconds to wait for state")
    return parser.parse_args()


def main():
    args = parse_args()
    if args.seconds <= 0.0 or args.rate <= 0.0:
        raise SystemExit("seconds and rate must be positive")

    import rclpy
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from unitree_hg.msg import HandCmd, HandState, MotorCmd

    rclpy.init()
    node = rclpy.create_node("dex5_hand_demo")
    qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    latest = {"msg": None}

    def on_state(msg):
        latest["msg"] = msg

    node.create_subscription(HandState, "/dex5/right/state", on_state, qos)
    publisher = None
    if args.open or args.close:
        publisher = node.create_publisher(HandCmd, "/dex5/right/cmd", qos)

    deadline = time.time() + args.timeout
    while latest["msg"] is None and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if latest["msg"] is None:
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit("no /dex5/right/state sample; start dex5_anemone and check USB first")

    start = [float(motor.q) for motor in latest["msg"].motor_state]
    print(f"state joints: {len(start)}")
    print("current q:", " ".join(f"{q:.3f}" for q in start))
    if len(start) != JOINT_COUNT:
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(f"expected {JOINT_COUNT} joints, got {len(start)}")

    if not args.open and not args.close:
        print("listen only; no HandCmd published")
        node.destroy_node()
        rclpy.shutdown()
        return

    goal = OPEN_Q if args.open else CLOSE_Q
    print("target q:", " ".join(f"{q:.3f}" for q in goal))
    steps = max(1, int(args.seconds * args.rate))
    period = 1.0 / args.rate
    for step in range(steps + 1):
        rclpy.spin_once(node, timeout_sec=0.0)
        command = HandCmd()
        command.motor_cmd = []
        for q in lerp(start, goal, step / steps):
            motor = MotorCmd()
            motor.mode = 1
            motor.q = float(q)
            motor.dq = 0.0
            motor.tau = 0.0
            motor.kp = float(args.kp)
            motor.kd = float(args.kd)
            command.motor_cmd.append(motor)
        publisher.publish(command)
        time.sleep(period)

    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.05)
    if latest["msg"] is not None:
        end = [float(motor.q) for motor in latest["msg"].motor_state]
        print("final q:", " ".join(f"{q:.3f}" for q in end))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
