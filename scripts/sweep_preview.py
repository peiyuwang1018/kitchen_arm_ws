#!/usr/bin/env python3
"""Play the friction sweep in MoveIt (fake hardware) and let MoveIt check every state.

Usage (through sweep_preview.sh, which sources ROS and the workspace):
    # terminal 1, arm NOT driven: no md_node, mapper or trajectory bridge running
    ros2 launch kitchen_arm_moveit_config demo.launch.py
    # optional, terminal 2: add the kitchen collision objects
    python3 scripts/kitchen_scene.py
    # terminal 3
    bash scripts/sweep_preview.sh --joints joint3,joint4      # default 4x faster than real
    bash scripts/sweep_preview.sh --check-only                # MoveIt check, no animation

Builds the same path as friction_sweep_test.sh (home -> prep -> J1 turned at prep ->
base_pose -> each joint up and down at every speed -> back home), asks move_group's
/check_state_validity for every 0.01 rad of it, then sends it to the fake
arm_controller so RViz shows the motion. Refuses to run while anything that drives
the real arm is up, because the console's mapper follows the same controller.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS))

import friction_sweep_test as fs  # noqa: E402
import gravity_hold_test as gh  # noqa: E402

DT = 0.05
REAL_ARM_NODES = ("candle", "md_node", "arm_joint_mapper", "trajectory_bridge", "motor_init", "teach_controller",
                  "gravity_hold_test", "friction_sweep_test", "arm_feedback_bridge")


def plan_samples(cfg: dict, joints: list, move_speed: float = 0.2, dt: float = DT) -> list:
    """(t, q, label) every dt along the path the friction sweep drives, in real time."""
    samples = []
    t = 0.0
    current = gh.HOME

    def add_profile(duration, at, label):
        nonlocal t
        steps = max(1, int(round(duration / dt)))
        for k in range(1, steps + 1):
            samples.append((t + k * duration / steps, at(k * duration / steps), label))
        t += duration

    samples.append((0.0, current, "home"))
    for step in fs.build_plan(cfg, joints):
        if step[0] == "move":
            goal, label = step[1], step[2]
            start = current
            duration = gh.move_duration(start, goal, move_speed)
            add_profile(duration, lambda s, a=start, b=goal, d=duration: gh.blend(a, b, s, d), label)
            current = goal
        elif step[0] == "pause":
            add_profile(step[1], lambda s, c=current: c, "pause")
        else:
            sweep = step[1]
            profile = fs.Trapezoid(sweep.start, sweep.end, sweep.speed, cfg["accel"])
            base = current
            label = f"{gh.JOINTS[sweep.joint]} {'up' if sweep.direction > 0 else 'down'} {sweep.speed:g}"
            add_profile(profile.duration,
                        lambda s, p=profile, b=base, j=sweep.joint: tuple(
                            p.at(s)[0] if i == j else v for i, v in enumerate(b)), label)
            current = samples[-1][1]
    for step in gh.return_route(cfg["base"][0]):
        start = current
        duration = gh.move_duration(start, step.target, move_speed)
        add_profile(duration, lambda s, a=start, b=step.target, d=duration: gh.blend(a, b, s, d), step.label)
        current = step.target
    return samples


def states_to_check(samples: list, resolution: float = 0.01) -> list:
    """Keep a sample whenever any joint moved by `resolution` since the last kept one."""
    kept = [samples[0]]
    for sample in samples[1:]:
        if max(abs(a - b) for a, b in zip(sample[1], kept[-1][1])) >= resolution:
            kept.append(sample)
    if kept[-1] is not samples[-1]:
        kept.append(samples[-1])
    return kept


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Preview the friction sweep in MoveIt")
    parser.add_argument("--config", type=Path, default=fs.CONFIG_FILE)
    parser.add_argument("--joints", default="", help="comma-separated subset, e.g. joint3,joint4")
    parser.add_argument("--speedup", type=float, default=4.0, help="animation faster than real time by this factor")
    parser.add_argument("--check-only", action="store_true", help="only ask MoveIt, do not animate")
    args = parser.parse_args(argv)

    cfg = fs.load_config(args.config)
    joints = [j.strip() for j in args.joints.split(",") if j.strip()] or cfg["order"]
    samples = plan_samples(cfg, joints)
    checks = states_to_check(samples)
    print(f"path: {samples[-1][0]:.0f} s real time, {len(checks)} states to check")

    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from moveit_msgs.srv import GetStateValidity
    from trajectory_msgs.msg import JointTrajectoryPoint

    rclpy.init()
    node = Node("sweep_preview")
    try:
        end = time.monotonic() + 1.5  # let discovery fill the graph
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        live = [n for n in node.get_node_names() if any(key in n for key in REAL_ARM_NODES)]
        if live or node.count_publishers("/md/joint_states"):
            print(f"REFUSED: nodes that drive the real arm are running {live or ['/md/joint_states']}.\n"
                  "Stop them first: bash scripts/stop_kitchen_arm.sh, then start only demo.launch.py.")
            return 2

        client = node.create_client(GetStateValidity, "/check_state_validity")
        if not client.wait_for_service(timeout_sec=10.0):
            print("move_group is not running: ros2 launch kitchen_arm_moveit_config demo.launch.py")
            return 2
        bad = []
        for t, q, label in checks:
            request = GetStateValidity.Request()
            request.group_name = "arm"
            request.robot_state.joint_state.name = list(gh.JOINTS)
            request.robot_state.joint_state.position = [float(v) for v in q]
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            result = future.result()
            if result is None:
                print("check_state_validity did not answer")
                return 2
            if not result.valid:
                pairs = sorted({f"{c.contact_body_1}-{c.contact_body_2}" for c in result.contacts})
                bad.append((t, q, label, pairs))
        if bad:
            print(f"\nMoveIt reports {len(bad)} invalid states, first ones:")
            for t, q, label, pairs in bad[:10]:
                print(f"  t={t:6.1f} s  {label:<18} q=[{', '.join(f'{v:+.3f}' for v in q)}]  {', '.join(pairs) or '(limits or constraints)'}")
        else:
            print("MoveIt: all states valid (self-collision, joint limits, and the scene if it is loaded)")
        if args.check_only:
            return 1 if bad else 0

        action = ActionClient(node, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        if not action.wait_for_server(timeout_sec=10.0):
            print("arm_controller action not available")
            return 2
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(gh.JOINTS)
        for t, q, _ in samples[1:]:
            point = JointTrajectoryPoint()
            point.positions = [float(v) for v in q]
            scaled = t / args.speedup
            point.time_from_start = Duration(sec=int(scaled), nanosec=int((scaled % 1) * 1e9))
            goal.trajectory.points.append(point)
        print(f"animating in RViz: {samples[-1][0] / args.speedup:.0f} s")
        future = action.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        handle = future.result()
        if handle is None or not handle.accepted:
            print("trajectory rejected by arm_controller")
            return 2
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=samples[-1][0] / args.speedup + 30)
        print("done" if result_future.done() else "timed out waiting for the controller")
        return 1 if bad else 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
