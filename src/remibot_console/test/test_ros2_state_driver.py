import json
import unittest

from PySide6.QtWidgets import QApplication

from kitchen_qt.backend.ros2_state_driver import (
    Ros2StateDriver,
    TransitionRequestTracker,
)


class FakeString:
    def __init__(self) -> None:
        self.data = ""


class RecordingPublisher:
    def __init__(self) -> None:
        self.messages = []

    def publish(self, message) -> None:
        self.messages.append(message)


class _Fake:
    def __init__(self, **kw) -> None:
        self.__dict__.update(kw)


class FakeDuration(_Fake):
    pass


class FakePoint(_Fake):
    pass


class FakeRobotTrajectory:
    def __init__(self) -> None:
        self.joint_trajectory = _Fake(header=_Fake(frame_id=""), joint_names=[], points=[])


class FakeDisplayTrajectory:
    def __init__(self) -> None:
        self.model_id = ""
        self.trajectory = []
        self.trajectory_start = _Fake(joint_state=_Fake(name=[], position=[]))


class TransitionRequestTrackerTest(unittest.TestCase):
    def test_request_id_matches_once_and_timeout_removes_pending(self):
        ids = iter(("first-id", "second-id"))
        tracker = TransitionRequestTracker(
            5.0,
            id_factory=lambda: next(ids),
        )
        first = tracker.issue("READY", "CW", 10.0)
        second = tracker.issue("STOWED", "CW", 11.0)
        self.assertEqual(first.request_id, "first-id")
        self.assertIs(tracker.resolve("unknown-id"), None)
        self.assertEqual(tracker.resolve("first-id"), first)
        self.assertIs(tracker.resolve("first-id"), None)
        self.assertEqual(tracker.expire(15.9), [])
        self.assertEqual(tracker.expire(16.0), [second])
        self.assertEqual(len(tracker), 0)


class Ros2StateDriverTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        # A full QApplication keeps later widget tests in the same process valid.
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self) -> None:
        self.now = 100.0
        self.driver = Ros2StateDriver(
            request_timeout_sec=5.0,
            monotonic_fn=lambda: self.now,
        )
        self.publisher = RecordingPublisher()
        self.driver.available = True
        self.driver.command_pub = self.publisher
        self.driver._String = FakeString
        self.results = []
        self.driver.subscribe_request_result(
            lambda accepted, reason: self.results.append((accepted, reason))
        )

    def tearDown(self) -> None:
        self.driver.available = False
        self.driver._timeout_timer.stop()

    def test_uuid_request_is_matched_only_by_exact_result_id(self):
        accepted, reason = self.driver.request_transition("ready")
        self.assertTrue(accepted)
        self.assertIn("awaiting state manager", reason)
        payload = json.loads(self.publisher.messages[-1].data)
        self.assertEqual(payload["transition"], "READY")
        self.assertEqual(len(payload["request_id"]), 32)
        self.assertEqual(self.driver.pending_request_count, 1)

        unrelated = FakeString()
        unrelated.data = json.dumps(
            {"request_id": "another-client", "accepted": True, "reason": "ok"}
        )
        self.driver._on_result_message(unrelated)
        self.assertEqual(self.results, [])
        self.assertEqual(self.driver.pending_request_count, 1)

        reply = FakeString()
        reply.data = json.dumps(
            {
                "request_id": payload["request_id"],
                "accepted": True,
                "reason": "raise accepted",
            }
        )
        self.driver._on_result_message(reply)
        self.assertEqual(self.results, [(True, "raise accepted")])
        self.assertEqual(self.driver.pending_request_count, 0)

    def test_replay_request_carries_the_recording_id(self):
        self.driver.request_transition("REPLAYING", name="teach_20261203_163029")
        payload = json.loads(self.publisher.messages[-1].data)
        self.assertEqual(payload["transition"], "REPLAYING")
        self.assertEqual(payload["name"], "teach_20261203_163029")
        self.driver.request_transition("PREP_POSE")
        self.assertNotIn("name", json.loads(self.publisher.messages[-1].data))

    def test_replay_name_and_lead_in_reach_the_snapshot(self):
        message = FakeString()
        message.data = json.dumps({"layer2_state": "READY", "layer3_state": "REPLAYING", "current_tool": 0,
                                   "mode": "AUTO", "estop": False, "stir_phase": "REPLAY_RUN",
                                   "replay_name": "teach_x", "replay_lead_in": 0.5})
        self.driver._on_state_message(message)
        self.app.processEvents()
        snap = self.driver.state_snapshot()
        self.assertEqual(snap.operation_phase, "REPLAY_RUN")
        self.assertEqual(snap.replay_name, "teach_x")
        self.assertAlmostEqual(snap.replay_lead_in, 0.5)

    def test_preview_publishes_a_display_trajectory(self):
        ok, reason = self.driver.preview_trajectory(["j1"], [0.0, 0.05], [(0.1,), (0.2,)])
        self.assertFalse(ok)
        self.assertIn("not started", reason)
        preview = RecordingPublisher()
        self.driver.preview_pub = preview
        self.driver._preview_msgs = (FakeDisplayTrajectory, FakeRobotTrajectory, FakePoint, FakeDuration)
        names = ["joint1", "joint2"]
        times = [0.0, 0.05, 1.5]
        positions = [(0.0, 0.5), (0.01, 0.5), (0.3, 0.6)]
        ok, reason = self.driver.preview_trajectory(names, times, positions)
        self.assertTrue(ok, reason)
        self.assertIn("1.5 s", reason)
        message = preview.messages[-1]
        self.assertEqual(message.model_id, "kitchen_arm")
        joint_trajectory = message.trajectory[0].joint_trajectory
        self.assertEqual(joint_trajectory.joint_names, names)
        self.assertEqual(joint_trajectory.header.frame_id, "base_link")
        self.assertEqual(len(joint_trajectory.points), 3)
        last = joint_trajectory.points[-1]
        self.assertEqual((last.time_from_start.sec, last.time_from_start.nanosec), (1, 500_000_000))
        self.assertEqual(last.positions, [0.3, 0.6])
        self.assertEqual(message.trajectory_start.joint_state.position, [0.0, 0.5])
        self.assertFalse(self.driver.preview_trajectory(names, [0.0], [(0.0, 0.5)])[0])

    def test_missing_result_times_out_and_user_can_retry(self):
        self.driver.request_transition("PREP_POSE")
        self.now = 105.0
        self.driver._check_request_timeouts()
        self.assertEqual(self.driver.pending_request_count, 0)
        self.assertEqual(len(self.results), 1)
        self.assertFalse(self.results[0][0])
        self.assertIn("Request timed out; please retry", self.results[0][1])

        accepted, _reason = self.driver.request_transition("PREP_POSE")
        self.assertTrue(accepted)
        self.assertEqual(self.driver.pending_request_count, 1)

    def test_transient_state_payload_updates_snapshot(self):
        snapshots = []
        self.driver.subscribe_state(snapshots.append)
        message = FakeString()
        message.data = json.dumps(
            {
                "layer2_state": "READY",
                "layer3_state": "PREP_POSE",
                "current_tool": 0,
                "mode": "AUTO",
                "estop": False,
                "stir_phase": "MOVING_TO_STIR_START",
            }
        )
        self.driver._on_state_message(message)
        snapshot = self.driver.state_snapshot()
        self.assertEqual(snapshot.layer2_state, "READY")
        self.assertEqual(snapshot.layer3_state, "PREP_POSE")
        self.assertEqual(snapshot.operation_phase, "MOVING_TO_STIR_START")
        self.assertEqual(snapshots[-1], snapshot)


if __name__ == "__main__":
    unittest.main()
