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
