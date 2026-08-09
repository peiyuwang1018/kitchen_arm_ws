"""Unit tests for the lift firmware parser and fake serial transport."""

from __future__ import annotations

import unittest

import rclpy
from std_msgs.msg import Int32

from remibot_console.lift_driver import (
    EventLine,
    InfoLine,
    LiftDriver,
    ProtocolParseError,
    StatusLine,
    parse_protocol_line,
)


class FakeSerial:
    def __init__(self, **_kwargs) -> None:
        self.received = bytearray()
        self.written: list[bytes] = []
        self.closed = False

    @property
    def in_waiting(self) -> int:
        return len(self.received)

    def read(self, count: int) -> bytes:
        result = bytes(self.received[:count])
        del self.received[:count]
        return result

    def write(self, data: bytes) -> int:
        self.written.append(data)
        return len(data)

    def close(self) -> None:
        self.closed = True

    def queue(self, *lines: str) -> None:
        for line in lines:
            self.received.extend(f"{line}\n".encode("utf-8"))


class ProtocolParserTest(unittest.TestCase):
    def test_status_line(self) -> None:
        parsed = parse_protocol_line(
            "STATUS homed=1 pos=12345 limit=0 moving=1 target=65000"
        )
        self.assertEqual(
            parsed,
            StatusLine(True, 12345, False, True, 65000),
        )

    def test_known_and_unknown_events_are_forwardable(self) -> None:
        self.assertEqual(
            parse_protocol_line("EVENT reached 65000"),
            EventLine("EVENT reached 65000", "reached", 65000),
        )
        self.assertEqual(
            parse_protocol_line("EVENT firmware_notice"),
            EventLine("EVENT firmware_notice", "firmware_notice"),
        )

    def test_information_line(self) -> None:
        self.assertEqual(parse_protocol_line("Arduino ready"), InfoLine("Arduino ready"))

    def test_malformed_structured_lines_fail_loudly(self) -> None:
        bad_lines = [
            "STATUS homed=2 pos=0 limit=0 moving=0 target=0",
            "STATUS homed=1 pos=0 moving=0 target=0",
            "STATUS homed=1 pos=nope limit=0 moving=0 target=0",
            "EVENT",
            "EVENT reached",
            "EVENT reached nope",
        ]
        for line in bad_lines:
            with self.subTest(line=line), self.assertRaises(ProtocolParseError):
                parse_protocol_line(line)


class LiftDriverFakeSerialTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        if rclpy.ok():
            rclpy.shutdown()

    def setUp(self) -> None:
        self.now = 100.0
        self.serial = FakeSerial()
        self.node = LiftDriver(
            serial_factory=lambda **_kwargs: self.serial,
            monotonic_fn=lambda: self.now,
        )
        self.assertTrue(self.node._connect_serial())

    def tearDown(self) -> None:
        self.node.destroy_node()

    def test_connect_queries_status_and_applies_serial_input(self) -> None:
        self.assertEqual(self.serial.written, [b"STATUS\n"])
        self.serial.queue(
            "Boot complete",
            "STATUS homed=1 pos=120 limit=0 moving=1 target=65000",
            "EVENT reached 65000",
        )
        self.node._read_serial()
        state = self.node.state
        self.assertTrue(state.homed)
        self.assertEqual(state.position, 65000)
        self.assertFalse(state.moving)
        self.assertEqual(state.target, 65000)

    def test_goto_topic_requires_homing_then_times_out(self) -> None:
        self.assertEqual(self.node.up_position, 76500)
        self.assertEqual(self.node.command_timeout_sec, 120.0)
        target = Int32(data=76500)
        writes_before_goto = list(self.serial.written)
        self.node._on_goto_cmd(target)
        self.assertEqual(self.serial.written, writes_before_goto)
        self.assertFalse(self.node.state.moving)

        self.node._handle_firmware_line("EVENT homed")
        self.node._on_goto_cmd(Int32(data=77001))
        self.assertEqual(self.serial.written, writes_before_goto)

        self.node._on_goto_cmd(target)
        self.assertEqual(self.serial.written[-1], b"76500\n")
        self.assertTrue(self.node.state.moving)

        published: list[str] = []
        self.node._publish_event = published.append
        self.now += self.node.command_timeout_sec + 0.1
        self.node._check_motion_timeout()
        self.assertEqual(published, ["EVENT timeout"])
        self.assertFalse(self.node.state.moving)


if __name__ == "__main__":
    unittest.main()
