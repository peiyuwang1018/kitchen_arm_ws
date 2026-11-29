from pathlib import Path
import tempfile
import unittest

from remibot_console.motor_params import (
    CandletoolMotorParams,
    CommandFailed,
    CommandResult,
    MockMotorParamsStore,
    MotorLayout,
    MotorLayoutError,
    MotorParamsError,
)


LAYOUT_PATH = Path(__file__).parents[1] / "config" / "motor_layout.yaml"


class FakeRunner:
    def __init__(self, responses):
        self.responses = list(responses)
        self.commands = []

    def run(self, argv):
        self.commands.append(tuple(argv))
        return self.responses.pop(0)


class MotorLayoutTest(unittest.TestCase):
    def test_strict_arm_ids_and_unknown_test_role(self):
        layout = MotorLayout.from_yaml(LAYOUT_PATH)
        self.assertEqual(layout.arm_ids, frozenset({11, 12, 13, 14, 15}))
        self.assertEqual(layout.motor_id_for_joint("joint4"), 14)
        self.assertEqual(layout.joint_for_motor_id(12), "joint2")
        self.assertEqual(layout.role_for(11), "arm")
        self.assertEqual(layout.role_for(21), "test")

    def test_invalid_layout_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "layout.yaml"
            path.write_text(
                "schema_version: 1\nunknown_motor_role: test\narm_motors: []\n",
                encoding="utf-8",
            )
            with self.assertRaises(MotorLayoutError):
                MotorLayout.from_yaml(path)


class CandletoolMotorParamsTest(unittest.TestCase):
    def test_discover_builds_command_and_parses_text(self):
        runner = FakeRunner(
            [CommandResult(0, "found id=21 model=MD80\nfound id=11 model=MD80\n")]
        )
        result = CandletoolMotorParams(runner).discover()
        self.assertEqual(runner.commands, [("candletool", "md", "discover")])
        self.assertEqual([item["id"] for item in result["motors"]], [11, 21])

    def test_info_parses_key_value_output(self):
        runner = FakeRunner(
            [CommandResult(0, "Model: MD80\nFirmware: 2.3.1\nBus voltage: 24.2\n")]
        )
        result = CandletoolMotorParams(runner).info(11)
        self.assertEqual(
            runner.commands,
            [("candletool", "md", "info", "11")],
        )
        self.assertEqual(result["fields"]["model"], "MD80")
        self.assertEqual(result["fields"]["bus_voltage"], 24.2)

    def test_register_read_and_write_are_structured(self):
        runner = FakeRunner(
            [
                CommandResult(0, "kp = 18.5\n"),
                CommandResult(0, "OK\n"),
            ]
        )
        client = CandletoolMotorParams(runner)
        read = client.read_register(21, "kp")
        write = client.write_register(21, "kd", 0.75)
        self.assertEqual(read["value"], 18.5)
        self.assertEqual(write["value"], 0.75)
        self.assertEqual(
            runner.commands[-1],
            ("candletool", "md", "register", "write", "21", "kd", "0.75"),
        )

    def test_nonzero_exit_raises_without_hiding_stderr(self):
        runner = FakeRunner([CommandResult(2, "", "device unavailable")])
        with self.assertRaisesRegex(CommandFailed, "device unavailable"):
            CandletoolMotorParams(runner).discover()


class MockMotorParamsStoreTest(unittest.TestCase):
    def setUp(self):
        self.layout = MotorLayout.from_yaml(LAYOUT_PATH)
        self.store = MockMotorParamsStore(self.layout)

    def test_discovery_contains_arm_and_dynamic_test_motors(self):
        discovered = self.store.discover()
        self.assertTrue(discovered["mock"])
        self.assertEqual(
            [item["id"] for item in discovered["motors"] if item["role"] == "test"],
            [21, 42],
        )

    def test_mock_register_round_trip(self):
        self.store.write_register(11, "kp", 23.0)
        self.assertEqual(self.store.read_register(11, "kp")["value"], 23.0)

    def test_sandbox_output_guard_and_arm_id_isolation(self):
        with self.assertRaisesRegex(MotorParamsError, "OUTPUT ENABLED"):
            self.store.send_test_command(21, "angle", 1.0, output_enabled=False)
        with self.assertRaisesRegex(MotorParamsError, "arm motor IDs"):
            self.store.send_test_command(11, "angle", 1.0, output_enabled=True)
        result = self.store.send_test_command(
            21, "velocity", 2.5, output_enabled=True
        )
        self.assertTrue(result["mock"])
        self.assertFalse(result["can_transmitted"])


if __name__ == "__main__":
    unittest.main()
