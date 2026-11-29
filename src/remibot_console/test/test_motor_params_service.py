import json
import unittest

import rclpy

from remibot_interfaces.srv import (
    DiscoverMotors,
    ReadMotorRegister,
    SendTestMotorCommand,
    WriteMotorRegister,
)
from remibot_console.motor_params_service import MotorParamsService


class MotorParamsServiceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = MotorParamsService()

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_discover_is_explicitly_mock(self):
        response = self.node._discover(
            DiscoverMotors.Request(), DiscoverMotors.Response()
        )
        motors = json.loads(response.motors_json)
        self.assertTrue(response.success)
        self.assertTrue(response.mock)
        self.assertEqual([item["id"] for item in motors[-2:]], [21, 42])

    def test_register_write_and_read_are_in_memory(self):
        write_request = WriteMotorRegister.Request()
        write_request.motor_id = 21
        write_request.register_name = "kp"
        write_request.value_json = "27.5"
        write_response = self.node._write_register(
            write_request, WriteMotorRegister.Response()
        )
        self.assertTrue(write_response.success)
        self.assertIn("no CAN write", write_response.message)

        read_request = ReadMotorRegister.Request()
        read_request.motor_id = 21
        read_request.register_name = "kp"
        read_response = self.node._read_register(
            read_request, ReadMotorRegister.Response()
        )
        self.assertEqual(json.loads(read_response.value_json), 27.5)

    def test_command_guard_rejects_disabled_and_arm_output(self):
        request = SendTestMotorCommand.Request()
        request.motor_id = 21
        request.mode = "angle"
        request.value = 1.0
        request.output_enabled = False
        response = self.node._send_test_command(
            request, SendTestMotorCommand.Response()
        )
        self.assertFalse(response.success)
        self.assertFalse(response.can_transmitted)

        request.motor_id = 11
        request.output_enabled = True
        response = self.node._send_test_command(
            request, SendTestMotorCommand.Response()
        )
        self.assertFalse(response.success)
        self.assertIn("arm motor IDs", response.message)
        self.assertFalse(response.can_transmitted)


if __name__ == "__main__":
    unittest.main()

