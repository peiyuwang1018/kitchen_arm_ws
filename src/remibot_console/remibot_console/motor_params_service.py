"""Mock-only ROS2 motor parameter service skeleton for Iteration 4."""

from __future__ import annotations

import json

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from remibot_interfaces.srv import (
    DiscoverMotors,
    GetMotorInfo,
    ReadMotorRegister,
    SendTestMotorCommand,
    WriteMotorRegister,
)

from .motor_params import MockMotorParamsStore, MotorLayout, MotorParamsError


class MotorParamsService(Node):
    """Expose typed motor-parameter services backed only by in-memory data."""

    def __init__(self) -> None:
        super().__init__("motor_params_service")
        self.declare_parameter("mock_only", True)
        if not bool(self.get_parameter("mock_only").value):
            raise RuntimeError(
                "real candletool/CAN access is not implemented; mock_only must remain true"
            )

        layout_path = (
            get_package_share_directory("remibot_console")
            + "/config/motor_layout.yaml"
        )
        self.store = MockMotorParamsStore(MotorLayout.from_yaml(layout_path))

        self.discover_service = self.create_service(
            DiscoverMotors,
            "/motor_params/discover",
            self._discover,
        )
        self.info_service = self.create_service(
            GetMotorInfo,
            "/motor_params/info",
            self._info,
        )
        self.read_service = self.create_service(
            ReadMotorRegister,
            "/motor_params/read_register",
            self._read_register,
        )
        self.write_service = self.create_service(
            WriteMotorRegister,
            "/motor_params/write_register",
            self._write_register,
        )
        self.command_service = self.create_service(
            SendTestMotorCommand,
            "/motor_params/send_test_command",
            self._send_test_command,
        )
        self.get_logger().warning(
            "motor_params_service is MOCK ONLY: candletool and CAN output are disabled"
        )

    def _discover(self, _request, response):
        result = self.store.discover()
        response.success = True
        response.message = "mock discovery complete"
        response.motors_json = json.dumps(result["motors"], sort_keys=True)
        response.mock = True
        return response

    def _info(self, request, response):
        try:
            result = self.store.info(request.motor_id)
        except MotorParamsError as exc:
            return self._failure(response, exc)
        response.success = True
        response.message = "mock motor info"
        response.info_json = json.dumps(result, sort_keys=True)
        response.mock = True
        return response

    def _read_register(self, request, response):
        try:
            result = self.store.read_register(request.motor_id, request.register_name)
        except MotorParamsError as exc:
            return self._failure(response, exc)
        response.success = True
        response.message = "mock register read"
        response.value_json = json.dumps(result["value"])
        response.mock = True
        return response

    def _write_register(self, request, response):
        try:
            value = json.loads(request.value_json)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise MotorParamsError("value_json must encode a number")
            self.store.write_register(
                request.motor_id, request.register_name, float(value)
            )
        except (json.JSONDecodeError, MotorParamsError) as exc:
            return self._failure(response, exc)
        response.success = True
        response.message = "mock register updated; no CAN write occurred"
        response.mock = True
        return response

    def _send_test_command(self, request, response):
        try:
            result = self.store.send_test_command(
                request.motor_id,
                request.mode,
                request.value,
                output_enabled=request.output_enabled,
            )
        except MotorParamsError as exc:
            response.can_transmitted = False
            return self._failure(response, exc)
        response.success = True
        response.message = "mock sandbox command recorded; no CAN output occurred"
        response.mock = True
        response.can_transmitted = bool(result["can_transmitted"])
        return response

    @staticmethod
    def _failure(response, error: Exception):
        response.success = False
        response.message = str(error)
        response.mock = True
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = MotorParamsService()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
