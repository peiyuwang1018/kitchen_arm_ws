"""GUI-facing motor parameter data source for the Iteration 4 skeleton."""

from __future__ import annotations

from pathlib import Path
from typing import Any

from remibot_console.motor_params import MockMotorParamsStore, MotorLayout


def find_motor_layout() -> Path:
    source_tree = Path(__file__).resolve().parents[1] / "config" / "motor_layout.yaml"
    if source_tree.exists():
        return source_tree
    try:
        from ament_index_python.packages import get_package_share_directory

        installed = (
            Path(get_package_share_directory("remibot_console"))
            / "config"
            / "motor_layout.yaml"
        )
        if installed.exists():
            return installed
    except Exception:
        pass
    raise FileNotFoundError("motor_layout.yaml was not found in source or install tree")


class MockMotorParamsDataSource:
    """Explicit mock source; the ROS2 service client is intentionally deferred."""

    name = "Mock motor parameters"
    is_mock = True
    hardware_writes_enabled = False

    def __init__(self, layout_path: str | Path | None = None) -> None:
        self.layout = MotorLayout.from_yaml(layout_path or find_motor_layout())
        self.store = MockMotorParamsStore(self.layout)

    def discover(self) -> list[dict[str, Any]]:
        return self.store.discover()["motors"]

    def arm_motors(self) -> list[dict[str, Any]]:
        return [item for item in self.discover() if self.layout.is_arm_motor(item["id"])]

    def test_motors(self) -> list[dict[str, Any]]:
        return [item for item in self.discover() if not self.layout.is_arm_motor(item["id"])]

    def info(self, motor_id: int) -> dict[str, Any]:
        return self.store.info(motor_id)

    def read_register(self, motor_id: int, register: str) -> Any:
        return self.store.read_register(motor_id, register)["value"]

    def write_register(self, motor_id: int, register: str, value: float) -> dict[str, Any]:
        return self.store.write_register(motor_id, register, value)

    def send_test_command(
        self, motor_id: int, mode: str, value: float, output_enabled: bool
    ) -> dict[str, Any]:
        return self.store.send_test_command(
            motor_id,
            mode,
            value,
            output_enabled=output_enabled,
        )

