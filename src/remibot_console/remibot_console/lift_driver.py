"""ROS2 driver for the Arduino lift-column serial protocol."""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from threading import RLock
from time import monotonic
from typing import Callable

import rclpy
import serial
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger


BAUD_RATE = 115200
DEFAULT_SERIAL_PORT = "/dev/ttyACM0"
RECONNECT_INTERVAL_SEC = 2.0
STATE_PUBLISH_HZ = 10.0
STATUS_QUERY_INTERVAL_SEC = 1.0
SERIAL_POLL_INTERVAL_SEC = 0.02
MIN_POSITION = 0
MAX_POSITION = 77000
DEFAULT_UP_POSITION = 76500


class ProtocolParseError(ValueError):
    """Raised when a structured firmware line is malformed."""


@dataclass(frozen=True)
class StatusLine:
    homed: bool
    position: int
    limit_triggered: bool
    moving: bool
    target: int


@dataclass(frozen=True)
class EventLine:
    raw: str
    name: str
    value: int | None = None


@dataclass(frozen=True)
class InfoLine:
    raw: str


ProtocolLine = StatusLine | EventLine | InfoLine


@dataclass
class LiftState:
    homed: bool = False
    position: int = 0
    limit_triggered: bool = False
    moving: bool = False
    target: int = 0


def _parse_flag(value: str, field: str) -> bool:
    if value not in {"0", "1"}:
        raise ProtocolParseError(f"{field} must be 0 or 1, got {value!r}")
    return value == "1"


def parse_protocol_line(line: str) -> ProtocolLine:
    """Parse one decoded line from the Arduino firmware.

    Host-to-firmware commands are newline terminated:

    - ``HOME`` starts the homing sequence.
    - ``STATUS`` requests a structured status line.
    - ``STOP`` stops lift motion.
    - ``TRUST_UP`` declares the current position as the configured UP position.
    - An integer such as ``65000`` requests an absolute position.

    Firmware-to-host structured lines are:

    - ``STATUS homed=1 pos=12345 limit=0 moving=1 target=65000``
    - ``EVENT homed``
    - ``EVENT reached <pos>``
    - ``EVENT limit_hit``
    - ``EVENT stopped``
    - ``EVENT trusted_up``

    Other non-empty lines are informational and are returned as ``InfoLine``.
    """

    stripped = line.strip()
    if not stripped:
        return InfoLine("")

    fields = stripped.split()
    if fields[0] == "STATUS":
        values: dict[str, str] = {}
        for token in fields[1:]:
            if "=" not in token:
                raise ProtocolParseError(f"malformed STATUS token: {token!r}")
            key, value = token.split("=", 1)
            if not key or key in values:
                raise ProtocolParseError(f"invalid STATUS key: {key!r}")
            values[key] = value
        required = {"homed", "pos", "limit", "moving", "target"}
        if set(values) != required:
            missing = sorted(required - set(values))
            extra = sorted(set(values) - required)
            raise ProtocolParseError(
                f"STATUS fields mismatch; missing={missing}, extra={extra}"
            )
        try:
            return StatusLine(
                homed=_parse_flag(values["homed"], "homed"),
                position=int(values["pos"]),
                limit_triggered=_parse_flag(values["limit"], "limit"),
                moving=_parse_flag(values["moving"], "moving"),
                target=int(values["target"]),
            )
        except ValueError as exc:
            if isinstance(exc, ProtocolParseError):
                raise
            raise ProtocolParseError(f"invalid STATUS integer: {exc}") from exc

    if fields[0] == "EVENT":
        if len(fields) < 2:
            raise ProtocolParseError("EVENT is missing an event name")
        name = fields[1]
        if name == "reached":
            if len(fields) != 3:
                raise ProtocolParseError("EVENT reached requires exactly one position")
            try:
                return EventLine(stripped, name, int(fields[2]))
            except ValueError as exc:
                raise ProtocolParseError(
                    f"EVENT reached position is not an integer: {fields[2]!r}"
                ) from exc
        if len(fields) != 2:
            raise ProtocolParseError(
                f"EVENT {name} does not accept arguments: {fields[2:]}"
            )
        return EventLine(stripped, name)

    return InfoLine(stripped)


class LiftDriver(Node):
    """Non-blocking ROS2 wrapper around the lift firmware serial link."""

    def __init__(
        self,
        serial_factory: Callable[..., object] | None = None,
        monotonic_fn: Callable[[], float] = monotonic,
    ) -> None:
        super().__init__("lift_driver")
        self.declare_parameter("serial_port", DEFAULT_SERIAL_PORT)
        self.declare_parameter("command_timeout_sec", 120.0)
        self.declare_parameter("up_position", DEFAULT_UP_POSITION)

        self.serial_port = str(self.get_parameter("serial_port").value)
        self.command_timeout_sec = float(
            self.get_parameter("command_timeout_sec").value
        )
        self.up_position = int(self.get_parameter("up_position").value)
        self._serial_factory = serial_factory or serial.Serial
        self._monotonic = monotonic_fn
        self._serial = None
        self._receive_buffer = bytearray()
        self._next_reconnect_at = 0.0
        self._motion_deadline: float | None = None
        self._state = LiftState()
        self._lock = RLock()

        self.state_pub = self.create_publisher(String, "/lift/state", 10)
        self.events_pub = self.create_publisher(String, "/lift/events", 10)
        self.goto_sub = self.create_subscription(
            Int32,
            "/lift/goto_cmd",
            self._on_goto_cmd,
            10,
        )
        self.home_service = self.create_service(
            Trigger, "/lift/home", self._handle_home
        )
        self.stop_service = self.create_service(
            Trigger, "/lift/stop", self._handle_stop
        )
        self.trust_up_service = self.create_service(
            Trigger, "/lift/trust_up", self._handle_trust_up
        )

        self.serial_timer = self.create_timer(
            SERIAL_POLL_INTERVAL_SEC, self._service_serial
        )
        self.publish_timer = self.create_timer(
            1.0 / STATE_PUBLISH_HZ, self._publish_state
        )
        self.status_timer = self.create_timer(
            STATUS_QUERY_INTERVAL_SEC, self._query_status
        )
        self.timeout_timer = self.create_timer(0.1, self._check_motion_timeout)

    @property
    def state(self) -> LiftState:
        with self._lock:
            return LiftState(**asdict(self._state))

    @property
    def connected(self) -> bool:
        return self._serial is not None

    def _service_serial(self) -> None:
        if self._serial is None:
            if self._monotonic() >= self._next_reconnect_at:
                self._connect_serial()
            return
        self._read_serial()

    def _connect_serial(self) -> bool:
        try:
            connection = self._serial_factory(
                port=self.serial_port,
                baudrate=BAUD_RATE,
                timeout=0,
                write_timeout=0.5,
            )
        except (OSError, serial.SerialException) as exc:
            self._next_reconnect_at = (
                self._monotonic() + RECONNECT_INTERVAL_SEC
            )
            self.get_logger().warning(
                f"Lift serial connection failed on {self.serial_port}: {exc}; "
                f"retrying in {RECONNECT_INTERVAL_SEC:.0f}s"
            )
            self._reset_disconnected_state()
            return False

        self._serial = connection
        self._receive_buffer.clear()
        self._motion_deadline = None
        self._reset_disconnected_state()
        self.get_logger().info(
            f"Lift serial connected: {self.serial_port} at {BAUD_RATE} baud"
        )
        if not self._send_command("STATUS"):
            return False
        return True

    def _disconnect_serial(self, reason: str) -> None:
        connection = self._serial
        self._serial = None
        if connection is not None:
            try:
                connection.close()
            except (OSError, serial.SerialException):
                pass
        self._receive_buffer.clear()
        self._motion_deadline = None
        self._next_reconnect_at = self._monotonic() + RECONNECT_INTERVAL_SEC
        self._reset_disconnected_state()
        self.get_logger().error(
            f"Lift serial disconnected: {reason}; retrying in "
            f"{RECONNECT_INTERVAL_SEC:.0f}s"
        )

    def _reset_disconnected_state(self) -> None:
        with self._lock:
            self._state = LiftState()

    def _read_serial(self) -> None:
        connection = self._serial
        if connection is None:
            return
        try:
            waiting = int(connection.in_waiting)
            if waiting <= 0:
                return
            chunk = connection.read(waiting)
        except (OSError, serial.SerialException) as exc:
            self._disconnect_serial(str(exc))
            return
        if not chunk:
            return
        self._receive_buffer.extend(chunk)
        while b"\n" in self._receive_buffer:
            raw_line, _, remainder = self._receive_buffer.partition(b"\n")
            self._receive_buffer = bytearray(remainder)
            line = raw_line.rstrip(b"\r").decode("utf-8", errors="replace")
            self._handle_firmware_line(line)

    def _handle_firmware_line(self, line: str) -> None:
        try:
            parsed = parse_protocol_line(line)
        except ProtocolParseError as exc:
            self.get_logger().warning(f"Malformed lift firmware line {line!r}: {exc}")
            return

        if isinstance(parsed, StatusLine):
            with self._lock:
                self._state = LiftState(
                    homed=parsed.homed,
                    position=parsed.position,
                    limit_triggered=parsed.limit_triggered,
                    moving=parsed.moving,
                    target=parsed.target,
                )
            return

        if isinstance(parsed, EventLine):
            self._apply_event(parsed)
            self._publish_event(parsed.raw)
            return

        if parsed.raw:
            self.get_logger().info(f"Lift firmware: {parsed.raw}")

    def _apply_event(self, event: EventLine) -> None:
        with self._lock:
            if event.name == "homed":
                self._state.homed = True
                self._state.position = MIN_POSITION
                self._state.limit_triggered = True
                self._state.moving = False
                self._state.target = MIN_POSITION
                self._motion_deadline = None
            elif event.name == "reached" and event.value is not None:
                self._state.position = event.value
                self._state.target = event.value
                self._state.limit_triggered = event.value == MIN_POSITION
                self._state.moving = False
                self._motion_deadline = None
            elif event.name == "limit_hit":
                self._state.position = MIN_POSITION
                self._state.target = MIN_POSITION
                self._state.limit_triggered = True
                self._state.homed = True
                self._state.moving = False
                self._motion_deadline = None
            elif event.name == "stopped":
                self._state.moving = False
                self._motion_deadline = None
            elif event.name == "trusted_up":
                self._state.homed = True
                self._state.position = self.up_position
                self._state.target = self.up_position
                self._state.limit_triggered = False
                self._state.moving = False
                self._motion_deadline = None
            else:
                self.get_logger().debug(f"Unrecognized lift event: {event.raw}")

    def _send_command(self, command: str) -> bool:
        connection = self._serial
        if connection is None:
            return False
        try:
            connection.write(f"{command}\n".encode("ascii"))
        except (OSError, serial.SerialException) as exc:
            self._disconnect_serial(str(exc))
            return False
        return True

    def _query_status(self) -> None:
        if self._serial is not None:
            self._send_command("STATUS")

    def _publish_state(self) -> None:
        message = String()
        message.data = json.dumps(asdict(self.state), separators=(",", ":"))
        self.state_pub.publish(message)

    def _publish_event(self, event: str) -> None:
        message = String()
        message.data = event
        self.events_pub.publish(message)

    def _on_goto_cmd(self, message: Int32) -> None:
        target = int(message.data)
        if not MIN_POSITION <= target <= MAX_POSITION:
            self.get_logger().warning(
                f"Rejected lift target {target}: expected a position between "
                f"{MIN_POSITION} and {MAX_POSITION}"
            )
            return
        if self._serial is None:
            self.get_logger().warning(
                f"Rejected lift target {target}: lift serial is disconnected"
            )
            return
        if not self.state.homed:
            self.get_logger().warning(
                f"Rejected lift target {target}: lift has not completed homing"
            )
            return
        if not self._send_command(str(target)):
            self.get_logger().warning(
                f"Failed to send lift target {target} to the serial link"
            )
            return

        with self._lock:
            self._state.moving = True
            self._state.target = target
            self._motion_deadline = (
                self._monotonic() + self.command_timeout_sec
            )

    def _handle_home(self, _request, response):
        return self._handle_simple_command("HOME", "homing initiated", response)

    def _handle_stop(self, _request, response):
        result = self._handle_simple_command("STOP", "stop requested", response)
        if result.success:
            with self._lock:
                self._motion_deadline = None
        return result

    def _handle_trust_up(self, _request, response):
        return self._handle_simple_command(
            "TRUST_UP", "trusted-UP request sent", response
        )

    def _handle_simple_command(self, command: str, success: str, response):
        if self._serial is None:
            response.success = False
            response.message = "lift serial is disconnected"
            return response
        if not self._send_command(command):
            response.success = False
            response.message = f"failed to write {command} to lift serial"
            return response
        response.success = True
        response.message = success
        return response

    def _check_motion_timeout(self) -> None:
        with self._lock:
            if (
                self._motion_deadline is None
                or self._monotonic() < self._motion_deadline
            ):
                return
            self._motion_deadline = None
            self._state.moving = False
        self.get_logger().error(
            f"Lift motion timed out after {self.command_timeout_sec:.1f}s"
        )
        self._publish_event("EVENT timeout")

    def destroy_node(self) -> bool:
        connection = self._serial
        self._serial = None
        if connection is not None:
            try:
                connection.close()
            except (OSError, serial.SerialException):
                pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LiftDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # Humble may surface a context-invalid RCLError when launch sends
        # SIGTERM. Preserve real runtime failures while keeping shutdown quiet.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
