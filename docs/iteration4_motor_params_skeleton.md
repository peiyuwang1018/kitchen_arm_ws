# Iteration 4 Motor Parameters Software Skeleton

## Scope

This iteration establishes the motor-parameter boundary without connecting to
real CAN hardware. It provides:

- A `motor_params.py` abstraction that constructs `candletool md discover`,
  `candletool md info`, and `candletool md register read/write` commands and
  converts injected runner output into dictionaries.
- A strict motor layout in
  `src/remibot_console/config/motor_layout.yaml`: IDs 11–15 map to
  `joint1`–`joint5`; every other discovered ID is a test-sandbox motor.
- Typed ROS2 service definitions in the `remibot_interfaces` package.
- A `motor_params_service` node backed only by an in-memory mock store.
- Separate **Arm Motors** and **Test Motors** GUI sub-tabs.

No production subprocess runner exists in this branch. No code invokes
`candletool`, opens CAN, or transmits a motor command. Setting the service
parameter `mock_only:=false` causes startup to fail.

## Abstraction boundary

`CandletoolMotorParams` requires an explicit runner implementing:

```python
run(argv: Sequence[str]) -> CommandResult
```

Unit tests provide a fake runner with captured stdout/stderr. A real runner must
be designed, reviewed, and hardware-tested separately before it can be added.
The GUI and ROS2 node do not instantiate `CandletoolMotorParams`; both currently
use `MockMotorParamsStore`.

## ROS2 services

| Service | Type | Mock behavior |
|---|---|---|
| `/motor_params/discover` | `remibot_interfaces/srv/DiscoverMotors` | Returns IDs 11–15, 21, and 42. |
| `/motor_params/info` | `remibot_interfaces/srv/GetMotorInfo` | Returns structured in-memory motor metadata. |
| `/motor_params/read_register` | `remibot_interfaces/srv/ReadMotorRegister` | Reads an in-memory register. |
| `/motor_params/write_register` | `remibot_interfaces/srv/WriteMotorRegister` | Updates mock memory; does not write CAN. |
| `/motor_params/send_test_command` | `remibot_interfaces/srv/SendTestMotorCommand` | Accepts non-arm IDs only when `output_enabled` is true, then records the command with `can_transmitted=false`. |

Run the mock service independently:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run remibot_console motor_params_service
```

It is intentionally not added to the 3b-demo hardware profile or tmux layout.

## GUI policies

### Arm Motors

- The selector is fixed to IDs 11–15 and their joint mapping.
- Kp/Ki/Kd values are read from the explicit mock data source.
- A PID change requires confirmation and updates mock memory only.
- The existing step-test visualization and history callbacks remain connected
  to the existing GUI backend.

### Test Motors

- Scan results are generated dynamically and filtered to exclude IDs 11–15.
- Mock register read/write does not require a confirmation dialog.
- Angle, velocity, and torque command inputs are present.
- **OUTPUT ENABLED** defaults off and disables all send buttons.
- Enabling output only permits in-memory command logging; the displayed and
  returned `can_transmitted` value remains false.

The GUI does not use the ROS2 services yet. That connection, a production
runner, hardware error handling, register-name validation against real devices,
and actual output enable/disable behavior are deferred until an on-site review.

