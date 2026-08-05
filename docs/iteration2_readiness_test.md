# Iteration 2 motor-readiness late-join test

The GUI subscribes to `/arm/motors_ready` as `std_msgs/msg/Bool` with depth
1, reliable reliability, and transient-local durability. The “Motors Ready”
indicator is independent of the existing homing state.

These procedures require the arm to be safe for motor initialization. Follow
the safety checks in `scripts/motor_init.py` and do not run them while the
hardware is under repair.

## Preparation

Build and source the workspace:

```bash
cd ~/kitchen_arm_ws
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
colcon build --packages-select remibot_console remibot_bringup
source install/setup.bash
```

Source the motor workspace in every terminal that runs `motor_init.py`:

```bash
source ~/motor_test_ws/install/setup.bash
```

## Scenario A: publisher starts before the GUI

1. Safely place the arm in its required zero pose.
2. Start `scripts/motor_init.py` and wait until it publishes
   `/arm/motors_ready = true`. Keep the node running so its transient-local
   sample remains available.
3. Start the GUI:

   ```bash
   ros2 run remibot_console kitchen_arm_gui --backend ros2
   ```

4. Confirm the top-bar indicator changes from “Motors Not Ready” to
   “Motors Ready” within 2 seconds.

Expected result: PASS. A late-joining GUI receives the retained sample.

## Scenario B: GUI starts before the publisher

1. Start the GUI:

   ```bash
   ros2 run remibot_console kitchen_arm_gui --backend ros2
   ```

2. Confirm the top-bar indicator initially reads “Motors Not Ready”.
3. Safely place the arm in its required zero pose.
4. Start `scripts/motor_init.py` and wait until it publishes
   `/arm/motors_ready = true`.
5. Confirm the indicator changes to “Motors Ready” within 2 seconds.

Expected result: PASS. A running GUI receives the new readiness sample.

## Test log

| Date | Scenario A | Scenario B | Environment | Notes |
|---|---|---|---|---|
| 2026-07-28 | PASS | PASS | Local ROS2 graph, synthetic `Bool` publisher with the exact `motor_init.py` QoS | Both backend state transitions completed within 2 seconds; no motor hardware was used |
| Not run | Pending | Pending | Physical arm | Hardware repair must be complete before running `motor_init.py` |
