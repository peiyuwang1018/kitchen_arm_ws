#!/usr/bin/env python3
"""Watch CAN health through md_node without enabling any drive.

Usage (via can_watch.sh, which sources ROS):
    ./scripts/can_watch.sh            # IDs 11-15, prints twice per second

md_node is started, the drives are registered but never enabled, so the
joints can be moved by hand. Every 0.5 s one line shows the feedback rate
and, per drive, its joint angle or "xx" when the drive returned an exact
all-zero frame (md_node's value for a drive that did not answer). A
complete, healthy bus reads about 110 Hz with all five angles present.
Ctrl-C stops md_node and prints a dropout summary.
"""

from __future__ import annotations

import collections
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

IDS = [int(x) for x in sys.argv[1:]] or [11, 12, 13, 14, 15]
PERIOD = 0.5


def main() -> int:
    for pattern in ("md_node_launch", "candle_container"):
        subprocess.run(["pkill", "-9", "-f", pattern], check=False)
    time.sleep(1.0)
    log_path = Path("/tmp/can_watch_md_node.log")
    proc = subprocess.Popen(
        ["ros2", "launch", "candle_ros2", "md_node_launch.py"],
        stdout=open(log_path, "w"), stderr=subprocess.STDOUT, start_new_session=True,
    )
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from candle_ros2.srv import AddDevices

    rclpy.init()
    node = Node("can_watch")
    frames = collections.deque()
    latest: dict[int, tuple] = {}
    dead_frames = collections.Counter()
    total = [0]

    def on_state(msg):
        now = time.monotonic()
        frames.append(now)
        total[0] += 1
        for i, name in enumerate(msg.name):
            match = re.search(r"(\d+)", str(name))
            if not match:
                continue
            motor = int(match.group(1))
            pos = msg.position[i] if i < len(msg.position) else 0.0
            vel = msg.velocity[i] if i < len(msg.velocity) else 0.0
            eff = msg.effort[i] if i < len(msg.effort) else 0.0
            dead = pos == 0.0 and vel == 0.0 and eff == 0.0
            if dead:
                dead_frames[motor] += 1
            latest[motor] = (pos, dead)

    node.create_subscription(JointState, "/md/joint_states", on_state, 100)
    client = node.create_client(AddDevices, "/md/add_mds")
    try:
        if not client.wait_for_service(timeout_sec=15.0):
            print("md_node did not start; see", log_path)
            return 1
        future = client.call_async(AddDevices.Request(device_ids=IDS))
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        result = future.result()
        print(f"add_mds {IDS}: success={list(result.success) if result else 'no response'} (drives NOT enabled)")
        print("move the joints by hand; Ctrl-C to stop\n")
        header = "time       rate  " + " ".join(f"{i:>7}" for i in IDS)
        print(header)
        next_print = time.monotonic() + PERIOD
        while True:
            rclpy.spin_once(node, timeout_sec=0.02)
            now = time.monotonic()
            while frames and now - frames[0] > PERIOD:
                frames.popleft()
            if now < next_print:
                continue
            next_print += PERIOD
            rate = len(frames) / PERIOD
            cells = []
            for motor in IDS:
                if motor not in latest:
                    cells.append(f"{'--':>7}")
                else:
                    pos, dead = latest[motor]
                    cells.append(f"{'xx':>7}" if dead else f"{pos:+7.3f}")
            flag = "" if rate > 80 and all(not latest.get(m, (0, True))[1] for m in IDS) else "  <-- CHECK"
            print(f"{time.strftime('%H:%M:%S')}  {rate:5.0f}  " + " ".join(cells) + flag)
    except KeyboardInterrupt:
        pass
    finally:
        print(f"\nframes: {total[0]}; all-zero (no answer) frames per ID: "
              + ", ".join(f"{m}: {dead_frames[m]}" for m in IDS))
        node.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=5)
        except Exception:
            subprocess.run(["pkill", "-9", "-f", "candle_container"], check=False)
    return 0


if __name__ == "__main__":
    sys.exit(main())
