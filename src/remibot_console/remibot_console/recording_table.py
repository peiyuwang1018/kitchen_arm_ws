"""Joint measurements and the last dispatched target in one recording segment."""

import math


class SegmentJointTable:
    def __init__(self, arm_dof):
        if arm_dof not in (5, 6):
            raise ValueError("arm_dof must be 5 or 6")
        self.joints = [f"joint{i}" for i in range(1, arm_dof + 1)]
        self.columns = [
            "time_sec",
            *(f"{joint}_{field}" for joint in self.joints for field in ("pos", "vel", "eff")),
            "motors_ready",
            *(f"{joint}_ref" for joint in self.joints),
        ]
        self.targets = {}
        self.rows = []

    def clear(self):
        self.targets.clear()
        self.rows.clear()

    def observe_command(self, names, positions):
        for joint, position in zip(names, positions):
            if joint in self.joints:
                self.targets[joint] = float(position)

    def observe_state(self, elapsed, ready, msg):
        row = {"time_sec": elapsed, "motors_ready": ready}
        indexes = {name: i for i, name in enumerate(msg.name)}
        for joint in self.joints:
            index = indexes.get(joint)
            for field, values in (("pos", msg.position), ("vel", msg.velocity), ("eff", msg.effort)):
                row[f"{joint}_{field}"] = (
                    float(values[index]) if index is not None and index < len(values) else math.nan
                )
            row[f"{joint}_ref"] = self.targets.get(joint, math.nan)
        self.rows.append(row)
