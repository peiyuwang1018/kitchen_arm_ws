"""Offline tests for scripts/gravity_model.py and scripts/gravity_replay.py.

No ROS, CAN or hardware is used.  Run from the workspace root:

    python3 -m unittest discover -s src/remibot_console/test -p test_gravity_model.py -v
"""

import math
import random
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[3] / "scripts"
sys.path.insert(0, str(SCRIPTS))

import gravity_model as gm  # noqa: E402
import gravity_replay as gr  # noqa: E402

FIVE_AXIS = [f"joint{i}" for i in range(1, 6)]
LIMITS = {
    "joint1": (-math.pi, math.pi),
    "joint2": (0.0, 2.618),
    "joint3": (0.0, 2.182),
    "joint4": (-1.833, 1.222),
    "joint5": (-2 * math.pi, 2 * math.pi),
}
NAMED_POSES = {
    "home": [0.0, 0.0, 0.0, 0.0, 0.0],
    "aug_reference": [0.0, 0.244, 0.785, 1.047, 0.0],
    "prep": [0.0, 0.471, 0.436, 0.035, 6.283],
    "over_pot": [1.867, 1.553, 1.431, -1.414, 0.0],
}

# Horizontal single link in the x-z plane.  Axis -y, so a positive joint
# angle rotates the +x centre of mass towards +z (lifts it).
SINGLE_LINK_URDF = """<?xml version="1.0"?>
<robot name="single_link">
  <link name="base"/>
  <link name="arm">
    <inertial>
      <origin xyz="0.1 0 0" rpy="0 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0"/>
    </inertial>
  </link>
  <joint name="j" type="revolute">
    <parent link="base"/>
    <child link="arm"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 -1 0"/>
  </joint>
</robot>
"""


def numeric_torque(model, q, joint, step):
    plus, minus = dict(q), dict(q)
    plus[joint] += step
    minus[joint] -= step
    return (model.potential_energy(plus) - model.potential_energy(minus)) / (2 * step)


class SingleLinkTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        path = Path(self.tmp.name) / "single.urdf"
        path.write_text(SINGLE_LINK_URDF, encoding="utf-8")
        self.model = gm.GravityModel.from_urdf(path, gravity=9.81)

    def tearDown(self):
        self.tmp.cleanup()

    def test_horizontal_zero_pose_needs_positive_torque(self):
        self.assertAlmostEqual(self.model.holding_torque({"j": 0.0})["j"], 0.981, delta=1e-3)

    def test_vertical_up_needs_no_torque(self):
        self.assertAlmostEqual(self.model.holding_torque({"j": math.pi / 2})["j"], 0.0, delta=1e-3)

    def test_flipped_pose_reverses_sign(self):
        self.assertAlmostEqual(self.model.holding_torque({"j": math.pi})["j"], -0.981, delta=1e-3)

    def test_positive_angle_raises_com(self):
        e0 = self.model.potential_energy({"j": 0.0})
        e1 = self.model.potential_energy({"j": 0.1})
        self.assertGreater(e1, e0)


class FiveAxisModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = gm.GravityModel.from_urdf(gm.DEFAULT_URDF)

    def poses(self):
        rng = random.Random(20261129)
        poses = [dict(zip(FIVE_AXIS, values)) for values in NAMED_POSES.values()]
        for _ in range(20):
            poses.append({j: rng.uniform(*LIMITS[j]) for j in FIVE_AXIS})
        return poses

    def test_joint_order_matches_hardware(self):
        self.assertEqual(self.model.joint_names, FIVE_AXIS)

    def test_matches_potential_energy_central_difference(self):
        for q in self.poses():
            torques = self.model.holding_torque(q)
            for joint in FIVE_AXIS:
                coarse = numeric_torque(self.model, q, joint, 1e-4)
                fine = numeric_torque(self.model, q, joint, 1e-5)
                self.assertAlmostEqual(coarse, fine, delta=1e-6)
                self.assertAlmostEqual(torques[joint], coarse, delta=1e-6, msg=f"{joint} at {q}")

    def test_vertical_base_axis_has_no_gravity_torque(self):
        for q in self.poses():
            self.assertAlmostEqual(self.model.holding_torque(q)["joint1"], 0.0, delta=1e-9)

    def test_input_order_does_not_change_named_result(self):
        q = dict(zip(FIVE_AXIS, NAMED_POSES["over_pot"]))
        expected = self.model.holding_torque(q)
        shuffled = list(reversed(FIVE_AXIS))
        result = self.model.holding_torque_from_lists(shuffled, [q[j] for j in shuffled])
        for joint in FIVE_AXIS:
            self.assertAlmostEqual(result[joint], expected[joint], delta=1e-12)

    def test_extra_joint_names_are_ignored(self):
        q = dict(zip(FIVE_AXIS, NAMED_POSES["prep"]))
        expected = self.model.holding_torque(q)
        q_extra = dict(q, lift_joint=0.3)
        self.assertEqual(self.model.holding_torque(q_extra), expected)

    def test_missing_joint_is_reported(self):
        q = dict(zip(FIVE_AXIS, NAMED_POSES["prep"]))
        del q["joint4"]
        with self.assertRaisesRegex(gm.GravityInputError, "missing joints: \\['joint4'\\]"):
            self.model.holding_torque(q)

    def test_non_finite_is_reported(self):
        for bad in (math.nan, math.inf):
            q = dict(zip(FIVE_AXIS, NAMED_POSES["prep"]), joint3=bad)
            with self.assertRaisesRegex(gm.GravityInputError, "non-finite.*joint3"):
                self.model.holding_torque(q)

    def test_duplicate_name_is_reported(self):
        names = FIVE_AXIS + ["joint2"]
        with self.assertRaisesRegex(gm.GravityInputError, "duplicate joint names"):
            self.model.holding_torque_from_lists(names, [0.0] * len(names))

    def test_evaluate_marks_invalid_without_raising(self):
        result = self.model.evaluate(FIVE_AXIS[:4], [0.0] * 4)
        self.assertFalse(result.valid)
        self.assertIn("joint5", result.reason)
        self.assertEqual(result.torques, {})

    def test_tilted_base_still_matches_energy(self):
        tilted = gm.GravityModel.from_urdf(gm.DEFAULT_URDF, base_rpy=(0.0, math.pi / 2, 0.0))
        q = dict(zip(FIVE_AXIS, NAMED_POSES["prep"]))
        torques = tilted.holding_torque(q)
        self.assertGreater(abs(torques["joint1"]), 1e-3)  # J1 no longer vertical
        for joint in FIVE_AXIS:
            self.assertAlmostEqual(torques[joint], numeric_torque(tilted, q, joint, 1e-5), delta=1e-6)

    def test_payload_adds_expected_torque_at_horizontal_wrist(self):
        q = dict(zip(FIVE_AXIS, [0.0] * 5))
        base = self.model.holding_torque(q)
        loaded = gm.GravityModel.from_urdf(gm.DEFAULT_URDF, payloads=[("link5", 0.2, (0.0, 0.0, 0.0))])
        delta = loaded.holding_torque(q)["joint5"] - base["joint5"]
        self.assertAlmostEqual(delta, 0.0, delta=1e-9)  # mass on J5 axis
        for joint in FIVE_AXIS:
            self.assertAlmostEqual(
                loaded.holding_torque(q)[joint], numeric_torque(loaded, q, joint, 1e-5), delta=1e-6
            )

    def test_bad_payload_link_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "not in URDF"):
            gm.GravityModel.from_urdf(gm.DEFAULT_URDF, payloads=[("tool", 0.1, (0, 0, 0))])


class TransmissionTest(unittest.TestCase):
    def setUp(self):
        self.transmissions = gm.load_transmissions(gm.DEFAULT_MOTOR_CONFIG)

    def test_virtual_work_is_preserved_for_every_joint(self):
        for joint, tr in self.transmissions.items():
            d, ratio = tr["direction"], tr["gear_ratio"]
            dq_joint, tau_joint = 0.013, 0.7
            dq_act = d * dq_joint / ratio  # mapper convention
            tau_act = gm.joint_to_actuator_torque(tau_joint, d, ratio)
            self.assertAlmostEqual(tau_act * dq_act, tau_joint * dq_joint, delta=1e-12, msg=joint)
            self.assertAlmostEqual(gm.actuator_to_joint_torque(tau_act, d, ratio), tau_joint, delta=1e-12)

    def test_joint4_reversed_and_scaled(self):
        tr = self.transmissions["joint4"]
        self.assertEqual((tr["direction"], tr["gear_ratio"]), (-1.0, 1.5))
        self.assertAlmostEqual(gm.joint_to_actuator_torque(1.0, tr["direction"], tr["gear_ratio"]), -1.5)


class ReplayBuilderTest(unittest.TestCase):
    def setUp(self):
        self.model = gm.GravityModel.from_urdf(gm.DEFAULT_URDF)
        self.transmissions = gm.load_transmissions(gm.DEFAULT_MOTOR_CONFIG)
        self.names = [f"Joint {self.transmissions[j]['id']}" for j in FIVE_AXIS]

    def frames(self):
        # 3 s of a static hold at the August reference pose, actuator side, 100 Hz.
        q = dict(zip(FIVE_AXIS, NAMED_POSES["aug_reference"]))
        tau = self.model.holding_torque(q)
        act_pos, act_tau = [], []
        for j in FIVE_AXIS:
            tr = self.transmissions[j]
            act_pos.append(tr["direction"] * q[j] / tr["gear_ratio"])
            act_tau.append(gm.joint_to_actuator_torque(tau[j], tr["direction"], tr["gear_ratio"]))
        return [(i * 0.01, act_pos, [0.0] * 5, act_tau) for i in range(300)], q, tau

    def build(self, frames, command=None):
        builder = gr.ReplayBuilder(self.model, self.transmissions)
        if command:
            builder.ingest_command(*command)
        for t, pos, vel, eff in frames:
            builder.ingest_feedback(t, self.names, pos, vel, eff)
        return builder

    def test_conversion_round_trip_gives_zero_residual(self):
        frames, q, tau = self.frames()
        row = self.build(frames).rows[-1]
        self.assertEqual(row["valid"], 1)
        for j in FIVE_AXIS:
            self.assertAlmostEqual(row[f"{j}_pos"], q[j], delta=1e-9)
            self.assertAlmostEqual(row[f"{j}_tau_meas"], tau[j], delta=1e-9)
            self.assertAlmostEqual(row[f"{j}_tau_resid"], 0.0, delta=1e-9)

    def test_command_reference_uses_joint4_transmission(self):
        frames, q, _ = self.frames()
        ids = [self.transmissions[j]["id"] for j in FIVE_AXIS]
        targets = [self.transmissions[j]["direction"] * q[j] / self.transmissions[j]["gear_ratio"] for j in FIVE_AXIS]
        row = self.build(frames, (ids, targets)).rows[-1]
        self.assertAlmostEqual(row["joint4_ref"], q["joint4"], delta=1e-9)

    def test_missing_motor_marks_invalid(self):
        builder = gr.ReplayBuilder(self.model, self.transmissions)
        builder.ingest_feedback(0.0, self.names[:4], [0.1] * 4, [0.0] * 4, [0.0] * 4)
        self.assertEqual(builder.rows[-1]["valid"], 0)
        self.assertIn("missing=['joint5']", builder.rows[-1]["invalid_reason"])

    def test_stale_motor_marks_invalid(self):
        builder = gr.ReplayBuilder(self.model, self.transmissions)
        builder.ingest_feedback(0.0, self.names, [0.1] * 5, [0.0] * 5, [0.1] * 5)
        builder.ingest_feedback(0.6, self.names[:4], [0.1] * 4, [0.0] * 4, [0.1] * 4)
        self.assertIn("stale=['joint5']", builder.rows[-1]["invalid_reason"])

    def test_duplicate_motor_keeps_first_and_counts(self):
        builder = gr.ReplayBuilder(self.model, self.transmissions)
        names = self.names + [self.names[1]]
        builder.ingest_feedback(0.0, names, [0.1] * 5 + [0.9], [0.0] * 6, [0.1] * 6)
        self.assertEqual(builder.duplicate_frames, 1)
        self.assertAlmostEqual(builder.rows[-1]["joint2_pos"], 0.1, delta=1e-12)

    def test_all_zero_frame_is_not_a_measurement(self):
        builder = gr.ReplayBuilder(self.model, self.transmissions)
        builder.ingest_feedback(0.0, self.names, [0.0] * 5, [0.0] * 5, [0.0] * 5)
        self.assertEqual(builder.rows[-1]["valid"], 0)
        self.assertEqual(builder.zero_frames, 1)

    def test_static_hold_is_detected_after_settle(self):
        frames, _, tau = self.frames()
        builder = self.build(frames)
        holds = gr.find_holds(builder.rows, FIVE_AXIS, 0.02, 1.0, 1e-4, 0.3)
        self.assertEqual(len(holds), 1)
        self.assertAlmostEqual(holds[0]["t_start"], 0.0)
        self.assertEqual(holds[0]["samples"], 300 - 30)
        self.assertAlmostEqual(holds[0]["joint2_tau_meas_mean"], tau["joint2"], delta=1e-9)

    def test_reference_change_splits_hold(self):
        frames, q, _ = self.frames()
        builder = gr.ReplayBuilder(self.model, self.transmissions)
        ids = [self.transmissions[j]["id"] for j in FIVE_AXIS]
        for index, (t, pos, vel, eff) in enumerate(frames):
            if index in (0, 150):
                builder.ingest_command(ids, [p + 0.01 * (index == 150) for p in pos])
            builder.ingest_feedback(t, self.names, pos, vel, eff)
        holds = gr.find_holds(builder.rows, FIVE_AXIS, 0.02, 1.0, 1e-4, 0.3)
        self.assertEqual(len(holds), 2)

    def test_same_input_gives_identical_csv(self):
        frames, _, _ = self.frames()
        with tempfile.TemporaryDirectory() as tmp:
            outputs = []
            for run in range(2):
                builder = self.build(frames)
                path = Path(tmp) / f"run{run}.csv"
                gr.write_csv(path, builder.columns(), builder.rows)
                outputs.append(path.read_bytes())
            self.assertEqual(outputs[0], outputs[1])


if __name__ == "__main__":
    unittest.main()
