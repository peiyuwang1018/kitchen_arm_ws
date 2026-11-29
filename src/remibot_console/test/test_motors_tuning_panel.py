import unittest

from PySide6.QtWidgets import QApplication

from kitchen_qt.motor_params_source import MockMotorParamsDataSource
from kitchen_qt.ui.motors_tuning_panel import MotorsTuningPanel


class MotorsTuningPanelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.source = MockMotorParamsDataSource()
        self.pid_calls = []
        self.step_calls = []
        self.panel = MotorsTuningPanel(
            self.source,
            lambda *args: self.pid_calls.append(args),
            lambda *args: self.step_calls.append(args),
        )

    def tearDown(self):
        self.panel.close()
        self.app.processEvents()

    def test_subtabs_and_strict_arm_mapping(self):
        self.assertEqual(self.panel.sub_tabs.count(), 2)
        self.assertEqual(self.panel.sub_tabs.tabText(0), "Arm Motors")
        self.assertEqual(self.panel.sub_tabs.tabText(1), "Test Motors")
        self.assertEqual(
            [self.panel.arm_motor_combo.itemData(index) for index in range(5)],
            [11, 12, 13, 14, 15],
        )

    def test_dynamic_test_scan_excludes_arm_ids(self):
        test_ids = [
            self.panel.test_motor_combo.itemData(index)
            for index in range(self.panel.test_motor_combo.count())
        ]
        self.assertEqual(test_ids, [21, 42])
        self.assertTrue(set(test_ids).isdisjoint({11, 12, 13, 14, 15}))

    def test_output_guard_defaults_off(self):
        self.assertFalse(self.panel.output_enabled.isChecked())
        self.assertTrue(
            all(not button.isEnabled() for _mode, _value, button in self.panel.command_controls)
        )

    def test_enabled_test_command_remains_mock_only(self):
        self.panel.output_enabled.setChecked(True)
        mode, value, button = self.panel.command_controls[0]
        value.setValue(1.25)
        button.click()
        record = self.source.store.command_log[-1]
        self.assertEqual(record["motor_id"], 21)
        self.assertEqual(record["mode"], mode)
        self.assertFalse(record["can_transmitted"])
        self.assertIn("CAN transmitted: False", self.panel.test_command_status.text())

    def test_sandbox_register_write_needs_no_confirmation(self):
        self.panel.test_register.setText("kp")
        self.panel.test_register_value.setValue(31.5)
        self.panel._write_test_register()
        self.assertEqual(self.source.read_register(21, "kp"), 31.5)


if __name__ == "__main__":
    unittest.main()
