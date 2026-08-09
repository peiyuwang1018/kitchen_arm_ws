import ast
from pathlib import Path
import unittest


SCRIPT_PATH = (
    Path(__file__).resolve().parents[3]
    / "scripts"
    / "arm_joint_mapper_filtered.py"
)


def load_forwarding_mode():
    tree = ast.parse(SCRIPT_PATH.read_text(encoding="utf-8"))
    function = next(
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name == "forwarding_mode"
    )
    module = ast.Module(body=[function], type_ignores=[])
    namespace = {}
    exec(compile(module, str(SCRIPT_PATH), "exec"), namespace)
    return namespace["forwarding_mode"]


class ForwardingModeTest(unittest.TestCase):
    def setUp(self):
        self.forwarding_mode = load_forwarding_mode()
        self.configured = [f"joint{index}" for index in range(1, 6)]

    def test_all_configured_joints_is_full_mode(self):
        mode, forwarded, skipped = self.forwarding_mode(
            self.configured, self.configured
        )
        self.assertEqual(mode, "full")
        self.assertEqual(forwarded, self.configured)
        self.assertEqual(skipped, [])

    def test_subset_is_filtered_with_ordered_skipped_list(self):
        mode, forwarded, skipped = self.forwarding_mode(
            self.configured, ["joint1", "joint5"]
        )
        self.assertEqual(mode, "filtered")
        self.assertEqual(forwarded, ["joint1", "joint5"])
        self.assertEqual(skipped, ["joint2", "joint3", "joint4"])


if __name__ == "__main__":
    unittest.main()
