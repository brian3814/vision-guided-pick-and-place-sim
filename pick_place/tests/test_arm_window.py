"""The planner's joint ranges (cell.ARM_WINDOW, cumotion_planner.urdf_with_limits) without cuMotion
or Isaac Sim (needs numpy: Isaac Sim's python.bat, or skipped).

    C:\\issacsim-6-2\\python.bat -m unittest discover -s pick_place/tests
"""

import ast
import pathlib
import sys
import types
import unittest

try:
    import numpy as np
except ImportError:  # the project venv has no numpy
    np = None

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

URDF = """<robot name="ur10">
  <joint name="shoulder_pan_joint" type="revolute">
    <parent link="base_link"/>
    <limit effort="330.0" lower="-6.283185307179586" upper="6.283185307179586" velocity="2.16"/>
  </joint>
  <joint name="elbow_joint" type="revolute">
    <limit effort="150.0" lower="-3.141592653589793" upper="3.141592653589793" velocity="3.15"/>
  </joint>
</robot>
"""


def cell_constants() -> dict:
    """cell.py's HOME_Q and ARM_WINDOW, read from its source (cell.py imports Isaac Sim)."""
    tree = ast.parse((HERE.parent / "cell.py").read_text(encoding="utf-8"))
    found = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name) and node.targets[0].id in ("HOME_Q", "ARM_WINDOW", "ARM_JOINTS"):
            found[node.targets[0].id] = ast.literal_eval(node.value)
    return found


@unittest.skipIf(np is None, "needs numpy")
class UrdfLimitsTest(unittest.TestCase):
    def setUp(self):
        sys.modules.setdefault("cumotion", types.ModuleType("cumotion"))  # the helpers need none of it
        import cumotion_planner

        self.m = cumotion_planner

    def test_the_ranges_are_narrowed_on_the_named_joints_only(self):
        text = self.m.urdf_with_limits(URDF, {"elbow_joint": (0.0, 3.1416)})
        self.assertIn('lower="0.0" upper="3.141592653589793" velocity="3.15"', text)
        self.assertIn('lower="-6.283185307179586" upper="6.283185307179586"', text)  # the base's, as it was

    def test_a_range_is_never_widened(self):
        text = self.m.urdf_with_limits(URDF, {"elbow_joint": (-5.0, 1.0), "shoulder_pan_joint": (-1.5708, 1.5708)})
        self.assertIn('lower="-3.141592653589793" upper="1.0"', text)
        self.assertIn('lower="-1.5708" upper="1.5708" velocity="2.16"', text)

    def test_an_unknown_joint_or_an_empty_range_is_an_error(self):
        with self.assertRaises(ValueError):
            self.m.urdf_with_limits(URDF, {"wrist_9_joint": (0.0, 1.0)})
        with self.assertRaises(ValueError):
            self.m.urdf_with_limits(URDF, {"elbow_joint": (4.0, 5.0)})


XRDF = """format: xrdf

default_joint_positions:
  shoulder_pan_joint: -1.57
  elbow_joint: -1.57
  wrist_2_joint: 1.57

cspace:
  joint_names:
"""


@unittest.skipIf(np is None, "needs numpy")
class XrdfDefaultsTest(unittest.TestCase):
    def test_defaults_outside_the_window_move_to_its_middle(self):
        sys.modules.setdefault("cumotion", types.ModuleType("cumotion"))
        import cumotion_planner

        text = cumotion_planner.xrdf_with_defaults_inside(
            XRDF, {"shoulder_pan_joint": (-1.5708, 1.5708), "elbow_joint": (0.0, 3.1416), "wrist_2_joint": (-3.1416, 0.0)})
        self.assertIn("default_joint_positions:\n  shoulder_pan_joint: -1.57\n  elbow_joint: 1.5708\n"
                      "  wrist_2_joint: -1.5708\n\ncspace:", text)


class ArmWindowTest(unittest.TestCase):
    def test_home_is_inside_the_window_and_every_joint_has_a_range(self):
        c = cell_constants()
        self.assertEqual(list(c["ARM_WINDOW"]), c["ARM_JOINTS"])
        for joint, q in zip(c["ARM_JOINTS"], c["HOME_Q"]):
            lo, hi = c["ARM_WINDOW"][joint]
            self.assertLess(lo, q, joint)
            self.assertLess(q, hi, joint)
            self.assertLessEqual(hi - lo, 2 * 3.1416 + 1e-9, f"{joint}: no more than one turn")


if __name__ == "__main__":
    unittest.main()
