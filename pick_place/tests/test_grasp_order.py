"""grasp_order.py: wrist 3's turn predicted from a tool pose, calibrated at home, and the order the
grasps are tried in (needs numpy: Isaac Sim's python.bat or .venv-vla, or skipped).

    C:\\issacsim-6-2\\python.bat -m unittest discover -s pick_place/tests
"""

import pathlib
import sys
import unittest

try:
    import numpy as np
except ImportError:  # the project venv has no numpy
    np = None

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

HOME = [0.0, -1.2, 1.4, -1.7708, -1.5708, 0.0]
D = 0.164  # the UR10's shoulder offset, about
HOME_YAW = -1.5646  # the tool's yaw at home, as fitted on the demonstrations


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rot_axis(axis, a):
    """Rodrigues: a turn by a about the unit vector axis."""
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(a) * k + (1 - np.cos(a)) * k @ k


def tool(pan, wrist3, reach=0.8, z=0.5, approach_z=-1.0):
    """A tool pose as the UR10 puts it: the base turned by pan, wrist 3 at wrist3, the tool `reach`
    out along the arm and D to its side, pointing down, or tilted within the arm's plane by wrist 1
    (about the arm's sideways axis) until its approach axis' z is approach_z."""
    pose = np.eye(4)
    pose[:3, 3] = rot_z(pan) @ np.array([reach, D, z])
    down = np.diag([1.0, -1.0, -1.0])  # x along the cell's x, z (the approach) straight down
    sideways = np.array([-np.sin(pan), np.cos(pan), 0.0])
    pose[:3, :3] = rot_axis(sideways, np.arccos(-approach_z)) @ rot_z(pan - wrist3 + HOME_YAW) @ down
    return pose


@unittest.skipIf(np is None, "needs numpy")
class WristTurnTest(unittest.TestCase):
    def setUp(self):
        import grasp_order

        self.mod = grasp_order
        self.turn = grasp_order.WristTurn(tool(HOME[0], HOME[5]), HOME)

    def test_none_at_home(self):
        self.assertAlmostEqual(self.turn(tool(0.0, 0.0)), 0.0, places=9)

    def test_the_wrist_wherever_the_base_has_turned(self):
        for pan, w3, reach in ((0.4, 0.7, 0.9), (-0.8, -1.2, 0.7), (-0.5, 2.5, 1.0), (1.2, -3.0, 0.85)):
            self.assertAlmostEqual(self.turn.wrist3(tool(pan, w3, reach)), w3, places=9)

    def test_the_offset_is_read_off_home(self):
        self.assertAlmostEqual(self.turn.d, D, places=9)

    def test_a_turn_past_half_a_turn_is_the_shorter_way(self):
        self.assertAlmostEqual(self.turn(tool(0.2, np.pi + 0.5)), -np.pi + 0.5, places=9)

    def test_tilting_the_tool_within_the_arms_plane_does_not_change_the_turn(self):
        for approach_z in (-0.9, -0.7, -0.45):
            self.assertAlmostEqual(self.turn(tool(-0.6, 0.9, approach_z=approach_z)), 0.9, places=9)

    def test_order_least_turn_first_side_grasps_last(self):
        poses = [tool(-0.6, 1.0), tool(-0.6, -0.2), tool(-0.6, 0.05, approach_z=-0.1),  # from the side
                 tool(-0.6, 0.2), tool(-0.6, 2.9), tool(-0.6, -3.0)]
        self.assertEqual(self.mod.by_wrist_turn(poses, self.turn), [1, 3, 0, 4, 5, 2])

    def test_ties_by_index(self):
        poses = [tool(-0.6, 0.3), tool(-0.6, -0.3), tool(-0.6, 0.3)]
        self.assertEqual(self.mod.by_wrist_turn(poses, self.turn), [0, 1, 2])


if __name__ == "__main__":
    unittest.main()
