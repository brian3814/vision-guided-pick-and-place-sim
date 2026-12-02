"""Which robust grasp to try first (run_cell.py --grasp-order wrist): the one wrist 3 turns least to
from home, so that the planned cycle's choice follows what the cameras see. Standard library and
numpy only.

Left to the planner (--grasp-order planner, the default), cuMotion takes whichever of the robust
grasps it reaches best, which the cameras cannot see. In the forward demonstrations
(studies/demos.toml) wrist 3 at the grasp then jumped by more than 1.5 rad between objects turned
to nearly the same yaw, 2 to 16 times per object, every time to another grasp of the matrix; a
SmolVLA trained on them turned wrist 3 faster than its limit in the middle of its chunks, between
the two. Ranked by the wrist's turn, the choice is a function of the object's pose.

The turn is predicted from a grasp's pose, without inverse kinematics. Wrist 3 turns the tool about
its own axis (the approach); its angle is the tool's x axis' about that axis, measured from the
arm's sideways axis (wrist 1's: horizontal and square to the arm's plane, which a tilt within the
plane leaves alone), plus a constant. The arm's plane is the base's pan, from where the tool is:
atan2(y, x) from the base less asin(d / r) for the shoulder's sideways offset d. The constant and d
are read off the tool's pose at home (d comes out at the UR10's 0.164 m). Over the forward
demonstrations' frames: within 0.003 rad of wrist 3 (median; 0.02 at the 90th percentile) with
the tool pointing down, 0.06 (0.18) with it tilted 60 to 70 degrees from down, 0.04 (0.84) from
the side. Grasps from the side (the approach near horizontal) come last anyway: from above, every
cycle moves alike.
"""

from __future__ import annotations

import numpy as np

SIDE_APPROACH_Z = -0.3  # an approach axis with z above this (within about 17 degrees of horizontal) is from the side


def wrap(a):
    return (np.asarray(a, dtype=float) + np.pi) % (2 * np.pi) - np.pi


def about_axis(pose: np.ndarray, pan: float) -> float:
    """The pose's x axis' angle about its z axis, from the arm's sideways axis at that pan."""
    x, a = pose[:3, 0], pose[:3, 2]
    n = np.array([-np.sin(pan), np.cos(pan), 0.0])
    n = n - a * float(n @ a)  # onto the plane square to the tool's axis
    return float(np.arctan2(float(np.cross(n, x) @ a), float(n @ x)))


class WristTurn:
    """Wrist 3's turn from home to a tool pose, in radians (signed, within -pi..pi), calibrated on
    the tool's pose at home (the planner's forward kinematics of the home joints) and the home joints.
    Poses are in the robot base's frame (the cell's: the base sits at its origin)."""

    def __init__(self, home_tool: np.ndarray, home_q):
        x, y = home_tool[0, 3], home_tool[1, 3]
        r = float(np.hypot(x, y))
        self.pan0, self.wrist0 = float(home_q[0]), float(home_q[5])
        self.d = r * float(np.sin(np.arctan2(y, x) - self.pan0))  # the shoulder's offset, from where the tool is at home
        self.c = self.wrist0 - about_axis(home_tool, self.pan0)

    def pan(self, pose: np.ndarray) -> float:
        x, y = pose[0, 3], pose[1, 3]
        r = max(float(np.hypot(x, y)), abs(self.d) + 1e-6)
        return float(np.arctan2(y, x) - np.arcsin(self.d / r))

    def wrist3(self, pose: np.ndarray) -> float:
        """Predicted wrist 3 at the pose, within -pi..pi."""
        return float(wrap(about_axis(pose, self.pan(pose)) + self.c))

    def __call__(self, pose: np.ndarray) -> float:
        return float(wrap(self.wrist3(pose) - self.wrist0))


def by_wrist_turn(poses: list[np.ndarray], turn: WristTurn) -> list[int]:
    """The poses' indices in the order to try them: those approached from above by how little
    wrist 3 turns, then those from the side, likewise; ties by index."""
    side = [float(p[2, 2]) > SIDE_APPROACH_Z for p in poses]
    return sorted(range(len(poses)), key=lambda i: (side[i], abs(turn(poses[i])), i))
