"""Record a cycle as an episode for imitation learning: at a fixed rate, what the robot sees and
feels (the scene camera's image, the arm's joints, the gripper, the tool's pose) and what it was
told to do (the joint targets and the gripper command last sent). numpy only, so the episodes can
be read back anywhere; converting them to LeRobot's or RLDS's format is a separate step.

One file per cycle, <dir>/<object>_s<seed>_c<cycle>.npz:
  image           (T, H, W, 3) uint8   the scene camera
  wrist           (T, h, w, 3) uint8   the wrist camera's colour image (320 x 200), if recorded
  t             (T,) float           simulated seconds since the cycle started
  q               (T, 6) float         arm joint positions, radians (cell.ARM_JOINTS order)
  gripper         (T,) float           how far the fingers have closed: 0 open, 1 pads touching
  tool            (T, 7) float         the wrist body's pose in the cell: x, y, z (m), qw, qx, qy, qz
  action_q        (T, 6) float         the arm's joint position targets to reach by the next frame
  action_gripper  (T,) float           the gripper command for the next frame: 0 open, 1 close
  meta            JSON string          object, gripper, seed, cycle, instruction, outcome, rate, camera

Frame k's action is the command in force at frame k + 1 (the last frame keeps its own): what the
robot is to do over the next interval. The command in force at frame k itself would teach nothing:
the targets change every physics step and the drives track them within a step, so it equals the
joints already reached (1.6e-5 rad apart in the first recorded cycle)."""

import json
import pathlib

import numpy as np


def quat_wxyz(rotation: np.ndarray) -> np.ndarray:
    """A rotation matrix as a unit quaternion (w, x, y, z), w >= 0."""
    m = rotation
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0:
        s = 2.0 * np.sqrt(trace + 1.0)
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = 2.0 * np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    q = np.array(q, dtype=float)
    q /= np.linalg.norm(q)
    return q if q[0] >= 0 else -q


def instruction(object_name: str) -> str:
    """The task in words, as a language-conditioned policy is given it: the object's kind from its
    catalog name (mug_A07RDPW843 -> mug)."""
    kind = object_name.rsplit("_", 1)[0].replace("_", " ")
    return f"pick up the {kind} and put it on the place marker"


def file_name(object_name: str, seed: int, cycle: int) -> str:
    return f"{object_name}_s{seed}_c{cycle}.npz"


class Recorder:
    """Frames of one cycle, taken every `every` physics steps (dt seconds each)."""

    def __init__(self, every: int, dt: float, meta: dict):
        if every < 1:
            raise ValueError("every: at least 1 physics step")
        self.every, self.dt, self.meta = every, dt, dict(meta)
        self.steps = 0
        self.frames: dict[str, list] = {k: [] for k in ("image", "t", "q", "gripper", "tool", "action_q", "action_gripper")}

    def step(self, observe) -> bool:
        """Count a physics step; on every `every`-th (from the first) call observe() and keep its
        frame: a dict with image, q, gripper, tool (4x4), action_q, action_gripper, and wrist (an
        image) or not. Returns whether a frame was taken. observe() may return None (no image yet),
        and so may the wrist camera: the frame is then skipped."""
        take = self.steps % self.every == 0
        t = self.steps * self.dt
        self.steps += 1
        if not take:
            return False
        frame = observe()
        if frame is None or (self.frames.get("wrist") and frame.get("wrist") is None):
            return False
        f = self.frames
        if "wrist" in frame and not len(self):
            f["wrist"] = []
        if "wrist" in f:
            f["wrist"].append(np.asarray(frame["wrist"], dtype=np.uint8))
        f["image"].append(np.asarray(frame["image"], dtype=np.uint8))
        f["t"].append(t)
        f["q"].append(np.asarray(frame["q"], dtype=float))
        f["gripper"].append(float(frame["gripper"]))
        tool = np.asarray(frame["tool"], dtype=float)
        f["tool"].append(np.concatenate([tool[:3, 3], quat_wxyz(tool[:3, :3])]))
        f["action_q"].append(np.asarray(frame["action_q"], dtype=float))
        f["action_gripper"].append(float(frame["action_gripper"]))
        return True

    def __len__(self) -> int:
        return len(self.frames["t"])

    def save(self, path, **meta) -> pathlib.Path:
        """Write the episode (with more metadata, e.g. the outcome)."""
        if not len(self):
            raise ValueError("no frames to save")
        path = pathlib.Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        info = dict(self.meta, **meta, frames=len(self), rate_hz=1.0 / (self.every * self.dt))
        arrays = {k: np.stack(v) if k in ("image", "wrist", "q", "tool", "action_q") else np.asarray(v, dtype=float)
                  for k, v in self.frames.items()}
        for k in ("action_q", "action_gripper"):  # the command for the next interval (see the module's docstring)
            arrays[k] = np.concatenate([arrays[k][1:], arrays[k][-1:]])
        arrays["meta"] = np.array(json.dumps(info))
        np.savez_compressed(path, **arrays)
        return path


def load(path) -> tuple[dict, dict[str, np.ndarray]]:
    """(meta, arrays) of a saved episode."""
    with np.load(path) as data:
        arrays = {k: data[k] for k in data.files if k != "meta"}
        return json.loads(str(data["meta"])), arrays
