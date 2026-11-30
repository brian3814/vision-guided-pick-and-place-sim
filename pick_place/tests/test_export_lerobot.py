"""export_lerobot.py: recorded episodes to frames (needs numpy: Isaac Sim's python.bat, or skipped),
and to a LeRobot dataset read back (needs LeRobot: .venv-vla, or skipped).

    C:\\issacsim-6-2\\python.bat -m unittest discover -s pick_place/tests
    .venv-vla\\Scripts\\python.exe -m unittest pick_place/tests/test_export_lerobot.py
"""

import pathlib
import sys
import tempfile
import unittest

try:
    import numpy as np
except ImportError:  # the project venv has no numpy
    np = None
try:
    import lerobot  # noqa: F401
except ImportError:
    lerobot = None

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

SCENE, WRIST = (64, 64, 3), (48, 80, 3)


def record(folder: pathlib.Path, obj: str, seed: int, cycle: int, outcome: str, n: int) -> pathlib.Path:
    """A recorded cycle of n frames at 10 Hz from t = 0, joints k / 10 at frame k."""
    import recorder

    rec = recorder.Recorder(every=1, dt=0.1, meta={"object": obj, "seed": seed, "cycle": cycle,
                                                   "instruction": recorder.instruction(obj)})
    for k in range(n):
        frame = {"image": np.full(SCENE, 10 * k, np.uint8), "wrist": np.full(WRIST, 200 - 10 * k, np.uint8),
                 "q": np.full(6, k / 10), "gripper": min(k / n, 1.0), "tool": np.eye(4),
                 "action_q": np.full(6, k / 10), "action_gripper": 1.0 if k >= n // 2 else 0.0}
        rec.step(lambda frame=frame: frame)
    return rec.save(folder / recorder.file_name(obj, seed, cycle), outcome=outcome)


@unittest.skipIf(np is None, "needs numpy")
class FramesTest(unittest.TestCase):
    def test_state_and_action_without_the_frame_at_t_0(self):
        import export_lerobot
        import recorder

        with tempfile.TemporaryDirectory() as tmp:
            meta, a = recorder.load(record(pathlib.Path(tmp), "mug_A07RDPW843", 2, 1, "placed", 6))
        fs = export_lerobot.frames(meta, a)
        self.assertEqual(len(fs), 5)  # t = 0.1 .. 0.5
        self.assertEqual(fs[0]["task"], "pick up the mug and put it on the place marker")
        self.assertEqual(fs[0]["observation.state"].dtype, np.float32)
        np.testing.assert_allclose(fs[0]["observation.state"], [0.1] * 6 + [1 / 6], rtol=1e-6)
        # the action is the next frame's command: joints k + 1, the gripper closing from frame 3
        np.testing.assert_allclose(fs[0]["action"], [0.2] * 6 + [0.0], rtol=1e-6)
        self.assertEqual([float(f["action"][6]) for f in fs], [0, 1, 1, 1, 1])
        self.assertEqual(fs[0]["observation.images.scene"].shape, SCENE)
        self.assertEqual(int(fs[0]["observation.images.wrist"][0, 0, 0]), 190)

    def test_only_the_chosen_outcomes_in_order(self):
        import export_lerobot

        with tempfile.TemporaryDirectory() as tmp:
            d = pathlib.Path(tmp)
            record(d, "mug_A07RDPW843", 3, 0, "placed", 3)
            record(d, "mug_A07RDPW843", 2, 4, "placed", 3)
            record(d, "jar_2CKZZHE3PV", 2, 0, "unreachable", 3)
            chosen = export_lerobot.select(d, {"placed"})
        self.assertEqual([p.name for p, _ in chosen], ["mug_A07RDPW843_s2_c4.npz", "mug_A07RDPW843_s3_c0.npz"])


@unittest.skipIf(np is None or lerobot is None, "needs LeRobot (.venv-vla)")
class DatasetTest(unittest.TestCase):
    def test_a_dataset_reads_back(self):
        import export_lerobot
        from lerobot.datasets.lerobot_dataset import LeRobotDataset

        with tempfile.TemporaryDirectory() as tmp:
            d = pathlib.Path(tmp)
            record(d, "mug_A07RDPW843", 2, 0, "placed", 8)
            record(d, "lemon_8SUCD6125H", 2, 0, "placed", 6)
            out = d / "dataset"
            total = export_lerobot.export(export_lerobot.select(d, {"placed"}), out, "local/test", log=lambda _: None)
            ds = LeRobotDataset("local/test", root=out)
            self.assertEqual(total, 7 + 5)
            self.assertEqual((ds.num_episodes, ds.num_frames, ds.fps), (2, 12, 10))
            item = ds[0]  # the lemon's first frame (ordered by object)
            self.assertEqual(item["task"], "pick up the lemon and put it on the place marker")
            np.testing.assert_allclose(item["observation.state"].numpy(), [0.1] * 6 + [1 / 6], rtol=1e-6)
            np.testing.assert_allclose(item["action"].numpy(), [0.2] * 6 + [0.0], rtol=1e-6)
            self.assertEqual(tuple(item["observation.images.scene"].shape), (3, 64, 64))
            self.assertEqual(tuple(item["observation.images.wrist"].shape), (3, 48, 80))
            # videos are lossy, but a flat grey frame stays near its value (images come as 0..1)
            self.assertAlmostEqual(float(item["observation.images.scene"].mean()), 10 / 255, delta=0.02)
            index = (out / "episodes.json").read_text(encoding="utf-8")
            self.assertIn("lemon_8SUCD6125H_s2_c0.npz", index)
            del ds


if __name__ == "__main__":
    unittest.main()
