"""recorder.py without Isaac Sim (needs numpy: Isaac Sim's python.bat, or skipped).

    C:\\issacsim-6-2\\python.bat -m unittest discover -s pick_place/tests
"""

import math
import pathlib
import sys
import tempfile
import unittest

try:
    import numpy as np
except ImportError:  # the project venv has no numpy
    np = None

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))


@unittest.skipIf(np is None, "needs numpy")
class RecorderTest(unittest.TestCase):
    def setUp(self):
        import recorder

        self.recorder = recorder

    def frame(self, k: float) -> dict:
        tool = np.eye(4)
        c, s = math.cos(k), math.sin(k)
        tool[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
        tool[:3, 3] = [0.7, -0.3 + k / 100, 0.2]
        return {"image": np.full((4, 5, 3), int(k) % 256, dtype=np.uint8), "q": np.full(6, k), "gripper": k / 100,
                "tool": tool, "action_q": np.full(6, k + 0.5), "action_gripper": 1.0 if k > 10 else 0.0}

    def test_every_nth_step_is_kept_and_saved(self):
        rec = self.recorder.Recorder(every=6, dt=1 / 60, meta={"object": "mug_A07RDPW843", "seed": 1, "cycle": 3})
        taken = [rec.step(lambda k=k: self.frame(k)) for k in range(20)]
        self.assertEqual([k for k, t in enumerate(taken) if t], [0, 6, 12, 18])
        with tempfile.TemporaryDirectory() as tmp:
            path = rec.save(pathlib.Path(tmp) / "ep.npz", outcome="placed")
            meta, arrays = self.recorder.load(path)
        self.assertEqual(meta["outcome"], "placed")
        self.assertEqual(meta["frames"], 4)
        self.assertAlmostEqual(meta["rate_hz"], 10.0)
        self.assertEqual(arrays["image"].shape, (4, 4, 5, 3))
        self.assertEqual(arrays["image"].dtype, np.uint8)
        np.testing.assert_allclose(arrays["t"], [0, 0.1, 0.2, 0.3])
        np.testing.assert_allclose(arrays["q"][:, 0], [0, 6, 12, 18])
        # each frame's action is the next frame's command in force; the last keeps its own
        np.testing.assert_allclose(arrays["action_q"][:, 0], [6.5, 12.5, 18.5, 18.5])
        np.testing.assert_allclose(arrays["action_gripper"], [0, 1, 1, 1])
        self.assertEqual(arrays["tool"].shape, (4, 7))

    def test_the_wrist_image_is_kept_when_given(self):
        rec = self.recorder.Recorder(every=1, dt=0.1, meta={})
        for k in range(3):
            frame = self.frame(k)
            frame["wrist"] = np.full((2, 3, 3), k, dtype=np.uint8)
            rec.step(lambda frame=frame: frame)
        rec.step(lambda: self.frame(3))  # the wrist camera had no image: no frame
        self.assertEqual(len(rec), 3)
        with tempfile.TemporaryDirectory() as tmp:
            _, arrays = self.recorder.load(rec.save(pathlib.Path(tmp) / "ep.npz"))
        self.assertEqual(arrays["wrist"].shape, (3, 2, 3, 3))
        self.assertEqual(arrays["wrist"][:, 0, 0, 0].tolist(), [0, 1, 2])
        self.assertEqual(arrays["image"].shape[0], 3)

    def test_a_frame_without_an_image_is_skipped(self):
        rec = self.recorder.Recorder(every=1, dt=0.1, meta={})
        rec.step(lambda: None)
        rec.step(lambda: self.frame(1))
        self.assertEqual(len(rec), 1)
        with self.assertRaises(ValueError):
            self.recorder.Recorder(every=1, dt=0.1, meta={}).save("x.npz")

    def test_quaternions_round_trip(self):
        rng = np.random.default_rng(0)
        for _ in range(50):
            q = rng.normal(size=4)
            q /= np.linalg.norm(q)
            w, x, y, z = q
            m = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                          [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                          [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
            got = self.recorder.quat_wxyz(m)
            np.testing.assert_allclose(got, q if q[0] >= 0 else -q, atol=1e-9)

    def test_instruction_names_the_kind_of_object(self):
        self.assertEqual(self.recorder.instruction("beer_stein_K58BL2P1CR"),
                         "pick up the beer stein and put it on the place marker")
        self.assertEqual(self.recorder.file_name("mug_A07RDPW843", 1, 3), "mug_A07RDPW843_s1_c3.npz")


if __name__ == "__main__":
    unittest.main()
