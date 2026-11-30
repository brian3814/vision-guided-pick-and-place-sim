"""policy.py (the protocol and the replay policy) and policy_rules.py (the safety shell and the
outcomes) without Isaac Sim (needs numpy: Isaac Sim's python.bat, or skipped).

    C:\\issacsim-6-2\\python.bat -m unittest discover -s pick_place/tests
"""

import pathlib
import sys
import tempfile
import unittest

try:
    import numpy as np
except ImportError:  # the project venv has no numpy
    np = None

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

HOME = [0.0, -1.2, 1.4, -1.7708, -1.5708, 0.0]


@unittest.skipIf(np is None, "needs numpy")
class ReplayTest(unittest.TestCase):
    """A replay policy served over HTTP gives back what was recorded, at the times it was."""

    def setUp(self):
        import policy
        import recorder

        self.policy = policy
        self.tmp = tempfile.TemporaryDirectory()
        rec = recorder.Recorder(every=6, dt=1 / 60, meta={"object": "mug_A07RDPW843", "gripper": "robotiq_2f_140",
                                                          "seed": 1, "cycle": 3})
        for k in range(30):  # as recorded: no image after the first step, then frames at 0.1, 0.2, ...
            rec.step(lambda k=k: None if k == 0 else {
                "image": np.zeros((4, 4, 3), np.uint8), "q": np.array(HOME) + k / 100, "gripper": 0.0,
                "tool": np.eye(4), "action_q": np.array(HOME) + k / 100, "action_gripper": float(k >= 18)})
        rec.save(pathlib.Path(self.tmp.name) / recorder.file_name("mug_A07RDPW843", 1, 3), outcome="placed")
        self.server, url = policy.start(policy.make(f"replay:{self.tmp.name}"))
        self.client = policy.Client(url, timeout_s=10)
        self.episode = {"object": "mug_A07RDPW843", "gripper": "robotiq_2f_140", "seed": 1, "cycle": 3,
                        "instruction": "pick up the mug and put it on the place marker"}

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.tmp.cleanup()

    def obs(self, t: float) -> dict:
        return self.policy.observation(t, self.episode["instruction"], np.zeros((4, 4, 3), np.uint8), HOME, 0.0, np.eye(4))

    def test_actions_come_back_at_their_recorded_times(self):
        self.client.reset(self.episode)
        actions, done = self.client.act(self.obs(0.0))  # before the first frame: hold
        self.assertFalse(done)
        np.testing.assert_allclose(actions[0]["q"], HOME)
        actions, _ = self.client.act(self.obs(0.1))  # frame 0 (k = 6): its action is frame 1's command (k = 12)
        np.testing.assert_allclose(actions[0]["q"], np.array(HOME) + 0.12)
        self.assertEqual(actions[0]["gripper"], 0)
        actions, _ = self.client.act(self.obs(0.2))  # frame 1 (k = 12): frame 2's command (k = 18), closing
        self.assertEqual(actions[0]["gripper"], 1)
        actions, done = self.client.act(self.obs(0.5))  # past the last frame (0.4)
        self.assertEqual((actions, done), ([], True))

    def test_errors_reach_the_cell(self):
        with self.assertRaisesRegex(self.policy.PolicyError, "act before reset"):
            self.client.act(self.obs(0.1))
        with self.assertRaisesRegex(self.policy.PolicyError, "no recorded episode"):
            self.client.reset(dict(self.episode, cycle=4))
        with self.assertRaisesRegex(self.policy.PolicyError, "recorded with robotiq_2f_140"):
            self.client.reset(dict(self.episode, gripper="other"))
        self.client.reset(self.episode)
        with self.assertRaisesRegex(self.policy.PolicyError, "no recorded frame at t=0.150"):
            self.client.act(self.obs(0.15))

    def test_no_server(self):
        with self.assertRaisesRegex(self.policy.PolicyError, "no policy server"):
            self.policy.Client("http://127.0.0.1:9", timeout_s=2).reset(self.episode)

    def test_the_image_and_the_state_go_across(self):
        image = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
        tool = np.eye(4)
        tool[:3, 3] = [0.7, -0.3, 0.25]
        obs = self.policy.observation(1.25, "x", image, HOME, 0.4, tool)
        np.testing.assert_array_equal(self.policy.image_of(obs), image)
        self.assertIsNone(self.policy.image_of(obs, "wrist_image"))
        wrist = np.arange(4 * 5 * 3, dtype=np.uint8).reshape(4, 5, 3)
        obs = self.policy.observation(1.25, "x", image, HOME, 0.4, tool, wrist)
        np.testing.assert_array_equal(self.policy.image_of(obs, "wrist_image"), wrist)
        self.assertEqual(obs["state"]["tool"], [0.7, -0.3, 0.25, 1.0, 0.0, 0.0, 0.0])
        self.assertEqual(obs["t"], 1.25)


@unittest.skipIf(np is None, "needs numpy")
class RulesTest(unittest.TestCase):
    def setUp(self):
        import policy_rules

        self.rules = policy_rules
        self.home = np.array(HOME)

    def test_the_safety_shell(self):
        check, home = self.rules.check_action, self.home
        self.assertIsNone(check(home, home + 0.15, 0.1, [0.05, 0.3]))  # 1.5 rad/s, above the table
        self.assertRegex(check(home, home + [0.3, 0, 0, 0, 0, 0], 0.1, [0.3]), "joint 0 would move at 3.00 rad/s")
        self.assertRegex(check(home, home, 0.1, [0.3, -0.004]), "4 mm into the table")
        self.assertRegex(check(home, [0, -1.2, 3.5, 0, 0, 0], 0.1, [0.3]), "joint 2 target 3.500 rad outside")
        self.assertRegex(check(home, [0, 0, float("nan"), 0, 0, 0], 0.1, [0.3]), "not six finite")
        self.assertRegex(check(home, [0, 0, 0], 0.1, [0.3]), "not six finite")

    def test_outcomes_from_what_the_object_did(self):
        judge, Track = self.rules.judge, self.rules.Track

        def track(rise, closed=True):
            t = Track(start_z=0.02)
            t.update(0.02 + rise, closed, 0.4)
            return t

        self.assertEqual(judge(track(0.15), True, False, 0.02, 0.004, True), ("placed", None))
        self.assertEqual(judge(track(0.15), False, False, 0.02, 0.05, True)[0], "misplaced")
        self.assertEqual(judge(track(0.15), False, False, 0.02, 0.30, True)[0], "dropped")
        self.assertEqual(judge(track(0.15), False, True, 0.17, 0.15, False),
                         ("timeout", "still holding the object, time ran out"))
        out, detail = judge(track(0.01), False, False, 0.02, 0.7, True)
        self.assertEqual(out, "missed")
        self.assertIn("fingers closed to 0.40", detail)
        self.assertEqual(judge(track(0.0, closed=False), False, False, 0.02, 0.7, False),
                         ("timeout", "never closed the gripper, time ran out"))


if __name__ == "__main__":
    unittest.main()
