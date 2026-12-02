"""lerobot_server.py: what the cell sends becomes the dataset's features and the model's chunk goes
back as the protocol's actions, with a stand-in model (needs numpy: Isaac Sim's python.bat, or
skipped); and a real LeRobot checkpoint (a tiny ACT made here with random weights, nothing
downloaded) loaded and served on the CPU (needs LeRobot: .venv-vla, or skipped).

    C:\\issacsim-6-2\\python.bat -m unittest discover -s pick_place/tests
    .venv-vla\\Scripts\\python.exe -m unittest pick_place/tests/test_lerobot_server.py
"""

import json
import os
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

HOME = [0.0, -1.2, 1.4, -1.7708, -1.5708, 0.0]
SCENE, WRIST = (64, 64, 3), (48, 80, 3)


def request(t=0.1, q=HOME, gripper=0.0, wrist=True, instruction="pick up the mug and put it on the place marker"):
    """An /act request as the cell makes it (policy.observation)."""
    import policy

    return policy.observation(t, instruction, np.full(SCENE, 7, np.uint8), q, gripper, np.eye(4),
                              np.full(WRIST, 9, np.uint8) if wrist else None)


class FakeModel:
    """Gives the chunks it is handed, one per call, and keeps what it was asked."""

    def __init__(self, *chunks, steps=None):
        self.chunks, self.asked, self.played, self.resets = list(chunks), [], [], 0
        if steps is not None:
            self.steps = steps

    def reset(self):
        self.resets += 1

    def chunk(self, observation, task, played=None):
        self.asked.append((observation, task))
        self.played.append(played)
        return self.chunks.pop(0)


def rows(*qs_and_grippers):
    """A chunk: (q offset from home, gripper) per action."""
    return np.array([[*(np.array(HOME) + dq), g] for dq, g in qs_and_grippers])


@unittest.skipIf(np is None, "needs numpy")
class LeRobotPolicyTest(unittest.TestCase):
    def setUp(self):
        import lerobot_server

        self.mod = lerobot_server

    def started(self, model, **kw):
        p = self.mod.LeRobotPolicy(model, **kw)
        p.reset({"object": "mug_A07RDPW843", "seed": 1, "cycle": 0})
        return p

    def test_the_cells_request_becomes_the_datasets_features(self):
        model = FakeModel(rows((0.0, 0.0)))
        self.started(model).act(request(q=[0.1, 0.2, 0.3, 0.4, 0.5, 0.6], gripper=0.25))
        observation, task = model.asked[0]
        self.assertEqual(task, "pick up the mug and put it on the place marker")
        self.assertEqual(set(observation), {self.mod.SCENE, self.mod.WRIST, self.mod.STATE})
        self.assertEqual((observation[self.mod.SCENE].shape, observation[self.mod.SCENE].dtype), (SCENE, np.uint8))
        self.assertEqual(int(observation[self.mod.SCENE][0, 0, 0]), 7)
        self.assertEqual((observation[self.mod.WRIST].shape, int(observation[self.mod.WRIST][0, 0, 0])), (WRIST, 9))
        self.assertEqual(observation[self.mod.STATE].dtype, np.float32)
        np.testing.assert_allclose(observation[self.mod.STATE], [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.25], rtol=1e-6)

    def test_the_chunk_goes_back_as_actions_with_the_gripper_as_a_command(self):
        p = self.started(FakeModel(rows((0.01, 0.2), (0.02, 0.51), (0.03, 0.9))))
        out = p.act(request())
        self.assertEqual([a["gripper"] for a in out["actions"]], [0, 1, 1])
        np.testing.assert_allclose(out["actions"][2]["q"], np.array(HOME) + 0.03)
        self.assertFalse(out["done"])

    def test_how_many_actions_a_request(self):
        chunk = rows(*[(k / 100, 0.0) for k in range(10)])
        self.assertEqual(len(self.started(FakeModel(chunk), steps=4).act(request())["actions"]), 4)
        self.assertEqual(len(self.started(FakeModel(chunk, steps=6)).act(request())["actions"]), 6)  # the policy's own
        self.assertEqual(len(self.started(FakeModel(chunk)).act(request())["actions"]), 10)

    def test_done_once_let_go_and_back_home_however_it_jitters(self):
        grab = [(0.1 * k, 1.0) for k in range(1, 4)]
        place = [(0.3, 0.0), (0.2, 0.0), (0.1, 0.0)]  # let go there, then on the way home
        home = [(0.01 * (-1) ** k, 0.0) for k in range(10)]  # back, 10 mrad either side, never standing still
        p = self.started(FakeModel(rows(*grab, *place, *home)), home_s=0.5)
        out = p.act(request())
        self.assertTrue(out["done"])
        # done after 5 actions in a row within 50 mrad of where the cycle started
        self.assertEqual(len(out["actions"]), len(grab) + len(place) + 5)
        self.assertEqual(p.act(request(t=2.0)), {"actions": [], "done": True})

    def test_at_home_before_the_gripper_closed_is_not_done(self):
        waiting = rows(*[(0.0, 0.0)] * 20)  # waiting at home, as a policy might at the start
        self.assertFalse(self.started(FakeModel(waiting)).act(request())["done"])

    def test_leaving_home_after_the_release_restarts_the_count(self):
        chunk = rows((0.0, 1.0), (0.0, 0.0), (0.0, 0.0), (0.1, 0.0), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0),
                     (0.0, 0.0))
        out = self.started(FakeModel(chunk), home_s=0.3).act(request())
        self.assertEqual(len(out["actions"]), 7)  # home 2, away, home 3: done there
        self.assertTrue(out["done"])

    def test_home_is_where_the_cycle_started(self):
        start = [0.2, -1.0, 1.6, -1.6, -1.4, 0.2]  # HOME + 0.2 rad on some joints
        let_go_at_home = rows((0.0, 1.0), *[(0.0, 0.0)] * 9)  # HOME is not where this cycle started
        self.assertFalse(self.started(FakeModel(let_go_at_home)).act(request(q=start))["done"])
        let_go_at_start = np.array([[*start, g] for g in [1.0] + [0.0] * 9])
        self.assertTrue(self.started(FakeModel(let_go_at_start)).act(request(q=start))["done"])

    def test_the_model_is_told_how_many_of_its_actions_were_played(self):
        chunk = rows(*[(0.0, 0.0)] * 10)
        model = FakeModel(chunk, chunk, chunk)
        p = self.started(model, steps=4)
        p.act(request())
        p.act(request(t=0.5))
        p.reset({})
        p.act(request())
        self.assertEqual(model.played, [None, 4, None])  # a cycle's first chunk follows none

    def test_a_new_cycle_starts_afresh(self):
        model = FakeModel(rows((0.0, 1.0), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)), rows((0.0, 0.0)))
        p = self.started(model, home_s=0.2)
        self.assertTrue(p.act(request())["done"])
        p.reset({})
        self.assertEqual(model.resets, 2)
        self.assertFalse(p.act(request())["done"])

    def test_problems_are_told_to_the_cell(self):
        import policy

        with self.assertRaisesRegex(policy.PolicyError, "act before reset"):
            self.mod.LeRobotPolicy(FakeModel(rows((0.0, 0.0)))).act(request())
        with self.assertRaisesRegex(policy.PolicyError, "no wrist_image"):
            self.started(FakeModel(rows((0.0, 0.0)))).act(request(wrist=False))
        with self.assertRaisesRegex(policy.PolicyError, r"shape \(1, 6\)"):
            self.started(FakeModel(np.zeros((1, 6)))).act(request())
        with self.assertRaisesRegex(policy.PolicyError, "finite"):
            self.started(FakeModel(np.full((2, 7), np.nan))).act(request())

    def test_served_over_the_protocol(self):
        import policy

        srv, url = policy.start(self.mod.LeRobotPolicy(FakeModel(rows((0.01, 0.0), (0.02, 1.0)))))
        self.addCleanup(srv.server_close)
        self.addCleanup(srv.shutdown)
        client = policy.Client(url, timeout_s=10)
        client.reset({"object": "mug_A07RDPW843", "gripper": "robotiq_2f_140", "seed": 1, "cycle": 0})
        actions, done = client.act(request())
        self.assertEqual(([a["gripper"] for a in actions], done), ([0, 1], False))
        with self.assertRaisesRegex(policy.PolicyError, "no wrist_image"):
            client.act(request(wrist=False))


@unittest.skipIf(np is None, "needs numpy")
class TrainedImageShapesTest(unittest.TestCase):
    """Which image sizes the policy was trained on: a checkpoint's folder as lerobot-train leaves it."""

    # smolvla_base's cameras, as a SmolVLA fine-tuned with --rename_map keeps them in its config
    RENAMED = {"observation.images.camera1": (3, 256, 256), "observation.images.camera2": (3, 256, 256),
               "observation.images.camera3": (3, 256, 256), "observation.state": (6,)}

    def setUp(self):
        import lerobot_server

        self.mod = lerobot_server
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = pathlib.Path(tmp.name)
        self.checkpoint = self.folder / "checkpoints" / "002500" / "pretrained_model"
        self.checkpoint.mkdir(parents=True)

    def trained_on(self, root: str) -> None:
        (self.checkpoint / "train_config.json").write_text(json.dumps({"dataset": {"root": root}}), encoding="utf-8")

    def dataset(self, name: str) -> None:
        (self.folder / name / "meta").mkdir(parents=True)
        features = {self.mod.SCENE: {"shape": [256, 256, 3]}, self.mod.WRIST: {"shape": [200, 320, 3]},
                    self.mod.STATE: {"shape": [7]}}
        (self.folder / name / "meta" / "info.json").write_text(json.dumps({"features": features}), encoding="utf-8")

    def test_from_the_dataset_it_was_trained_on_not_the_renamed_config(self):
        self.dataset("demos_forward")
        self.trained_on("demos_forward")  # relative, as lerobot-train was given it, from where it was run
        cwd = os.getcwd()
        os.chdir(self.folder)
        self.addCleanup(os.chdir, cwd)
        shapes, source = self.mod.trained_image_shapes(self.checkpoint, self.RENAMED)
        self.assertEqual(shapes, {self.mod.SCENE: (256, 256, 3), self.mod.WRIST: (200, 320, 3)})
        self.assertIn("the dataset it was trained on", source)

    def test_from_the_config_where_it_names_the_cameras_as_the_dataset(self):
        shapes, source = self.mod.trained_image_shapes(
            self.checkpoint, {self.mod.SCENE: (3, 64, 64), self.mod.WRIST: (3, 48, 80), self.mod.STATE: (7,)})
        self.assertEqual((shapes, source), ({self.mod.SCENE: (64, 64, 3), self.mod.WRIST: (48, 80, 3)},
                                            "the policy's config"))

    def test_unchecked_when_neither_says(self):
        self.trained_on(str(self.folder / "gone"))
        shapes, source = self.mod.trained_image_shapes(self.checkpoint, self.RENAMED)
        self.assertEqual(shapes, {})
        self.assertIn("not where train_config.json says", source)


@unittest.skipIf(np is None or lerobot is None, "needs LeRobot (.venv-vla)")
class CheckpointTest(unittest.TestCase):
    """A checkpoint saved as lerobot-train saves one, loaded by its config and served."""

    @classmethod
    def setUpClass(cls):
        import torch
        from lerobot.configs.types import FeatureType, PolicyFeature
        from lerobot.policies.act.configuration_act import ACTConfig
        from lerobot.policies.factory import get_policy_class, make_pre_post_processors

        import lerobot_server as mod

        cls.mod, cls.tmp = mod, tempfile.TemporaryDirectory()
        cls.folder = pathlib.Path(cls.tmp.name)
        visual = lambda h, w: PolicyFeature(FeatureType.VISUAL, (3, h, w))
        config = ACTConfig(
            input_features={mod.SCENE: visual(*SCENE[:2]), mod.WRIST: visual(*WRIST[:2]),
                            mod.STATE: PolicyFeature(FeatureType.STATE, (7,))},
            output_features={"action": PolicyFeature(FeatureType.ACTION, (7,))},
            pretrained_backbone_weights=None, chunk_size=5, n_action_steps=3, dim_model=32, n_heads=2,
            dim_feedforward=64, n_encoder_layers=1, n_decoder_layers=1, use_vae=False, device="cpu")
        vector = {s: torch.full((7,), v) for s, v in (("mean", 0.0), ("std", 1.0), ("min", -1.0), ("max", 1.0))}
        image = {s: torch.full((3, 1, 1), v) for s, v in (("mean", 0.5), ("std", 0.25), ("min", 0.0), ("max", 1.0))}
        stats = {mod.STATE: vector, "action": vector, mod.SCENE: image, mod.WRIST: image}
        pre, post = make_pre_post_processors(config, dataset_stats=stats)
        get_policy_class("act")(config).save_pretrained(cls.folder)
        pre.save_pretrained(cls.folder)
        post.save_pretrained(cls.folder)
        cls.model = mod.LeRobotModel(cls.folder, "cpu")

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_the_checkpoint_answers_the_cell(self):
        import policy

        self.assertEqual(self.model.config.type, "act")
        srv, url = policy.start(self.mod.LeRobotPolicy(self.model))
        self.addCleanup(srv.server_close)
        self.addCleanup(srv.shutdown)
        client = policy.Client(url, timeout_s=60)
        client.reset({"object": "mug_A07RDPW843", "gripper": "robotiq_2f_140", "seed": 1, "cycle": 0})
        actions, done = client.act(request())
        self.assertEqual((len(actions), done), (3, False))  # the policy's n_action_steps
        for a in actions:
            self.assertEqual(len(a["q"]), 6)
            self.assertTrue(np.isfinite(a["q"]).all())
            self.assertIn(a["gripper"], (0, 1))

    def observation(self):
        return {self.mod.SCENE: np.zeros(SCENE, np.uint8), self.mod.WRIST: np.zeros(WRIST, np.uint8),
                self.mod.STATE: np.zeros(7, np.float32)}

    def test_rtc_only_for_a_policy_that_has_it(self):
        with self.assertRaisesRegex(ValueError, "a act policy has no real-time chunking"):
            self.mod.LeRobotModel(self.folder, "cpu", rtc=True)

    def test_rtc_steers_towards_what_was_left_of_the_last_chunk(self):
        import torch

        model = self.mod.LeRobotModel(self.folder, "cpu")
        model.rtc = True  # ACT has none: what the policy would be given is recorded instead
        predict, seen = model.policy.predict_action_chunk, []

        def spy(batch, **steer):
            seen.append((steer, torch.is_inference_mode_enabled()))
            return predict(batch)

        model.policy.predict_action_chunk = spy
        model.chunk(self.observation(), "pick up the mug")
        first = model.last.clone()
        model.chunk(self.observation(), "pick up the mug", played=3)
        model.reset()
        model.chunk(self.observation(), "pick up the mug", played=3)  # a new cycle: nothing to follow
        self.assertEqual([s for s, _ in seen[::2]], [{}, {}])
        steer = seen[1][0]
        self.assertEqual((steer["inference_delay"], steer["execution_horizon"]), (0, 2))  # chunk_size 5, 3 played
        torch.testing.assert_close(steer["prev_chunk_left_over"], first[3:])
        self.assertEqual({mode for _, mode in seen}, {False})  # guided rtc needs gradients

    def test_without_rtc_in_inference_mode(self):
        import torch

        model = self.mod.LeRobotModel(self.folder, "cpu")
        predict, modes = model.policy.predict_action_chunk, []
        model.policy.predict_action_chunk = lambda batch, **steer: modes.append(torch.is_inference_mode_enabled()) or predict(batch)
        model.chunk(self.observation(), "pick up the mug")
        model.chunk(self.observation(), "pick up the mug", played=3)
        self.assertEqual((modes, model.last), ([True, True], None))

    def test_an_image_of_another_size_is_refused(self):
        import policy

        observation = {self.mod.SCENE: np.zeros((32, 32, 3), np.uint8), self.mod.WRIST: np.zeros(WRIST, np.uint8),
                       self.mod.STATE: np.zeros(7, np.float32)}
        with self.assertRaisesRegex(policy.PolicyError, "image is 32x32x3; the policy was trained on 64x64x3"):
            self.model.chunk(observation, "pick up the mug")


if __name__ == "__main__":
    unittest.main()
