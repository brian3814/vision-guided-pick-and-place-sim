"""A LeRobot policy (SmolVLA fine-tuned on the cell's demonstrations, or any policy LeRobot
trains) served to the cell over policy.py's protocol. Runs in the Python with LeRobot and torch
(.venv-vla), not in Isaac Sim's; the cell connects with --policy <url>:

    .venv-vla\\Scripts\\python.exe pick_place\\lerobot_server.py <checkpoint> --port 8765
    C:\\issacsim-6-2\\python.bat pick_place\\run_cell.py --policy http://127.0.0.1:8765 ...

<checkpoint>: the folder lerobot-train saves (.../checkpoints/<step>/pretrained_model: config.json,
model.safetensors and the processors' files); the policy's type is read from its config.

What the cell sends becomes the dataset's features (export_lerobot.py), and the policy's actions go
back as the protocol's:
  image, wrist_image        -> observation.images.scene, observation.images.wrist (uint8 HWC;
                               LeRobot makes them float CHW in 0..1, as in training)
  state.q, state.gripper    -> observation.state (the six joints, then the gripper's closure)
  instruction               -> task
  action[:6], action[6]     -> {"q": joint targets, "gripper": 1 if above 0.5, else 0}
An image of another size than the policy was trained on is refused; the sizes are the dataset's,
from where the checkpoint's train_config.json says it is (see trained_image_shapes).

Each /act predicts a chunk and sends its first --steps actions (by default the policy's own
n_action_steps); the cell plays them a tenth of a second each and asks again. Where one chunk's
actions end and the next one's begin, the two need not agree: a policy that learnt two ways of doing
the same thing (two grasps half a turn of the wrist apart) can pick one, then the other. With --rtc
(real-time chunking, guided: LeRobot's RTCProcessor, for policies that have it, SmolVLA among them)
each new chunk is steered, while it is sampled, towards what was left of the last one, most strongly
at its start; the simulation is paused while the policy thinks, so no action is played meanwhile
(an inference delay of 0).

The policy never says it is done; the server does: once the gripper has closed and opened again (the
object let go) and the joint targets have then stayed within --home-rad of where the arm stood at the
cycle's first request for --home-s (the planned cycle ends there, at home). Without that the cell would
run every cycle to --policy-max-s, and its cycle times would mean nothing. A rule that wanted the
targets standing still instead never fired: a SmolVLA back at home keeps them moving by about 9 mrad
an action, all within about 11 mrad of home.
"""

from __future__ import annotations

import argparse
import json
import pathlib
import sys
from typing import Any

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import policy  # noqa: E402

SCENE, WRIST, STATE = "observation.images.scene", "observation.images.wrist", "observation.state"
CAMERAS = {SCENE: "image", WRIST: "wrist_image"}  # dataset feature -> the protocol's key
INTERVAL_S = 0.1  # one action's interval: the cell's default --policy-hz, and the dataset's rate
ROOT = pathlib.Path(__file__).resolve().parents[1]  # lerobot-train is run here: its paths are relative to it


def trained_image_shapes(checkpoint: pathlib.Path, input_features: dict[str, tuple]) -> tuple[dict[str, tuple], str]:
    """The image sizes (H, W, C) the policy was trained on, by the dataset's names, and where they
    came from (or, with none, why). From the dataset named in the checkpoint's train_config.json:
    the config's input_features (C, H, W) cannot be trusted with them, since a policy fine-tuned
    from a pretrained one with --rename_map keeps that one's cameras and sizes (smolvla_base's
    camera1-3, all 256x256, where the wrist's images are 200x320). Without the dataset, from
    input_features where they are named as in the dataset (a policy trained from scratch: there
    they are the dataset's); else none, and the sizes go unchecked."""
    try:
        config = json.loads((checkpoint / "train_config.json").read_text(encoding="utf-8"))
        root = pathlib.Path(config["dataset"]["root"])
    except (OSError, ValueError, KeyError, TypeError):  # no file, or a dataset on the Hub
        root = None
    if root is not None:
        for folder in [root] if root.is_absolute() else [pathlib.Path.cwd() / root, ROOT / root]:
            info = folder / "meta" / "info.json"
            if info.is_file():
                features = json.loads(info.read_text(encoding="utf-8"))["features"]
                return ({k: tuple(features[k]["shape"]) for k in CAMERAS if k in features},
                        f"the dataset it was trained on ({folder})")
    shapes = {k: (s[1], s[2], s[0]) for k, s in input_features.items() if k in CAMERAS}
    if shapes:
        return shapes, "the policy's config"
    return {}, ("the dataset it was trained on is not where train_config.json says, and the policy's config "
                "names other cameras")


def size(shape: tuple) -> str:
    return "x".join(str(n) for n in shape)


class Model:
    """What LeRobotPolicy needs of a model: reset() at a cycle's start, and chunk() the actions
    (n, 7) from one observation, as named in the dataset ({SCENE, WRIST: uint8 HWC, STATE: float32
    (7,)}) and the instruction. played: how many of the last chunk's actions the cell has played
    since it was given (None for a cycle's first). LeRobotModel is the real one; the tests use a
    stand-in."""

    def reset(self) -> None:
        pass

    def chunk(self, observation: dict[str, np.ndarray], task: str, played: int | None = None) -> np.ndarray:
        raise NotImplementedError


class LeRobotModel(Model):
    """A LeRobot checkpoint, with the processors saved beside it (normalisation, tokenizer).
    rtc: steer each chunk towards what is left of the last one (see the module's docstring)."""

    def __init__(self, checkpoint: pathlib.Path, device: str | None = None, rtc: bool = False):
        import torch
        from lerobot.configs.policies import PreTrainedConfig
        from lerobot.policies.factory import get_policy_class, make_pre_post_processors

        self.torch = torch
        config = PreTrainedConfig.from_pretrained(checkpoint)
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        config.device = self.device
        self.policy = get_policy_class(config.type).from_pretrained(checkpoint, config=config)
        self.policy.to(self.device).eval()
        self.pre, self.post = make_pre_post_processors(
            config, pretrained_path=checkpoint, preprocessor_overrides={"device_processor": {"device": self.device}})
        self.config = config
        self.steps = int(getattr(config, "n_action_steps", 1))
        # (H, W, C) of each image as trained on, for clear errors when the cell sends another size
        self.image_shapes, self.image_source = trained_image_shapes(
            pathlib.Path(checkpoint), {k: tuple(f.shape) for k, f in config.input_features.items()})
        self.rtc = rtc
        if rtc:
            if not (callable(getattr(self.policy, "supports_rtc", None)) and self.policy.supports_rtc()):
                raise ValueError(f"a {config.type} policy has no real-time chunking")
            from lerobot.policies.rtc.configuration_rtc import RTCConfig

            config.rtc_config = RTCConfig()  # guided, LeRobot's defaults; the horizon is given with each chunk
            self.policy.init_rtc_processor()
        self.last: Any = None  # the last chunk in the policy's own (normalised) terms, a tensor, for rtc

    def reset(self) -> None:
        self.policy.reset()
        self.last = None

    def chunk(self, observation: dict[str, np.ndarray], task: str, played: int | None = None) -> np.ndarray:
        from lerobot.policies.utils import prepare_observation_for_inference
        from lerobot.processor import policy_output_to_transition, transition_to_policy_action

        for key, shape in self.image_shapes.items():
            if observation[key].shape != shape:
                raise policy.PolicyError(f"{CAMERAS[key]} is {size(observation[key].shape)}; the policy was "
                                         f"trained on {size(shape)}")
        steer = {}
        if self.rtc and self.last is not None and played is not None and played < len(self.last):
            left = self.last[played:]  # what the cell would have played next, all of it steered towards
            steer = {"inference_delay": 0, "prev_chunk_left_over": left, "execution_horizon": len(left)}
        # guided rtc takes gradients while sampling: no inference mode, as LeRobot's own loop does it
        with self.torch.inference_mode(not self.rtc), self.torch.no_grad():
            batch = prepare_observation_for_inference(dict(observation), self.torch.device(self.device), task)
            actions = self.policy.predict_action_chunk(self.pre(batch), **steer)
            actions = transition_to_policy_action(policy_output_to_transition(actions))
            if self.rtc:
                self.last = actions[0].detach().clone()  # before the postprocessor, which may change it in place
            actions = self.post(actions)
        return actions[0].float().cpu().numpy()


class LeRobotPolicy(policy.Policy):
    """The protocol's side of a Model: observations in, chunks of actions out, and when it is done."""

    def __init__(self, model: Model, steps: int | None = None, home_rad: float = 0.05, home_s: float = 0.5):
        self.model, self.steps = model, steps
        self.home_rad, self.home_for = home_rad, max(1, round(home_s / INTERVAL_S))
        self.started = False
        self.clear()

    def reset(self, episode: dict) -> None:
        self.model.reset()
        self.started = True
        self.clear()

    def clear(self) -> None:
        self.closed = self.released = self.finished = False
        self.start: np.ndarray | None = None  # the joints at the cycle's first request
        self.played: int | None = None  # actions sent with the last chunk
        self.home = 0  # actions in a row since the release with every joint target within home_rad of start

    @staticmethod
    def observation(obs: dict) -> dict[str, np.ndarray]:
        out = {}
        for feature, key in CAMERAS.items():
            image = policy.image_of(obs, key)
            if image is None:
                raise policy.PolicyError(f"the cell sent no {key}; the policy needs both cameras")
            out[feature] = image.copy()  # decoded in place, read-only; torch wants to own its memory
        state = obs["state"]
        out[STATE] = np.array([*state["q"], state["gripper"]], dtype=np.float32)
        if out[STATE].shape != (7,):
            raise policy.PolicyError(f"state has {len(state['q'])} joints, not 6")
        return out

    def act(self, obs: dict) -> dict:
        if not self.started:
            raise policy.PolicyError("act before reset")
        if self.finished:
            return {"actions": [], "done": True}
        observation = self.observation(obs)
        if self.start is None:
            self.start = observation[STATE][:6].astype(float)
        chunk = np.asarray(self.model.chunk(observation, obs["instruction"], self.played), dtype=float)
        if chunk.ndim != 2 or chunk.shape[1] != 7 or not len(chunk) or not np.isfinite(chunk).all():
            raise policy.PolicyError(f"the model gave actions of shape {chunk.shape}, not (n, 7) and finite")
        steps = self.steps or getattr(self.model, "steps", None) or len(chunk)
        actions = []
        for a in chunk[:steps]:
            q, close = a[:6], bool(a[6] > 0.5)
            actions.append({"q": q.tolist(), "gripper": int(close)})
            if self.done_after(q, close):
                self.finished = True
                break
        self.played = len(actions)
        return {"actions": actions, "done": self.finished}

    def done_after(self, q: np.ndarray, close: bool) -> bool:
        """Whether the cycle is over once this action has been played."""
        if close:
            self.closed = True
        elif self.closed:
            self.released = True
        if not self.released:
            return False
        self.home = self.home + 1 if float(np.max(np.abs(q - self.start))) < self.home_rad else 0
        return self.home >= self.home_for


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("checkpoint", type=pathlib.Path, help="a pretrained_model folder saved by lerobot-train")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--device", help="cuda or cpu (default: cuda if there is one)")
    p.add_argument("--steps", type=int, help="actions sent per request (default: the policy's n_action_steps)")
    p.add_argument("--rtc", action="store_true", help="real-time chunking: steer each chunk towards what is left of the last")
    p.add_argument("--home-rad", type=float, default=0.05,
                   help="done: every joint target within this of where the cycle started (rad), ...")
    p.add_argument("--home-s", type=float, default=0.5, help="... for this long, after the gripper let go")
    a = p.parse_args()
    if not (a.checkpoint / "config.json").is_file():
        sys.exit(f"{a.checkpoint} has no config.json: give the pretrained_model folder of a checkpoint")
    try:
        model = LeRobotModel(a.checkpoint, a.device, rtc=a.rtc)
    except ValueError as e:
        sys.exit(str(e))
    srv = policy.server(LeRobotPolicy(model, a.steps, a.home_rad, a.home_s), a.host, a.port)
    print(f"[policy] {model.config.type} {a.checkpoint} on {model.device}, {a.steps or model.steps} actions a request"
          f"{', real-time chunking' if a.rtc else ''}, done back within {a.home_rad} rad of the start for {a.home_s} s,"
          f" at http://{a.host}:{srv.server_address[1]}", flush=True)
    if model.image_shapes:
        sizes = ", ".join(f"{CAMERAS[k]} {size(s)}" for k, s in model.image_shapes.items())
        print(f"[policy] image sizes from {model.image_source}: {sizes}", flush=True)
    else:
        print(f"[policy] image sizes unchecked: {model.image_source}", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
