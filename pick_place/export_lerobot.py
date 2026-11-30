"""Export recorded episodes (run_cell.py --record) as a LeRobot dataset, to fine-tune a
vision-language-action model on (SmolVLA, or any policy LeRobot trains). Runs in the Python with
LeRobot and torch (.venv-vla), not in Isaac Sim's:

    .venv-vla\\Scripts\\python.exe pick_place\\export_lerobot.py results\\episodes\\demos --out results\\lerobot\\demos

The dataset (LeRobot's format, the cameras as videos), at the episodes' rate:
  observation.images.scene  (256, 256, 3)  the fixed scene camera
  observation.images.wrist  (200, 320, 3)  the wrist camera
  observation.state         (7,) float32   the six arm joints (rad, cell.ARM_JOINTS order), then the
                                           gripper's closure (0 open, 1 pads touching)
  action                    (7,) float32   the joint targets for the next frame, then the gripper
                                           command (0 open, 1 close): what the planned cycle did next
  task                      the instruction ("pick up the mug and put it on the place marker")

Only cycles whose outcome is in --outcomes are exported (by default the placed ones: a policy is
to learn what worked). A frame at t = 0 is left out: it is taken right after the scene was reset for
the next cycle, before the renderer has drawn it (the viewport's grid shows in both cameras), and
the arm does not move in it. episodes.json beside the dataset gives each episode's source file,
object, seed, cycle and outcome.
"""

import argparse
import json
import pathlib
import shutil
import sys
import time

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import recorder  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parents[1]
ARM_JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
STATE_NAMES = ARM_JOINTS + ["gripper"]
ROBOT_TYPE = "ur10_robotiq_2f_140"


def read_meta(path: pathlib.Path) -> dict:
    """An episode's metadata alone (its images are not decompressed)."""
    with np.load(path) as data:
        return json.loads(str(data["meta"]))


def select(folder: pathlib.Path, outcomes: set[str]) -> list[tuple[pathlib.Path, dict]]:
    """The episodes to export, ordered by object, seed and cycle."""
    found = [(p, read_meta(p)) for p in folder.glob("*.npz")]
    chosen = [(p, m) for p, m in found if m["outcome"] in outcomes]
    return sorted(chosen, key=lambda pm: (pm[1]["object"], pm[1]["seed"], pm[1]["cycle"]))


def frames(meta: dict, a: dict) -> list[dict]:
    """An episode's frames as LeRobot takes them (add_frame), without the frame at t = 0."""
    if "wrist" not in a:
        raise ValueError(f"{meta['object']} seed {meta['seed']} cycle {meta['cycle']}: no wrist camera images")
    state = np.concatenate([a["q"], a["gripper"][:, None]], axis=1).astype(np.float32)
    action = np.concatenate([a["action_q"], a["action_gripper"][:, None]], axis=1).astype(np.float32)
    return [{"observation.images.scene": a["image"][k], "observation.images.wrist": a["wrist"][k],
             "observation.state": state[k], "action": action[k], "task": meta["instruction"]}
            for k in np.nonzero(a["t"] > 1e-6)[0]]


def features(scene_shape: tuple, wrist_shape: tuple) -> dict:
    camera = lambda shape: {"dtype": "video", "shape": tuple(shape), "names": ["height", "width", "channels"]}
    vector = {"dtype": "float32", "shape": (len(STATE_NAMES),), "names": STATE_NAMES}
    return {"observation.images.scene": camera(scene_shape), "observation.images.wrist": camera(wrist_shape),
            "observation.state": vector, "action": dict(vector)}


def export(episodes: list[tuple[pathlib.Path, dict]], out: pathlib.Path, repo_id: str, log=print) -> int:
    """Write the episodes as a LeRobot dataset in `out` (which must not exist). Returns the frames written."""
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    rates = {m["rate_hz"] for _, m in episodes}
    if len(rates) != 1 or abs(next(iter(rates)) - round(next(iter(rates)))) > 1e-9:
        raise ValueError(f"the episodes' rates differ or are not whole frames a second: {sorted(rates)}")
    _, first = recorder.load(episodes[0][0])
    shapes = (first["image"].shape[1:], first["wrist"].shape[1:])
    ds = LeRobotDataset.create(repo_id, fps=int(round(rates.pop())), features=features(*shapes), root=out,
                               robot_type=ROBOT_TYPE, use_videos=True)
    index, total, t0 = [], 0, time.perf_counter()
    try:
        for i, (path, meta) in enumerate(episodes):
            _, a = recorder.load(path)
            if (a["image"].shape[1:], a["wrist"].shape[1:]) != shapes:
                raise ValueError(f"{path.name}: image sizes {a['image'].shape[1:]}, {a['wrist'].shape[1:]}, not {shapes}")
            fs = frames(meta, a)
            for f in fs:
                ds.add_frame(f)
            ds.save_episode()
            total += len(fs)
            index.append({"episode": i, "file": path.name, "object": meta["object"], "seed": meta["seed"],
                          "cycle": meta["cycle"], "outcome": meta["outcome"], "frames": len(fs)})
            if (i + 1) % 25 == 0 or i + 1 == len(episodes):
                log(f"  {i + 1}/{len(episodes)} episodes, {total} frames ({time.perf_counter() - t0:.0f} s)")
    finally:
        ds.finalize()
    (out / "episodes.json").write_text(json.dumps(index, indent=1), encoding="utf-8")
    return total


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("episodes", type=pathlib.Path, help="folder of recorded .npz episodes")
    p.add_argument("--out", type=pathlib.Path, required=True, help="the dataset's folder (new)")
    p.add_argument("--repo-id", default="local/pick_place_demos", help="the dataset's name for LeRobot")
    p.add_argument("--outcomes", default="placed", help="comma-separated outcomes to export (default: placed)")
    p.add_argument("--overwrite", action="store_true", help="replace --out if it holds a LeRobot dataset")
    args = p.parse_args()

    out = args.out if args.out.is_absolute() else ROOT / args.out
    if out.exists():
        if not (args.overwrite and (out / "meta" / "info.json").is_file()):
            print(f"{out} exists" + ("" if args.overwrite else "; --overwrite to replace it")
                  + (" and is not a LeRobot dataset" if args.overwrite else ""), file=sys.stderr)
            return 1
        shutil.rmtree(out)
    folder = args.episodes if args.episodes.is_absolute() else ROOT / args.episodes
    episodes = select(folder, {s.strip() for s in args.outcomes.split(",") if s.strip()})
    if not episodes:
        print(f"no episodes in {folder} with outcome {args.outcomes}", file=sys.stderr)
        return 1
    print(f"{len(episodes)} episodes ({args.outcomes}) from {folder} -> {out}")
    total = export(episodes, out, args.repo_id)
    print(f"done: {len(episodes)} episodes, {total} frames; index: {out / 'episodes.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
