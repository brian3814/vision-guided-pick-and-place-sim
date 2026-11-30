"""Look at a recorded episode (run_cell.py --record): what it holds, and its frames as an animated GIF
beside it, each frame captioned with its time, the gripper's closure and the gripper command.
Needs numpy and Pillow, both in Isaac Sim's Python (no Isaac Sim started):

    C:\\issacsim-6-2\\python.bat pick_place\\show_episode.py results\\episodes\\mug_A07RDPW843_s1_c0.npz
"""

import argparse
import pathlib
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import recorder  # noqa: E402


def summary(meta: dict, a: dict) -> str:
    changes = (np.nonzero(np.diff(a["action_gripper"]))[0] + 1).tolist()
    step = np.abs(a["action_q"] - a["q"]).max(axis=1)
    lines = [
        f"{meta['object']} seed {meta['seed']} cycle {meta['cycle']} ({meta.get('perception', '?')}): {meta['outcome']}"
        + (f", {meta['detail']}" if meta.get("detail") else ""),
        f"instruction: {meta['instruction']}",
        f"{meta['frames']} frames at {meta['rate_hz']:g} Hz, {a['t'][-1]:.1f} s; scene image {a['image'].shape[1:]}"
        + (f", wrist image {a['wrist'].shape[1:]}" if "wrist" in a else ", no wrist image"),
        f"gripper command changes at frames {changes} (t = {[round(float(a['t'][k]), 1) for k in changes]} s)",
        f"gripper closure: {a['gripper'].min():.2f} to {a['gripper'].max():.2f}",
        f"action - joints, per frame: median {np.median(step):.4f} rad, max {step.max():.4f} rad "
        "(near 0 everywhere would mean the actions repeat the state)",
    ]
    return "\n".join(lines)


def gif(a: dict, path: pathlib.Path, scale: int = 2) -> pathlib.Path:
    frames = []
    wrists = a["wrist"] if "wrist" in a else [None] * len(a["image"])
    for img, wrist, t, g, cmd in zip(a["image"], wrists, a["t"], a["gripper"], a["action_gripper"]):
        if wrist is not None:  # the wrist camera's image beside the scene's, on the same height
            h = max(img.shape[0], wrist.shape[0])
            canvas = np.zeros((h, img.shape[1] + wrist.shape[1], 3), np.uint8)
            canvas[:img.shape[0], :img.shape[1]] = img
            canvas[:wrist.shape[0], img.shape[1]:] = wrist
            img = canvas
        im = Image.fromarray(img).resize((img.shape[1] * scale, img.shape[0] * scale), Image.NEAREST)
        ImageDraw.Draw(im).text((6, 6), f"t {t:4.1f} s  closed {g:.2f}  cmd {'close' if cmd else 'open'}",
                                fill=(255, 255, 0))
        frames.append(im)
    dt_ms = int(round(1000 * float(np.median(np.diff(a["t"])))))
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=dt_ms, loop=0)
    return path


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("episodes", nargs="+", type=pathlib.Path)
    p.add_argument("--no-gif", action="store_true")
    args = p.parse_args()
    for path in args.episodes:
        meta, a = recorder.load(path)
        print(summary(meta, a))
        if not args.no_gif:
            print("->", gif(a, path.with_suffix(".gif")))
        print()


if __name__ == "__main__":
    main()
