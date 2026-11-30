"""Policies that drive the cell from observations, and the protocol between the cell and them: a
local HTTP server taking JSON, so a policy can run in a Python of its own (a VLA model needs torch,
which Isaac Sim's Python has not got) or on another machine. Standard library and numpy only.

The cell asks at a fixed rate (policy_cycle.PolicyCycle, 10 times a simulated second by default);
the simulation is paused while it waits, so how long a policy takes changes nothing in the physics.

    POST /reset  {"object", "gripper", "seed", "cycle", "instruction"}            -> {"ok": true}
    POST /act    {"t": seconds since the cycle started,
                  "instruction": "pick up the mug and put it on the place marker",
                  "image": base64 of the scene camera's RGB bytes, "image_shape": [256, 256, 3],
                  "wrist_image": the wrist camera's, likewise, "wrist_image_shape": [200, 320, 3],
                  "state": {"q": [6 joint positions, rad], "gripper": closure 0 open .. 1 pads touching,
                            "tool": [x, y, z, qw, qx, qy, qz] of the wrist in the cell}}
              -> {"actions": [{"q": [6 joint targets, rad], "gripper": 0 open or 1 close}, ...],
                  "done": the policy has finished}

Each action is what the arm is to reach by the end of one interval (a tenth of a second by
default), as in the recorded episodes (recorder.py): the cell moves its joint targets there in
equal steps and sets the gripper command at the interval's start. Several actions (a chunk) are
played one interval each before the cell asks again. An error is {"error": "..."} with status 400.

Policies here:
  replay:<folder>  plays back recorded episodes (run_cell.py --record) by object, seed and cycle:
                   the check that the protocol, the timing and the action definition are right,
                   since it must come out as the planned cycle it was recorded from did.

    C:\\issacsim-6-2\\python.bat pick_place\\policy.py replay results\\episodes --port 8765
"""

import argparse
import base64
import json
import pathlib
import sys
import threading
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import recorder  # noqa: E402


# --- the protocol ----------------------------------------------------------------------------
def observation(t: float, instruction: str, image: np.ndarray, q, gripper: float, tool: np.ndarray,
                wrist: np.ndarray | None = None) -> dict:
    """An /act request. tool: the wrist's pose, 4x4; wrist: the wrist camera's image, if any."""
    tool = np.asarray(tool, dtype=float)
    obs = {"t": round(float(t), 4), "instruction": instruction,
           "state": {"q": [float(v) for v in q], "gripper": float(gripper),
                     "tool": [*map(float, tool[:3, 3]), *map(float, recorder.quat_wxyz(tool[:3, :3]))]}}
    for key, img in (("image", image), ("wrist_image", wrist)):
        if img is not None:
            img = np.ascontiguousarray(img, dtype=np.uint8)
            obs[key], obs[f"{key}_shape"] = base64.b64encode(img.tobytes()).decode("ascii"), list(img.shape)
    return obs


def image_of(obs: dict, key: str = "image") -> np.ndarray | None:
    """An image in an /act request, (H, W, 3) uint8: the scene camera's ("image") or the wrist
    camera's ("wrist_image"; None if not sent)."""
    if key not in obs:
        return None
    return np.frombuffer(base64.b64decode(obs[key]), dtype=np.uint8).reshape(obs[f"{key}_shape"])


class PolicyError(RuntimeError):
    pass


class Client:
    """The cell's side: a policy server at url (e.g. http://127.0.0.1:8765)."""

    def __init__(self, url: str, timeout_s: float = 600.0):
        self.url, self.timeout_s = url.rstrip("/"), timeout_s

    def _post(self, path: str, body: dict) -> dict:
        req = urllib.request.Request(self.url + path, data=json.dumps(body).encode(), method="POST",
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                return json.loads(resp.read())
        except urllib.error.HTTPError as e:
            try:
                detail = json.loads(e.read()).get("error", "")
            except ValueError:
                detail = ""
            raise PolicyError(f"policy server {path}: {e.code} {detail}") from None
        except urllib.error.URLError as e:
            raise PolicyError(f"no policy server at {self.url}: {e.reason}") from None

    def reset(self, episode: dict) -> None:
        self._post("/reset", episode)

    def act(self, obs: dict) -> tuple[list[dict], bool]:
        """(actions, done)."""
        r = self._post("/act", obs)
        return list(r.get("actions", [])), bool(r.get("done", False))


# --- serving ---------------------------------------------------------------------------------
class Policy:
    """What a policy server runs: reset() at each cycle's start, then act() at every interval."""

    def reset(self, episode: dict) -> None:
        pass

    def act(self, obs: dict) -> dict:
        raise NotImplementedError


def server(policy: Policy, host: str = "127.0.0.1", port: int = 0) -> ThreadingHTTPServer:
    """An HTTP server for the policy (not started: serve_forever(), or start() for a thread).
    port 0: any free port (server.server_address[1])."""
    lock = threading.Lock()  # one request at a time: policies keep per-cycle state

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):  # noqa: N802
            try:
                body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
                with lock:
                    if self.path == "/reset":
                        policy.reset(body)
                        out = {"ok": True}
                    elif self.path == "/act":
                        out = policy.act(body)
                    else:
                        raise PolicyError(f"no such endpoint: {self.path}")
                status = 200
            except Exception as e:  # noqa: BLE001  told to the cell, which stops the run
                out, status = {"error": f"{type(e).__name__}: {e}"}, 400
            data = json.dumps(out).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, format, *args):  # noqa: A002  quiet: one request per tenth of a second
            pass

    return ThreadingHTTPServer((host, port), Handler)


def start(policy: Policy, host: str = "127.0.0.1", port: int = 0) -> tuple[ThreadingHTTPServer, str]:
    """Serve the policy on a thread of this process. Returns the server and its url."""
    srv = server(policy, host, port)
    threading.Thread(target=srv.serve_forever, name="policy server", daemon=True).start()
    return srv, f"http://{host}:{srv.server_address[1]}"


# --- policies --------------------------------------------------------------------------------
class ReplayPolicy(Policy):
    """Plays back recorded episodes: at time t, the action recorded in the frame taken at t; before
    the first frame (the camera had no image yet), hold the joints. Done after the last frame."""

    def __init__(self, folder):
        self.folder = pathlib.Path(folder)
        self.episode: dict[str, np.ndarray] | None = None

    def reset(self, episode: dict) -> None:
        path = self.folder / recorder.file_name(episode["object"], episode["seed"], episode["cycle"])
        if not path.exists():
            raise PolicyError(f"no recorded episode {path}")
        meta, self.episode = recorder.load(path)
        if meta.get("gripper") != episode.get("gripper"):
            raise PolicyError(f"{path.name} was recorded with {meta.get('gripper')}, not {episode.get('gripper')}")

    def act(self, obs: dict) -> dict:
        e = self.episode
        if e is None:
            raise PolicyError("act before reset")
        t = float(obs["t"])
        if t > e["t"][-1] + 1e-6:
            return {"actions": [], "done": True}
        k = int(np.argmin(np.abs(e["t"] - t)))
        if abs(e["t"][k] - t) > 1e-3:
            if t < e["t"][0]:
                return {"actions": [{"q": obs["state"]["q"], "gripper": 0}], "done": False}
            raise PolicyError(f"no recorded frame at t={t:.3f} s (asked at another rate than recorded?)")
        return {"actions": [{"q": e["action_q"][k].tolist(), "gripper": int(e["action_gripper"][k] > 0.5)}],
                "done": False}


def make(spec: str) -> Policy:
    """A policy from its name: replay:<folder> (relative to the project)."""
    kind, _, arg = spec.partition(":")
    if kind == "replay" and arg:
        folder = pathlib.Path(arg)
        return ReplayPolicy(folder if folder.is_absolute() else pathlib.Path(__file__).resolve().parents[1] / folder)
    raise ValueError(f"unknown policy {spec!r} (replay:<folder>)")


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("kind", choices=["replay"])
    p.add_argument("folder", help="replay: the recorded episodes")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8765)
    a = p.parse_args()
    srv = server(make(f"{a.kind}:{a.folder}"), a.host, a.port)
    print(f"[policy] {a.kind} {a.folder} at http://{a.host}:{srv.server_address[1]}", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
