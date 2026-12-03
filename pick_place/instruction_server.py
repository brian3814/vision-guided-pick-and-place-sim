"""From a sentence to what the cell is to do: "把杯子放到藍色標記上" becomes place the mug on the
blue spot. A local HTTP service, as policy.py's policies are, that asks Claude to read the sentence
against the scene and answers with one move, or a plan of moves in order ("the mug on t1, then the
block on t2"), or with a question back when the sentence leaves something open. It only interprets: what is done with the move (checked, confirmed by the operator,
run by the planner or a policy, judged) is the cell's. Runs in the project's Python (.venv, with
the `anthropic` package):

    .venv\\Scripts\\python.exe pick_place\\instruction_server.py --port 8770

Claude's credentials are the SDK's: ANTHROPIC_API_KEY, or ANTHROPIC_AUTH_TOKEN, or a profile from
`ant auth login`. Settings the environment does not have are read, best effort, from .env at the
repository's root (NAME=value lines; git ignores the file); the environment wins. Without any
credentials the service says so and does not start (exit status 2).

    POST /interpret {"session": a name for the conversation (e.g. the page's), "text": what was said,
                     "scene": {"objects": [{"name": "mug_A07RDPW843", "kind": "mug"}, ...],
                               "spots": [{"name": "green", "xy": [0.75, 0.35]}, ...],
                               "table": {"x": [-0.35, 1.25], "y": [-0.8, 0.8]},
                               "frame": what x and y mean, in words (optional),
                               "current": what is chosen now (optional, any JSON)},
                     "language": the operator's, e.g. "zh-TW" (optional: for replies to a sentence
                                 that does not show it, such as 放好, the same in both Chinese scripts)}
                 -> {"reply": what to tell the operator, in their language,
                     "action": {"kind": "place", "object": an object's name,
                                "target": {"spot": a spot's name} or {"x": metres, "y": metres},
                                "from": "start" or "where_it_lies"},
                               or {"kind": "plan", "moves": [such moves, 2 to MAX_MOVES, in order]},
                               or null (a question back, or why not),
                     "problem": why Claude's move was not taken, if it was not,
                     "details": {"model", "seconds": how long the sentence took, "tries": [what each
                                 request to Claude gave: its model, stop reason, input and output
                                 tokens, the action as Claude wrote it, and why it was sent back]}}
    POST /forget    {"session"} -> {"ok": true}       (the conversation starts afresh)

The scene is sent with every sentence, so what Claude reads is the scene as it is now. Its move is
checked against it here: the object one of the scene's (by name, or by kind if only one object is
of that kind), the spot one of its spots, a free target on the table. A move that fails is sent
back to Claude once with the reason; if the second fails too, there is no action, and the problem
says why. Whether the arm can reach a target is for the cell to say, as for any target.

Claude answers in a fixed JSON form (structured outputs), so its answer always parses; the form is
the same for every scene, so it is compiled once. A conversation is kept per session, up to
MAX_TURNS sentences, then started afresh.
"""

from __future__ import annotations

import argparse
import json
import os
import pathlib
import sys
import threading
import time
from collections.abc import MutableMapping
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

DOTENV = pathlib.Path(__file__).resolve().parents[1] / ".env"
MODEL = "claude-opus-5-5"
EFFORT = "low"  # a short reading of one sentence: quick answers matter more than deep thought
MAX_TURNS = 40
MAX_MOVES = 10  # in a plan: each is a cycle
FALLBACK_BETA = "server-side-fallback-2026-07-01"  # another model takes over if this one declines

SYSTEM = """\
You turn what an operator says to a robot work cell into a move, a plan of moves, or a question back.

The cell is a robot arm at a table. In a cycle it picks up one object and puts it down at a target
on the table. A cycle takes the object either from its start spot (the cell puts it back there
first) or from where the move before left it, lying on the table. Each operator message comes with
the scene as it is now, as JSON:
- objects: what can be picked up, each with a name and a kind ("mug", "toy block", ...);
- spots: named place targets with their table coordinates [x, y] in metres;
- table: the x and y ranges, in metres, a free target must lie within;
- frame (if given): what x and y mean, in words; use it for directions such as "further left";
- current (if given): what is chosen now, and where the object is now (object_at): at its start
  spot, or where the last move left it; can_take_where_it_lies says whether a move can take it
  from there (why_not_where_it_lies says why not).

Answer with:
- reply: one or two short sentences to the operator, in the language they wrote in (or the one
  the message names, when what they wrote does not settle it). For a move, say what will be done,
  naming the object and the target, so they can confirm it; it has not been done yet, so never say
  it has. For a question, ask it. Call an object by its kind in the reply ("the mug"), and by its
  name only when two objects share a kind; names are for the action.
- action: {"kind": "place", "object": the object's name, "target": {"spot": a spot's name} or
  {"x": ..., "y": ...}, "from": "start" or "where_it_lies"}; or, when the message asks for several
  moves in order ("first ..., then ..."), {"kind": "plan", "moves": [such place moves, 2 to 10, in
  order]}, one cycle each; or {"kind": "none"} when you ask back or cannot make a move.

"from" is where the cycle takes the object: "start", its start spot, or "where_it_lies", where the
move before left it (in a plan, the move before in the plan; first, where the last move left it, if
can_take_where_it_lies). Read it from what the operator means: moving an object on from where it
was put down ("then move it from t1 to t2", "now push it further left") is where_it_lies, the same
object; putting an object down afresh, or another object, is start. A move from where it lies
takes the object the move before put down, no other. If what is asked needs the object where it
lies and it cannot be taken there, say why and ask back.

Make a move only when the message says (or the conversation has made clear) which object and which
target; with one object in the scene, "it" or "the object" is that one. A target described by a
spot ("the blue marker") is that spot; one given by position ("10 cm left of the blue marker", "the
middle of the table") is {"x", "y"}, worked out from the spots' coordinates and the frame. Ask back
when the target or the object is unclear, when what is asked is not a pick and place, or when it
names something that is not in the scene; say what the scene has. Use only names from the scene.
"""

TARGET = {"anyOf": [
    {"type": "object", "properties": {"spot": {"type": "string"}}, "required": ["spot"],
     "additionalProperties": False},
    {"type": "object", "properties": {"x": {"type": "number"}, "y": {"type": "number"}},
     "required": ["x", "y"], "additionalProperties": False},
]}
PLACE = {"type": "object",
         "properties": {"kind": {"const": "place"}, "object": {"type": "string"}, "target": TARGET,
                        "from": {"type": "string", "enum": ["start", "where_it_lies"]}},
         "required": ["kind", "object", "target", "from"], "additionalProperties": False}
SCHEMA = {
    "type": "object",
    "properties": {
        "reply": {"type": "string"},
        "action": {"anyOf": [
            PLACE,
            {"type": "object", "properties": {"kind": {"const": "plan"}, "moves": {"type": "array", "items": PLACE}},
             "required": ["kind", "moves"], "additionalProperties": False},
            {"type": "object", "properties": {"kind": {"const": "none"}}, "required": ["kind"],
             "additionalProperties": False},
        ]},
    },
    "required": ["reply", "action"],
    "additionalProperties": False,
}


class InstructionError(RuntimeError):
    """A request that cannot be answered (told to the caller as a 400)."""


def load_dotenv(path: pathlib.Path, environ: MutableMapping[str, str] = os.environ) -> list[str]:
    """Best effort: the settings in `path` put into `environ`, but for those it already has (an empty
    one counts as not had). Lines are NAME=value, the value bare or in quotes, `export ` before the
    name allowed; blank lines, # comments and lines that are not settings are skipped. The names put
    in ([] without the file); never the values, which may be secrets."""
    try:
        text = path.read_text(encoding="utf-8-sig")
    except (OSError, UnicodeDecodeError):
        return []
    added = []
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("export "):
            line = line[len("export "):].lstrip()
        name, equals, value = (part.strip() for part in line.partition("="))
        if not equals or not name.isidentifier():
            continue
        if len(value) >= 2 and value[0] == value[-1] and value[0] in "\"'":
            value = value[1:-1]
        else:
            value = value.split(" #", 1)[0].rstrip()  # a comment after a bare value
        if not environ.get(name):
            environ[name] = value
            added.append(name)
    return added


def has_credentials(client) -> bool:
    """Whether the SDK's client found a way to sign in: a key, a token, or a profile's credentials.
    Without one it is made all the same, and fails at the first request."""
    return bool(client.api_key or client.auth_token or client.credentials is not None)


def check_scene(scene: dict) -> None:
    if not isinstance(scene, dict) or not scene.get("objects"):
        raise InstructionError("the scene has no objects")
    for key in ("x", "y"):
        lo, hi = scene.get("table", {}).get(key, (None, None))
        if not (isinstance(lo, (int, float)) and isinstance(hi, (int, float)) and lo < hi):
            raise InstructionError(f"the scene's table has no {key} range")


def check_action(action: dict, scene: dict) -> tuple[dict | None, str | None]:
    """Claude's action against the scene: (a move, or a plan of them, with the objects' names, or None;
    the problem). A plan of one move is that move."""
    if action.get("kind") != "plan":
        return check_move(action, scene)
    moves = action.get("moves") or []
    if not 1 <= len(moves) <= MAX_MOVES:
        return None, f"a plan has 1 to {MAX_MOVES} moves, not {len(moves)}"
    checked = []
    for k, move in enumerate(moves):
        move, problem = check_move({**move, "kind": "place"}, scene)
        if problem:
            return None, f"move {k + 1}: {problem}"
        checked.append(move)
    return (checked[0], None) if len(checked) == 1 else ({"kind": "plan", "moves": checked}, None)


def check_move(action: dict, scene: dict) -> tuple[dict | None, str | None]:
    """Claude's move against the scene: (the move, with the object's name, or None; the problem)."""
    if action.get("kind") != "place":
        return None, None
    said, objects = str(action.get("object", "")), scene["objects"]
    named = [o for o in objects if o["name"] == said]
    of_kind = [o for o in objects if o.get("kind", "").lower() == said.lower()]
    if named or len(of_kind) == 1:
        name = (named or of_kind)[0]["name"]
    else:
        known = ", ".join(f"{o['name']} ({o.get('kind', '?')})" for o in objects)
        return None, f"there is no object {said!r} in the scene" + (" (more than one of that kind)" if of_kind else "") + f"; it has {known}"
    target = action.get("target", {})
    if "spot" in target:
        spots = {s["name"]: s for s in scene.get("spots", [])}
        if target["spot"] not in spots:
            return None, f"there is no spot {target['spot']!r}; the spots are {', '.join(spots) or 'none'}"
        target = {"spot": target["spot"]}
    elif "x" in target and "y" in target:
        x, y = float(target["x"]), float(target["y"])
        (x0, x1), (y0, y1) = scene["table"]["x"], scene["table"]["y"]
        if not (x0 <= x <= x1 and y0 <= y <= y1):
            return None, f"({x:.3f}, {y:.3f}) is off the table (x {x0} to {x1}, y {y0} to {y1})"
        target = {"x": x, "y": y}
    else:
        return None, "the move has no target (a spot, or x and y)"
    source = action.get("from", "start")
    if source not in ("start", "where_it_lies"):
        return None, f"a move is from 'start' or 'where_it_lies', not {source!r}"
    return {"kind": "place", "object": name, "target": target, "from": source}, None


class Interpreter:
    """The conversations, and Claude asked through `client` (anthropic.Anthropic(), or a stand-in
    with the same beta.messages.create)."""

    def __init__(self, client, model: str = MODEL, effort: str = EFFORT, max_turns: int = MAX_TURNS):
        self.client, self.model, self.effort, self.max_turns = client, model, effort, max_turns
        self.sessions: dict[str, list] = {}
        self.turns: dict[str, int] = {}
        self.lock = threading.Lock()  # one sentence at a time: a session's history is appended in order

    def forget(self, session: str) -> None:
        with self.lock:
            self.sessions.pop(session, None)
            self.turns.pop(session, None)

    def interpret(self, session: str, text: str, scene: dict, language: str | None = None) -> dict:
        """language: the operator's (e.g. "zh-TW", the page's), for replies to what does not show it."""
        if not str(text).strip():
            raise InstructionError("nothing was said")
        check_scene(scene)
        said = [{"type": "text", "text": f"(The operator's language: {language}.)"}] if language else []
        started, tries = time.monotonic(), []
        with self.lock:
            out = self._interpret(session, text, scene, said, tries)
        return {**out, "details": {"model": self.model, "seconds": round(time.monotonic() - started, 2), "tries": tries}}

    def _interpret(self, session: str, text: str, scene: dict, said: list, tries: list) -> dict:
        """The sentence read in its conversation (under self.lock); what each request gave goes on `tries`."""
        if self.turns.get(session, 0) >= self.max_turns:
            self.sessions.pop(session, None)
            self.turns[session] = 0
        messages = self.sessions.setdefault(session, [])
        self.turns[session] = self.turns.get(session, 0) + 1
        messages.append({"role": "user", "content": [
            {"type": "text", "text": "Scene now:\n" + json.dumps(scene, ensure_ascii=False)},
            *said, {"type": "text", "text": str(text)}]})
        answer = self.ask(messages, tries)
        if answer is None:
            return {"reply": "Claude declined to answer that.", "action": None, "problem": "declined"}
        move, problem = check_action(answer["action"], scene)
        if problem:
            tries[-1]["sent_back"] = problem
            messages.append({"role": "user", "content": f"That move cannot be taken: {problem}. Answer again."})
            answer = self.ask(messages, tries)
            if answer is None:
                return {"reply": "Claude declined to answer that.", "action": None, "problem": "declined"}
            move, problem = check_action(answer["action"], scene)
        return {"reply": answer["reply"], "action": move, "problem": problem}

    def ask(self, messages: list, tries: list | None = None) -> dict | None:
        """Claude's answer to the conversation so far, kept in it; None if it declined. What the
        request gave goes on `tries`."""
        response = self.client.beta.messages.create(
            model=self.model, max_tokens=16000, system=SYSTEM, messages=messages,
            output_config={"effort": self.effort, "format": {"type": "json_schema", "schema": SCHEMA}},
            betas=[FALLBACK_BETA], fallbacks="default")
        usage = getattr(response, "usage", None)
        tried = {"model": getattr(response, "model", self.model), "stop": response.stop_reason,
                 "input_tokens": getattr(usage, "input_tokens", None), "output_tokens": getattr(usage, "output_tokens", None)}
        if tries is not None:
            tries.append(tried)
        if response.stop_reason == "refusal":
            messages.pop()  # leave the conversation as if it had not been said
            return None
        if response.stop_reason == "max_tokens":
            messages.pop()
            raise InstructionError("Claude's answer was cut off (max_tokens)")
        text = "".join(b.text for b in response.content if b.type == "text")
        try:
            answer = json.loads(text)
            if not isinstance(answer["reply"], str) or "kind" not in answer["action"]:
                raise ValueError
        except (ValueError, KeyError, TypeError):
            messages.pop()
            raise InstructionError(f"Claude's answer is not in the agreed form: {text[:200]!r}") from None
        messages.append({"role": "assistant", "content": response.content})  # thinking blocks too, unchanged
        tried["action"] = answer["action"]
        return answer


def server(interpreter: Interpreter, host: str = "127.0.0.1", port: int = 0) -> ThreadingHTTPServer:
    """The HTTP service (not started: serve_forever()). port 0: any free port."""

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):  # noqa: N802
            try:
                body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
                session = str(body.get("session", "default"))
                if self.path == "/interpret":
                    out = interpreter.interpret(session, body.get("text", ""), body.get("scene") or {},
                                                body.get("language"))
                elif self.path == "/forget":
                    interpreter.forget(session)
                    out = {"ok": True}
                else:
                    raise InstructionError(f"no such endpoint: {self.path}")
                status = 200
            except Exception as e:  # noqa: BLE001  told to the caller
                out, status = {"error": f"{type(e).__name__}: {e}"}, 400
            data = json.dumps(out, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, format, *args):  # noqa: A002
            pass

    return ThreadingHTTPServer((host, port), Handler)


def stop(why: str) -> int:
    print(f"[instructions] {why}; not starting", file=sys.stderr, flush=True)
    return 2


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8770)
    p.add_argument("--model", default=MODEL)
    p.add_argument("--effort", default=EFFORT, choices=["low", "medium", "high", "xhigh", "max"])
    a = p.parse_args()
    loaded = load_dotenv(DOTENV)
    if loaded:
        print(f"[instructions] from {DOTENV}: {', '.join(loaded)}", flush=True)
    try:
        import anthropic
    except ImportError:
        return stop(f"this Python has no `anthropic` package ({sys.executable}): run it with .venv's")
    client = anthropic.Anthropic()
    if not has_credentials(client):
        return stop(f"no credentials for Claude: set ANTHROPIC_API_KEY in the environment or in {DOTENV} "
                    "(a line ANTHROPIC_API_KEY=...), or sign in with `ant auth login`")
    try:
        srv = server(Interpreter(client, a.model, a.effort), a.host, a.port)
    except OSError as e:
        return stop(f"cannot listen on {a.host}:{a.port}: {e}")
    print(f"[instructions] {a.model} (effort {a.effort}) at http://{a.host}:{srv.server_address[1]}", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("[instructions] stopped", flush=True)
    finally:
        srv.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
