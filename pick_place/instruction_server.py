"""From a sentence to what the cell is to do: "把杯子放到藍色標記上" becomes place the mug on the
blue spot. A local HTTP service, as policy.py's policies are, that asks Claude to read the sentence
against the scene and answers with one move, or with a question back when the sentence leaves
something open. It only interprets: what is done with the move (checked, confirmed by the operator,
run by the planner or a policy, judged) is the cell's. Runs in the project's Python (.venv, with
the `anthropic` package); the key is read from ANTHROPIC_API_KEY, never from a file:

    .venv\\Scripts\\python.exe pick_place\\instruction_server.py --port 8770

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
                                "target": {"spot": a spot's name} or {"x": metres, "y": metres}}
                               or null (a question back, or why not),
                     "problem": why Claude's move was not taken, if it was not}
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
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

MODEL = "claude-opus-5-5"
EFFORT = "low"  # a short reading of one sentence: quick answers matter more than deep thought
MAX_TURNS = 40
FALLBACK_BETA = "server-side-fallback-2026-07-01"  # another model takes over if this one declines

SYSTEM = """\
You turn what an operator says to a robot work cell into one move, or a question back.

The cell is a robot arm at a table. It picks up one object and puts it down at a target on the
table. Each operator message comes with the scene as it is now, as JSON:
- objects: what can be picked up, each with a name and a kind ("mug", "toy block", ...);
- spots: named place targets with their table coordinates [x, y] in metres;
- table: the x and y ranges, in metres, a free target must lie within;
- frame (if given): what x and y mean, in words; use it for directions such as "further left";
- current (if given): what is chosen now.

Answer with:
- reply: one or two short sentences to the operator, in the language they wrote in (or the one
  the message names, when what they wrote does not settle it). For a move, say what will be done,
  naming the object and the target, so they can confirm it; it has not been done yet, so never say
  it has. For a question, ask it. Call an object by its kind in the reply ("the mug"), and by its
  name only when two objects share a kind; names are for the action.
- action: {"kind": "place", "object": the object's name, "target": {"spot": a spot's name} or
  {"x": ..., "y": ...}}, or {"kind": "none"} when you ask back or cannot make a move.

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
SCHEMA = {
    "type": "object",
    "properties": {
        "reply": {"type": "string"},
        "action": {"anyOf": [
            {"type": "object",
             "properties": {"kind": {"const": "place"}, "object": {"type": "string"}, "target": TARGET},
             "required": ["kind", "object", "target"], "additionalProperties": False},
            {"type": "object", "properties": {"kind": {"const": "none"}}, "required": ["kind"],
             "additionalProperties": False},
        ]},
    },
    "required": ["reply", "action"],
    "additionalProperties": False,
}


class InstructionError(RuntimeError):
    """A request that cannot be answered (told to the caller as a 400)."""


def check_scene(scene: dict) -> None:
    if not isinstance(scene, dict) or not scene.get("objects"):
        raise InstructionError("the scene has no objects")
    for key in ("x", "y"):
        lo, hi = scene.get("table", {}).get(key, (None, None))
        if not (isinstance(lo, (int, float)) and isinstance(hi, (int, float)) and lo < hi):
            raise InstructionError(f"the scene's table has no {key} range")


def check_move(action: dict, scene: dict) -> tuple[dict | None, str | None]:
    """Claude's action against the scene: (the move, with the object's name, or None; the problem)."""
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
    return {"kind": "place", "object": name, "target": target}, None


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
        with self.lock:
            if self.turns.get(session, 0) >= self.max_turns:
                self.sessions.pop(session, None)
                self.turns[session] = 0
            messages = self.sessions.setdefault(session, [])
            self.turns[session] = self.turns.get(session, 0) + 1
            messages.append({"role": "user", "content": [
                {"type": "text", "text": "Scene now:\n" + json.dumps(scene, ensure_ascii=False)},
                *said, {"type": "text", "text": str(text)}]})
            answer = self.ask(messages)
            if answer is None:
                return {"reply": "Claude declined to answer that.", "action": None, "problem": "declined"}
            move, problem = check_move(answer["action"], scene)
            if problem:
                messages.append({"role": "user", "content": f"That move cannot be taken: {problem}. Answer again."})
                answer = self.ask(messages)
                if answer is None:
                    return {"reply": "Claude declined to answer that.", "action": None, "problem": "declined"}
                move, problem = check_move(answer["action"], scene)
            return {"reply": answer["reply"], "action": move, "problem": problem}

    def ask(self, messages: list) -> dict | None:
        """Claude's answer to the conversation so far, kept in it; None if it declined."""
        response = self.client.beta.messages.create(
            model=self.model, max_tokens=16000, system=SYSTEM, messages=messages,
            output_config={"effort": self.effort, "format": {"type": "json_schema", "schema": SCHEMA}},
            betas=[FALLBACK_BETA], fallbacks="default")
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


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8770)
    p.add_argument("--model", default=MODEL)
    p.add_argument("--effort", default=EFFORT, choices=["low", "medium", "high", "xhigh", "max"])
    a = p.parse_args()
    import anthropic

    srv = server(Interpreter(anthropic.Anthropic(), a.model, a.effort), a.host, a.port)
    print(f"[instructions] {a.model} (effort {a.effort}) at http://{a.host}:{srv.server_address[1]}", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
