"""What the operator says to the cell, read by the instruction service (instruction_server.py, which
asks Claude), and the move read there, carried out once the operator confirms it: the web page's
conversation with the cell, through web_bridge.py. Nothing here imports Kit. The service is asked
from a thread, so Kit goes on drawing while Claude reads.

    say {text, language}   what was said goes to the service with the scene as it is now: the objects
                           offered with the gripper, the spots, where on the table a free point may
                           be, what is chosen. The answer comes as a reply event. A move in it, or
                           a plan of moves in order, is checked as the place and object controls
                           check theirs, and is proposed.
    confirm                the proposal carried out: for each move, the object and the place chosen,
                           then one cycle (CellControl.carry_out), the object taken from its start
                           spot or from where the move before left it, as Claude read the sentence
                           (each move's "from"); stop ends it after a move
    dismiss                the proposal dropped

The conversation and the controls never act at once. While cycles run or the cell is being built,
nothing can be said (nor confirmed); while Claude reads, the controls are held (CellControl.hold),
and their actions are refused; a confirmed move keeps the cell busy for the conversation until its
cycle is done.

Events, in the controller's stream (CellControl.emit), each with a line for a log (`text`): said
{said}: what was said, at once; reply {reply, moves, problem, details}: what Claude answered, the
moves proposed, in order (each: object, its kind, place, where in words, text) or None, why a move
Claude made was not taken,
and the service's details (instruction_server.py: the model, how long, each request's tokens and action);
confirmed {moves} and dismissed {moves}: what became of a proposal (the confirmed moves' cycles come
next, as the controller's headings and results). The page draws them as a chat. The state
(`state()`): whether a sentence is being read (`waiting`), the proposal ({moves, text}), and the scene as Claude
gets it with the next sentence (`scene`), for the page to show above the chat.
"""

from __future__ import annotations

import asyncio
import json
import urllib.error
import urllib.request
from dataclasses import dataclass
from typing import Protocol

import cell_control
import cell_layout

SESSION = "cell"  # the service's conversation: one, as the stream has one page
READING = "Claude is reading what was said: wait for its reply"
TIMEOUT_S = 120.0  # for an answer from the service, which waits for Claude
NO_SERVICE = "no instruction service: start cell_app.py with --instructions <its url>"


class Service(Protocol):
    """What the conversation needs of the instruction service (blocking: called from a thread)."""

    def interpret(self, body: dict) -> dict: ...  # POST /interpret: {reply, action, problem}

    def forget(self, session: str) -> None: ...  # POST /forget: start the conversation afresh


class HttpService:
    """instruction_server.py at `url` (http://127.0.0.1:8770)."""

    def __init__(self, url: str, timeout: float = TIMEOUT_S):
        self.url, self.timeout = url.rstrip("/"), timeout

    def _post(self, path: str, body: dict) -> dict:
        request = urllib.request.Request(self.url + path, data=json.dumps(body).encode(), method="POST",
                                         headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(request, timeout=self.timeout) as response:
                return json.loads(response.read().decode("utf-8"))
        except urllib.error.HTTPError as e:  # the service's own error, said in its body
            with e:
                text = e.read().decode("utf-8", "replace")
            try:
                text = json.loads(text)["error"]
            except (ValueError, KeyError, TypeError):
                pass
            raise RuntimeError(text) from None

    def interpret(self, body: dict) -> dict:
        return self._post("/interpret", body)

    def forget(self, session: str) -> None:
        self._post("/forget", {"session": session})


def kind(name: str) -> str:
    """What an object is, from its name: mug_A07RDPW843 is a mug, toy_block_6MPL7NVFVU a toy block."""
    return name.rsplit("_", 1)[0].replace("_", " ") if "_" in name else name


def free_area() -> dict:
    """Where on the table a free point may be: inside its edge by cell_layout.EDGE_M, as cell_layout.free
    checks (which also keeps the base clear)."""
    return {axis: [round(lo + cell_layout.EDGE_M, 3), round(hi - cell_layout.EDGE_M, 3)]
            for axis, (lo, hi) in (("x", cell_layout.TABLE_X), ("y", cell_layout.TABLE_Y))}


FRAME = (f"x: metres forward from the arm's base, y: metres to its left; the base stands at (0, 0), and "
         f"nothing is put down within {cell_layout.BASE_M:g} m of it")


@dataclass(frozen=True)
class Move:
    """A move the operator can confirm: the object put down at the place, in one cycle, taken from its
    start spot or from where the last move left it (from_where_it_lies)."""

    name: str
    place: cell_layout.Place
    from_where_it_lies: bool = False

    def text(self) -> str:
        source = " from where it lies" if self.from_where_it_lies else ""
        return f"{self.name}{source} to {cell_control.place_text(self.place)}"

    def plain(self) -> dict:
        return {"object": self.name, "kind": kind(self.name), "place": {"spot": self.place.spot, "xy": list(self.place.xy)},
                "where": cell_control.place_text(self.place), "from": "where_it_lies" if self.from_where_it_lies else "start",
                "text": self.text()}


def plan_text(moves: list[Move]) -> str:
    """Moves in order, in words: "mug to t1, then toy to the blue spot"."""
    return ", then ".join(m.text() for m in moves)


def cycles(n: int) -> str:
    return "one cycle" if n == 1 else f"{n} cycles, one a move"


class Conversation:
    """The operator's conversation with the cell, through `service`, carried out by `control`."""

    def __init__(self, control: cell_control.CellControl, service: Service, session: str = SESSION):
        self.control, self.service, self.session = control, service, session
        self.waiting = False
        self.proposal: list[Move] | None = None  # in order

    def state(self) -> dict:
        proposal = None if self.proposal is None else \
            {"moves": [m.plain() for m in self.proposal], "text": plan_text(self.proposal)}
        return {"waiting": self.waiting, "proposal": proposal, "scene": self.scene()}

    def scene(self) -> dict:
        """The scene as the service takes it, as it is now."""
        c = self.control
        gripper, name = c.cell.gripper, c.cell.object_name
        return {"objects": [{"name": n, "kind": kind(n)} for n in c.menu[gripper][0]],
                "spots": [{"name": s, "xy": list(xy)} for s, (xy, _) in cell_layout.SPOTS.items()],
                "table": free_area(), "frame": FRAME,
                "current": {"gripper": c.labels[gripper], "object": name, "place": cell_control.place_text(c.place),
                            "object_at": (c.object_at() or {}).get("text", "at its start spot"),
                            "can_take_where_it_lies": c.at_lie,
                            "why_not_where_it_lies": None if c.at_lie else c._lies_why() or "it is at its start spot"}}

    async def start(self) -> None:
        """Start the service's conversation afresh: what an earlier run of the cell said is not this one's.
        Best effort: the service may not be up yet."""
        try:
            await asyncio.to_thread(self.service.forget, self.session)
        except Exception:  # noqa: BLE001  it is asked again with the first sentence, as a new conversation or not
            pass

    # --- actions: None when taken, or why not -----------------------------------------------------
    def say(self, text: str, language: str | None = None) -> str | None:
        text = str(text).strip()
        if not text:
            return "nothing was said"
        if self.waiting:
            return "wait for the answer to what was said before"
        if self.control.busy:
            return cell_control.BUSY
        self.proposal, self.waiting = None, True
        self.control.emit({"type": "said", "text": f"you: {text}", "said": text})
        self.control.hold(READING)  # and the views hear of it
        self.control.spawn(self._ask(text, language))
        return None

    def confirm(self) -> str | None:
        if self.proposal is None:
            return "nothing to confirm"
        moves = self.proposal
        problem = self.control.carry_out([(m.name, m.place, m.from_where_it_lies) for m in moves])
        if problem is None:  # the cycles' headings and results come after this, as they run
            self.proposal = None
            self.control.emit({"type": "confirmed", "text": f"confirmed: {plan_text(moves)}, in {cycles(len(moves))}",
                               "moves": [m.plain() for m in moves]})
            self._changed()
        return problem

    def dismiss(self) -> str | None:
        if self.proposal is None:
            return "nothing to dismiss"
        moves, self.proposal = self.proposal, None
        self.control.emit({"type": "dismissed", "text": f"dismissed: {plan_text(moves)}", "moves": [m.plain() for m in moves]})
        self._changed()
        return None

    # --- the work --------------------------------------------------------------------------------
    async def _ask(self, text: str, language: str | None) -> None:
        body = {"session": self.session, "text": text, "scene": self.scene(), "language": language}
        try:
            answer = await asyncio.to_thread(self.service.interpret, body)
            reply, action, problem = str(answer.get("reply") or ""), answer.get("action"), answer.get("problem")
            details = answer.get("details") if isinstance(answer.get("details"), dict) else None
        except Exception as e:  # noqa: BLE001  said in the results list; the conversation goes on
            reply, action, problem, details = "", None, f"the instruction service did not answer: {e}", None
        moves = None
        try:
            if action:
                moves, problem = self._moves(action)
            line = f"Claude: {reply}" if reply else "Claude: (no answer)"
            self.control.emit({"type": "reply", "text": line + (f"  ({problem})" if problem else ""), "reply": reply,
                               "moves": None if moves is None else [m.plain() for m in moves], "problem": problem,
                               "details": details})
        finally:  # whatever happened, the controls are free again
            self.proposal, self.waiting = moves, False
            self.control.hold(None)  # and the views hear of it

    def _moves(self, action: dict) -> tuple[list[Move] | None, str | None]:
        """The service's move, or plan of moves, checked: (the moves in order, or None; why not)."""
        if isinstance(action, dict) and action.get("kind") == "plan":
            steps = action.get("moves")
            if not isinstance(steps, list) or not steps:
                return None, "the plan has no moves"
            moves = []
            for k, step in enumerate(steps):
                move, problem = self._move(step)
                if problem:
                    return None, f"move {k + 1}: {problem}"
                moves.append(move)
        else:
            move, problem = self._move(action)
            if move is None:
                return None, problem
            moves = [move]
        # Whether each move can take its object where it is to be taken from, as far as can be told now.
        problem = self.control.moves_problem([(m.name, m.place, m.from_where_it_lies) for m in moves])
        return (None, problem) if problem else (moves, None)

    def _move(self, action: dict) -> tuple[Move | None, str | None]:
        """The service's move, checked as the controls check theirs: (the move, or None; why not)."""
        c = self.control
        if not isinstance(action, dict) or not isinstance(action.get("target") or {}, dict):
            return None, "the move is not in the agreed form"
        name, target = str(action.get("object", "")), action.get("target") or {}
        lies = action.get("from") == "where_it_lies"
        if name not in c.menu[c.cell.gripper][0]:
            return None, f"{name} is not offered with the {c.labels[c.cell.gripper]}"
        if "spot" in target:
            spot = str(target["spot"]).strip().lower()
            if spot not in cell_layout.SPOTS:
                return None, f"there is no spot {target['spot']!r}"
            return Move(name, cell_layout.spot(spot), lies), None
        try:
            return Move(name, cell_layout.free(float(target["x"]), float(target["y"])), lies), None
        except (KeyError, TypeError, ValueError) as e:
            return None, str(e) if isinstance(e, ValueError) else "the move has no place"

    def _changed(self) -> None:
        self.control.emit({"type": "state", "state": self.control.state()})
