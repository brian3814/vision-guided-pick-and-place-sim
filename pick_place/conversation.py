"""What the operator says to the cell, read by the instruction service (instruction_server.py, which
asks Claude), and the move read there, carried out once the operator confirms it: the web page's
conversation with the cell, through web_bridge.py. Nothing here imports Kit. The service is asked
from a thread, so Kit goes on drawing while Claude reads.

    say {text, language}   what was said goes to the service with the scene as it is now: the objects
                           offered with the gripper, the spots, where on the table a free point may
                           be, what is chosen. The answer comes as a reply event. A move in it is
                           checked as the place and object controls check theirs, and is proposed.
    confirm                the proposal carried out: the object and the place chosen, then one cycle
                           (CellControl.carry_out)
    dismiss                the proposal dropped

Events, in the controller's stream (CellControl.emit), each with the line the results list shows
(`text`): said (at once), reply {reply, move, problem}: what Claude answered, the move proposed
(object, place, text) or None, and why a move Claude made was not taken. The state (`state()`):
whether a sentence is being read (`waiting`) and the proposal.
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
    """A move the operator can confirm: the object put down at the place, in one cycle."""

    name: str
    place: cell_layout.Place

    def text(self) -> str:
        return f"{self.name} to {cell_control.place_text(self.place)}"

    def plain(self) -> dict:
        return {"object": self.name, "place": {"spot": self.place.spot, "xy": list(self.place.xy)}, "text": self.text()}


class Conversation:
    """The operator's conversation with the cell, through `service`, carried out by `control`."""

    def __init__(self, control: cell_control.CellControl, service: Service, session: str = SESSION):
        self.control, self.service, self.session = control, service, session
        self.waiting = False
        self.proposal: Move | None = None

    def state(self) -> dict:
        return {"waiting": self.waiting, "proposal": None if self.proposal is None else self.proposal.plain()}

    def scene(self) -> dict:
        """The scene as the service takes it, as it is now."""
        c = self.control
        gripper, name = c.cell.gripper, c.cell.object_name
        return {"objects": [{"name": n, "kind": kind(n)} for n in c.menu[gripper][0]],
                "spots": [{"name": s, "xy": list(xy)} for s, (xy, _) in cell_layout.SPOTS.items()],
                "table": free_area(), "frame": FRAME,
                "current": {"gripper": c.labels[gripper], "object": name, "place": cell_control.place_text(c.place)}}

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
        self.proposal, self.waiting = None, True
        self.control.emit({"type": "said", "text": f"you: {text}"})
        self._changed()
        self.control.spawn(self._ask(text, language))
        return None

    def confirm(self) -> str | None:
        if self.proposal is None:
            return "nothing to confirm"
        problem = self.control.carry_out(self.proposal.name, self.proposal.place)
        if problem is None:
            self.proposal = None
            self._changed()
        return problem

    def dismiss(self) -> str | None:
        if self.proposal is None:
            return "nothing to dismiss"
        self.proposal = None
        self._changed()
        return None

    # --- the work --------------------------------------------------------------------------------
    async def _ask(self, text: str, language: str | None) -> None:
        body = {"session": self.session, "text": text, "scene": self.scene(), "language": language}
        try:
            answer = await asyncio.to_thread(self.service.interpret, body)
            reply, action, problem = str(answer.get("reply") or ""), answer.get("action"), answer.get("problem")
        except Exception as e:  # noqa: BLE001  said in the results list; the conversation goes on
            reply, action, problem = "", None, f"the instruction service did not answer: {e}"
        move = None
        if action:
            move, problem = self._move(action)
        self.proposal, self.waiting = move, False
        line = f"Claude: {reply}" if reply else "Claude: (no answer)"
        self.control.emit({"type": "reply", "text": line + (f"  ({problem})" if problem else ""), "reply": reply,
                           "move": None if move is None else move.plain(), "problem": problem})
        self._changed()

    def _move(self, action: dict) -> tuple[Move | None, str | None]:
        """The service's move, checked as the controls check theirs: (the move, or None; why not)."""
        c = self.control
        name, target = str(action.get("object", "")), action.get("target") or {}
        if name not in c.menu[c.cell.gripper][0]:
            return None, f"{name} is not offered with the {c.labels[c.cell.gripper]}"
        if "spot" in target:
            spot = str(target["spot"]).strip().lower()
            if spot not in cell_layout.SPOTS:
                return None, f"there is no spot {target['spot']!r}"
            return Move(name, cell_layout.spot(spot)), None
        try:
            return Move(name, cell_layout.free(float(target["x"]), float(target["y"]))), None
        except (KeyError, TypeError, ValueError) as e:
            return None, str(e) if isinstance(e, ValueError) else "the move has no place"

    def _changed(self) -> None:
        self.control.emit({"type": "state", "state": self.control.state()})
