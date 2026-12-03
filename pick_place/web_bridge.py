"""The window in a browser: what a web page needs of the window's controller (cell_control.py).

The page shows Kit's viewport as a WebRTC stream and draws the panel itself, next to it. It reaches
the controller through the stream's data channel (livestream.py hooks this module to Kit's
messaging extension), with four kinds of JSON message:

    page -> Kit    cell:request    {action, request_id, ...}            one per user action
    Kit -> page    cell:response   {ok, error, state, request_id, ...}  whether the action was taken
    Kit -> page    cell:event      {event}    each controller event but state: heading, result, warning
    Kit -> page    cell:state      {state}    the controller's state, whenever it changed

Actions, as the panel's widgets call them: hello, gripper {name}, object {name}, pose {pose},
place {spot} or {x, y} (a point on the table, in metres), run {n}, stop. An action starts the
work and is answered at once; what the work does comes as events and state, as it does to the
omni.ui panel.

The page has no Kit menus, so it also switches the viewport's camera, as Isaac Sim's camera menu
does: action camera {path}, taken at any time, even while cycles run, since it only changes what
the stream shows (viewport_cameras.py); and grid {on}, Kit's grid drawn or not, also at any time. The state carries the cameras, under `view`: which there
are, and which one the viewport looks through; and the stage's unit of length, for the page's legend.
And the place can be chosen by clicking the view: action place_at {u, v} (the click, from the view's
left and top, as shares of its width and height) finds the point of the table's top the view shows
there (ViewportCameras.table_point), and is then taken as place {x, y} is. The page also adds
spots of the operator's own, clicked in the view: table_point {u, v} says where a click is on the
table and whether it can be a spot (nothing changes), and add_targets {targets: [{name, x, y,
colour: "#rrggbb"}]} adds them, all or none (CellControl.add_targets).

With an instruction service (cell_app.py --instructions), the page also talks to the cell
(conversation.py): say {text, language} sends what the operator said; Claude's reading comes as
events (said, reply), and a move it proposes is carried out on confirm, or dropped on dismiss
(confirmed, dismissed). The state carries the conversation under `conversation`: whether a sentence
is being read, the proposal, and the scene Claude gets with the next sentence; None without a
service. The controls and the conversation never act at once: the state says for whom the cell is
busy (`by`: "controls" or "conversation") and why the controls are held (`held`, while Claude
reads), and an action of the other is refused meanwhile.

A page that connects, or reloads, says `hello`. The answer holds the events so far (`log`), so the
results list comes back as it was, and the state. Every event is stamped with the time it was sent
(`at`, seconds since the epoch).

The page's client library does not put the messaging extension's message id on the wire, and the
extension can then hand a message over twice. So the page puts its own `request_id` in each
request; the answer carries it back, and a request id already answered gets the same answer again
without running the action a second time.

Nothing here imports Kit: the tests drive it with the real controller, a fake cell and a fake
viewport.
"""

from __future__ import annotations

import json
import time
from collections import OrderedDict, deque
from collections.abc import Callable
from typing import Any

import cell_layout
from conversation import NO_SERVICE

# 2: the state carries the viewport's cameras (`view`), and the camera action; 3: `view` names the stage's unit;
# 4: the state carries where the object goes (`place`) and the spots (`places`), and the place action;
# 5: the place_at action, a point of the view put on the table; 6: the conversation (`conversation`, the say,
# confirm and dismiss actions, the said and reply events); 7: the state says for whom the cell is busy (`by`) and
# why the controls are held (`held`), and the controls and the conversation are refused while the other acts; the
# conversation's scene in the state, and the confirmed and dismissed events, for the page's chat; the table_point
# and add_targets actions, the targets event, and each spot's colour in the state; the grid action, and `view.grid`
# 8: a policy's cycle as it goes, in the state (`policy`), and what the policy did, in its result (`policy`)
PROTOCOL = 8
REQUEST = "cell:request"
RESPONSE = "cell:response"
EVENT = "cell:event"
STATE = "cell:state"
NO_VIEW = {"camera": None, "cameras": [], "unit": None, "grid": None}  # the state's `view` without a viewport
ANSWERS_KEPT = 64  # answers kept by request id, for a request handed over twice
LOG_KEPT = 2000  # events a page that connects later gets (about 400 cycles' results)

Send = Callable[[str, dict], None]


def colour(text: str) -> tuple[float, float, float]:
    """A colour as the page's colour picker gives it ("#f2c12e") in red, green and blue, each 0 to 1."""
    text = str(text).strip()
    if len(text) != 7 or text[0] != "#":
        raise ValueError(f"{text!r} is not a colour #rrggbb")
    r, g, b = (int(text[i:i + 2], 16) / 255 for i in (1, 3, 5))
    return round(r, 4), round(g, 4), round(b, 4)


def jsonable(value: Any) -> Any:
    """`value` as JSON gives it back: anything JSON cannot hold, as text."""
    return json.loads(json.dumps(value, default=str))


class WebBridge:
    """The controller's side of the web page. `send(event_type, payload)` puts a message on the stream;
    it can be set later (livestream.connect does). `clock` stamps the events. `view`: the viewport's
    cameras (viewport_cameras.ViewportCameras). `talk`: the conversation (conversation.Conversation)."""

    def __init__(self, control, send: Send | None = None, clock: Callable[[], float] = time.time, view=None,
                 talk=None):
        self._c = control
        self._view = view
        self._talk = talk
        self.send: Send = send or (lambda _type, _payload: None)
        self._clock = clock
        self._log: deque[dict] = deque(maxlen=LOG_KEPT)
        self._state: dict | None = None  # the state the page has
        self._answered: OrderedDict[str, dict] = OrderedDict()
        self._unsubscribe = control.subscribe(self._on_event)

    def close(self) -> None:
        """Stop listening to the controller."""
        self._unsubscribe()
        self.send = lambda _type, _payload: None

    # --- from the controller -----------------------------------------------------------------------
    def _on_event(self, event: dict) -> None:
        if event["type"] == "state":
            self._push_state(event["state"])
            return
        event = jsonable({**event, "at": self._clock()})
        self._log.append(event)
        self.send(EVENT, {"event": event})

    def _with_view(self, state: dict) -> dict:
        return jsonable({**state, "view": NO_VIEW if self._view is None else self._view.state(),
                         "conversation": None if self._talk is None else self._talk.state()})

    def _push_state(self, state: dict) -> None:
        state = self._with_view(state)
        if state != self._state:
            self._state = state
            self.send(STATE, {"state": state})

    # --- from the page ---------------------------------------------------------------------------
    def handle(self, action: str, args: dict | None = None) -> dict:
        """Run the page's request; the answer, with the state after it."""
        args = dict(args or {})
        request_id = args.pop("request_id", None)
        if request_id is not None and request_id in self._answered:
            return self._answered[request_id]
        answer = self._run(action, args)
        if request_id is not None:
            answer["request_id"] = request_id
            self._answered[request_id] = answer
            while len(self._answered) > ANSWERS_KEPT:
                self._answered.popitem(last=False)
        return answer

    def _run(self, action: str, args: dict) -> dict:
        method = self._ACTIONS.get(action)
        if method is None:
            result = {"ok": False, "error": f"unknown action: {action!r}"}
        else:
            try:
                result = method(self, **args)
            except (TypeError, ValueError, KeyError) as e:  # what the page sent does not fit the action
                result = {"ok": False, "error": f"{action}: {e}"}
        self._state = self._with_view(self._c.state())
        return {**result, "state": self._state}

    @staticmethod
    def _taken(problem: str | None) -> dict:
        return {"ok": True} if problem is None else {"ok": False, "error": problem}

    def _hello(self) -> dict:
        return {"ok": True, "protocol": PROTOCOL, "log": list(self._log)}

    def _gripper(self, name: str) -> dict:
        return self._taken(self._c.choose_gripper(str(name)))

    def _object(self, name: str) -> dict:
        return self._taken(self._c.choose_object(str(name)))

    def _pose(self, pose: int) -> dict:
        return self._taken(self._c.set_pose(int(pose)))

    def _place(self, spot: str | None = None, x: float | None = None, y: float | None = None) -> dict:
        if x is None and y is None:
            return self._taken(self._c.choose_place(spot=None if spot is None else str(spot)))
        if x is None or y is None:
            return self._taken("a point needs both x and y")
        return self._taken(self._c.choose_place(spot=None if spot is None else str(spot), xy=(float(x), float(y))))

    def _place_at(self, u: float, v: float) -> dict:
        u, v = float(u), float(v)
        if self._view is None:
            return self._taken("no viewport to point in")
        try:
            xy = self._view.table_point(u, v)
        except ValueError as e:
            return self._taken(str(e))
        return self._taken(self._c.choose_place(xy=xy))

    def _say(self, text: str, language: str | None = None) -> dict:
        if self._talk is None:
            return self._taken(NO_SERVICE)
        return self._taken(self._talk.say(str(text), None if language is None else str(language)))

    def _confirm(self) -> dict:
        return self._taken(NO_SERVICE if self._talk is None else self._talk.confirm())

    def _dismiss(self) -> dict:
        return self._taken(NO_SERVICE if self._talk is None else self._talk.dismiss())

    def _table_point(self, u: float, v: float) -> dict:
        u, v = float(u), float(v)
        if self._view is None:
            return self._taken("no viewport to point in")
        try:
            x, y = self._view.table_point(u, v)
        except ValueError as e:
            return self._taken(str(e))
        problem = cell_layout.target_problem(x, y)
        return {"ok": problem is None, "point": [x, y], **({"error": problem} if problem else {})}

    def _add_targets(self, targets: list) -> dict:
        added = [(str(t["name"]), (float(t["x"]), float(t["y"])), colour(t["colour"])) for t in targets]
        return self._taken(self._c.add_targets(added))

    def _run_cycles(self, n: int) -> dict:
        return self._taken(self._c.run(int(n)))

    def _stop(self) -> dict:
        return self._taken(self._c.stop())

    def _camera(self, path: str) -> dict:
        if self._view is None:
            return self._taken("no viewport to switch the camera of")
        return self._taken(self._view.set_camera(str(path)))

    def _grid(self, on: bool) -> dict:
        if self._view is None:
            return self._taken("no viewport to draw a grid in")
        return self._taken(self._view.set_grid(bool(on)))

    _ACTIONS = {
        "hello": _hello,
        "gripper": _gripper,
        "object": _object,
        "pose": _pose,
        "place": _place,
        "place_at": _place_at,
        "table_point": _table_point,
        "add_targets": _add_targets,
        "run": _run_cycles,
        "stop": _stop,
        "camera": _camera,
        "grid": _grid,
        "say": _say,
        "confirm": _confirm,
        "dismiss": _dismiss,
    }
