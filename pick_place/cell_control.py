"""The interactive window's rules, apart from Kit: which gripper and object are chosen, the start
pose, where the object is put down, running cycles and stopping, and what the window says about
them. cell_app.py's omni.ui panel is a view of it: it calls the actions and draws from the events. A
web page is another, through web_bridge.py, so the two cannot drift apart. Nothing here imports Kit.
The cell itself comes in through `Cell` (cell_app.KitCell in Isaac Sim, tests/fake_cell.py in the
tests).

Actions (choose_gripper, choose_object, set_pose, choose_place, run, stop, add_targets: spots of the
operator's own, with their colours, and carry_out: moves the operator confirmed, each the object and
the place chosen and one cycle run) return None when taken, or why not. They start the work and return at once; what happens comes as events, to every
subscriber, in order:

    state     {"type": "state", "state": state()}: whenever what the controls show changed
    heading   a gripper x object starts in the results list, or another place for it (named
              in the text when it is not the green spot)
    targets   spots added (add_targets): each with its name, x and y, and colour
    result    one cycle's result, with the line the views show (`text`) and whether it placed (`ok`);
              a policy's cycle also with what the policy did (`policy`: its requests, the gripper's
              turns, how it ended; null for the planner's)
    warning   something put right before a cycle (the wrist camera moved in the stage)

A cycle starts the object at its start pose, seeded; a confirmed move can start it instead where
the last cycle left it (`from_where_it_lies`). After confirmed moves the object is shown where it
lies, so the next can go on from there; after the controls' cycles, at the next start pose, as
always. The state says where the object is (`object_at`) and, at a start pose, why no move could
start where the last cycle left it (`lies_why`).

Every change to the stage waits for the one before it (`lock`). `busy` is set while cycles run or
the cell is being built with another gripper: the controls are then off, and actions are refused.
`by` says for whom: "controls" (run, choose_gripper) or "conversation" (carry_out).

Another part of the window (the conversation, conversation.py) can put its own events in the same
stream (`emit`), in order with these, and start work that `settled` waits for (`spawn`). It can also
hold the controls (`hold`) while it works without the cell being busy (Claude reading what was
said): their actions are then refused, with why. So the controls and the conversation never act at
once: while one works, the other is refused.
"""

from __future__ import annotations

import asyncio
import time
import traceback
from collections.abc import Callable, Coroutine
from typing import Any, Protocol

import cell_layout

READY = "Choose a gripper and an object, and run a cycle."
BUSY = "busy: wait until the cycles run, or the cell being built, are done"
MODES = {"truth": "the simulation (true pose)", "camera": "the wrist camera", "blind": "nowhere (blind)",
         "ros": "the wrist camera, via the ROS 2 object_locator"}
SPOT_NEAR_M = 0.03  # the object this near a spot is on it, as the window says
POLICY_PUSH_S = 0.25  # a policy's progress goes to the views at most this often (and at each turn of the gripper)

RESULT_FIELDS = ("outcome", "place_error_m", "tilt_deg", "est_centre_mm", "est_rot_deg", "grasp_index", "detail", "cycle_s")

# gripper -> (objects offered, robust grasps per object, objects with batch results)
Offer = tuple[list[str], dict[str, int], set[str]]
Listener = Callable[[dict], None]


class Cell(Protocol):
    """What the controller needs of the cell. Each coroutine leaves the simulation stopped, or (show)
    paused at the next cycle's start."""

    @property
    def gripper(self) -> str: ...

    @property
    def object_name(self) -> str: ...

    @property
    def grasp_count(self) -> int: ...  # robust grasps of the gripper x object

    @property
    def place(self) -> cell_layout.Place: ...  # where the object is put down

    def cannot_use(self, gripper: str) -> str | None: ...  # why the cell cannot be built with it

    async def load_object(self, name: str) -> bool: ...  # False: no robust grasps, nothing changed

    async def build(self, gripper: str, name: str) -> bool: ...  # the cell again, with another gripper

    async def set_place(self, place: cell_layout.Place) -> None: ...  # the next cycles' target, the marker there

    async def show_targets(self) -> None: ...  # a marker on each spot added (cell_layout.added_spots), in its colour

    # The object at the start pose (or where the last cycle left it), the arm at home: its turn (deg) and place.
    async def show(self, pose: int, where_it_lies: bool = False) -> tuple[float, tuple[float, float]]: ...

    def where_it_lies(self) -> tuple[float, float] | str: ...  # where the last cycle left it, or why no cycle can start there

    async def begin_run(self) -> None: ...  # before cycles: a run in the results database, if none is open

    def guard(self) -> list[str]: ...  # put back what was moved in the stage; what was put back; raises if it cannot run

    async def run_cycle(self, pose: int, label: str, on_log: Callable[[str], None], where_it_lies: bool = False,
                        on_progress: Callable[[dict], None] | None = None) -> dict: ...  # on_progress: a policy's, as it goes


def plain(value: Any) -> Any:
    """A numpy scalar as a Python number, so the events are JSON."""
    return value.item() if hasattr(value, "item") else value


def result_text(pose: int, r: dict, where_it_lies: bool = False) -> str:
    """The results list's line for a cycle: start pose ("lies" for a cycle from where the last one
    left the object), outcome, place error, how far off the found pose was (with the camera), the
    grasp, and why it failed."""
    text = f"{'lies' if where_it_lies else pose:>4}   {r['outcome']}"
    if r.get("place_error_m") is not None:
        text += f", {r['place_error_m'] * 1000:.1f} mm from the target"
    if r.get("est_centre_mm") is not None:
        text += f"; found {r['est_centre_mm']:.1f} mm / {r['est_rot_deg']:.1f} deg off"
    if r.get("grasp_index") is not None:
        text += f"; grasp {r['grasp_index']}"
    if r["outcome"] != "placed" and r.get("detail"):
        text += f"  ({r['detail']})"
    return text


def place_text(place: cell_layout.Place) -> str:
    """Where the object goes, as the window says it: "the blue spot", or "(0.600, 0.000)" for a point."""
    return f"the {place.spot} spot" if place.spot else str(place)


class CellControl:
    """The window's state and actions. labels: gripper -> the name shown; fixed_gripper: the gripper
    cannot change (with ROS 2, whose locator's camera mount comes from its launch file)."""

    def __init__(self, cell: Cell, menu: dict[str, Offer], labels: dict[str, str], perception: str,
                 pose: int = 0, fixed_gripper: bool | None = None):
        self.cell, self.menu, self.labels, self.perception = cell, menu, labels, perception
        self.fixed_gripper = perception == "ros" if fixed_gripper is None else fixed_gripper
        self.pose = pose
        self.place = cell.place
        self.busy = self.stopping = False
        self.by: str | None = None  # for whom the cell is busy: "controls" or "conversation"
        self.held: str | None = None  # why another part holds the controls (None: they are free)
        self.at_lie = False  # the object is shown where the last cycle left it, not at a start pose
        self.object_xy: tuple[float, float] | None = None  # where the object is shown
        self.status = READY
        self.policy: dict | None = None  # how a policy's cycle stands while it runs (PolicyCycle.progress)
        self._policy_pushed = (-POLICY_PUSH_S, None)  # when the views last got it, and the gripper then
        self.clock = time.monotonic
        self.lock = asyncio.Lock()
        self._listeners: list[Listener] = []
        self._tasks: set[asyncio.Task] = set()

    # --- listeners -------------------------------------------------------------------------------
    def subscribe(self, listener: Listener) -> Callable[[], None]:
        """Call `listener` with every event from now on. Returns what unsubscribes it."""
        self._listeners.append(listener)

        def unsubscribe() -> None:
            if listener in self._listeners:
                self._listeners.remove(listener)
        return unsubscribe

    def _emit(self, event: dict) -> None:
        for listener in list(self._listeners):
            try:
                listener(event)
            except Exception:  # noqa: BLE001  one view's fault must not stop the cell or the other views
                traceback.print_exc()

    def _changed(self) -> None:
        self._emit({"type": "state", "state": self.state()})

    def _say(self, text: str) -> None:
        self.status = text
        self._changed()

    # --- state -----------------------------------------------------------------------------------
    def info(self) -> str:
        text = f"The object's pose from {MODES[self.perception]}."
        if self.fixed_gripper:
            text += " The gripper stays as started: the locator's camera mount comes from its launch file."
        return text

    def gripper_text(self, gripper: str) -> str:
        text = f"{self.labels[gripper]}   {len(self.menu[gripper][0])} objects"
        if self.cell.cannot_use(gripper):
            text += "   (no hand-eye calibration)"
        return text

    def state(self) -> dict:
        """What the controls show: the choices, what is chosen, whether the controls are on, and the
        cycle's latest step (`status`). The place: its spot (None for a point), x and y in metres;
        `places`: the spots to choose from (any other point on the table can be given by x and y)."""
        gripper = self.cell.gripper
        objects, counts, tested = self.menu[gripper]
        return {
            "perception": self.perception,
            "info": self.info(),
            "gripper": gripper,
            "object": self.cell.object_name,
            "pose": self.pose,
            "busy": self.busy,
            "by": self.by,
            "held": self.held,
            "stopping": self.stopping,
            "fixed_gripper": self.fixed_gripper,
            "status": self.status,
            "policy": self.policy,
            "grippers": [{"name": g, "text": self.gripper_text(g), "usable": self.cell.cannot_use(g) is None}
                         for g in self.menu],
            "objects": [{"name": n, "text": f"{n}   {counts[n]} grasps{'   (batch-tested)' if n in tested else ''}"}
                        for n in objects],
            "place": {"spot": self.place.spot, "xy": list(self.place.xy), "text": place_text(self.place)},
            "object_at": self.object_at(),
            "lies_why": None if self.at_lie else self._lies_why(),
            "places": [{"name": name, "text": f"{name}   ({x:.2f}, {y:.2f})", "xy": [x, y], "colour": list(colour),
                        "added": name not in cell_layout.BUILT_IN}
                       for name, ((x, y), colour) in cell_layout.SPOTS.items()],
        }

    # --- actions ---------------------------------------------------------------------------------
    def object_at(self) -> dict | None:
        """Where the object is shown: at a start pose, or where the last cycle left it ("where it lies")."""
        if self.object_xy is None:
            return None
        x, y = self.object_xy
        near = [name for name, (xy, _) in cell_layout.SPOTS.items() if abs(xy[0] - x) < SPOT_NEAR_M and abs(xy[1] - y) < SPOT_NEAR_M]
        where = f"on the {near[0]} spot, at ({x:.3f}, {y:.3f})" if near else f"at ({x:.3f}, {y:.3f})"
        return {"where": "where it lies" if self.at_lie else "start", "xy": [round(x, 3), round(y, 3)],
                "text": f"where the last move left it, {where}" if self.at_lie else f"at its start spot, {where}"}

    def _lies_why(self) -> str | None:
        lies = self.cell.where_it_lies()
        return lies if isinstance(lies, str) else None

    def moves_problem(self, moves: list[tuple[str, cell_layout.Place, bool]]) -> str | None:
        """Why these moves (object, place, from where it lies) cannot be carried out, as far as can be
        told before they run, or None. A move from where it lies takes the object the move before left,
        or, first, the one the last cycle left, shown there."""
        if not moves:
            return "no moves to carry out"
        held, lies = self.cell.object_name, self.at_lie
        for k, (name, _, from_lie) in enumerate(moves):
            which = f"move {k + 1}: " if len(moves) > 1 else ""
            if name not in self.menu[self.cell.gripper][0]:
                return f"{which}{name} is not offered with the {self.labels[self.cell.gripper]}"
            if from_lie:
                if not lies:
                    return f"{which}{name} cannot be taken where it lies: {self._lies_why() or 'it is at its start spot'}"
                if name != held:
                    return f"{which}{name} cannot be taken where it lies: the object there is {held}"
            held, lies = name, True
        return None

    def refused(self) -> str | None:
        """Why an action cannot be taken now: the cell is busy, or another part holds the controls."""
        return BUSY if self.busy else self.held

    def choose_gripper(self, gripper: str) -> str | None:
        if problem := self.refused():
            return problem
        if gripper not in self.menu:
            return f"{gripper} is not offered"
        if self.fixed_gripper and gripper != self.cell.gripper:
            return "the gripper stays as started: the locator's camera mount comes from its launch file"
        self._spawn(self._switch_gripper(gripper))
        return None

    def choose_object(self, name: str) -> str | None:
        if problem := self.refused():
            return problem
        if name not in self.menu[self.cell.gripper][0]:
            return f"{name} is not offered with the {self.labels[self.cell.gripper]}"
        self._spawn(self._switch(name))
        return None

    def set_pose(self, pose: int) -> str | None:
        """The next cycle's start pose (seeded: the same number, the same start), shown at once."""
        if problem := self.refused():
            return problem
        if int(pose) == self.pose:
            return None
        self.pose = int(pose)
        self._changed()
        self._spawn(self._locked(lambda: self._show(where_it_lies=False)))
        return None

    def choose_place(self, spot: str | None = None, xy: tuple[float, float] | None = None) -> str | None:
        """Where the next cycles put the object down: a spot by its name, or a point on the table (x,
        y in metres) clear of its edge and of the arm's base. The place marker goes there."""
        if problem := self.refused():
            return problem
        if spot is not None and xy is None:
            name = spot.strip().lower()
            if name not in cell_layout.SPOTS:
                return f"there is no spot {spot!r}; the spots are {', '.join(cell_layout.SPOTS)}"
            place = cell_layout.spot(name)
        elif xy is not None and spot is None:
            try:
                place = cell_layout.free(*xy)
            except ValueError as e:
                return str(e)
        else:
            return "a place is a spot, or a point x, y"
        if place == self.place:
            return None
        self.place = place
        self._heading()
        self._changed()
        self._spawn(self._move_place(place))
        return None

    def carry_out(self, moves: list[tuple[str, cell_layout.Place, bool]]) -> str | None:
        """Moves the operator confirmed, in order, one cycle each: (object, place, from where it lies),
        the object and the place chosen first, as their actions would, then the cycle run: from the
        start pose, or from where the last cycle left the object. Busy from the start, so nothing
        comes between; stop() ends it after the move that runs. The conversation's: busy `by` it.
        Afterwards the object is shown where it lies, for the next move to go on from there."""
        if problem := self.refused() or self.moves_problem(moves):
            return problem
        self.busy, self.stopping, self.by = True, False, "conversation"
        self._changed()
        self._spawn(self._carry_out(list(moves)))
        return None

    def add_targets(self, targets: list[tuple[str, tuple[float, float], tuple[float, float, float]]]) -> str | None:
        """Spots of the operator's own, (name, (x, y), (r, g, b)) each: from now on spots like the
        three, to choose and to name in a sentence, for every cycle while the window runs, each
        marked on the table in its colour. All are added, or none, with why."""
        if problem := self.refused():
            return problem
        if not targets:
            return "no targets to add"
        names = [name.strip().lower() for name, _, _ in targets]
        if len(set(names)) < len(names):
            return f"two targets are named {next(n for n in names if names.count(n) > 1)!r}"
        for name, xy, colour in targets:
            if problem := cell_layout.spot_problem(name, xy, colour):
                return problem
        added = [cell_layout.add_spot(name, xy, colour) for name, xy, colour in targets]
        self._emit({"type": "targets", "text": "added targets: " + ", ".join(f"{p.spot} {p.xy[0]:.2f}, {p.xy[1]:.2f}" for p in added),
                    "targets": [{"name": p.spot, "xy": list(p.xy), "colour": list(p.colour)} for p in added]})
        self._changed()
        self._spawn(self._mark_targets())
        return None

    def run(self, n: int) -> str | None:
        """Run n cycles, from the start pose on (each the next pose)."""
        if problem := self.refused():
            return problem
        if int(n) < 1:
            return "run at least one cycle"
        self.busy, self.stopping, self.by = True, False, "controls"
        self._changed()
        self._spawn(self._run(int(n)))
        return None

    def stop(self) -> str | None:
        """Stop after the cycle that runs: the controls' cycles, or the confirmed moves."""
        if not self.busy:
            return "nothing runs"
        self.stopping = True
        self._say(self.status + "  (stopping after this cycle)")
        return None

    async def start(self) -> None:
        """Once the cell is built and the views subscribed: the first heading, and the first start."""
        self._heading()
        self._changed()
        await self._locked(self._show)

    async def settled(self) -> None:
        """Until every action taken has done its work."""
        while self._tasks:
            await asyncio.gather(*list(self._tasks), return_exceptions=True)

    def emit(self, event: dict) -> None:
        """Put another part's event in the stream, to every subscriber; a state event (with state())
        says the controls changed."""
        self._emit(event)

    def spawn(self, work: Coroutine) -> None:
        """Start another part's work, which settled() waits for. It must catch its own errors."""
        self._spawn(work)

    def hold(self, why: str | None) -> None:
        """Hold the controls for another part's work (`why`, said when an action is refused), or free
        them (None)."""
        self.held = why
        self._changed()

    # --- the work --------------------------------------------------------------------------------
    def _spawn(self, work: Coroutine) -> None:
        task = asyncio.ensure_future(work)
        self._tasks.add(task)
        task.add_done_callback(self._done)

    def _done(self, task: asyncio.Task) -> None:
        self._tasks.discard(task)
        e = None if task.cancelled() else task.exception()
        if e is not None:
            traceback.print_exception(e)
            self.busy = self.stopping = False
            self.by = None
            self._say(f"error: {e}")

    async def _locked(self, work: Callable[[], Coroutine]) -> None:
        async with self.lock:
            await work()

    async def _switch(self, name: str) -> None:
        async with self.lock:
            if name == self.cell.object_name:
                return
            if await self.cell.load_object(name):
                self._heading()
            await self._show(where_it_lies=False)

    async def _switch_gripper(self, gripper: str) -> None:
        """Build the cell again with this gripper, keeping the object if the gripper has robust
        grasps for it (otherwise the first in its list)."""
        async with self.lock:
            cell = self.cell
            if gripper == cell.gripper:
                return
            problem = cell.cannot_use(gripper)
            if problem:
                self._say(problem)
                return
            objects = self.menu[gripper][0]
            name = cell.object_name if cell.object_name in objects else objects[0]
            self.busy, self.by = True, "controls"
            self._say(f"Building the cell with the {self.labels[gripper]}...")
            ok = False
            try:
                ok = await cell.build(gripper, name)
            except Exception as e:  # noqa: BLE001  shown in the views; the window stays usable
                traceback.print_exc()
                self.status = f"error: {e}"
            finally:
                self.busy, self.by = False, None
                self._changed()
            if ok:
                self._heading()
                await self._show(where_it_lies=False)

    async def _carry_out(self, moves: list[tuple[str, cell_layout.Place, bool]]) -> None:
        cell, failed, n = self.cell, False, len(moves)
        async with self.lock:
            try:
                for k, (name, place, from_lie) in enumerate(moves):
                    if from_lie:
                        lies = cell.where_it_lies()
                        if isinstance(lies, str):  # the move before did not leave it where a cycle can start
                            self.status = f"stopped before move {k + 1} of {n}: {name} cannot be taken where it lies: {lies}"
                            failed = True
                            break
                        if place != self.place:
                            self.place = place
                            await cell.set_place(place)
                            self._heading()
                        await cell.begin_run()
                        await self._cycle(f" (move {k + 1}/{n})" if n > 1 else "", where_it_lies=True)
                        if self.stopping:
                            break
                        continue
                    changed = name != cell.object_name or place != self.place
                    if name != cell.object_name and not await cell.load_object(name):
                        self.status = f"{name} could not be loaded (no robust grasps): " + \
                                      ("nothing was run" if k == 0 else f"stopped before move {k + 1} of {n}")
                        failed = True
                        break
                    if place != self.place:
                        self.place = place
                        await cell.set_place(place)
                    if changed or self.at_lie:  # from the start pose, shown
                        if changed:
                            self._heading()
                        await self._show(where_it_lies=False)
                    await cell.begin_run()
                    await self._cycle(f" (move {k + 1}/{n})" if n > 1 else "")
                    if self.stopping:
                        break
            except Exception as e:  # noqa: BLE001  shown in the views; the window stays usable
                traceback.print_exc()
                self.status, failed = f"error: {e}", True
            finally:
                self.busy = self.stopping = False
                self.by = None
                self._changed()
            if not failed:
                await self._show(where_it_lies=True)  # for the next move to go on from there

    async def _cycle(self, label: str, where_it_lies: bool = False) -> None:
        """One cycle from the start pose, or from where the last one left the object (`label` after the
        pose in its name), its result reported, and the next start pose taken up."""
        i = self.pose
        for text in self.cell.guard():
            self._emit({"type": "warning", "text": text})
        name = f"where it lies{label}" if where_it_lies else f"start pose {i}{label}"
        try:
            r = (await self.cell.run_cycle(i, name, self._on_log, where_it_lies=True, on_progress=self._on_policy)
                 if where_it_lies else await self.cell.run_cycle(i, name, self._on_log, on_progress=self._on_policy))
        finally:
            self.policy, self._policy_pushed = None, (-POLICY_PUSH_S, None)
        self._emit(self._result(i, r, where_it_lies))
        self.pose = i + 1
        self._changed()

    async def _mark_targets(self) -> None:
        """The added spots marked on the table; then the cell as the next cycle starts again: marking
        them stops the simulation, which leaves the arm at zero joint angles, lying over the table."""
        async with self.lock:
            await self.cell.show_targets()
            await self._show()

    async def _move_place(self, place: cell_layout.Place) -> None:
        async with self.lock:
            await self.cell.set_place(place)
            await self._show()

    async def _show(self, where_it_lies: bool | None = None) -> None:
        """Show the cell as the next cycle starts: the object at its start pose (where_it_lies False), or
        where the last cycle left it (True, when a cycle can start there), or as it is shown now (None);
        the arm at home."""
        cell, i = self.cell, self.pose
        lie = (self.at_lie if where_it_lies is None else where_it_lies) and not isinstance(cell.where_it_lies(), str)
        yaw, pick = await (cell.show(i, where_it_lies=True) if lie else cell.show(i))
        self.at_lie, self.object_xy = lie, (float(pick[0]), float(pick[1]))
        whose = f"{self.labels[cell.gripper]} x {cell.object_name} ({cell.grasp_count} robust grasps)"
        if lie:
            self._say(f"{whose}, where the last move left it: turned {yaw:+.0f} deg at ({pick[0]:.3f}, {pick[1]:.3f}). Ready.")
        else:
            self._say(f"{whose}, start pose {i}: turned {yaw:+.0f} deg at ({pick[0]:.3f}, {pick[1]:.3f}). Ready.")

    async def _run(self, n: int) -> None:
        cell = self.cell
        failed = False
        async with self.lock:
            try:
                await cell.begin_run()
                for k in range(n):
                    await self._cycle(f" ({k + 1}/{n})" if n > 1 else "")
                    if self.stopping:
                        break
            except Exception as e:  # noqa: BLE001  shown in the views; the window stays usable
                traceback.print_exc()
                self.status, failed = f"error: {e}", True
            finally:
                self.busy = self.stopping = False
                self.by = None
                self._changed()
            if not failed:
                await self._show(where_it_lies=False)

    def _on_log(self, line: str) -> None:
        self._say(line.replace("[cell] ", ""))

    def _on_policy(self, progress: dict) -> None:
        """How a policy's cycle stands: to the views at most every POLICY_PUSH_S, and at once when the
        gripper turns."""
        self.policy = progress
        now, (then, gripper) = self.clock(), self._policy_pushed
        if now - then >= POLICY_PUSH_S or progress.get("gripper") != gripper:
            self._policy_pushed = (now, progress.get("gripper"))
            self._changed()

    def _heading(self) -> None:
        gripper, name = self.cell.gripper, self.cell.object_name
        text = f"{self.labels[gripper]} x {name}"
        if self.place.spot != cell_layout.DEFAULT:
            text += f", to {place_text(self.place)}"
        self._emit({"type": "heading", "gripper": gripper, "object": name, "text": text})

    def _result(self, pose: int, r: dict, where_it_lies: bool = False) -> dict:
        return {"type": "result", "pose": pose, "ok": r["outcome"] == "placed", "text": result_text(pose, r, where_it_lies),
                "policy": r.get("policy"),
                **{k: plain(r.get(k)) for k in RESULT_FIELDS}}
